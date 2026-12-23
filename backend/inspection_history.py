"""Archived inspections for the viewer's result and history pages. Read-only on the inspections directory.

An inspection leaves report.json, decisions.jsonl and, when its pass was not saved, its photos in a directory of its own
(backend/inspection_host.py). The photos of a saved pass stay in the pass's robot/ directory. A photo is served only when
the report names it, and only from below one of the given run roots. What a gantry camera saw comes from the recording of
the inspection's pass, when that pass was saved.
"""
from __future__ import annotations

import json
import logging
import re
import time
from pathlib import Path

import numpy as np

from portal_core import Run
from portal_core.runs.view_recording import INDEX_FILE, VIEW_DIR
from portal_core.sensors.thermal import live_frame

logger = logging.getLogger(__name__)

INSPECTION_ID = re.compile(r'insp_[0-9A-Za-z_]+')
REPORT_FILE, DECISIONS_FILE = 'report.json', 'decisions.jsonl'
# The thermal photo is a 16-bit temperature grid no browser can draw. The robot writes a coloured picture beside it.
THERMAL_SUFFIX, THERMAL_VIEW_SUFFIX = '_thermal.png', '_thermal_view.png'
# A pixel shows a heat finding when it is this close to the finding's temperature, as a share of its distance from the
# threshold. Narrow enough to leave out another, cooler or hotter, part of the same picture. Chooses a picture only.
NEAR_VALUE = 0.25
CARD_KEYS = ('id', 'type', 'component', 'location', 'value', 'threshold', 'unit')


def _findings(report: dict) -> list[dict]:
    """The findings the report ends with; an inspection that was cut off has only the first ones."""
    findings = report.get('findings') or {}
    return findings.get('final') or findings.get('initial') or []


class InspectionHistory:
    def __init__(self, run_roots: list[Path], name: str):
        """run_roots: where passes are, searched in order. name: the inspections directory below each of them."""
        self.run_roots = list(dict.fromkeys(Path(r).resolve() for r in run_roots))
        self.roots = [r / name for r in self.run_roots]

    # ---- reading ---------------------------------------------------------------------------------------------------
    def _dir(self, inspection_id: str) -> Path:
        if not isinstance(inspection_id, str) or not INSPECTION_ID.fullmatch(inspection_id):
            raise ValueError(f'invalid inspection id {inspection_id!r}')
        found = [r / inspection_id for r in self.roots if (r / inspection_id / REPORT_FILE).is_file()]
        if not found:
            raise FileNotFoundError(f'{inspection_id}: no archived report')
        return found[0]

    def _report(self, inspection_id: str) -> dict:
        return json.loads((self._dir(inspection_id) / REPORT_FILE).read_text(encoding='utf-8'))

    def _pass_dir(self, pass_id) -> Path | None:
        """The saved pass of an inspection, or None. A pass is replayable once its manifest is written."""
        for root in self.run_roots:
            if pass_id and (root / str(pass_id) / 'manifest.json').is_file():
                return root / str(pass_id)
        return None

    def _photo(self, relative: str) -> Path | None:
        """A photo named by a report, as a file the browser can show."""
        if relative.endswith(THERMAL_SUFFIX):
            relative = relative[:-len(THERMAL_SUFFIX)] + THERMAL_VIEW_SUFFIX
        for root in self.run_roots:
            path = (root / relative).resolve()
            if path.is_relative_to(root) and path.is_file():
                return path
        return None

    # ---- answers ---------------------------------------------------------------------------------------------------
    def list(self) -> dict:
        """Every archived inspection, newest first, with what a card shows."""
        out = []
        for path in (p for root in self.roots for p in root.glob(f'*/{REPORT_FILE}')):
            try:
                report = self._report(path.parent.name)
                out.append(self._card(report))
            except (OSError, ValueError, KeyError, TypeError) as exc:      # one broken report must not hide the others
                logger.warning('%s: unreadable report (%s: %s)', path, type(exc).__name__, exc)
        out.sort(key=lambda c: (c['started_wall'] or 0, c['inspection_id']), reverse=True)
        return dict(inspections=out)

    def _card(self, report: dict) -> dict:
        times, pass_dir = report.get('times') or {}, self._pass_dir(report.get('pass_id'))
        photos = self._photos(report)
        return dict(inspection_id=report['inspection_id'], pass_id=report.get('pass_id'), state=report.get('state'),
                    source=report.get('source'), end_reason=report.get('end_reason'),
                    started_wall=times.get('started_wall'), archived_wall=times.get('archived_wall'),
                    findings=[{k: f.get(k) for k in CARD_KEYS} for f in _findings(report)],
                    missions=len(report.get('missions') or []), photos=sum(len(p['kinds']) for p in photos),
                    cover=next((dict(mission=p['mission'], waypoint=p['waypoint']) for p in photos if 'rgb' in p['kinds']), None),
                    recorded=pass_dir is not None,
                    view_recorded=pass_dir is not None and (pass_dir / VIEW_DIR / INDEX_FILE).is_file())

    def _photos(self, report: dict) -> list[dict]:
        """[{mission, waypoint, kinds: {kind: metadata}}] of the photos that are still on disk."""
        out = []
        for mission in report.get('missions') or []:
            for waypoint, files in (mission.get('images') or {}).items():
                found = {kind: self._photo(relative) for kind, relative in files.items()}
                about = self._about(next((p for p in found.values() if p is not None), None), waypoint)
                out.append(dict(mission=mission['n'], waypoint=waypoint, pose=about.get('pose'),
                                kinds={kind: about.get(kind) or {} for kind, path in found.items() if path is not None}))
        return out

    @staticmethod
    def _about(photo: Path | None, waypoint: str) -> dict:
        """What the robot wrote about its photos at a waypoint: resolution, field of view, apparent temperatures."""
        path = None if photo is None else photo.parent / f'{waypoint}.json'
        if path is None or not path.is_file():
            return {}
        return json.loads(path.read_text(encoding='utf-8'))

    def detail(self, inspection_id: str) -> dict:
        report = self._report(inspection_id)
        pass_dir = self._pass_dir(report.get('pass_id'))
        return dict(report=report, photos=self._photos(report), log=self._decisions(inspection_id),
                    best_views={} if pass_dir is None else self._best_views(Run(pass_dir), report),
                    recorded=pass_dir is not None,
                    view_recorded=pass_dir is not None and (pass_dir / VIEW_DIR / INDEX_FILE).is_file())

    @staticmethod
    def _best_views(run: Run, report: dict) -> dict[str, float]:
        """finding id -> the pass time at which one of its thermal cameras saw it best: the frame of its evidence with
        the most pixels near the finding's temperature. The middle of the evidence can miss the part altogether."""
        out = {}
        for f in _findings(report):
            evidence = f.get('evidence') or {}
            t0, t1 = evidence.get('t_first'), evidence.get('t_last')
            streams = [s for s in evidence.get('streams') or [] if s in run.thermal_streams]
            if not streams or None in (t0, t1, f.get('value'), f.get('threshold')):
                continue
            near = NEAR_VALUE * abs(f['value'] - f['threshold'])
            seen = [(int(np.count_nonzero(np.abs(run.load_thermal_c(s, e) - f['value']) <= near)), e['sim_t'])
                    for s in streams for e in run.frames(s) if t0 <= e['sim_t'] <= t1]
            pixels, t = max(seen, default=(0, None))
            if pixels:
                out[f['id']] = t
        return out

    def _decisions(self, inspection_id: str) -> list[dict]:
        """The decision log without the views put to the seat, which repeat the report."""
        path = self._dir(inspection_id) / DECISIONS_FILE
        if not path.is_file():
            return []
        entries = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]
        return [e for e in entries if e.get('kind') != 'view']

    def photo(self, inspection_id: str, mission: int, waypoint: str, kind: str) -> Path:
        """The file of one photo the report names."""
        for m in self._report(inspection_id).get('missions') or []:
            relative = ((m.get('images') or {}).get(waypoint) or {}).get(kind) if m.get('n') == mission else None
            path = self._photo(relative) if relative else None
            if path is not None:
                return path
        raise FileNotFoundError(f'{inspection_id}: no {kind} photo of {waypoint} in mission {mission}')

    def gantry_picture(self, inspection_id: str, stream: str, t: float) -> bytes:
        """JPEG of the last frame a gantry camera recorded up to pass time t, coloured as in the live view."""
        pass_dir = self._pass_dir(self._report(inspection_id).get('pass_id'))
        if pass_dir is None:
            raise FileNotFoundError(f'{inspection_id}: its pass was not saved')
        run = Run(pass_dir)
        if stream not in run.rgb_streams + run.thermal_streams:
            raise FileNotFoundError(f'{inspection_id}: no recorded pictures of {stream}')
        entry = max((e for e in run.frames(stream) if e['sim_t'] <= t), key=lambda e: e['sim_t'], default=None)
        if entry is None:
            raise FileNotFoundError(f'{inspection_id}: {stream} recorded nothing before {t} s')
        if stream in run.rgb_streams:
            return run.frame_jpeg(stream, entry)
        profile = run.manifest['devices'][stream]['profile']
        preview = profile['preview']
        return live_frame(dict(entry, stream=stream), run.load_thermal_c(stream, entry), run.manifest['calibration'][stream],
                          preview, time.time(), profile['palettes'][preview['palette']])[1]
