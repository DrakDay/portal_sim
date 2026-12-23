"""What the viewer was shown during a saved pass: the simulator's picture, the robot's pictures and where it was.

Instruments record themselves (portal_core/runs/writer.py). This records the rest of what the live channel carried, so a
replay can show the same inspection again, the robot's part included. Nothing here is a measurement, and fusion and
evaluation never read it.

    runs/<pass_id>/view/index.jsonl   a header line, then one line per record in the order it was sent
    runs/<pass_id>/view/frames.bin    the JPEG pictures, one after another; a frame line has its offset and size

A record is a `frame` (a picture's live-channel entry) or a `mission` (the status's mission block). Both have `t`, seconds
on the pass clock. The pass's manifest is written before the robot leaves, so the directory grows after it. A line is
written after the bytes it names, so a recording cut short is readable up to its last whole line.
"""
from __future__ import annotations

import json
import logging
import threading
from pathlib import Path

logger = logging.getLogger(__name__)

SCHEMA = 'portal_sim.view_recording/1'
VIEW_DIR = 'view'
INDEX_FILE = 'index.jsonl'
FRAMES_FILE = 'frames.bin'
# Identity of the live session a picture came from. A replay is a session of its own and stamps its own.
SESSION_KEYS = ('epoch', 'generation', 'pass_id', 'rendered_wall', 'encode_ms')


class ViewRecorder:
    """Writes one pass's view recording. `frame` and `status` may be called from any thread and never raise."""

    def __init__(self, pass_dir: Path, pass_id: str, streams: dict):
        """streams: the live meta's entries of the non-instrument streams (the presentation camera), kept for replay."""
        self.pass_id = pass_id
        self.dir = Path(pass_dir) / VIEW_DIR
        self.dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._offset = 0
        self._last_mission: dict | None = None
        self._frames = (self.dir / FRAMES_FILE).open('wb')
        self._index = (self.dir / INDEX_FILE).open('w', encoding='utf-8', newline='\n')
        self._line(dict(kind='header', schema=SCHEMA, pass_id=pass_id, streams=streams))

    def _line(self, record: dict) -> None:
        self._index.write(json.dumps(record, default=str) + '\n')
        self._index.flush()

    def _guarded(self, write) -> None:
        """Run write() under the lock. A failure ends the recording, not the pass."""
        with self._lock:
            if self._index is None:
                return
            try:
                write()
            except (OSError, ValueError, TypeError):
                logger.exception('%s: recording the view failed; it stops here and the pass goes on', self.pass_id)
                self._close()

    def frame(self, entry: dict, jpeg: bytes) -> None:
        """One picture on its way to the viewer. Instruments and pictures of another pass or without a time are skipped."""
        t = entry.get('sim_t')
        if entry.get('instrument') or t is None or entry.get('pass_id') != self.pass_id:
            return

        def write():
            self._frames.write(jpeg)
            self._frames.flush()
            self._line(dict(kind='frame', t=float(t), offset=self._offset, bytes=len(jpeg),
                            entry={k: v for k, v in entry.items() if k not in SESSION_KEYS}))
            self._offset += len(jpeg)
        self._guarded(write)

    def status(self, status: dict) -> None:
        """The mission block of one status, when it changed."""
        mission, t = status.get('mission') or dict(active=False), status.get('sim_t')
        if t is None or status.get('pass_id') != self.pass_id:
            return
        if self._last_mission is None and not mission.get('active'):
            return                                   # the robot has not left yet

        def write():
            if mission != self._last_mission:
                self._last_mission = mission
                self._line(dict(kind='mission', t=float(t), mission=mission))
        self._guarded(write)

    def _close(self) -> None:
        for f in (self._frames, self._index):
            try:
                f.close()
            except OSError:
                logger.exception('%s: closing the view recording failed', self.pass_id)
        self._frames = self._index = None

    def close(self) -> None:
        with self._lock:
            if self._index is not None:
                self._close()


class ViewRecording:
    """Reads one pass's view recording. `load` returns None for a pass without one."""

    def __init__(self, directory: Path, header: dict, records: list[dict]):
        self.dir, self.streams = Path(directory), header.get('streams') or {}
        self.frames = [r for r in records if r['kind'] == 'frame']
        self.missions = [r for r in records if r['kind'] == 'mission']

    @classmethod
    def load(cls, pass_dir: Path) -> 'ViewRecording | None':
        directory = Path(pass_dir) / VIEW_DIR
        index, frames = directory / INDEX_FILE, directory / FRAMES_FILE
        if not index.is_file() or not frames.is_file():
            return None
        size, records = frames.stat().st_size, []
        for line in index.read_text(encoding='utf-8').splitlines():
            try:
                record = json.loads(line)
            except ValueError:                       # the line the recording was cut off in
                break
            if record.get('kind') == 'frame' and record['offset'] + record['bytes'] > size:
                break
            records.append(record)
        if not records or records[0].get('schema') != SCHEMA:
            raise ValueError(f'{index}: not a {SCHEMA} recording')
        return cls(directory, records[0], records[1:])

    def jpeg(self, record: dict) -> bytes:
        with (self.dir / FRAMES_FILE).open('rb') as f:
            f.seek(record['offset'])
            return f.read(record['bytes'])


def add_phase(phases: list[dict], t: float | None, mission: dict | None) -> list[dict]:
    """`phases` with the mission's current step appended when it differs from the last one.

    phases: [{t, phase, waypoint}], what the viewer's time bar is divided by. phase is None once the robot is home.
    """
    mission = mission or {}
    active = bool(mission.get('active'))
    step = dict(phase=mission.get('phase') if active else None, waypoint=mission.get('waypoint') if active else None)
    if t is None or (not phases and not active):
        return phases
    if phases and all(phases[-1][k] == step[k] for k in step):
        return phases
    return [*phases, dict(t=float(t), **step)]
