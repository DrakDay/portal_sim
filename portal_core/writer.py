"""Write runs/<pass_id>/ (generation side: sim/capture.py, later the hardware recorder).

The only module that writes truth/. Observation readers (run_io.Run, live.LiveSource) never open it.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .run_io import LIDAR_DTYPE, SCHEMA, scan_name


class RunWriter:
    """Creates runs/<pass_id>/ and writes streams; used by sim/capture.py."""

    def __init__(self, root: Path, prefix: str = 'pass_', *, reserved_root: Path | None = None):
        root.mkdir(parents=True, exist_ok=True)
        roots = {root, reserved_root} - {None}
        taken = [int(p.name[len(prefix):]) for base in roots for p in base.glob(prefix + '*')
                 if p.name[len(prefix):].isdigit()]
        number = max(taken, default=0) + 1
        while True:
            self.pass_id = f'{prefix}{number:04d}'
            self.dir = root / self.pass_id
            try:
                self.dir.mkdir()
                break
            except FileExistsError:
                number += 1
        self.index: dict[str, list] = {}

    def write_lidar_scan(self, stream: str, points: np.ndarray, t_start: float, t_end: float, raw: dict) -> None:
        if points.dtype != LIDAR_DTYPE:
            raise TypeError(f'write_lidar_scan({stream!r}): points dtype {points.dtype}, expected LIDAR_DTYPE {LIDAR_DTYPE}')
        d = self.dir / stream
        d.mkdir(exist_ok=True)
        name = scan_name(t_start)
        np.save(d / name, points)
        self.index.setdefault(stream, []).append(dict(file=name, t_start=t_start, t_end=t_end, points=int(len(points)), **raw))

    def write_truth(self, name: str, data) -> Path:
        d = self.dir / 'truth'
        d.mkdir(exist_ok=True)
        p = d / name
        if isinstance(data, np.ndarray):
            np.save(p, data)
        elif isinstance(data, str):
            p.write_text(data, encoding='utf-8')
        else:
            p.write_text(json.dumps(data, indent=1), encoding='utf-8')
        return p

    def finish(self, manifest: dict) -> Path:
        for stream, scans in self.index.items():
            (self.dir / stream / 'scans.json').write_text(json.dumps(scans, indent=1), encoding='utf-8')
        manifest = dict(pass_id=self.pass_id, schema=SCHEMA, **manifest)
        p = self.dir / 'manifest.json'
        p.write_text(json.dumps(manifest, indent=1, default=str), encoding='utf-8')
        return p
