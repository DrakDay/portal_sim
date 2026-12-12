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

    def __init__(self, root: Path, prefix: str = 'pass_'):
        root.mkdir(parents=True, exist_ok=True)
        taken = [int(p.name[len(prefix):]) for p in root.glob(prefix + '*') if p.name[len(prefix):].isdigit()]
        self.pass_id = f'{prefix}{(max(taken) + 1 if taken else 1):04d}'
        self.dir = root / self.pass_id
        self.dir.mkdir()
        self.index: dict[str, list] = {}

    def write_lidar_scan(self, stream: str, points: np.ndarray, t_start: float, t_end: float, raw: dict) -> None:
        assert points.dtype == LIDAR_DTYPE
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
