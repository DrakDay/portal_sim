"""Write runs/<pass_id>/ (generation side: sim/capture.py, later the hardware recorder).

The only module that writes truth/. Observation readers (run_io.Run, live.LiveSource) never open it. Truth file names
come from portal_core/truth.py, imported only inside the truth writers so that importing portal_core for observation
(fusion, gateway) does not load the truth module.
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
        self.frame_index: dict[str, list] = {}

    def write_rgb_frame(self, stream: str, rgb: np.ndarray, entry: dict) -> None:
        """Append a lossless instrument observation; never replace an existing sample."""
        from PIL import Image
        t = float(entry['sim_t'])
        if Path(stream).name != stream or stream in ('.', '..'):
            raise ValueError('RGB stream must be a single path component')
        if not np.isfinite(t) or rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
            raise ValueError('RGB frame requires finite float64 time and uint8 HxWx3 pixels')
        index = self.frame_index.setdefault(stream, [])
        if index and t <= index[-1]['sim_t']:
            raise ValueError(f'{stream}: frame times must increase strictly')
        d = self.dir / stream
        d.mkdir(exist_ok=True)
        name = f'{t:020.9f}.png'
        with (d / name).open('xb') as output:
            Image.fromarray(rgb).save(output, 'PNG')
        index.append(dict(entry, file=name, sim_t=t, width=rgb.shape[1], height=rgb.shape[0]))

    def write_lidar_scan(self, stream: str, points: np.ndarray, t_start: float, t_end: float, raw: dict) -> None:
        if points.dtype != LIDAR_DTYPE:
            raise TypeError(f'write_lidar_scan({stream!r}): points dtype {points.dtype}, expected LIDAR_DTYPE {LIDAR_DTYPE}')
        d = self.dir / stream
        d.mkdir(exist_ok=True)
        name = scan_name(t_start)
        np.save(d / name, points)
        self.index.setdefault(stream, []).append(dict(file=name, t_start=t_start, t_end=t_end, points=int(len(points)), **raw))

    def write_truth(self, name: str, data) -> Path:
        from . import truth
        d = self.dir / truth.TRUTH_DIR
        d.mkdir(exist_ok=True)
        p = d / name
        if isinstance(data, np.ndarray):
            np.save(p, data)
        elif isinstance(data, str):
            p.write_text(data, encoding='utf-8')
        else:
            p.write_text(json.dumps(data, indent=1), encoding='utf-8')
        return p

    def write_lidar_hits(self, stream: str, t_start: float, hit_index: np.ndarray) -> Path:
        """Per-point index into the hit prim table, same order as write_lidar_scan(stream, ..., t_start)."""
        from .truth import hits_name
        return self.write_truth(hits_name(stream, t_start), hit_index)

    def write_hit_prims(self, table: dict[str, str]) -> Path:
        """{str(index): hit label}."""
        from .truth import HIT_PRIMS_FILE
        return self.write_truth(HIT_PRIMS_FILE, table)

    def write_cart_trajectory(self, csv: str) -> Path:
        from .truth import CART_TRAJECTORY_FILE
        return self.write_truth(CART_TRAJECTORY_FILE, csv)

    def truth_files(self) -> list[str]:
        from .truth import truth_dir
        return sorted(f.name for f in truth_dir(self.dir).glob('*'))

    def finish(self, manifest: dict) -> Path:
        for stream, frames in self.frame_index.items():
            with (self.dir / stream / 'frames.json').open('x', encoding='utf-8') as output:
                json.dump(frames, output, indent=1)
        for stream, scans in self.index.items():
            (self.dir / stream / 'scans.json').write_text(json.dumps(scans, indent=1), encoding='utf-8')
        manifest = dict(pass_id=self.pass_id, schema=SCHEMA, **manifest)
        p = self.dir / 'manifest.json'
        p.write_text(json.dumps(manifest, indent=1, default=str), encoding='utf-8')
        return p
