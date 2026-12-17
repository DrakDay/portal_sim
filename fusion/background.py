"""Static background as a voxel occupancy set, built from an empty-track pass (cart absent)."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np

from portal_core import Run, select_points, sensor_to_portal
from portal_core.config import ResourceRoots
from portal_core.sensors.lidar import lidar_provenance, resolve_lidar_devices

_OFF, _S = 1 << 15, 1 << 16          # voxel index offset / stride: +-32768 voxels per axis


def voxel_keys(xyz: np.ndarray, voxel: float) -> np.ndarray:
    i = np.floor(xyz / voxel).astype(np.int64) + _OFF
    return (i[:, 0] * _S + i[:, 1]) * _S + i[:, 2]


class Background:
    def __init__(self, keys: np.ndarray, voxel: float, source: dict):
        self.keys, self.voxel, self.source = np.sort(np.unique(keys)), voxel, source

    def contains(self, xyz: np.ndarray) -> np.ndarray:
        if not self.keys.size:
            return np.zeros(len(xyz), bool)
        k = voxel_keys(xyz, self.voxel)
        pos = np.searchsorted(self.keys, k)
        pos[pos == len(self.keys)] = 0
        return self.keys[pos] == k

    @classmethod
    def from_empty_run(cls, run: Run, lidar_cfg: dict, voxel: float, dilate: int, cache_dir: Path | None = None,
                       *, resources: ResourceRoots | None = None, override_lidar: bool = False):
        if cache_dir is None:
            if resources is None:
                raise TypeError('from_empty_run requires resources or an explicit cache_dir')
            directory = resources.result_dir(run.pass_id)
        else:
            directory = resources.writable(cache_dir) if resources is not None else cache_dir
        devices = resolve_lidar_devices(run.manifest, lidar_cfg, override=override_lidar)
        scans = {s: run.scans(s) for s in run.lidar_streams}
        profiles = {s: devices[s].profile(run.manifest['devices'][s]) for s in scans}
        sig = dict(pass_id=run.pass_id, voxel=voxel, dilate=dilate, lidar_devices=lidar_provenance(devices))
        # Retain the existing scalar keys for identical profiles across the two sensors.
        for key in ('channels', 'min_range_m'):
            unique = {device.values[key] for device in devices.values()}
            sig[key] = next(iter(unique)) if len(unique) == 1 else None
        inputs = {s: [(e['file'], (run.dir / s / e['file']).stat().st_mtime_ns) for e in entries]
                  for s, entries in scans.items()}
        identity = dict(signature=sig, run_path=str(run.dir.resolve()), inputs=inputs,
                        calibration=run.manifest['calibration'],
                        kept_rings={s: p.kept_rings().tolist() for s, p in profiles.items()})
        tag = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()[:12]
        cache = directory / f'background_{tag}.npz'
        if resources is not None:
            cache = resources.writable(cache)
        if cache.exists():
            with np.load(cache) as z:
                return cls(z['keys'], float(z['voxel']), sig)
        keys = []
        for stream, entries in scans.items():
            T = run.sensor_to_portal(stream)
            for e in entries:
                selected = select_points(run.load_scan(stream, e), profiles[stream])
                keys.append(np.unique(voxel_keys(sensor_to_portal(selected, T), voxel)))
        base = np.unique(np.concatenate(keys)) if keys else np.empty(0, np.int64)
        if dilate:
            i = np.stack([base // (_S * _S), (base // _S) % _S, base % _S], 1)
            r = np.arange(-dilate, dilate + 1)
            offs = np.stack(np.meshgrid(r, r, r, indexing='ij'), -1).reshape(-1, 3)
            j = (i[:, None, :] + offs[None]).reshape(-1, 3)
            base = np.unique((j[:, 0] * _S + j[:, 1]) * _S + j[:, 2])
        directory.mkdir(parents=True, exist_ok=True)
        with NamedTemporaryFile(dir=directory, suffix='.npz', delete=False) as f:
            temporary = Path(f.name)
        try:
            np.savez_compressed(temporary, keys=base, voxel=voxel)
            temporary.replace(cache)
        finally:
            temporary.unlink(missing_ok=True)
        return cls(base, voxel, sig)
