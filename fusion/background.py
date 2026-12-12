"""Static background as a voxel occupancy set, built from an empty-track pass (cart absent)."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

from portal_core import LidarProfile, Run, select_points, sensor_to_portal

_OFF, _S = 1 << 15, 1 << 16          # voxel index offset / stride: +-32768 voxels per axis


def voxel_keys(xyz: np.ndarray, voxel: float) -> np.ndarray:
    i = np.floor(xyz / voxel).astype(np.int64) + _OFF
    return (i[:, 0] * _S + i[:, 1]) * _S + i[:, 2]


class Background:
    def __init__(self, keys: np.ndarray, voxel: float, source: dict):
        self.keys, self.voxel, self.source = np.sort(np.unique(keys)), voxel, source

    def contains(self, xyz: np.ndarray) -> np.ndarray:
        k = voxel_keys(xyz, self.voxel)
        pos = np.searchsorted(self.keys, k)
        pos[pos == len(self.keys)] = 0
        return self.keys[pos] == k

    @classmethod
    def from_empty_run(cls, run: Run, lidar_cfg: dict, voxel: float, dilate: int, cache_dir: Path | None = None):
        sig = dict(pass_id=run.pass_id, voxel=voxel, dilate=dilate, channels=lidar_cfg['channels'],
                   min_range_m=lidar_cfg['min_range_m'])
        tag = hashlib.sha256(json.dumps(sig, sort_keys=True).encode()).hexdigest()[:12]
        cache = (cache_dir or run.dir) / f'background_{tag}.npz'
        if cache.exists():
            z = np.load(cache)
            return cls(z['keys'], float(z['voxel']), sig)
        keys = []
        for stream in run.lidar_streams:
            prof = LidarProfile.from_config(lidar_cfg, run.manifest['devices'][stream])
            T = run.sensor_to_portal(stream)
            for e in run.scans(stream):
                keys.append(np.unique(voxel_keys(sensor_to_portal(select_points(run.load_scan(stream, e), prof), T), voxel)))
        base = np.unique(np.concatenate(keys))
        if dilate:
            i = np.stack([base // (_S * _S), (base // _S) % _S, base % _S], 1)
            r = np.arange(-dilate, dilate + 1)
            offs = np.stack(np.meshgrid(r, r, r, indexing='ij'), -1).reshape(-1, 3)
            j = (i[:, None, :] + offs[None]).reshape(-1, 3)
            base = np.unique((j[:, 0] * _S + j[:, 1]) * _S + j[:, 2])
        np.savez_compressed(cache, keys=base, voxel=voxel)
        return cls(base, voxel, sig)
