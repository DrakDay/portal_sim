"""Accumulate motion-compensated returns in a cart-attached voxel model."""
from __future__ import annotations

import numpy as np

from .background import voxel_keys


class CartAccumulator:
    def __init__(self, voxel_m: float, min_observations: int):
        self.voxel_m = voxel_m
        self.min_observations = min_observations
        self.keys: set[int] = set()
        self.model_keys = np.zeros(0, np.int64)
        self._voxels: dict[int, tuple[tuple, int]] = {}
        self._new_xyz: list[np.ndarray] = []           # first cart-frame point of each new voxel, in insertion order
        self._xyz_cache = np.zeros((0, 3))
        self._new_src: list[np.ndarray] = []
        self._src_cache = np.zeros(0)

    def add(self, xyz: np.ndarray, displacement: np.ndarray, source: int) -> int:
        cart = xyz.copy()
        cart[:, 0] -= displacement
        keys, first = np.unique(voxel_keys(cart, self.voxel_m), return_index=True)
        new = 0
        new_rows = []
        for key, i in zip(keys.tolist(), first.tolist()):
            if key in self._voxels:
                row, count = self._voxels[key]
                self._voxels[key] = (row, count + 1)
            else:
                self.keys.add(key)
                self._voxels[key] = ((*cart[i], source), 1)
                new_rows.append(i)
                new += 1
        if new:
            self.model_keys = np.union1d(self.model_keys, keys)
            self._new_xyz.append(cart[new_rows, :3])
            self._new_src.append(np.full(len(new_rows), float(source)))
        return new

    def positions(self) -> np.ndarray:
        """Cart-frame position (first point) of every accumulated voxel regardless of observation count, (N, 3)."""
        if self._new_xyz:
            self._xyz_cache = np.concatenate([self._xyz_cache] + self._new_xyz)
            self._src_cache = np.concatenate([self._src_cache] + self._new_src)
            self._new_xyz, self._new_src = [], []
        return self._xyz_cache

    def cloud_keys(self, min_observations: int | None = None) -> tuple[np.ndarray, np.ndarray]:
        """cloud() rows plus their voxel keys in the same order (for per-voxel attributes such as colour)."""
        minimum = self.min_observations if min_observations is None else min_observations
        n = len(self._voxels)
        counts = np.fromiter((c for _, c in self._voxels.values()), np.int64, n)
        keep = counts >= minimum
        if not keep.any():
            return np.zeros((0, 4)), np.zeros(0, np.int64)
        keys = np.fromiter(self._voxels.keys(), np.int64, n)[keep]
        xyz = self.positions()                         # insertion order == dict order (rows appended as inserted)
        rows = np.column_stack([xyz, self._src_cache])[keep]
        return rows, keys

    def cloud(self, min_observations: int | None = None) -> np.ndarray:
        """Return the first point per voxel, keeping voxels seen in enough distinct scans."""
        minimum = self.min_observations if min_observations is None else min_observations
        rows = [row for row, count in self._voxels.values() if count >= minimum]
        return np.asarray(rows, float) if rows else np.zeros((0, 4))


def cloud_dimensions(cloud: np.ndarray, percentiles: tuple[float, float] | list[float]) -> dict | None:
    """Robust extent of the accumulated cart-frame cloud along x (length), y (width), z (height), metres.

    Single shared implementation used by OnlineLidarFusion (live/replay) and evaluation/m1_lidar.py (offline M1),
    with bounds taken from config/fusion.yaml (lidar_online.extent_percentiles).
    """
    if len(cloud) == 0:
        return None
    p_lo, p_hi = float(percentiles[0]), float(percentiles[1])
    if not (0.0 <= p_lo < p_hi <= 100.0):
        raise ValueError(f'extent_percentiles must satisfy 0 <= lo < hi <= 100, got {(p_lo, p_hi)!r}')
    lo = np.percentile(cloud[:, :3], p_lo, axis=0)
    hi = np.percentile(cloud[:, :3], p_hi, axis=0)
    ext = hi - lo
    return dict(
        length_m=float(ext[0]), width_m=float(ext[1]), height_m=float(ext[2]),
        min=[float(v) for v in lo], max=[float(v) for v in hi],
        percentiles=[p_lo, p_hi],
        definition=f'p{p_lo:g}..p{p_hi:g} extent of accumulated cart-frame voxels',
    )


def cart_bbox_portal(dimensions: dict | None, displacement: float | None, *, v_est: float | None,
                     v_scan: float | None, t: float) -> dict | None:
    """Estimated cart 3D bounding box in the portal frame, derived strictly from online fusion output (never truth)."""
    if dimensions is None or displacement is None:
        return None
    lo = dimensions['min']
    hi = dimensions['max']
    dx = float(displacement)
    min_p = [float(lo[0]) + dx, float(lo[1]), float(lo[2])]
    max_p = [float(hi[0]) + dx, float(hi[1]), float(hi[2])]
    center_p = [0.5 * (min_p[i] + max_p[i]) for i in range(3)]
    return dict(frame='portal', min=min_p, max=max_p, center=center_p,
                length_m=float(dimensions['length_m']), width_m=float(dimensions['width_m']),
                height_m=float(dimensions['height_m']), v_est=v_est, v_scan=v_scan,
                t=float(t), source='fusion_estimate')
