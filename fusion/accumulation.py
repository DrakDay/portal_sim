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

    def add(self, xyz: np.ndarray, displacement: np.ndarray, source: int) -> int:
        cart = xyz.copy()
        cart[:, 0] -= displacement
        keys, first = np.unique(voxel_keys(cart, self.voxel_m), return_index=True)
        new = 0
        for key, i in zip(keys.tolist(), first.tolist()):
            if key in self._voxels:
                row, count = self._voxels[key]
                self._voxels[key] = (row, count + 1)
            else:
                self.keys.add(key)
                self._voxels[key] = ((*cart[i], source), 1)
                new += 1
        if new:
            self.model_keys = np.union1d(self.model_keys, keys)
        return new

    def cloud(self, min_observations: int | None = None) -> np.ndarray:
        """Return the first point per voxel, keeping voxels seen in enough distinct scans."""
        minimum = self.min_observations if min_observations is None else min_observations
        rows = [row for row, count in self._voxels.values() if count >= minimum]
        return np.asarray(rows, float) if rows else np.zeros((0, 4))
