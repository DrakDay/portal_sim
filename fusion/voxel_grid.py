"""Cart- and portal-frame voxel grid shared by every fusion stage: packed voxel keys and dense occupancy.

A voxel is addressed by one int64 key packing three offset 16-bit indices (x, y, z); keys sort and compare as plain
integers, so membership is a sorted-array lookup. The dense occupancy grid is the same set over its bounding box.
"""
from __future__ import annotations

import numpy as np


KEY_OFFSET, KEY_STRIDE = 1 << 15, 1 << 16          # voxel index offset / stride: +-32768 voxels per axis


def voxel_keys(xyz: np.ndarray, voxel: float) -> np.ndarray:
    i = np.floor(xyz / voxel).astype(np.int64) + KEY_OFFSET
    return (i[:, 0] * KEY_STRIDE + i[:, 1]) * KEY_STRIDE + i[:, 2]


# Upper bound on the dense occupancy grid used by registration (cells, 1 byte each). The cart model spans about
# 1 m x 1 m x 0.3 m (~3e5 cells at 1 cm); beyond this bound the exact sorted-key lookup is used instead.
_MAX_GRID_CELLS = 1 << 26


def yz_in_packed_range(fg: np.ndarray, voxel_m: float) -> bool:
    """True when every point's Y and Z voxel index fits the packed 16-bit key fields (floor is monotonic, so the
    extremes decide). Dense-grid lookups (NumPy or GPU) are exact only then."""
    if not len(fg):
        return True
    lo = np.floor(fg[:, 1:].min(axis=0) / voxel_m).astype(np.int64) + KEY_OFFSET
    hi = np.floor(fg[:, 1:].max(axis=0) / voxel_m).astype(np.int64) + KEY_OFFSET
    return bool((lo >= 0).all() and (hi < KEY_STRIDE).all())


def key_indices(keys: np.ndarray) -> np.ndarray:
    """(N, 3) offset voxel indices of packed voxel keys (inverse of voxel_keys before the offset is removed)."""
    return np.stack([keys // (KEY_STRIDE * KEY_STRIDE), (keys // KEY_STRIDE) % KEY_STRIDE, keys % KEY_STRIDE], axis=1)


def occupancy_grid(model_keys: np.ndarray, pad: int = 0) -> tuple[np.ndarray | None, np.ndarray]:
    """Dense boolean grid over the voxel-index bounding box of the model, widened by pad cells per side (exact
    membership), as (grid, lo); grid is None if it would exceed _MAX_GRID_CELLS."""
    idx = key_indices(model_keys)
    lo, hi = idx.min(axis=0) - pad, idx.max(axis=0) + pad
    shape = hi - lo + 1
    if int(np.prod(shape)) > _MAX_GRID_CELLS:
        return None, lo
    grid = np.zeros(tuple(int(v) for v in shape), bool)
    j = idx - lo
    grid[j[:, 0], j[:, 1], j[:, 2]] = True
    return grid, lo
