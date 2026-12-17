"""NumPy reference kernels (always available). A GPU kernel must return exactly what its function here returns."""
from __future__ import annotations

import numpy as np

from fusion.voxel_grid import KEY_OFFSET, KEY_STRIDE, occupancy_grid


def registration_scores(fg: np.ndarray, s: np.ndarray, deltas: np.ndarray, voxel_m: float,
                        model_keys: np.ndarray, occupancy: tuple[np.ndarray | None, np.ndarray] | None = None) -> np.ndarray:
    """Number of foreground points that fall into model voxels for every X correction in deltas, (D,) int64.

    Point p maps to the cart-frame voxel of (x - s - delta, y, z). All candidates are evaluated in one array pass; the
    float arithmetic per element is the same as voxel_keys() on the shifted copy (x - s first, then - delta), so the
    scores equal the former per-delta loop exactly. occupancy: precomputed (grid, lo) of model_keys (the
    accumulator keeps one up to date), otherwise built here.
    """
    if not len(model_keys) or not len(fg):
        return np.zeros(len(deltas), np.int64)
    bx = fg[:, 0] - s
    px = bx[None, :] - deltas[:, None]                                    # (D, N)
    ix = np.floor(px / voxel_m).astype(np.int64) + KEY_OFFSET
    iyz = np.floor(fg[:, 1:] / voxel_m).astype(np.int64) + KEY_OFFSET
    # The dense grid decodes model keys into canonical fields; it equals the packed-key lookup only while every query
    # Y/Z index fits its 16-bit field (outside it voxel_keys carries into the next field). Otherwise use packed keys.
    in_range = bool(len(iyz)) and int(iyz.min()) >= 0 and int(iyz.max()) < KEY_STRIDE
    grid, lo = (None, None) if not in_range else (occupancy if occupancy is not None else occupancy_grid(model_keys))
    if grid is None:                                                      # out of field range or model too spread out
        keys = (ix * KEY_STRIDE + iyz[:, 0]) * KEY_STRIDE + iyz[:, 1]
        pos = np.searchsorted(model_keys, keys)
        pos[pos == len(model_keys)] = 0
        return (model_keys[pos] == keys).sum(axis=1)
    ny, nz = grid.shape[1:]
    jy, jz = iyz[:, 0] - lo[1], iyz[:, 1] - lo[2]
    keep_yz = (jy >= 0) & (jy < ny) & (jz >= 0) & (jz < nz)
    if not keep_yz.any():
        return np.zeros(len(deltas), np.int64)
    jx = ix[:, keep_yz] - lo[0]
    yz = jy[keep_yz] * nz + jz[keep_yz]
    inside = (jx >= 0) & (jx < grid.shape[0])
    flat = grid.reshape(-1)
    hits = np.zeros(jx.shape, bool)
    hits[inside] = flat[(jx * (ny * nz) + yz[None, :])[inside]]
    return hits.sum(axis=1)
