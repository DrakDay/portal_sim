"""NVIDIA Warp kernels (imported by dispatch.py only when compute.backend is gpu and Warp is available).

Each kernel reproduces the NumPy reference bit for bit: the same float64 operations in the same order, integer
voxel indices, exact occupancy membership.
"""
from __future__ import annotations

import numpy as np
import warp as wp

from fusion.compute.numpy_kernels import registration_scores as _registration_scores_numpy
from fusion.voxel_grid import KEY_OFFSET, occupancy_grid, yz_in_packed_range


@wp.kernel
def _registration_kernel(fg: wp.array2d(dtype=wp.float64), s: wp.array(dtype=wp.float64),
                         deltas: wp.array(dtype=wp.float64), voxel_m: wp.float64, offset: wp.vec3l,
                         grid: wp.array3d(dtype=wp.uint8), scores: wp.array(dtype=wp.int32)):
    i = wp.tid()
    y = wp.int64(wp.floor(fg[i, 1] / voxel_m)) + offset[1]
    z = wp.int64(wp.floor(fg[i, 2] / voxel_m)) + offset[2]
    if y < wp.int64(0) or y >= wp.int64(grid.shape[1]) or z < wp.int64(0) or z >= wp.int64(grid.shape[2]):
        return
    bx = fg[i, 0] - s[i]
    nx = wp.int64(grid.shape[0])
    for d in range(deltas.shape[0]):
        jx = wp.int64(wp.floor((bx - deltas[d]) / voxel_m)) + offset[0]
        if jx >= wp.int64(0) and jx < nx:
            if grid[wp.int32(jx), wp.int32(y), wp.int32(z)] != wp.uint8(0):
                wp.atomic_add(scores, d, 1)


def registration_scores(wp_mod, device: str, fg: np.ndarray, s: np.ndarray, deltas: np.ndarray, voxel_m: float,
                        model_keys: np.ndarray, occupancy=None) -> np.ndarray:
    """GPU version of numpy_kernels.registration_scores (same result)."""
    if not yz_in_packed_range(fg, voxel_m):                      # packed-key semantics: exact NumPy path
        return _registration_scores_numpy(fg, s, deltas, voxel_m, model_keys)
    grid, lo = occupancy if occupancy is not None else occupancy_grid(model_keys)
    if grid is None:
        return _registration_scores_numpy(fg, s, deltas, voxel_m, model_keys, occupancy=(grid, lo))
    scores = wp.zeros(len(deltas), dtype=wp.int32, device=device)
    offset = wp.vec3l(*(int(KEY_OFFSET - v) for v in lo))
    wp.launch(_registration_kernel, dim=len(fg), device=device, inputs=[
        wp.array(np.ascontiguousarray(fg, np.float64), dtype=wp.float64, device=device),
        wp.array(np.ascontiguousarray(np.broadcast_to(s, len(fg)), np.float64), dtype=wp.float64, device=device),
        wp.array(np.ascontiguousarray(deltas, np.float64), dtype=wp.float64, device=device),
        wp.float64(voxel_m), offset,
        wp.array(grid.view(np.uint8), dtype=wp.uint8, device=device),
        scores])
    return scores.numpy().astype(np.int64)


def warmup(device: str) -> None:
    """Load the kernel module once at backend construction (first launch costs tens of ms) so no scan pays for it."""
    keys = np.array([((KEY_OFFSET * (1 << 16)) + KEY_OFFSET) * (1 << 16) + KEY_OFFSET], np.int64)
    registration_scores(wp, device, np.zeros((1, 3)), np.zeros(1), np.zeros(1), 0.01, keys)
