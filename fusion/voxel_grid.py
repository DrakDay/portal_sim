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


class UnionFind:
    """Union-Find over n items with path halving and union by rank.

    One copy for every clustering in fusion. Both callers need the same three things -- merge two
    items, find a representative, and read the groups out in a stable order -- and both used to carry
    their own (fusion/thermal/hotspots.py on a Python list, fusion/lidar/segmentation.py on an
    ndarray with min-root union). Keeping two meant two chances to get path compression wrong on the
    hot path of a 115 000-return scan.
    """

    __slots__ = ('parent', 'rank')

    def __init__(self, n: int):
        self.parent = list(range(n))
        self.rank = [0] * n

    def find(self, x: int) -> int:
        parent = self.parent
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(self, a: int, b: int) -> None:
        ra, rb = self.find(a), self.find(b)
        if ra == rb:
            return
        if self.rank[ra] < self.rank[rb]:
            ra, rb = rb, ra
        self.parent[rb] = ra
        if self.rank[ra] == self.rank[rb]:
            self.rank[ra] += 1

    def union_pairs(self, a, b) -> None:
        """Merge every pair (a[i], b[i]); a and b are index arrays or lists of equal length."""
        for i, j in zip(np.asarray(a).tolist(), np.asarray(b).tolist()):
            self.union(int(i), int(j))

    def roots(self) -> np.ndarray:
        """The representative of every item, as an int64 array (resolves the whole forest once)."""
        return np.fromiter((self.find(i) for i in range(len(self.parent))), np.int64, len(self.parent))


def neighbour_offsets(gap: int = 1) -> list[tuple[int, int, int]]:
    """Half the (2*gap+1)^3 - 1 neighbourhood: the offsets strictly greater than (0, 0, 0) in tuple order.

    Half is enough for connectivity -- probing a cell's forward neighbours covers its backward ones when
    those cells are probed in turn -- and halves the number of searchsorted passes. gap = 1 is the
    26-neighbourhood (Chebyshev distance 1), which is what both the hotspot clustering and the scan
    segmentation use.
    """
    gap = int(gap)
    if gap < 1:
        raise ValueError(f'neighbour_offsets: gap must be >= 1, got {gap!r}')
    return [(dx, dy, dz)
            for dx in range(0, gap + 1) for dy in range(-gap, gap + 1) for dz in range(-gap, gap + 1)
            if (dx, dy, dz) > (0, 0, 0)]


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
