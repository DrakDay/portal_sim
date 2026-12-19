"""Accumulate motion-compensated returns in a cart-attached voxel model."""
from __future__ import annotations

import numpy as np

from fusion.voxel_grid import key_indices, occupancy_grid, voxel_keys

# Free cells kept around the model's index box when the registration occupancy grid is (re)built, so a growing model
# rarely forces a rebuild. Membership stays exact; only the array is larger.
GRID_PAD_CELLS = 16


class CartAccumulator:
    """Cart-frame voxel model held in flat arrays (no per-voxel Python).

    Rows are in first-observation order (within one scan: ascending voxel key, as np.unique returns them). Each row
    keeps the first cart-frame point of its voxel, the source stream index and the number of scans that observed it.
    model_keys is the sorted key set; _sorted_rows maps each sorted key to its row.
    """

    def __init__(self, voxel_m: float, min_observations: int):
        self.voxel_m = voxel_m
        self.min_observations = min_observations
        self.model_keys = np.zeros(0, np.int64)        # sorted unique voxel keys
        self._sorted_rows = np.zeros(0, np.int64)      # row of each model_keys entry
        self._row_keys = np.zeros(0, np.int64)         # voxel key per row (insertion order)
        self._counts = np.zeros(0, np.int64)
        self._new_xyz: list[np.ndarray] = []           # first cart-frame point of each new voxel, in insertion order
        self._xyz_cache = np.zeros((0, 3))
        self._new_src: list[np.ndarray] = []
        self._src_cache = np.zeros(0)
        self._grid: tuple[np.ndarray | None, np.ndarray] | None = None   # (grid, lo) for registration, lazily built

    def occupancy(self) -> tuple[np.ndarray | None, np.ndarray]:
        """Dense occupancy (grid, lo) of model_keys for the registration kernel (fusion/compute/), kept up to date by add()."""
        if self._grid is None:
            self._grid = occupancy_grid(self.model_keys, pad=GRID_PAD_CELLS)
        return self._grid

    def _mark_grid(self, new_keys: np.ndarray) -> None:
        if self._grid is None:
            return
        grid, lo = self._grid
        if grid is None:
            self._grid = None
            return
        j = key_indices(new_keys) - lo
        if (j < 0).any() or (j >= np.asarray(grid.shape)).any():
            self._grid = None                          # outgrew the padded box: rebuild on next use
            return
        grid[j[:, 0], j[:, 1], j[:, 2]] = True

    @property
    def keys(self) -> np.ndarray:
        """Sorted unique voxel keys of the model (same set as model_keys)."""
        return self.model_keys

    def __len__(self) -> int:
        return len(self._row_keys)

    def add(self, xyz: np.ndarray, displacement: np.ndarray, source: int) -> int:
        cart = xyz.copy()
        cart[:, 0] -= displacement
        keys, first = np.unique(voxel_keys(cart, self.voxel_m), return_index=True)
        if not len(keys):
            return 0
        pos = np.searchsorted(self.model_keys, keys)
        known = pos < len(self.model_keys)
        known[known] = self.model_keys[pos[known]] == keys[known]
        if known.any():
            self._counts[self._sorted_rows[pos[known]]] += 1
        new = ~known
        n_new = int(new.sum())
        if n_new:
            rows = len(self._row_keys) + np.arange(n_new, dtype=np.int64)
            self.model_keys = np.insert(self.model_keys, pos[new], keys[new])
            self._sorted_rows = np.insert(self._sorted_rows, pos[new], rows)
            self._row_keys = np.concatenate([self._row_keys, keys[new]])
            self._counts = np.concatenate([self._counts, np.ones(n_new, np.int64)])
            self._new_xyz.append(cart[first[new], :3])
            self._new_src.append(np.full(n_new, float(source)))
            self._mark_grid(keys[new])
        return n_new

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
        keep = self._counts >= minimum
        if not keep.any():
            return np.zeros((0, 4)), np.zeros(0, np.int64)
        xyz = self.positions()
        rows = np.column_stack([xyz, self._src_cache])[keep]
        return rows, self._row_keys[keep]

    def cloud(self, min_observations: int | None = None) -> np.ndarray:
        """Return the first point per voxel, keeping voxels seen in enough distinct scans."""
        return self.cloud_keys(min_observations)[0]


def cloud_dimensions(cloud: np.ndarray, percentiles: tuple[float, float] | list[float]) -> dict | None:
    """Robust extent of the accumulated cart-frame cloud along x (length), y (width), z (height), metres.

    Single shared implementation used by OnlineLidarFusion (live/replay) and evaluation/m1_lidar.py (offline M1),
    with bounds taken from config/fusion/fusion.yaml (lidar_online.extent_percentiles).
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
