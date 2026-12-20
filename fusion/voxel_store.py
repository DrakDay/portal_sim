"""The per-voxel accumulator every modality keeps: find a voxel's row, add rows for new voxels, write
observations into a bounded ring of its most recent samples.

fusion/rgb/voxels.py VoxelColours and fusion/thermal/voxels.py VoxelThermal both do exactly this, over
the same cart-frame voxel keys, and differ only in what a sample is (uint8 RGB triple against float32
degrees Celsius) and what is computed from the ring (a robust colour against median/p90/max). This base
holds the addressing and the ring arithmetic; each subclass holds its own statistics.

Pure NumPy, no Isaac Sim, no truth access.
"""
from __future__ import annotations

import numpy as np


class VoxelRingStore:
    """Rows addressed by packed voxel key, each with an exact observation count and a ring of K samples.

    Rows are in first-observation order and never move or disappear within an acquisition, so a row
    index handed out by `lookup` stays valid (fusion/thermal/voxels.py returns them for the hotspot
    evidence). Keys are found by binary search in a sorted copy of the key column: a scan asks about
    tens of thousands of voxels at once, and a Python dict lookup per key would not fit the scan period.

    The ring: observation j (0-based, in scan order) of a voxel that already holds c observations goes
    to slot (c + j) % K, so the ring always holds the most recent K observations. When one scan brings
    more than K observations of a single voxel, only its last K are written -- to unique slots, which is
    why `_ring_slots` computes a rank per voxel rather than writing in arrival order. The count stays
    exact regardless; it is not capped at K.

    A subclass:
      * passes `samples=K` to __init__,
      * implements `_grow_columns(grow, capacity_changed)` to extend its own per-row arrays, and
      * reads `self.count`, `self._dirty` and its own sample array to compute statistics lazily.
    """

    def __init__(self, samples: int, *, label: str = 'accumulation_samples'):
        if int(samples) < 1:
            raise ValueError(f'{label} must be >= 1, got {samples!r}')
        self.k = int(samples)
        self.keys = np.zeros(0, np.int64)
        self.count = np.zeros(0, np.int64)
        self._dirty = np.zeros(0, bool)
        self._sorted_keys = np.zeros(0, np.int64)
        self._sorted_rows = np.zeros(0, np.int64)

    def __len__(self) -> int:
        return len(self.keys)

    def _grow_columns(self, grow: int, capacity: int | None) -> None:
        """Extend the subclass's per-row arrays by `grow` rows.

        `capacity` is the new ring capacity when the sample store had to be reallocated (at least
        len(self.keys), grown geometrically), or None when the existing capacity still fits. Arrays
        indexed by row (statistics, masks, times) grow by `grow`; arrays of shape (capacity, K) are
        reallocated only when `capacity` is not None.
        """
        raise NotImplementedError

    def _find(self, keys: np.ndarray) -> np.ndarray:
        """Row of each key, -1 when the voxel is unknown."""
        if not len(self._sorted_keys) or not len(keys):
            return np.full(len(keys), -1, np.int64)
        pos = np.minimum(np.searchsorted(self._sorted_keys, keys), len(self._sorted_keys) - 1)
        return np.where(self._sorted_keys[pos] == keys, self._sorted_rows[pos], -1)

    def _rows(self, keys: np.ndarray, *, capacity_floor: int = 1024) -> np.ndarray:
        """Row of each key, adding a row for every voxel not seen before.

        The sorted index is updated by insertion rather than re-sorted: a scan adds few voxels beside
        the ones already known, and np.insert on a sorted array is linear where argsort is n log n.
        """
        rows = self._find(keys)
        miss = rows < 0
        if not miss.any():
            return rows
        new, inv = np.unique(keys[miss], return_inverse=True)
        base = len(self.keys)
        rows[miss] = base + inv
        grow = len(new)
        new_rows = base + np.arange(grow, dtype=np.int64)
        ins = np.searchsorted(self._sorted_keys, new)
        self._sorted_keys = np.insert(self._sorted_keys, ins, new)
        self._sorted_rows = np.insert(self._sorted_rows, ins, new_rows)
        self.keys = np.concatenate([self.keys, new])
        self.count = np.concatenate([self.count, np.zeros(grow, np.int64)])
        self._dirty = np.concatenate([self._dirty, np.zeros(grow, bool)])
        self._grow_columns(grow, self._capacity_for(len(self.keys), capacity_floor))
        return rows

    def _capacity_for(self, need: int, floor: int) -> int | None:
        """New ring capacity when `need` rows no longer fit, else None. Doubling, with a floor."""
        return None if need <= self._ring_capacity() else max(need, 2 * self._ring_capacity(), floor)

    def _ring_capacity(self) -> int:
        """Rows the subclass's sample array currently has room for (>= len(self.keys))."""
        raise NotImplementedError

    @staticmethod
    def grow_ring(old: np.ndarray, capacity: int, fill) -> np.ndarray:
        """A (capacity, K) copy of `old`, the new rows filled with `fill`."""
        grown = np.full((capacity,) + old.shape[1:], fill, old.dtype)
        grown[:len(old)] = old
        return grown

    def _ring_slots(self, rows: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Where this scan's observations go: (order, r, slot, keep) for observations grouped by voxel.

        `order` sorts the observations by row (stable, so scan order survives within a voxel); `r` is
        the sorted rows; `slot` the ring slot for each; `keep` is False for the observations a voxel
        would overwrite within this same scan (only the last K of a voxel's observations are written).
        Also returns nothing about `count`: the caller updates it, because RGB counts only coloured
        observations while thermal counts every finite one.
        """
        order = np.argsort(rows, kind='stable')
        r = rows[order]
        _, start, size = np.unique(r, return_index=True, return_counts=True)
        rank = np.arange(len(r)) - np.repeat(start, size)
        keep = rank >= np.repeat(size, size) - self.k
        slot = (self.count[r] + rank) % self.k
        return order, r, slot, keep

    def counts(self, keys: np.ndarray) -> np.ndarray:
        """Observation count per voxel key (0 when unknown), without evaluating any statistic."""
        rows = self._find(np.asarray(keys, np.int64))
        out = np.zeros(len(keys), np.int64)
        known = rows >= 0
        out[known] = self.count[rows[known]]
        return out
