"""Per cart-frame voxel colour: the running mean or a robust estimator over a bounded ring of samples.

Split out of fusion/rgb/colouring.py on 2026-12-20 (Commit 3.1), which now holds the per-scan stage-8
pipeline alone. The voxel addressing and the sample ring are fusion/voxel_store.py, shared with the
thermal accumulator; what is here is what RGB does with them.

Pure NumPy, no Isaac Sim, no truth access.
"""
from __future__ import annotations

import numpy as np

from fusion.voxel_store import VoxelRingStore

ACCUMULATORS = ('mean', 'median', 'trimmed_mean')


def robust_colour(samples: np.ndarray, n: np.ndarray, estimator: str, trim_fraction: float = 0.0) -> np.ndarray:
    """Per-channel robust colour of bounded per-voxel samples.

    samples (M, K, 3) uint8, of which the first n[i] slots (1 <= n[i] <= K) of row i hold observations.
    'median': per-channel median (mean of the two middle values for even n). 'trimmed_mean': per-channel mean after
    dropping floor(trim_fraction * n) lowest and highest values. 'mean': plain mean of the samples.
    Returns float (M, 3).
    """
    if estimator not in ACCUMULATORS:
        raise ValueError(f'rgb_colour.accumulation: expected one of {ACCUMULATORS}, got {estimator!r}')
    m, k = samples.shape[:2]
    n = np.asarray(n, np.int64)
    if m == 0:
        return np.zeros((0, 3))
    slot = np.arange(k)[None, :]
    valid = slot < n[:, None]                                          # (M, K)
    s = np.where(valid[..., None], samples.astype(np.float64), np.inf)
    s.sort(axis=1)                                                     # observations first, ascending per channel
    rows = np.arange(m)
    if estimator == 'median':
        lo, hi = (n - 1) // 2, n // 2
        return 0.5 * (s[rows, lo] + s[rows, hi])
    t = np.floor(float(trim_fraction) * n).astype(np.int64) if estimator == 'trimmed_mean' else np.zeros(m, np.int64)
    keep = (slot >= t[:, None]) & (slot < (n - t)[:, None])            # rank window [t, n - t) per channel
    total = np.where(keep[..., None], s, 0.0).sum(axis=1)
    return total / keep.sum(axis=1)[:, None]


class VoxelColours(VoxelRingStore):
    """Per cart-frame voxel: colour estimate, colour observation count, and the smallest LiDAR range observed.

    accumulation 'mean' keeps an exact running sum (no per-observation memory). 'median' / 'trimmed_mean' keep a
    bounded ring of the last `samples` colour observations per voxel (uint8, 3 * samples bytes per voxel) and evaluate
    the robust estimator only for voxels changed since the last lookup. The observation count stays exact.
    Rows are in first-observation order; voxel keys are found by binary search in a sorted copy (no per-key Python).
    """

    def __init__(self, accumulation: str = 'mean', samples: int = 32, trim_fraction: float = 0.25):
        if accumulation not in ACCUMULATORS:
            raise ValueError(f'rgb_colour.accumulation: expected one of {ACCUMULATORS}, got {accumulation!r}')
        if not 0.0 <= float(trim_fraction) < 0.5:
            raise ValueError(f'rgb_colour.trim_fraction must be in [0, 0.5), got {trim_fraction!r}')
        super().__init__(samples, label='rgb_colour.accumulation_samples')
        self.accumulation, self.trim_fraction = accumulation, float(trim_fraction)
        self.robust = accumulation != 'mean'
        self.sum = np.zeros((0, 3))
        self.range_m = np.zeros(0)
        self._samples = np.zeros((0, self.k, 3), np.uint8) if self.robust else None   # capacity rows >= len(keys)
        self._estimate = np.zeros((0, 3))

    def _ring_capacity(self) -> int:
        # With accumulation 'mean' there is no ring at all: report a capacity nothing can exceed, so
        # _rows never asks for one to be grown.
        return len(self.keys) if self._samples is None else len(self._samples)

    def _grow_columns(self, grow: int, capacity: int | None) -> None:
        self.sum = np.vstack([self.sum, np.zeros((grow, 3))])
        self.range_m = np.concatenate([self.range_m, np.full(grow, np.inf)])
        if not self.robust:
            return
        if capacity is not None:
            self._samples = self.grow_ring(self._samples, capacity, 0)
        self._estimate = np.vstack([self._estimate, np.zeros((grow, 3))])

    def _store_samples(self, rows: np.ndarray, rgb: np.ndarray) -> None:
        """Write this scan's colour observations into each voxel's ring of K slots (before count is updated)."""
        order, r, slot, keep = self._ring_slots(rows)
        vals = np.clip(np.rint(rgb[order]), 0, 255).astype(np.uint8)
        self._samples[r[keep], slot[keep]] = vals[keep]
        self._dirty[r] = True

    def add(self, keys: np.ndarray, ranges: np.ndarray, rgb: np.ndarray, coloured: np.ndarray) -> None:
        rows = self._rows(np.asarray(keys, np.int64))
        np.minimum.at(self.range_m, rows, ranges)
        if coloured.any():
            if self.robust:
                self._store_samples(rows[coloured], rgb[coloured])
            np.add.at(self.sum, rows[coloured], rgb[coloured])
            np.add.at(self.count, rows[coloured], 1)

    def _robust_estimates(self) -> np.ndarray:
        """Robust colour per row, re-evaluated only for rows changed since the last call."""
        dirty = np.flatnonzero(self._dirty)
        if len(dirty):
            n = np.minimum(self.count[dirty], self.k)
            self._estimate[dirty] = robust_colour(self._samples[dirty], n, self.accumulation, self.trim_fraction)
            self._dirty[dirty] = False
        return self._estimate

    def lookup(self, keys: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(rgb uint8 (N, 3), observation count (N,), range m (N,)) for voxel keys; unknown voxels are uncoloured."""
        rows = self._find(np.asarray(keys, np.int64))
        known = rows >= 0
        count = np.zeros(len(keys), np.int64)
        count[known] = self.count[rows[known]]
        rgb = np.zeros((len(keys), 3), np.uint8)
        c = count > 0
        if c.any():
            est = (self._robust_estimates()[rows[c]] if self.robust else self.sum[rows[c]] / count[c, None])
            rgb[c] = np.clip(np.rint(est), 0, 255).astype(np.uint8)
        rng = np.full(len(keys), np.nan)
        rng[known] = self.range_m[rows[known]]
        return rgb, count, rng
