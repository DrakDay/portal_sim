"""Per cart-frame voxel temperature: a bounded ring of degrees Celsius, its robust statistics and its evidence.

Split out of fusion/thermal/mapping.py on 2026-12-20 (Commit 3.1), which now holds the per-scan stage-9
pipeline alone. The voxel addressing and the sample ring are fusion/voxel_store.py, shared with the RGB
colour accumulator; what is here is what thermal does with them -- median / p90 / max, and the evidence
(which cameras and LiDARs observed a voxel, which frames, over what time span) a hotspot is reported with.

Pure NumPy, no Isaac Sim, no truth access.
"""
from __future__ import annotations

import numpy as np

from fusion.voxel_store import VoxelRingStore


def robust_thermal(samples: np.ndarray, n: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Per-voxel median, p90 (linear interpolation, matching np.percentile(..., 90)) and max over a bounded ring.

    samples (M, K) float32 where the first n[i] slots (1 <= n[i] <= K) of row i hold finite deg C observations.
    Returns (median, p90, t_max) each float32 (M,).
    """
    m, k = samples.shape
    n = np.asarray(n, np.int64)
    if m == 0:
        empty = np.zeros(0, np.float32)
        return empty, empty.copy(), empty.copy()
    slot = np.arange(k)[None, :]
    valid = slot < n[:, None]
    s = np.where(valid, samples, np.float32(np.inf))
    s.sort(axis=1)
    rows = np.arange(m)
    med = np.float32(0.5) * (s[rows, (n - 1) // 2] + s[rows, n // 2])
    pos = 0.9 * (n - 1)
    lo = np.floor(pos).astype(np.int64)
    hi = np.ceil(pos).astype(np.int64)
    frac = (pos - lo).astype(np.float32)
    p90 = s[rows, lo] + frac * (s[rows, hi] - s[rows, lo])
    tmax = s[rows, n - 1]
    return med.astype(np.float32), p90.astype(np.float32), tmax.astype(np.float32)


class VoxelThermal(VoxelRingStore):
    """Per cart-frame voxel: bounded float32 ring of temperature samples, exact count, robust stats and evidence.

    Stats (median, p90, max) are lazily evaluated only for rows modified since the last lookup.
    """

    def __init__(self, samples: int = 32, min_observations: int = 2):
        if int(min_observations) < 1:
            raise ValueError(f'thermal.min_observations must be >= 1, got {min_observations!r}')
        super().__init__(samples, label='thermal.accumulation_samples')
        self.min_observations = int(min_observations)
        self._samples = np.zeros((0, self.k), np.float32)
        self._frame_seqs = np.full((0, self.k), -1, np.int32)
        self._median = np.zeros(0, np.float32)
        self._p90 = np.zeros(0, np.float32)
        self._max = np.zeros(0, np.float32)
        self._cam_mask = np.zeros(0, np.uint32)
        self._lidar_mask = np.zeros(0, np.uint32)
        self._t_first = np.zeros(0, np.float64)
        self._t_last = np.zeros(0, np.float64)

    def _ring_capacity(self) -> int:
        return len(self._samples)

    def _grow_columns(self, grow: int, capacity: int | None) -> None:
        if capacity is not None:
            self._samples = self.grow_ring(self._samples, capacity, 0)
            self._frame_seqs = self.grow_ring(self._frame_seqs, capacity, -1)
        self._median = np.concatenate([self._median, np.full(grow, np.nan, np.float32)])
        self._p90 = np.concatenate([self._p90, np.full(grow, np.nan, np.float32)])
        self._max = np.concatenate([self._max, np.full(grow, np.nan, np.float32)])
        self._cam_mask = np.concatenate([self._cam_mask, np.zeros(grow, np.uint32)])
        self._lidar_mask = np.concatenate([self._lidar_mask, np.zeros(grow, np.uint32)])
        self._t_first = np.concatenate([self._t_first, np.full(grow, np.inf, np.float64)])
        self._t_last = np.concatenate([self._t_last, np.full(grow, -np.inf, np.float64)])

    def add(self, keys: np.ndarray, temp_c: np.ndarray, valid: np.ndarray, *,
            cam_idx: np.ndarray, frame_seq: np.ndarray, frame_t: np.ndarray, lidar_bit: int = 0) -> None:
        """Record valid deg C observations for a scan's returns into their cart-frame voxel rings."""
        if not len(keys) or not valid.any():
            return
        k_ok = np.asarray(keys, np.int64)[valid]
        t_ok = np.asarray(temp_c, np.float32)[valid]
        finite = np.isfinite(t_ok)
        if not finite.any():
            return
        k_ok = k_ok[finite]
        t_ok = t_ok[finite]
        c_ok = np.asarray(cam_idx, np.int64)[valid][finite]
        q_ok = np.asarray(frame_seq, np.int32)[valid][finite]
        tf_ok = np.asarray(frame_t, np.float64)[valid][finite]

        rows = self._rows(k_ok)
        order, r, slot, keep = self._ring_slots(rows)
        u_rows, size = np.unique(r, return_counts=True)
        self._samples[r[keep], slot[keep]] = t_ok[order][keep]
        self._frame_seqs[r[keep], slot[keep]] = q_ok[order][keep]
        self._dirty[u_rows] = True

        self.count[u_rows] += size
        if lidar_bit:
            self._lidar_mask[u_rows] |= np.uint32(lidar_bit)
        # Fast path when all observations in a scan come from a single camera (typical side-camera scan).
        c0 = int(c_ok[0])
        if (c_ok == c0).all():
            if c0 >= 0:
                self._cam_mask[u_rows] |= np.uint32(1 << c0)
            tf0 = float(tf_ok[0])
            if (tf_ok == tf0).all():
                self._t_first[u_rows] = np.minimum(self._t_first[u_rows], tf0)
                self._t_last[u_rows] = np.maximum(self._t_last[u_rows], tf0)
            else:
                np.minimum.at(self._t_first, rows, tf_ok)
                np.maximum.at(self._t_last, rows, tf_ok)
        else:
            valid_cam = c_ok >= 0
            if valid_cam.any():
                bits = np.left_shift(np.uint32(1), c_ok[valid_cam].astype(np.uint32))
                np.bitwise_or.at(self._cam_mask, rows[valid_cam], bits)
            np.minimum.at(self._t_first, rows, tf_ok)
            np.maximum.at(self._t_last, rows, tf_ok)

    def _refresh_stats(self) -> None:
        dirty = np.flatnonzero(self._dirty)
        if len(dirty):
            n = np.minimum(self.count[dirty], self.k)
            med, p90, tmax = robust_thermal(self._samples[dirty], n)
            self._median[dirty] = med
            self._p90[dirty] = p90
            self._max[dirty] = tmax
            self._dirty[dirty] = False

    def lookup(self, keys: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """For each requested voxel key: (median, p90, t_max, observed, observations, row_idx).

        Unobserved voxels (observations < min_observations) have observed=False and NaN median/p90/t_max.
        """
        keys = np.asarray(keys, np.int64)
        n_q = len(keys)
        rows = self._find(keys)
        known = rows >= 0
        obs_count = np.zeros(n_q, np.int64)
        obs_count[known] = self.count[rows[known]]
        observed = obs_count >= self.min_observations
        med = np.full(n_q, np.nan, np.float32)
        p90 = np.full(n_q, np.nan, np.float32)
        tmax = np.full(n_q, np.nan, np.float32)
        if observed.any():
            self._refresh_stats()
            r_obs = rows[observed]
            med[observed] = self._median[r_obs]
            p90[observed] = self._p90[r_obs]
            tmax[observed] = self._max[r_obs]
        return med, p90, tmax, observed, obs_count, rows

    def cluster_evidence(self, row_indices: np.ndarray, cam_names: list[str], lidar_names: list[str]) -> dict:
        """Aggregate stream names, unique frame sequence numbers and frame time span for a hotspot's voxel rows."""
        r = row_indices[row_indices >= 0]
        if not len(r):
            return dict(streams=[], frame_seqs=[], t_first=0.0, t_last=0.0)
        cmask = int(np.bitwise_or.reduce(self._cam_mask[r]))
        lmask = int(np.bitwise_or.reduce(self._lidar_mask[r]))
        streams = [name for i, name in enumerate(cam_names) if cmask & (1 << i)]
        streams += [name for i, name in enumerate(lidar_names) if lmask & (1 << i)]
        seqs_raw = self._frame_seqs[r]
        n_valid = np.minimum(self.count[r], self.k)
        slot = np.arange(self.k)[None, :]
        valid_seq = (slot < n_valid[:, None]) & (seqs_raw >= 0)
        frame_seqs = [int(v) for v in np.unique(seqs_raw[valid_seq]).tolist()] if valid_seq.any() else []
        t_first = float(np.min(self._t_first[r]))
        t_last = float(np.max(self._t_last[r]))
        return dict(streams=streams, frame_seqs=frame_seqs, t_first=t_first, t_last=t_last)
