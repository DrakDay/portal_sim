"""Estimate along-track motion from foreground scans and the accumulated cart model."""
from __future__ import annotations

import numpy as np

from .background import _OFF, _S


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
    ix = np.floor(px / voxel_m).astype(np.int64) + _OFF
    iyz = np.floor(fg[:, 1:] / voxel_m).astype(np.int64) + _OFF
    grid, lo = occupancy if occupancy is not None else occupancy_grid(model_keys)
    if grid is None:                                                      # model too spread out for a dense grid
        keys = (ix * _S + iyz[:, 0]) * _S + iyz[:, 1]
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


# Upper bound on the dense occupancy grid used by registration (cells, 1 byte each). The cart model spans about
# 1 m x 1 m x 0.3 m (~3e5 cells at 1 cm); beyond this bound the exact sorted-key lookup is used instead.
_MAX_GRID_CELLS = 1 << 26


def key_indices(keys: np.ndarray) -> np.ndarray:
    """(N, 3) offset voxel indices of packed voxel keys (inverse of voxel_keys before the offset is removed)."""
    return np.stack([keys // (_S * _S), (keys // _S) % _S, keys % _S], axis=1)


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


class MotionEstimator:
    def __init__(self, cfg: dict, x_edges: np.ndarray, z_range: tuple[float, float],
                 rotation_hz: dict[str, float], backend=None):
        from .compute import NUMPY
        self.c = cfg
        self.backend = backend if backend is not None else NUMPY
        self.x_edges = x_edges
        z0, z1 = z_range
        z_step = cfg['motion_bin_z_m']
        self.z_edges = np.arange(z0, z1 + z_step, z_step)
        self.rotation_hz = rotation_hz
        self.prev: dict[str, tuple[np.ndarray, float]] = {}
        self.v_hist: list[float] = []
        self.v_est: float | None = None
        self.track: tuple[float, float] | None = None  # Time and displacement from the first detection.
        self.reg_prev: dict[str, tuple[float, float]] = {}
        self.last_registered: bool = False
        self.last_delta: float | None = None

    def _profile(self, xz: np.ndarray) -> np.ndarray:
        """Binary X-Z occupancy. Point counts would follow the sensor (densest where the surface is closest),
        not the cart: with counts the estimate collapsed to ~0 m/s while the cart passed the LiDARs (2026-12-11)."""
        h, _, _ = np.histogram2d(xz[:, 0], xz[:, 1], [self.x_edges, self.z_edges])
        return (h > 0).astype(np.float32)

    @staticmethod
    def _correlation(a: np.ndarray, b: np.ndarray, max_lag: int) -> np.ndarray:
        """Mean-removed cross-correlation of b against a along X (axis 0) for lags -max_lag..max_lag, all lags at once.

        cc[l] = sum over the overlap of (a[i] - mean a)(b[i + l] - mean b), expanded into overlap sums
        S_ab - mean_b S_a - mean_a S_b + N mean_a mean_b. Binary occupancy profiles make S_ab, S_a, S_b and N exact
        integers, so the only rounding is the final float64 combination (the former per-lag float32 loop rounded in
        every product; results agree to float32 precision, see tests/test_fusion_vectorised.py).
        """
        A = np.asarray(a, np.float64)
        B = np.asarray(b, np.float64)
        n, nz = A.shape[0], int(np.prod(A.shape[1:], dtype=np.int64))
        A, B = A.reshape(n, nz), B.reshape(n, nz)
        ma, mb = A.mean(), B.mean()
        lags = np.arange(-max_lag, max_lag + 1)
        L = max_lag
        Bp = np.zeros((n + 2 * L, nz))
        Bp[L:L + n] = B
        windows = np.lib.stride_tricks.sliding_window_view(Bp, n, axis=0)   # (2L+1, nz, n): window k = B[i + k - L]
        s_ab = np.einsum('iz,kzi->k', A, windows)
        ra = np.concatenate([[0.0], np.cumsum(A.sum(axis=1))])
        rb = np.concatenate([[0.0], np.cumsum(B.sum(axis=1))])
        lo_a, hi_a = np.maximum(0, -lags), n - np.maximum(0, lags)
        lo_b, hi_b = np.maximum(0, lags), n - np.maximum(0, -lags)
        valid = hi_a > lo_a
        s_a = np.where(valid, ra[np.clip(hi_a, 0, n)] - ra[np.clip(lo_a, 0, n)], 0.0)
        s_b = np.where(valid, rb[np.clip(hi_b, 0, n)] - rb[np.clip(lo_b, 0, n)], 0.0)
        count = np.where(valid, (hi_a - lo_a) * nz, 0).astype(np.float64)
        return s_ab - mb * s_a - ma * s_b + count * ma * mb

    def _shift(self, a: np.ndarray, b: np.ndarray, max_lag: int) -> float | None:
        """Lag along X (bins) maximising correlation of b against a; parabolic sub-bin refinement."""
        lags = np.arange(-max_lag, max_lag + 1)
        cc = self._correlation(a, b, max_lag)
        k = int(np.argmax(cc))
        if cc[k] <= 0:
            return None
        if 0 < k < len(cc) - 1:
            d = cc[k - 1] - 2 * cc[k] + cc[k + 1]
            return float(lags[k] + (0.5 * (cc[k - 1] - cc[k + 1]) / d if d else 0.0))
        return float(lags[k])

    def _register(self, fg: np.ndarray, s: np.ndarray, model_keys: np.ndarray, occupancy=None) -> float | None:
        """Correction to the predicted displacement maximising model-voxel hits (sub-step parabolic refinement)."""
        step, w, v = self.c['register_step_m'], self.c['register_search_m'], self.c['accumulate_voxel_m']
        deltas = np.arange(-w, w + step / 2, step)
        scores = self.backend.registration_scores(fg, s, deltas, v, model_keys, occupancy=occupancy).astype(float)
        i = int(np.argmax(scores))
        if scores[i] < self.c['register_min_hits']:
            return None
        if 0 < i < len(scores) - 1:
            den = scores[i - 1] - 2 * scores[i] + scores[i + 1]
            return float(deltas[i] + (0.5 * (scores[i - 1] - scores[i + 1]) / den * step if den else 0.0))
        return float(deltas[i])

    def _update_velocity(self, velocity: float) -> float:
        self.v_hist = (self.v_hist + [velocity])[-self.c['velocity_window_scans']:]
        self.v_est = float(np.median(self.v_hist))
        return velocity

    def _bootstrap(self, stream: str, fg: np.ndarray, times: np.ndarray) -> float | None:
        profile, tm = self._profile(fg[:, [0, 2]]), float(times.mean())
        prev = self.prev.get(stream)
        self.prev[stream] = (profile, tm)
        if prev is None:
            return None
        previous_profile, previous_time = prev
        dt = tm - previous_time
        if not dt > 0:
            return None
        step = self.c['motion_bin_m']
        max_lag = int(np.ceil(self.c['max_speed_mps'] * dt / step)) + 1
        lag = self._shift(previous_profile, profile, max_lag)
        return None if lag is None else self._update_velocity(lag * step / dt)

    def estimate(self, stream: str, fg: np.ndarray, times: np.ndarray, model_keys: np.ndarray,
                 occupancy=None) -> tuple[float | None, np.ndarray | None]:
        """Return this scan's velocity measurement and per-point displacement for accumulation (None if not safe to accumulate).

        occupancy: optional callable returning the model's (grid, lo) (CartAccumulator.occupancy); called only when
        registration runs."""
        self.last_registered = False
        self.last_delta = None
        if len(fg) < self.c['min_foreground_points']:
            self.prev.pop(stream, None)
            return None, None

        v_scan = self._bootstrap(stream, fg, times) if not model_keys.size else None
        if self.v_est is None:
            return v_scan, None
        if self.track is None:
            self.track = (float(times.min()), 0.0)

        t_last, s_last = self.track
        displacement = s_last + self.v_est * (times - t_last)
        if not model_keys.size:
            self.last_registered = True
            return v_scan, displacement

        delta = self._register(fg, displacement, model_keys, occupancy() if occupancy is not None else None)
        if delta is None:
            # Registration failed (e.g. cart exited corridor or abrupt stop exceeded search window):
            # never accumulate unverified dead-reckoned points into the cart model.
            return v_scan, None

        self.last_registered = True
        self.last_delta = float(delta)
        tm = float(times.mean())
        s_tm = s_last + self.v_est * (tm - t_last) + delta
        prev = self.reg_prev.get(stream)
        # Use successive scans from the same LiDAR. Left and right scans are only milliseconds apart.
        if prev is not None and tm - prev[0] > 0.5 / self.rotation_hz[stream]:
            v_scan = self._update_velocity((s_tm - prev[1]) / (tm - prev[0]))
        self.reg_prev[stream] = (tm, s_tm)
        self.track = (tm, s_tm)

        # Freeze cart-model accumulation when the cart has stalled or registration jumped sharply (e.g. end-of-pass stop):
        # stationary scans add no new cart aspect while allowing leaked background returns to cross min_observations.
        min_v = self.c['min_accumulate_speed_mps']
        max_d = self.c['max_accumulate_register_delta_m']
        if abs(self.v_est) < min_v or (v_scan is not None and abs(v_scan) < min_v) or abs(delta) > max_d:
            return v_scan, None
        return v_scan, s_tm + self.v_est * (times - tm)
