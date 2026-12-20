"""Estimate along-track motion from foreground scans and the accumulated cart model."""
from __future__ import annotations

import numpy as np

from fusion.compute.dispatch import NUMPY


class WindowDisplacementTracker:
    """One cart displacement per scan window, coalesced across the LiDARs that reported in it.

    Moved out of fusion/online.py on 2026-12-20 (Commit 3.2), unchanged: it is motion state, and the
    pipeline that owned it should only have to ask for a number.

    Each LiDAR estimates the cart's displacement at the time of its own track update (`track_t`), and
    the two sensors scan milliseconds apart. Projecting each to the window's common `t_end` and
    averaging gives one figure per window rather than two that disagree by a scan's worth of travel.

    No monotonic clamp: a genuine cart direction reversal updates immediately on the next window. When a
    scan is unregistered (track lost, cart exited), the last VERIFIED window displacement is held rather
    than dead-reckoned onwards -- an unregistered scan is precisely the case where the velocity estimate
    cannot be trusted to extrapolate.
    """

    def __init__(self, *, expected_streams: int, min_accumulate_speed_mps: float):
        self.expected_streams = max(1, int(expected_streams))
        self.min_speed = float(min_accumulate_speed_mps)
        self.displacement: float | None = None
        self._t_end: float | None = None
        self._s_end: dict[str, float] = {}

    def update(self, stream: str, t_end: float, track: tuple[float, float] | None, v_est: float | None, *,
               v_scan: float | None = None, registered: bool = True) -> float | None:
        """Fold one scan's track estimate into the current window; returns the window displacement so far."""
        if track is None or not registered:
            return self.displacement
        track_t, track_s = float(track[0]), float(track[1])
        if v_scan is not None and abs(float(v_scan)) < self.min_speed:
            v_proj = 0.0
        else:
            v_proj = float(v_est) if v_est is not None else 0.0
        s_end = track_s + v_proj * (float(t_end) - track_t)
        wk = round(float(t_end), 6)
        if self._t_end is None or wk > self._t_end:
            # A new window opens: if the previous one never heard from every sensor, average what it did
            # hear rather than discarding it.
            if self._s_end and len(self._s_end) < self.expected_streams:
                self.displacement = float(np.mean(list(self._s_end.values())))
            self._t_end = wk
            self._s_end = {stream: s_end}
        elif wk == self._t_end:
            self._s_end[stream] = s_end
        else:
            # A scan from a window already closed: it cannot revise the answer, but if nothing has been
            # established yet its own estimate is better than nothing.
            return self.displacement if self.displacement is not None else s_end
        if len(self._s_end) >= self.expected_streams:
            self.displacement = float(np.mean(list(self._s_end.values())))
        return self.displacement


class MotionEstimator:
    def __init__(self, cfg: dict, x_edges: np.ndarray, z_range: tuple[float, float],
                 rotation_hz: dict[str, float], backend=None):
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
        every product; results agree to float32 precision, see tests/regression/test_fusion_vectorised_equivalence.py).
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

    @staticmethod
    def _correlation_float32(a: np.ndarray, b: np.ndarray, max_lag: int) -> np.ndarray:
        """Correlation with the original float32 per-lag reduction for the lags that can decide the result.

        The exact float64 correlation finds every lag whose float32 value can be within rounding of the maximum (bound E
        on |float32 - exact| below); only those lags and their refinement neighbours are reduced in float32, exactly as
        the original implementation did (same centring, same slices, same np.sum). All other lags are set to -inf: they
        are strictly below the float32 maximum, so argmax, ties (first index wins) and the parabola equal the original.
        """
        exact = MotionEstimator._correlation(a, b, max_lag)
        n = len(a)
        terms = int(np.prod(np.shape(a), dtype=np.int64))
        # Centring (float32 mean), products and pairwise float32 summation of at most `terms` values of magnitude <= 1:
        # error <= ~(log2(terms) + 2) * u * terms with u = 2**-24; a factor 8 margin keeps the bound conservative.
        bound = 8.0 * (np.log2(max(terms, 2)) + 2.0) * 2.0 ** -24 * terms
        candidates = np.flatnonzero(exact >= exact.max() - 2.0 * bound)
        need = np.unique(np.clip(np.concatenate([candidates - 1, candidates, candidates + 1]), 0, len(exact) - 1))
        a32, b32 = a - a.mean(), b - b.mean()
        cc = np.full(len(exact), -np.inf, np.float32)
        for k in need.tolist():                                  # a handful of lags (ties + neighbours), not all lags
            l = k - max_lag
            cc[k] = np.sum(a32[max(0, -l):n - max(0, l)] * b32[max(0, l):n - max(0, -l)])
        return cc

    def _shift(self, a: np.ndarray, b: np.ndarray, max_lag: int) -> float | None:
        """Lag along X (bins) maximising correlation of b against a; parabolic sub-bin refinement."""
        lags = np.arange(-max_lag, max_lag + 1)
        cc = self._correlation_float32(a, b, max_lag)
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
