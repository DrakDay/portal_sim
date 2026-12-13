"""Estimate along-track motion from foreground scans and the accumulated cart model."""
from __future__ import annotations

import numpy as np

from .background import voxel_keys


class MotionEstimator:
    def __init__(self, cfg: dict, x_edges: np.ndarray, z_range: tuple[float, float],
                 rotation_hz: dict[str, float]):
        self.c = cfg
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

    def _shift(self, a: np.ndarray, b: np.ndarray, max_lag: int) -> float | None:
        """Lag along X (bins) maximising correlation of b against a; parabolic sub-bin refinement."""
        a, b = a - a.mean(), b - b.mean()
        lags = np.arange(-max_lag, max_lag + 1)
        n = len(a)
        cc = np.array([np.sum(a[max(0, -l):n - max(0, l)] * b[max(0, l):n - max(0, -l)]) for l in lags])
        k = int(np.argmax(cc))
        if cc[k] <= 0:
            return None
        if 0 < k < len(cc) - 1:
            d = cc[k - 1] - 2 * cc[k] + cc[k + 1]
            return float(lags[k] + (0.5 * (cc[k - 1] - cc[k + 1]) / d if d else 0.0))
        return float(lags[k])

    def _register(self, fg: np.ndarray, s: np.ndarray, model_keys: np.ndarray) -> float | None:
        """Correction to the predicted displacement maximising model-voxel hits (sub-step parabolic refinement)."""
        step, w, v = self.c['register_step_m'], self.c['register_search_m'], self.c['accumulate_voxel_m']
        deltas = np.arange(-w, w + step / 2, step)
        base = fg.copy()
        base[:, 0] -= s
        scores = []
        for d in deltas:
            p = base.copy()
            p[:, 0] -= d
            k = voxel_keys(p, v)
            pos = np.searchsorted(model_keys, k)
            pos[pos == len(model_keys)] = 0
            scores.append(int((model_keys[pos] == k).sum()))
        scores = np.asarray(scores, float)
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

    def estimate(self, stream: str, fg: np.ndarray, times: np.ndarray,
                 model_keys: np.ndarray) -> tuple[float | None, np.ndarray | None]:
        """Return this scan's velocity measurement and per-point displacement for accumulation (None if not safe to accumulate)."""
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

        delta = self._register(fg, displacement, model_keys)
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
