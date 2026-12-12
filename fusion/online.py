"""Incremental dual-LiDAR fusion (M1, option A): one call per scan, result within the scan period.

Per scan: emulated device (rings, min range) -> portal frame -> remove static background -> keep the cart corridor
-> along-track speed from the shift of the foreground X profile against the previous scan of the same LiDAR
(rolling median over both LiDARs) -> motion-compensate each point by its own timestamp -> accumulate in a
cart-attached frame (origin = portal X at the first detection). Inputs: observation scans and calibration only.
"""
from __future__ import annotations

import time

import numpy as np

from portal_core import select_points, sensor_to_portal
from portal_core.lidar import resolve_lidar_devices
from .background import Background, voxel_keys


class OnlineLidarFusion:
    def __init__(self, manifest: dict, lidar_cfg: dict, fusion_cfg: dict, portal_cfg: dict, background: Background | None,
                 *, override_lidar: bool = False):
        self.c = fusion_cfg['lidar_online']
        self.devices = resolve_lidar_devices(manifest, lidar_cfg, override=override_lidar)
        self.profiles = {s: d.profile(manifest['devices'][s]) for s, d in self.devices.items()}
        self.T = {s: np.asarray(manifest['calibration'][s]['sensor_to_portal'], float) for s in self.profiles}
        self.bg = background
        cart, env = portal_cfg['cart'], portal_cfg['envelope']
        self.half_y = cart['width_y'] / 2 + env['lateral_tolerance']
        self.z_range = (self.c['corridor_z_floor_m'], cart['height'] + env['vertical_tolerance'])
        x0, x1 = self.c['corridor_x_m']
        self.edges = np.arange(x0, x1 + self.c['motion_bin_m'], self.c['motion_bin_m'])
        self.z_edges = np.arange(self.z_range[0], self.z_range[1] + self.c['motion_bin_z_m'], self.c['motion_bin_z_m'])
        self.prev: dict[str, tuple] = {}            # stream -> (profile, mean t)
        self.v_hist: list[float] = []
        self.v_est: float | None = None
        self.track = None                            # (t_last, s_last): cart displacement since first detection
        self.acc_keys: set = set()
        self.acc_count: dict[int, int] = {}
        self.acc_index: dict[int, int] = {}
        self.acc_rows: list[tuple] = []
        self.model_keys = np.zeros(0, np.int64)         # sorted voxel keys of the accumulated cart model
        self.reg_prev: dict[str, tuple] = {}             # stream -> (time, displacement) of its last registered scan
        self.results: list[dict] = []

    def _profile(self, xz: np.ndarray) -> np.ndarray:
        """Binary X-Z occupancy. Point counts would follow the sensor (densest where the surface is closest),
        not the cart: with counts the estimate collapsed to ~0 m/s while the cart passed the LiDARs (2026-12-11)."""
        h, _, _ = np.histogram2d(xz[:, 0], xz[:, 1], [self.edges, self.z_edges])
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

    def _register(self, fg: np.ndarray, s: np.ndarray) -> float | None:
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
            pos = np.searchsorted(self.model_keys, k)
            pos[pos == len(self.model_keys)] = 0
            scores.append(int((self.model_keys[pos] == k).sum()))
        scores = np.asarray(scores, float)
        i = int(np.argmax(scores))
        if scores[i] < self.c['register_min_hits']:
            return None
        if 0 < i < len(scores) - 1:
            den = scores[i - 1] - 2 * scores[i] + scores[i + 1]
            return float(deltas[i] + (0.5 * (scores[i - 1] - scores[i + 1]) / den * step if den else 0.0))
        return float(deltas[i])

    def process(self, scan: dict) -> dict:
        t0 = time.perf_counter()
        stream, pts = scan['stream'], select_points(scan['points'], self.profiles[scan['stream']])
        xyz = sensor_to_portal(pts, self.T[stream])
        # Corridor first (cheap, keeps ~10 %), then the background lookup on the remainder.
        keep = (np.abs(xyz[:, 1]) <= self.half_y) & (xyz[:, 2] >= self.z_range[0]) & (xyz[:, 2] <= self.z_range[1])
        keep &= (xyz[:, 0] >= self.edges[0]) & (xyz[:, 0] <= self.edges[-1])
        if self.bg is not None:
            idx = np.flatnonzero(keep)
            keep[idx[self.bg.contains(xyz[idx])]] = False
        fg, tf = xyz[keep], pts['t'][keep]
        v_scan = None
        if len(fg) >= self.c['min_foreground_points']:
            prof, tm = self._profile(fg[:, [0, 2]]), float(tf.mean())
            if stream in self.prev:
                p_prev, t_prev = self.prev[stream]
                dt = tm - t_prev
                if dt > 0:
                    lag = self._shift(p_prev, prof, int(np.ceil(self.c['max_speed_mps'] * dt / self.c['motion_bin_m'])) + 1)
                    if lag is not None and not self.model_keys.size:   # bootstrap only; registration takes over
                        v_scan = lag * self.c['motion_bin_m'] / dt
                        self.v_hist = (self.v_hist + [v_scan])[-self.c['velocity_window_scans']:]
                        self.v_est = float(np.median(self.v_hist))
            self.prev[stream] = (prof, tm)
        else:
            self.prev.pop(stream, None)
        n_acc_new = 0
        delta = None
        if self.v_est is not None and len(fg) >= self.c['min_foreground_points']:
            if self.track is None:
                self.track = (float(tf.min()), 0.0)
            t_last, s_last = self.track
            s = s_last + self.v_est * (tf - t_last)                 # predicted displacement at each point's own time
            if self.model_keys.size:                               # scan-to-model registration along X
                delta = self._register(fg, s)
                if delta is not None:
                    s = s + delta
                    tm = float(tf.mean())
                    s_tm = s_last + self.v_est * (tm - t_last) + delta
                    prev = self.reg_prev.get(stream)   # same LiDAR, one scan period earlier (left/right are ms apart)
                    if prev is not None and tm - prev[0] > 0.5 / self.devices[stream].values['rotation_hz']:
                        v_reg = (s_tm - prev[1]) / (tm - prev[0])
                        self.v_hist = (self.v_hist + [v_reg])[-self.c['velocity_window_scans']:]
                        self.v_est = float(np.median(self.v_hist))
                        v_scan = v_reg
                    self.reg_prev[stream] = (tm, s_tm)
                    t_last, s_last = tm, s_tm
                    s = s_last + self.v_est * (tf - t_last)
            cart = fg.copy()
            cart[:, 0] -= s
            k = voxel_keys(cart, self.c['accumulate_voxel_m'])
            uk, first = np.unique(k, return_index=True)
            src = list(self.profiles).index(stream)
            for kk, i in zip(uk.tolist(), first.tolist()):     # count scans per voxel; keep the first point seen
                if kk in self.acc_keys:
                    self.acc_count[kk] += 1
                else:
                    self.acc_keys.add(kk)
                    self.acc_count[kk] = 1
                    self.acc_index[kk] = len(self.acc_rows)
                    self.acc_rows.append((cart[i, 0], cart[i, 1], cart[i, 2], src))
                    n_acc_new += 1
            if n_acc_new:
                self.model_keys = np.union1d(self.model_keys, uk)
            self.track = (t_last, s_last)
        proc = time.perf_counter() - t0
        res = dict(stream=stream, t_start=scan['entry']['t_start'], t_end=scan['entry']['t_end'], points=int(len(scan['points'])),
                   profile_points=int(len(pts)), foreground=int(len(fg)), v_scan=v_scan, v_est=self.v_est,
                   displacement=None if self.track is None else self.track[1], accumulated=len(self.acc_keys), new_accumulated=n_acc_new,
                   proc_s=proc, latency_s=time.time() - scan['published_wall'])
        self.results.append(res)
        return res

    def cart_cloud(self, min_observations: int | None = None) -> np.ndarray:
        """Accumulated motion-compensated cart points (x, y, z, source index), cart-attached frame.

        Only voxels seen in >= min_observations scans: static stray returns land in a different cart-frame voxel
        each scan and are dropped (2026-12-11: 45 of 14752 points, up to 3 m away, without this filter)."""
        n = self.c['min_observations'] if min_observations is None else min_observations
        rows = [self.acc_rows[self.acc_index[k]] for k, c in self.acc_count.items() if c >= n]
        return np.asarray(rows, float) if rows else np.zeros((0, 4))
