"""Incremental dual-LiDAR fusion (M1, option A): one call per scan.

Inputs are observation scans and calibration. Foreground returns in the portal frame are
motion-compensated by their acquisition times and accumulated in the cart frame.
"""
from __future__ import annotations

import time

import numpy as np

from portal_core.lidar import resolve_lidar_devices

from .accumulation import CartAccumulator
from .background import Background
from .motion import MotionEstimator
from .preprocessing import ScanPreprocessor


class OnlineLidarFusion:
    def __init__(self, manifest: dict, lidar_cfg: dict, fusion_cfg: dict, portal_cfg: dict, background: Background | None,
                 *, override_lidar: bool = False):
        self.c = c = fusion_cfg['lidar_online']
        self.devices = resolve_lidar_devices(manifest, lidar_cfg, override=override_lidar)
        profiles = {s: d.profile(manifest['devices'][s]) for s, d in self.devices.items()}
        transforms = {s: np.asarray(manifest['calibration'][s]['sensor_to_portal'], float) for s in profiles}
        self._source_index = {s: i for i, s in enumerate(profiles)}
        self._preprocessor = ScanPreprocessor(profiles, transforms, c, portal_cfg, background)
        self._motion = MotionEstimator(c, self._preprocessor.x_edges,
                                       self._preprocessor.z_range,
                                       {s: d.values['rotation_hz'] for s, d in self.devices.items()})
        self._accumulator = CartAccumulator(c['accumulate_voxel_m'], c['min_observations'])
        self.results: list[dict] = []

    @property
    def v_est(self) -> float | None:
        return self._motion.v_est

    @property
    def acc_keys(self) -> set[int]:
        return self._accumulator.keys

    def process(self, scan: dict) -> dict:
        t0 = time.perf_counter()
        stream, points = scan['stream'], scan['points']
        foreground, times, profile_points = self._preprocessor.process(stream, points)
        v_scan, displacement = self._motion.estimate(stream, foreground, times, self._accumulator.model_keys)
        new_points = 0
        if displacement is not None:
            new_points = self._accumulator.add(foreground, displacement, self._source_index[stream])
        proc = time.perf_counter() - t0
        track = self._motion.track
        result = dict(stream=stream, t_start=scan['entry']['t_start'], t_end=scan['entry']['t_end'], points=int(len(points)),
                      profile_points=int(profile_points), foreground=int(len(foreground)), v_scan=v_scan, v_est=self.v_est,
                      displacement=None if track is None else float(track[1]),
                      track_t=None if track is None else float(track[0]),
                      accumulated=len(self.acc_keys),
                      new_accumulated=new_points, proc_s=proc, latency_s=time.time() - scan['published_wall'])
        self.results.append(result)
        return result

    def removed_background(self, scan: dict) -> np.ndarray:
        """Portal-frame points from one scan classified as static background (for display diagnostics only)."""
        return self._preprocessor.removed_background(scan['stream'], scan['points'])

    def cart_cloud(self, min_observations: int | None = None) -> np.ndarray:
        """Return the accumulated cart-frame cloud as (x, y, z, source index) rows."""
        return self._accumulator.cloud(min_observations)
