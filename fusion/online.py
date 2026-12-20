"""Online fusion pipeline: one call per LiDAR scan, each scan finished within one scan period (option A).

Inputs are observation scans, instrument frames and calibration from a manifest; never truth, never Isaac Sim.
process() runs the stages in order:
  1-3  fusion/lidar/preprocessing.py  device profile, portal frame, corridor, static background removal
  4-5  fusion/lidar/motion.py         along-track speed and displacement (bootstrap correlation, then registration)
  6-7  fusion/lidar/accumulation.py   motion-compensated accumulation in the cart frame, robust dimensions, bounding box
  8    fusion/rgb/colouring.py        colour of the cart voxels from the RGB cameras (optional)
  9    fusion/thermal/mapping.py      temperature of the cart voxels and candidate hotspots (optional)
  10   fusion/decision.py             hotspots -> Alert JSON
A failing colour or thermal stage is logged and reported in the result; geometry and tracking are always emitted.
"""
from __future__ import annotations

import logging
import time

import numpy as np

from fusion.compute.dispatch import ComputeBackend
from fusion.decision import decide
from fusion.lidar.accumulation import CartAccumulator, cart_bbox_portal, cloud_dimensions
from fusion.lidar.background import Background
from fusion.lidar.motion import MotionEstimator
from fusion.lidar.preprocessing import ScanPreprocessor
from fusion.rgb.colouring import RgbColouriser
from fusion.thermal.mapping import ThermalMapper
from portal_core.sensors.lidar import resolve_lidar_devices

logger = logging.getLogger(__name__)


class OnlineLidarFusion:
    def __init__(self, manifest: dict, lidar_cfg: dict, fusion_cfg: dict, portal_cfg: dict, background: Background | None,
                 *, override_lidar: bool = False, compute_device: str | None = None):
        self.c = c = fusion_cfg['lidar_online']
        self.compute = ComputeBackend.from_config(fusion_cfg, compute_device)
        self.devices = resolve_lidar_devices(manifest, lidar_cfg, override=override_lidar)
        profiles = {s: d.profile(manifest['devices'][s]) for s, d in self.devices.items()}
        transforms = {s: np.asarray(manifest['calibration'][s]['sensor_to_portal'], float) for s in profiles}
        self._source_index = {s: i for i, s in enumerate(profiles)}
        self._preprocessor = ScanPreprocessor(profiles, transforms, c, portal_cfg, background)
        self._motion = MotionEstimator(c, self._preprocessor.x_edges,
                                       self._preprocessor.z_range,
                                       {s: d.values['rotation_hz'] for s, d in self.devices.items()},
                                       backend=self.compute)
        self._accumulator = CartAccumulator(c['accumulate_voxel_m'], c['min_observations'])
        # The shared projection geometry. Each modality below resolves it with its OWN overrides; it is
        # never one modality's block handed to another (2026-12-19).
        projection = fusion_cfg['projection']
        rc = fusion_cfg.get('rgb_colour') or {}
        self._colour = (RgbColouriser(manifest, rc, c['accumulate_voxel_m'], {s: T[:3, 3] for s, T in transforms.items()},
                                      projection_cfg=projection)
                        if rc.get('enabled') else None)
        self._colour_errors = 0
        tc = fusion_cfg.get('thermal') or {}
        self._thermal = (ThermalMapper(manifest, tc, c['accumulate_voxel_m'], projection_cfg=projection)
                         if tc.get('enabled') else None)
        self._thermal_errors = 0
        self._last_thermal_hotspots: list[dict] = []
        self._extent_percentiles = tuple(c['extent_percentiles'])
        self._pass_id = manifest['pass_id']
        self._decision = fusion_cfg['decision']
        # `.get`, matching how `tc` is read above: thermal fusion may be absent or disabled, and indexing
        # it unconditionally raised before this line could ever be reached in that case (2026-12-19).
        self._hotspot_cfg = tc.get('hotspot') or {}
        # stream id -> instrument kind, for the decision rules' required evidence (recorded streams, then devices)
        self._modalities = {s: v['kind'] for section in ('devices', 'streams')
                            for s, v in (manifest.get(section) or {}).items() if isinstance(v, dict) and 'kind' in v}
        self._expected_streams = max(1, len(profiles))
        self._win_t_end: float | None = None
        self._win_s_end: dict[str, float] = {}
        self._window_displacement: float | None = None
        self._last_dims: dict | None = None
        self.results: list[dict] = []

    @property
    def v_est(self) -> float | None:
        return self._motion.v_est

    @property
    def acc_keys(self) -> np.ndarray:
        return self._accumulator.keys

    def _update_window_displacement(self, stream: str, t_end: float, track: tuple[float, float] | None,
                                    v_est: float | None, *, v_scan: float | None = None,
                                    registered: bool = True) -> float | None:
        """Align single-sensor track_t estimates to the common scan-window t_end and coalesce across streams.

        No monotonic clamp: a genuine cart direction reversal updates immediately on the next scan window.
        When a scan is unregistered (track lost / cart exited), hold the last verified window displacement rather
        than dead-reckoning indefinitely.
        """
        if track is None or not registered:
            return self._window_displacement
        track_t, track_s = float(track[0]), float(track[1])
        min_v = self.c['min_accumulate_speed_mps']
        if v_scan is not None and abs(float(v_scan)) < min_v:
            v_proj = 0.0
        else:
            v_proj = float(v_est) if v_est is not None else 0.0
        s_end = track_s + v_proj * (float(t_end) - track_t)
        wk = round(float(t_end), 6)
        if self._win_t_end is None or wk > self._win_t_end:
            if self._win_s_end and len(self._win_s_end) < self._expected_streams:
                self._window_displacement = float(np.mean(list(self._win_s_end.values())))
            self._win_t_end = wk
            self._win_s_end = {stream: s_end}
        elif wk == self._win_t_end:
            self._win_s_end[stream] = s_end
        else:
            return self._window_displacement if self._window_displacement is not None else s_end
        if len(self._win_s_end) >= self._expected_streams:
            self._window_displacement = float(np.mean(list(self._win_s_end.values())))
        return self._window_displacement

    def cart_dimensions(self, cloud: np.ndarray | None = None) -> dict | None:
        """Robust cart-frame dimensions (p_lo..p_hi from config/fusion/fusion.yaml) and cache for portal bbox."""
        c = self.cart_cloud() if cloud is None else cloud
        dims = cloud_dimensions(c, self._extent_percentiles)
        if dims is not None:
            self._last_dims = dims
        return dims

    def cart_bbox_portal(self, *, t: float, v_scan: float | None = None,
                         refresh_dimensions: bool = False) -> dict | None:
        """Portal-frame 3D cart bounding box from fusion's robust dimensions and window-aligned displacement."""
        if refresh_dimensions or self._last_dims is None:
            self.cart_dimensions()
        return cart_bbox_portal(self._last_dims, self._window_displacement, v_est=self.v_est, v_scan=v_scan, t=t)

    @property
    def rgb_cameras(self) -> list[str]:
        return [] if self._colour is None else list(self._colour.cameras)

    @property
    def thermal_cameras(self) -> list[str]:
        return [] if self._thermal is None else list(self._thermal.cameras)

    def add_thermal_frame(self, stream: str, entry: dict, *, png16: bytes | None = None,
                          raw: np.ndarray | None = None, temp_c: np.ndarray | None = None) -> bool:
        """Buffer one radiometric thermal frame (current acquisition) for mapping later scans. False if not used."""
        if self._thermal is None:
            return False
        try:
            return self._thermal.add_frame(stream, entry, png16=png16, raw=raw, temp_c=temp_c)
        except Exception:  # noqa: BLE001 - malformed thermal frame must never disrupt online LiDAR fusion
            self._thermal_errors += 1
            logger.warning('Thermal add_thermal_frame failed for %s; ignoring frame', stream, exc_info=True)
            return False

    def add_frame(self, stream: str, entry: dict, *, jpeg: bytes | None = None, rgb: np.ndarray | None = None,
                  png16: bytes | None = None, raw: np.ndarray | None = None,
                  temp_c: np.ndarray | None = None) -> bool:
        """Buffer one instrument frame (RGB or thermal, current acquisition) for later scans. False if not used."""
        if entry.get('kind') == 'thermal' or (self._thermal is not None and stream in self._thermal.stores):
            return self.add_thermal_frame(stream, entry, png16=png16, raw=raw, temp_c=temp_c)
        if self._colour is None:
            return False
        try:
            return self._colour.add_frame(stream, entry, jpeg=jpeg, rgb=rgb)
        except Exception:  # noqa: BLE001 - malformed frame must never disrupt online LiDAR fusion
            self._colour_errors += 1
            logger.warning('RGB add_frame failed for %s; ignoring frame', stream, exc_info=True)
            return False

    @property
    def pending_colour(self) -> int:
        """Scans waiting for frame decodes before they can be coloured (decode_policy on_demand)."""
        return 0 if self._colour is None else self._colour.pending_jobs

    def drain_colour(self) -> int:
        """Colour queued scans whose frames are decoded, without blocking. Returns the number completed."""
        if self._colour is None:
            return 0
        try:
            return self._colour.drain()
        except Exception:  # noqa: BLE001 - colour failure must never drop geometry
            self._colour_errors += 1
            logger.warning('RGB colour drain failed', exc_info=True)
            return 0

    def discard_colour(self) -> int:
        """Drop queued colour work (acquisition reset / shutdown) with a count; it is never applied elsewhere."""
        return 0 if self._colour is None else self._colour.discard_pending()

    def flush_colour(self, timeout_s: float | None = None) -> int:
        """Colour scans still waiting for frame decodes (on_demand policy); call at the end of a pass before reading
        the final coloured cloud. Returns the number of scans completed."""
        if self._colour is None:
            return 0
        try:
            return self._colour.flush(timeout_s)
        except Exception:  # noqa: BLE001 - colour failure must never drop geometry
            self._colour_errors += 1
            logger.warning('RGB colour flush failed', exc_info=True)
            return 0

    def close(self) -> None:
        """Release the RGB decode workers of this acquisition."""
        if self._colour is not None:
            self._colour.close()

    def alert(self, hotspots: list[dict], timestamp: float) -> tuple[dict, dict] | tuple[None, None]:
        """Alert JSON and diagnostics sidecar from candidate hotspots (fusion/decision.py); (None, None) if disabled."""
        if not self._decision['enabled']:
            return None, None
        return decide(hotspots, pass_id=self._pass_id, timestamp=timestamp, decision_cfg=self._decision,
                      hotspot_cfg=self._hotspot_cfg, modalities=self._modalities)

    def _colour_stage(self, stream: str, foreground, times, displacement: float, t_end: float) -> dict:
        """Stage 8 for one scan; a failure is reported in the result instead of raised."""
        try:
            return self._colour.colour_scan(stream, foreground, times, displacement, float(self.v_est),
                                            self._accumulator.positions())
        except Exception as exc:  # noqa: BLE001 - colour failure must never drop LiDAR geometry/tracking
            self._colour_errors += 1
            logger.warning('RGB colouring failed on %s scan t_end=%.6f; emitting geometry without colour',
                           stream, float(t_end), exc_info=True)
            return dict(available=False, error=f'{type(exc).__name__}: {exc}', points=int(len(foreground)), coloured=0)

    def _thermal_stage(self, stream: str, foreground, times, displacement: float, t_end: float) -> tuple[dict, list[dict]]:
        """Stage 9 for one scan: (thermal result, current candidate hotspots); a failure is reported, not raised."""
        try:
            thermal = self._thermal.map_scan(stream, foreground, times, displacement, float(self.v_est),
                                             self._accumulator.positions())
            if self._thermal.cameras and thermal['mapped'] > 0:
                rows, keys = self._accumulator.cloud_keys()
                if len(rows):
                    self._last_thermal_hotspots = self._thermal.detect_cloud_hotspots(
                        rows, keys, extent_percentiles=self._extent_percentiles)
            return thermal, list(self._last_thermal_hotspots)
        except Exception as exc:  # noqa: BLE001 - thermal failure must never drop LiDAR geometry/tracking
            self._thermal_errors += 1
            logger.warning('Thermal mapping failed on %s scan t_end=%.6f; emitting geometry without thermal',
                           stream, float(t_end), exc_info=True)
            return dict(available=False, error=f'{type(exc).__name__}: {exc}', points=int(len(foreground)), mapped=0), []

    def process(self, scan: dict) -> dict:
        """One scan through every stage; returns the per-scan result (also appended to self.results)."""
        t0 = time.perf_counter()
        stream, points = scan['stream'], scan['points']
        t_end = scan['entry']['t_end']
        foreground, times, profile_points = self._preprocessor.process(stream, points, t_end)
        v_scan, displacement = self._motion.estimate(stream, foreground, times, self._accumulator.model_keys,
                                                     occupancy=self._accumulator.occupancy)
        new_points = 0
        colour = None
        thermal = None
        thermal_hotspots = list(self._last_thermal_hotspots)
        if displacement is not None:
            new_points = self._accumulator.add(foreground, displacement, self._source_index[stream])
            if self._colour is not None and len(foreground):
                colour = self._colour_stage(stream, foreground, times, displacement, t_end)
            if self._thermal is not None and len(foreground):
                thermal, thermal_hotspots = self._thermal_stage(stream, foreground, times, displacement, t_end)
        elif self._colour is not None and self._colour.pending_jobs:
            self.drain_colour()                       # no accumulation (stall/tail): still complete decoded scans
        proc = time.perf_counter() - t0
        track = self._motion.track
        win_disp = self._update_window_displacement(stream, t_end, track, self.v_est,
                                                    v_scan=v_scan, registered=self._motion.last_registered)
        if self._last_dims is None and len(self.acc_keys) > 0:
            self.cart_dimensions()
        bbox = cart_bbox_portal(self._last_dims, win_disp, v_est=self.v_est, v_scan=v_scan, t=t_end)
        alert, alert_diagnostics = self.alert(thermal_hotspots, float(t_end))
        result = dict(stream=stream, t_start=scan['entry']['t_start'], t_end=t_end, points=int(len(points)),
                      profile_points=int(profile_points), foreground=int(len(foreground)), v_scan=v_scan, v_est=self.v_est,
                      displacement=win_disp,
                      track_displacement=None if track is None else float(track[1]),
                      track_t=None if track is None else float(track[0]),
                      bbox_portal=bbox,
                      accumulated=len(self.acc_keys), scan_accumulated=displacement is not None,
                      new_accumulated=new_points, proc_s=proc,
                      colour=colour, thermal=thermal, thermal_hotspots=thermal_hotspots,
                      alert=alert, alert_diagnostics=alert_diagnostics,
                      # Every object the scan was segmented into, the cart included (is_cart marks it).
                      # The single-object fields above still describe the cart alone, so existing readers
                      # keep working; a reader that wants the robot or anything else reads tracks.
                      tracks=self._preprocessor.last_tracks,
                      latency_s=time.time() - scan['published_wall'])
        self.results.append(result)
        return result

    def last_removed_background(self) -> np.ndarray:
        """Portal-frame corridor points removed by static background subtraction during the latest process() call."""
        return self._preprocessor.last_removed_bg

    def cart_cloud(self, min_observations: int | None = None) -> np.ndarray:
        """Return the accumulated cart-frame cloud as (x, y, z, source index) rows."""
        return self._accumulator.cloud(min_observations)

    def coloured_cart_cloud(self, min_observations: int | None = None) -> tuple[np.ndarray, dict | None]:
        """cart_cloud() rows plus per-voxel colour (rgb uint8, count, coloured flag, observation range) and a summary
        with the colour coverage of the fused voxels. Colour is None when RGB colouring is disabled or unavailable."""
        if self._colour is not None and self._colour.pending_jobs:
            self.drain_colour()
        rows, keys = self._accumulator.cloud_keys(min_observations)
        if self._colour is None:
            return rows, None
        try:
            colour = self._colour.cloud_colours(keys)
        except Exception:  # noqa: BLE001 - cloud colour lookup must never drop geometry cloud
            self._colour_errors += 1
            logger.warning('RGB coloured_cart_cloud failed; returning geometry cloud without colour', exc_info=True)
            return rows, None
        colour['summary']['colour_errors'] = getattr(self, '_colour_errors', 0)
        return rows, colour

    def thermal_cart_cloud(self, min_observations: int | None = None) -> tuple[np.ndarray, dict | None]:
        """cart_cloud() rows plus per-voxel thermal statistics, candidate hotspots and the contract thermal layer.
        Thermal is None when thermal mapping is disabled or unavailable (geometry rows are always returned)."""
        rows, keys = self._accumulator.cloud_keys(min_observations)
        if self._thermal is None:
            return rows, None
        try:
            thermal = self._thermal.cloud_thermal(rows, keys, extent_percentiles=self._extent_percentiles)
        except Exception:  # noqa: BLE001 - cloud thermal lookup must never drop geometry cloud
            self._thermal_errors += 1
            logger.warning('Thermal thermal_cart_cloud failed; returning geometry cloud without thermal', exc_info=True)
            return rows, None
        thermal['summary']['thermal_errors'] = getattr(self, '_thermal_errors', 0)
        return rows, thermal

    def thermal_layer(self, min_observations: int | None = None) -> dict | None:
        """Contract thermal layer (THERMAL_LAYER_KEYS) aligned with cart_cloud(min_observations), or None."""
        _, thermal = self.thermal_cart_cloud(min_observations)
        return None if thermal is None else thermal['layer']
