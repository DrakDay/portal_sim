"""Online fusion pipeline: one call per LiDAR scan, each scan finished within one scan period (option A).

Inputs are observation scans, instrument frames and calibration from a manifest; never truth, never Isaac Sim.
process() runs the stages in order:
  1-3  fusion/lidar/preprocessing.py  device profile, portal frame, corridor, static background removal
  4-5  fusion/lidar/motion.py         along-track speed, displacement, and the per-window coalescing
  6-7  fusion/lidar/accumulation.py   motion-compensated accumulation in the cart frame, robust dimensions, bounding box
  8-9  fusion/stages.py               every enabled voxel modality (RGB colour, thermal), from the registry
  10   fusion/decision.py             hotspots -> Alert JSON
Sound is not a voxel modality: fusion/acoustic/ beamforms the arrays' blocks as they arrive and reads them at the axle
ends once this pipeline knows where the cart was. Its candidates join the hotspots at stage 10.
A failing modality stage is logged and reported in the result; geometry and tracking are always emitted.

Stages 8 and 9 are not named here. They come from `MODALITY_STAGE_FACTORIES`, so a modality is in the
pipeline exactly when its configuration section is enabled.
"""
from __future__ import annotations

import logging
import time

import numpy as np

from fusion.acoustic.evidence import AcousticMapper
from fusion.compute.dispatch import ComputeBackend
from fusion.decision import decide
from fusion.lidar.accumulation import CartAccumulator, cart_bbox_portal, cloud_dimensions
from fusion.lidar.background import Background
from fusion.lidar.motion import MotionEstimator, WindowDisplacementTracker
from fusion.lidar.preprocessing import ScanPreprocessor
from fusion.stages import StageRunner, build_stages
from portal_core.sensors.lidar import resolve_lidar_devices

logger = logging.getLogger(__name__)

# Which modality a legacy accessor refers to, and the key its per-scan result carries.
RGB, THERMAL = 'rgb_colour', 'thermal'
ACOUSTIC = 'acoustic'                  # not a voxel stage; counted with them in stage_errors


class OnlineLidarFusion:
    def __init__(self, manifest: dict, lidar_cfg: dict, fusion_cfg: dict, portal_cfg: dict, background: Background | None,
                 *, override_lidar: bool = False, compute_device: str | None = None, observer=None):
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
        self._window = WindowDisplacementTracker(expected_streams=len(profiles),
                                                 min_accumulate_speed_mps=c['min_accumulate_speed_mps'])
        self._runner = StageRunner(observer)
        self.stages = {s.name: s for s in build_stages(manifest, fusion_cfg, voxel_m=c['accumulate_voxel_m'],
                                                       sensor_origins={s: T[:3, 3] for s, T in transforms.items()})}
        # Which stage each frame kind belongs to, built from the stages themselves: a frame is offered to
        # the stage that declared its stream, never guessed at by name.
        self._stream_stage = {cam: st.name for st in self.stages.values() for cam in st.cameras}
        self._last_hotspots: list[dict] = []
        self._extent_percentiles = tuple(c['extent_percentiles'])
        self._pass_id = manifest['pass_id']
        self._decision = fusion_cfg['decision']
        # `.get`, matching how the stage sections are read: thermal fusion may be absent or disabled, and
        # indexing it unconditionally raised before this line could ever be reached in that case (2026-12-19).
        self._hotspot_cfg = (fusion_cfg.get(THERMAL) or {}).get('hotspot') or {}
        # stream id -> instrument kind, for the decision rules' required evidence (recorded streams, then devices)
        self._modalities = {s: v['kind'] for section in ('devices', 'streams')
                           for s, v in (manifest.get(section) or {}).items() if isinstance(v, dict) and 'kind' in v}
        ac = fusion_cfg.get(ACOUSTIC) or {}
        self._acoustic = AcousticMapper(manifest, ac, (fusion_cfg.get(THERMAL) or {}).get('nominal_parts') or []) \
            if ac.get('enabled') else None
        self._last_sounds: list[dict] = []
        self._last_dims: dict | None = None
        self._evidence_t: float | None = None         # end of the last scan accumulated into the cart
        self.results: list[dict] = []

    # Stage access -----------------------------------------------------------------------------------

    def _impl(self, name: str):
        """The modality implementation behind a stage, or None when that modality is disabled."""
        stage = self.stages.get(name)
        return None if stage is None else stage.impl

    def modality(self, name: str):
        """The implementation of one modality stage by configuration section name, or None if disabled.

        The supported way to reach a stage from outside -- a test driving a failure, a tool reading a
        store's decode counters. Replaces reaching for `_colour` / `_thermal`, which named two
        modalities in code that no longer names any (2026-12-20). To TIME a stage rather than touch it,
        pass a `StageObserver` to the constructor instead; that needs no access at all.
        """
        return self._impl(name)

    @property
    def source_names(self) -> list[str]:
        """The LiDAR streams, in the order their source indices and evidence bits number them."""
        return list(self._source_index)

    @property
    def stage_errors(self) -> dict[str, int]:
        """Failures per stage name so far this acquisition."""
        return dict(self._runner.errors)

    @property
    def collaborators(self) -> dict:
        """The non-stage pieces of the pipeline, by the name a report would give them.

        For a benchmark or profiler that needs to time them: unlike the modality stages they have no
        observer, because each is called once per scan from one place and carries no failure policy of
        its own. Named here rather than reached for privately, so a rename is one edit (2026-12-20).
        """
        return {'1_preprocess': self._preprocessor, '4_motion': self._motion,
                '5_accumulate': self._accumulator, '7_align': self._window}

    @property
    def v_est(self) -> float | None:
        return self._motion.v_est

    @property
    def acc_keys(self) -> np.ndarray:
        return self._accumulator.keys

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
        return cart_bbox_portal(self._last_dims, self._window.displacement, v_est=self.v_est, v_scan=v_scan, t=t)

    @property
    def rgb_cameras(self) -> list[str]:
        stage = self.stages.get(RGB)
        return [] if stage is None else stage.cameras

    @property
    def thermal_cameras(self) -> list[str]:
        stage = self.stages.get(THERMAL)
        return [] if stage is None else stage.cameras

    # Frame intake -----------------------------------------------------------------------------------

    def add_thermal_frame(self, stream: str, entry: dict, *, png16: bytes | None = None,
                          raw: np.ndarray | None = None, temp_c: np.ndarray | None = None) -> bool:
        """Buffer one radiometric thermal frame (current acquisition) for mapping later scans. False if not used."""
        return self._add_to_stage(THERMAL, stream, entry, png16=png16, raw=raw, temp_c=temp_c)

    def _add_to_stage(self, name: str, stream: str, entry: dict, **payload) -> bool:
        stage = self.stages.get(name)
        if stage is None:
            return False
        try:
            return stage.add_frame(stream, entry, **payload)
        except Exception:  # noqa: BLE001 - a malformed frame must never disrupt online LiDAR fusion
            self._runner.count_error(name)
            logger.warning('%s add_frame failed for %s; ignoring frame', name, stream, exc_info=True)
            return False

    def add_frame(self, stream: str, entry: dict, *, jpeg: bytes | None = None, rgb: np.ndarray | None = None,
                  png16: bytes | None = None, raw: np.ndarray | None = None,
                  temp_c: np.ndarray | None = None) -> bool:
        """Buffer one instrument frame (RGB or thermal, current acquisition) for later scans. False if not used."""
        if entry.get('kind') == 'thermal' or self._stream_stage.get(stream) == THERMAL:
            return self.add_thermal_frame(stream, entry, png16=png16, raw=raw, temp_c=temp_c)
        return self._add_to_stage(RGB, stream, entry, jpeg=jpeg, rgb=rgb)

    # Sound ------------------------------------------------------------------------------------------

    @property
    def acoustic_streams(self) -> list[str]:
        """The arrays fusion listens to."""
        return [] if self._acoustic is None else list(self._acoustic.arrays)

    def add_audio(self, stream: str, entry: dict, samples: np.ndarray) -> bool:
        """Beamform one block of an array. False if not used. Never raises: sound must not cost the pass its geometry."""
        if self._acoustic is None:
            return False
        try:
            return self._acoustic.add_block(stream, entry, samples)
        except Exception:  # noqa: BLE001
            self._runner.count_error(ACOUSTIC)
            logger.warning('acoustic block of %s failed; ignoring it', stream, exc_info=True)
            return False

    def refresh_sounds(self) -> None:
        """Read the axle ends again with the cart position known by now, and re-detect abnormal sounds."""
        if self._acoustic is None or not len(self.acc_keys):
            return
        try:
            dims = cloud_dimensions(self.cart_cloud(), self._extent_percentiles)
            if dims is not None:
                self._acoustic.update(0.5 * (dims['min'][0] + dims['max'][0]))
                self._last_sounds = self._acoustic.candidates(self.source_names)
        except Exception:  # noqa: BLE001 - as add_audio; the previous candidates stand
            self._runner.count_error(ACOUSTIC)
            logger.warning('acoustic evidence failed; keeping the previous candidates', exc_info=True)

    def acoustic_coverage(self) -> dict | None:
        """Per array: blocks received and lost, axle ends measured or not; None when sound is off or not recorded."""
        return self._acoustic.coverage() if self.acoustic_streams else None

    def acoustic_levels(self) -> list[dict]:
        """Source level per measured axle end (dB SPL at 1 m), abnormal or not."""
        return [] if self._acoustic is None else [dict(v) for v in self._acoustic.levels]

    def acoustic_images(self, seen: dict | None = None) -> dict:
        """Latest beamformed map and spectrum per array, for display; without those `seen` ({stream: t_end})."""
        return {} if self._acoustic is None else self._acoustic.images(seen)

    # Colour queue (decode_policy on_demand) ----------------------------------------------------------

    @property
    def pending_colour(self) -> int:
        """Scans waiting for frame decodes before they can be coloured (decode_policy on_demand)."""
        colour = self._impl(RGB)
        return 0 if colour is None else colour.pending_jobs

    def _colour_queue(self, action: str, *args) -> int:
        """drain / flush / discard the colour queue, reporting a failure instead of raising."""
        colour = self._impl(RGB)
        if colour is None:
            return 0
        try:
            return getattr(colour, action)(*args)
        except Exception:  # noqa: BLE001 - colour failure must never drop geometry
            self._runner.count_error(RGB)
            logger.warning('RGB colour %s failed', action, exc_info=True)
            return 0

    def drain_colour(self) -> int:
        """Colour queued scans whose frames are decoded, without blocking. Returns the number completed."""
        return self._colour_queue('drain')

    def discard_colour(self) -> int:
        """Drop queued colour work (acquisition reset / shutdown) with a count; it is never applied elsewhere."""
        return self._colour_queue('discard_pending')

    def flush_colour(self, timeout_s: float | None = None) -> int:
        """Colour scans still waiting for frame decodes (on_demand policy); call at the end of a pass before reading
        the final coloured cloud. Returns the number of scans completed."""
        return self._colour_queue('flush', timeout_s)

    def close(self) -> None:
        """Release the RGB decode workers of this acquisition."""
        colour = self._impl(RGB)
        if colour is not None:
            colour.close()

    def thermal_alignment(self) -> dict | None:
        """Per thermal camera, how many scans had a frame of it (ThermalMapper.alignment); None when thermal is off."""
        thermal = self._impl(THERMAL)
        return None if thermal is None else thermal.alignment()

    @property
    def pending_thermal(self) -> int:
        """Scans still waiting for a thermal frame that may come, summed over the cameras."""
        return sum(c['waiting'] for c in (self.thermal_alignment() or {}).values())

    def drain_thermal(self, *, final: bool = False) -> int:
        """Map waiting scans whose thermal frames have arrived and refresh the hotspots; returns points mapped.

        final: the pass is over and no frame will follow. Never raises: a thermal failure must not cost geometry.
        """
        stage = self.stages.get(THERMAL)
        if stage is None:
            return 0
        try:
            mapped = stage.impl.drain(self._accumulator.positions(), final=final)
        except Exception:  # noqa: BLE001 - thermal failure must never drop geometry
            self._runner.count_error(THERMAL)
            logger.warning('Thermal drain failed', exc_info=True)
            return 0
        if mapped:
            self._refresh_hotspots(stage)
        return mapped

    def late_update(self, timestamp: float) -> dict:
        """The result fields that change when late thermal frames or sound arrive after a scan's result was made."""
        self.refresh_sounds()
        alert, diagnostics = self.alert(list(self._last_hotspots), float(timestamp))
        return dict(alert=alert, alert_diagnostics=diagnostics, thermal_hotspots=list(self._last_hotspots),
                    thermal_alignment=self.thermal_alignment(), acoustic_levels=self.acoustic_levels(),
                    acoustic_coverage=self.acoustic_coverage())

    # Decision ---------------------------------------------------------------------------------------

    def alert(self, hotspots: list[dict], timestamp: float) -> tuple[dict, dict] | tuple[None, None]:
        """Alert JSON and diagnostics sidecar from candidate hotspots and the current abnormal sounds
        (fusion/decision.py); (None, None) if disabled."""
        if not self._decision['enabled']:
            return None, None
        return decide([*hotspots, *self._last_sounds], pass_id=self._pass_id, timestamp=timestamp, decision_cfg=self._decision,
                      hotspot_cfg=self._hotspot_cfg, modalities=self._modalities)

    # Per scan ---------------------------------------------------------------------------------------

    def _run_stages(self, stream: str, foreground, times, displacement: float, t_end: float) -> dict:
        """Every enabled modality for one scan, keyed by stage name. Thermal also refreshes the hotspots."""
        out = {}
        model_xyz = self._accumulator.positions()
        for name, stage in self.stages.items():
            out[name] = self._runner.run(stage, stream, foreground, times, displacement, float(self.v_est),
                                         model_xyz, t_end=t_end)
            if name == THERMAL and out[name].get('available') and (out[name].get('mapped', 0) > 0
                                                                   or out[name].get('late_mapped', 0) > 0):
                self._refresh_hotspots(stage)
        return out

    def _refresh_hotspots(self, stage) -> None:
        """Re-detect candidate hotspots on the cart cloud after a scan that mapped something."""
        try:
            rows, keys = self._accumulator.cloud_keys()
            if len(rows):
                self._last_hotspots = stage.impl.detect_cloud_hotspots(
                    rows, keys, extent_percentiles=self._extent_percentiles)
        except Exception:  # noqa: BLE001 - hotspot detection must never drop the scan's geometry
            self._runner.count_error(THERMAL)
            logger.warning('Thermal hotspot detection failed; keeping the previous candidates', exc_info=True)

    def process(self, scan: dict) -> dict:
        """One scan through every stage; returns the per-scan result (also appended to self.results)."""
        t0 = time.perf_counter()
        stream, points = scan['stream'], scan['points']
        t_end = scan['entry']['t_end']
        foreground, times, profile_points = self._preprocessor.process(stream, points, t_end)
        v_scan, displacement = self._motion.estimate(stream, foreground, times, self._accumulator.model_keys,
                                                     occupancy=self._accumulator.occupancy)
        new_points = 0
        stage_results: dict[str, dict] = {}
        hotspots = list(self._last_hotspots)
        if displacement is not None:
            self._evidence_t = float(t_end)
            new_points = self._accumulator.add(foreground, displacement, self._source_index[stream])
            if len(foreground):
                stage_results = self._run_stages(stream, foreground, times, displacement, t_end)
                hotspots = list(self._last_hotspots)
        else:                                         # no accumulation (stall/tail): still complete waiting scans
            if self.pending_colour:
                self.drain_colour()
            if self.drain_thermal():
                hotspots = list(self._last_hotspots)
        track = self._motion.track
        if self._acoustic is not None:
            if track is not None:
                self._acoustic.note_cart(*track, self._evidence_t)
            if displacement is not None:
                self.refresh_sounds()
        proc = time.perf_counter() - t0
        win_disp = self._window.update(stream, t_end, track, self.v_est,
                                       v_scan=v_scan, registered=self._motion.last_registered)
        if self._last_dims is None and len(self.acc_keys) > 0:
            self.cart_dimensions()
        bbox = cart_bbox_portal(self._last_dims, win_disp, v_est=self.v_est, v_scan=v_scan, t=t_end)
        alert, alert_diagnostics = self.alert(hotspots, float(t_end))
        result = dict(stream=stream, t_start=scan['entry']['t_start'], t_end=t_end, points=int(len(points)),
                      profile_points=int(profile_points), foreground=int(len(foreground)), v_scan=v_scan, v_est=self.v_est,
                      displacement=win_disp,
                      track_displacement=None if track is None else float(track[1]),
                      track_t=None if track is None else float(track[0]),
                      bbox_portal=bbox,
                      accumulated=len(self.acc_keys), scan_accumulated=displacement is not None,
                      new_accumulated=new_points, proc_s=proc,
                      # `colour` and `thermal` stay the keys they always were, so every existing reader
                      # (gateway, viewer, evaluation, recorded results) keeps working; they are now
                      # whatever the registry produced rather than two hand-written branches.
                      colour=stage_results.get(RGB), thermal=stage_results.get(THERMAL),
                      thermal_hotspots=hotspots, thermal_alignment=self.thermal_alignment(),
                      acoustic_levels=self.acoustic_levels(), acoustic_coverage=self.acoustic_coverage(),
                      alert=alert, alert_diagnostics=alert_diagnostics,
                      # What the alert rests on ends here, however late the result was made: a parked cart adds
                      # nothing, and thermal mapped late belongs to scans already accumulated.
                      evidence_t=self._evidence_t,
                      # Every object the scan was segmented into, the cart included (is_cart marks it).
                      # The single-object fields above still describe the cart alone, so existing readers
                      # keep working; a reader that wants the robot or anything else reads tracks.
                      tracks=self._preprocessor.last_tracks,
                      latency_s=time.time() - scan['published_wall'])
        self.results.append(result)
        return result

    # Cloud readers ----------------------------------------------------------------------------------

    def last_removed_background(self) -> np.ndarray:
        """Portal-frame corridor points removed by static background subtraction during the latest process() call."""
        return self._preprocessor.last_removed_bg

    def cart_cloud(self, min_observations: int | None = None) -> np.ndarray:
        """Return the accumulated cart-frame cloud as (x, y, z, source index) rows."""
        return self._accumulator.cloud(min_observations)

    def coloured_cart_cloud(self, min_observations: int | None = None) -> tuple[np.ndarray, dict | None]:
        """cart_cloud() rows plus per-voxel colour (rgb uint8, count, coloured flag, observation range) and a summary
        with the colour coverage of the fused voxels. Colour is None when RGB colouring is disabled or unavailable."""
        if self.pending_colour:
            self.drain_colour()
        rows, keys = self._accumulator.cloud_keys(min_observations)
        colour_impl = self._impl(RGB)
        if colour_impl is None:
            return rows, None
        try:
            colour = colour_impl.cloud_colours(keys)
        except Exception:  # noqa: BLE001 - cloud colour lookup must never drop geometry cloud
            self._runner.count_error(RGB)
            logger.warning('RGB coloured_cart_cloud failed; returning geometry cloud without colour', exc_info=True)
            return rows, None
        colour['summary']['colour_errors'] = self._runner.errors.get(RGB, 0)
        return rows, colour

    def thermal_cart_cloud(self, min_observations: int | None = None) -> tuple[np.ndarray, dict | None]:
        """cart_cloud() rows plus per-voxel thermal statistics, candidate hotspots and the contract thermal layer.
        Thermal is None when thermal mapping is disabled or unavailable (geometry rows are always returned)."""
        rows, keys = self._accumulator.cloud_keys(min_observations)
        thermal_impl = self._impl(THERMAL)
        if thermal_impl is None:
            return rows, None
        try:
            thermal = thermal_impl.cloud_thermal(rows, keys, extent_percentiles=self._extent_percentiles)
        except Exception:  # noqa: BLE001 - cloud thermal lookup must never drop geometry cloud
            self._runner.count_error(THERMAL)
            logger.warning('Thermal thermal_cart_cloud failed; returning geometry cloud without thermal', exc_info=True)
            return rows, None
        thermal['summary']['thermal_errors'] = self._runner.errors.get(THERMAL, 0)
        return rows, thermal

    def thermal_cart_arrays(self, min_observations: int | None = None) -> tuple[np.ndarray, np.ndarray | None]:
        """cart_cloud() rows plus the per-voxel median temperature alone, without the base64 layer.

        For a caller that wants the numbers and not the contract payload -- a benchmark timing the
        thermal lookup, or a check comparing per-voxel values. Encoding the layer dominates the cost of
        `thermal_cart_cloud` on a large cloud, so timing that call measures mostly base64.
        """
        rows, thermal = self.thermal_cart_cloud(min_observations)
        return rows, None if thermal is None else thermal['temperature']

    def thermal_layer(self, min_observations: int | None = None) -> dict | None:
        """Contract thermal layer (THERMAL_LAYER_KEYS) aligned with cart_cloud(min_observations), or None."""
        _, thermal = self.thermal_cart_cloud(min_observations)
        return None if thermal is None else thermal['layer']
