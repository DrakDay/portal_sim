"""Data-level thermal-to-LiDAR fusion (stage 9): per-voxel temperature statistics and the hotspots found in them.

Frame buffering is in frames.py, hotspot detection (step 5 below) in hotspots.py; ThermalMapper here ties them together.

Per LiDAR scan (parameters from config/fusion/fusion.yaml thermal + projection/occlusion from rgb_colour):
  1. Nearest-frame time alignment: for each thermal camera take the radiometric frame closest in simulation time to
     the scan's mean foreground-point time, if within max_frame_offset_s (no interpolation, never from palette).
     A scan whose frame has not arrived waits, per camera, and is mapped when it does; geometry never waits.
  2. Motion compensation to frame time t_f, projection through recorded intrinsics/extrinsics/OpenCV distortion, and
     per-camera depth-scaled z-buffer occlusion (reusing fusion/projection.py, identical to stage 8).
  3. Radiometric sampling (nearest or bilinear on deg C; raw == 0 no-data pixels are treated as NaN and excluded) and
     multi-camera selection (nearest / centre / weighted).
  4. Per cart-frame voxel robust statistics over a bounded float32 ring of the most recent accumulation_samples
     observations: median, p90, max, exact observation count, and observed flag (count >= min_observations), plus
     per-voxel evidence tracking (thermal/LiDAR streams, frame seqs, first/last frame times).
  5. Hotspot detection: observed voxels whose configured statistic (p90 or median) exceeds abs_threshold_c OR
     t_reference_c + apparent_rise_c (t_reference_c = median of all observed cart voxels; all values are apparent
     temperatures as the camera sees them, emissivity included) are grouped into 3D connected components in the cart
     voxel grid (Chebyshev distance <= cluster_gap_voxels; 1 = 26-neighbourhood), filtered by min_voxels, and
     associated with nominal_parts via portal_core.sensors.thermal.associate_part_candidates (overlapping part volumes: nearest
     centre, other containing parts reported as part_candidates) using X relative to the stage-6 robust cart X centre.

Pure NumPy (no Isaac Sim, no truth access, never reads generation-side temperature tables or imports synth).
"""
from __future__ import annotations

import math
import time

import numpy as np

from fusion.projection import (SAMPLING_METHODS, resolve_projection, sample_scalar, select_scalar,
                               visible_in_camera)
from fusion.thermal.frames import ThermalFrameStore
from fusion.thermal.hotspots import HOTSPOT_STATS, detect_hotspots
from fusion.thermal.voxels import VoxelThermal
from fusion.voxel_grid import voxel_keys
from portal_core.sensors.thermal import KIND, encode_thermal_layer


class _WaitingScan:
    """One accumulated scan until every thermal camera has contributed its frame or the pass ends."""

    __slots__ = ('stream', 'xyz', 'times', 'displacement', 'v_est', 't_ref', 'waiting', 'hits', 'offsets',
                 'per_camera', 'mapped', 'done')

    def __init__(self, stream, xyz, times, displacement, v_est, cameras):
        self.stream, self.xyz, self.times, self.displacement, self.v_est = stream, xyz, times, displacement, v_est
        self.t_ref = float(times.mean())
        self.waiting = set(cameras)                      # cameras that have not contributed yet
        self.hits: dict[str, tuple] = {}                 # camera -> nearest frame received so far
        self.offsets: dict[str, float | None] = dict.fromkeys(cameras)
        self.per_camera: dict[str, int] = {}
        self.mapped = 0
        self.done = np.zeros(len(xyz), bool)             # returns that already have a temperature


class ThermalMapper:
    """Online radiometric thermal mapping onto cart-frame voxels and candidate hotspot detection (stage 9).

    One instance per acquisition, owned by OnlineLidarFusion (or used directly on synthetic/recorded scans).
    """

    def __init__(self, manifest: dict, cfg: dict, voxel_m: float, projection_cfg: dict):
        self.c = cfg
        self.voxel_m = float(voxel_m)
        if not (math.isfinite(self.voxel_m) and self.voxel_m > 0.0):
            raise ValueError(f'ThermalMapper voxel_m must be positive, got {voxel_m!r}')
        self.sampling = cfg['sampling']
        if self.sampling not in SAMPLING_METHODS:
            raise ValueError(f'thermal.sampling: expected one of {SAMPLING_METHODS}, got {self.sampling!r}')
        self.hotspot_cfg = cfg['hotspot']
        if self.hotspot_cfg['statistic'] not in HOTSPOT_STATS:
            raise ValueError(f'thermal.hotspot.statistic: expected one of {HOTSPOT_STATS}, '
                             f'got {self.hotspot_cfg["statistic"]!r}')
        self.nominal_parts = [dict(p) for p in cfg['nominal_parts']]
        # fusion.projection plus this modality's own overrides. `projection_cfg` used to be the RGB
        # colouriser's whole block, read key by key as a fallback: the thermal projection then silently
        # followed whatever the RGB colouring was set to (2026-12-19).
        self.proj_cfg = resolve_projection(projection_cfg, cfg.get('projection'))

        streams = manifest.get('streams') or {}
        calib = manifest.get('calibration') or {}
        devices = manifest.get('devices') or {}
        self.cameras = sorted(s for s, v in streams.items() if v.get('kind') == KIND)
        self.stores: dict[str, ThermalFrameStore] = {}
        for s in self.cameras:
            s_meta = streams.get(s) or {}
            d_eff = (devices.get(s) or {}).get('effective') or {}
            default_step = s_meta.get('kelvin_per_lsb')
            if default_step is None:
                default_step = d_eff.get('kelvin_per_lsb')
            self.stores[s] = ThermalFrameStore(s, calib.get(s), cfg['frame_buffer_s'],
                                               default_kelvin_per_lsb=default_step)
        # Time-alignment tolerance per camera: max_frame_offset_s is set for the sensor's full frame rate (half its
        # period); a channel that delivers fewer frames (live / gateway replay thermal preview, meta
        # streams.<s>.preview_hz) scales it by sensor fps / delivered rate, so every scan still finds its nearest
        # frame (review M3 round 1: 69/134 scans unmapped at 15 Hz with the 30 Hz tolerance).
        self.max_offset_s = {}
        for s in self.cameras:
            fps = ((devices.get(s) or {}).get('effective') or {}).get('fps')
            delivered = (streams.get(s) or {}).get('preview_hz')
            scale = float(fps) / float(delivered) if fps and delivered and float(delivered) < float(fps) else 1.0
            self.max_offset_s[s] = float(cfg['max_frame_offset_s']) * scale
        # Half of each camera's delivered frame period: a frame this close to a scan is its nearest for certain.
        self._half_period_s = {}
        for s in self.cameras:
            rate = ((streams.get(s) or {}).get('preview_hz')
                    or ((devices.get(s) or {}).get('effective') or {}).get('fps'))
            self._half_period_s[s] = 0.5 / float(rate) if rate else 0.0
        self._queue: list[_WaitingScan] = []
        self._cam_index = {s: i for i, s in enumerate(self.cameras)}
        self._lidar_names: list[str] = []
        self._lidar_index: dict[str, int] = {}
        self.voxels = VoxelThermal(int(cfg['accumulation_samples']), int(cfg['min_observations']))
        self.last: dict | None = None
        self.totals = dict(scans=0, points=0, mapped=0, no_frame=0, scans_mapped=0, per_camera={})
        self._with_frame = {s: 0 for s in self.cameras}      # scans each camera had a usable frame for

    def _lidar_bit(self, stream: str) -> int:
        idx = self._lidar_index.get(stream)
        if idx is None:
            idx = len(self._lidar_names)
            self._lidar_names.append(stream)
            self._lidar_index[stream] = idx
        return 1 << idx

    def add_frame(self, stream: str, entry: dict, *, png16: bytes | None = None, raw: np.ndarray | None = None,
                  temp_c: np.ndarray | None = None) -> bool:
        """Buffer one radiometric thermal frame for the current acquisition. Returns False if unused."""
        store = self.stores.get(stream)
        if store is None:
            return False
        if entry.get('camera') is not None:
            store.set_calibration(entry['camera'])
        item = store.accept(entry, png16=png16, raw=raw, temp_c=temp_c)
        if item is None:
            return False
        for job in self._queue:                              # late for these scans: held for the next drain
            dt = abs(item[0] - job.t_ref)
            if stream in job.waiting and dt <= self.max_offset_s[stream] and (
                    stream not in job.hits or dt < abs(job.hits[stream][0] - job.t_ref)):
                job.hits[stream] = item
        return True

    def map_scan(self, stream: str, xyz: np.ndarray, times: np.ndarray, displacement: np.ndarray, v_est: float,
                 model_xyz: np.ndarray) -> dict:
        """Queue one accumulated LiDAR scan, then map every queued scan whose thermal frames have arrived.

        On time, that is this scan and all its cameras. The returned statistics are this scan's own;
        `waiting` names the cameras it still waits for and `late_mapped` counts points of earlier scans.
        """
        t0 = time.perf_counter()
        n = len(xyz)
        self.totals['scans'] += 1
        self.totals['points'] += n
        self.totals['no_frame'] += 1                        # taken back when the first frame is found
        if not self.cameras or not n:
            self.last = dict(available=True, points=n, mapped=0, per_camera={}, frame_offset_s={}, waiting=[],
                             late_mapped=0, thermal_s=time.perf_counter() - t0)
            return self.last
        job = _WaitingScan(stream, xyz, times, displacement, v_est, self.cameras)
        for cam in self.cameras:
            item = self.stores[cam].nearest(job.t_ref, self.max_offset_s[cam])
            if item is not None:
                job.hits[cam] = item
        self._queue.append(job)
        total = self.drain(model_xyz)
        self.last = dict(available=True, points=n, mapped=job.mapped, per_camera=dict(job.per_camera),
                         frame_offset_s=dict(job.offsets), waiting=[c for c in self.cameras if c in job.waiting],
                         late_mapped=total - job.mapped, thermal_s=time.perf_counter() - t0)
        return self.last

    def _settled(self, job: _WaitingScan, cam: str) -> bool:
        """Whether job.hits[cam] is certainly the camera's nearest frame, so nothing is gained by waiting.

        True once a frame at or after the scan's time is in (later ones are farther), and at once for a
        frame within half the camera's own period, which no other frame of it can beat.
        """
        dt = job.hits[cam][0] - job.t_ref
        newest = self.stores[cam].newest_t
        return abs(dt) <= self._half_period_s[cam] + 1e-6 or (newest is not None and newest >= job.t_ref - 1e-6)

    def drain(self, model_xyz: np.ndarray, *, final: bool = False) -> int:
        """Map every queued scan with the cameras whose frame has arrived; returns the points mapped.

        Cameras wait separately: one that is stuck never holds back the other. Occlusion uses the cart
        model as accumulated now. final: nothing more will come, so take the nearest frame there is.
        """
        mapped = 0
        for job in self._queue:
            cams = [c for c in self.cameras if c in job.waiting and c in job.hits and (final or self._settled(job, c))]
            if cams:
                mapped += self._map_job(job, cams, model_xyz)
        self._queue = [j for j in self._queue if j.waiting]
        return mapped

    def waiting(self, cam: str) -> int:
        """Queued scans that camera may still contribute to: its frame is in but not mapped, or its newest
        frame is older than the scan. A scan the camera has passed without a frame is not waited for."""
        newest = self.stores[cam].newest_t
        return sum(1 for j in self._queue
                   if cam in j.waiting and (cam in j.hits or newest is None or newest < j.t_ref - 1e-6))

    def _map_job(self, job: _WaitingScan, cams: list[str], model_xyz: np.ndarray) -> int:
        """Project one scan into the frames of `cams` and accumulate per-voxel deg C; returns points mapped.

        Cameras ready together compete per point under the selection rule. One that comes later fills only
        the points no earlier camera measured, so no return is counted twice.
        """
        xyz, times, displacement, n = job.xyz, job.times, job.displacement, len(job.xyz)
        views, values, used, used_cam_idx, used_seq, used_tf = [], [], [], [], [], []
        for cam in cams:
            job.waiting.discard(cam)
            store, item = self.stores[cam], job.hits.pop(cam)
            img = None if store.calibration is None else store.image(item)
            if img is None:
                continue
            if not job.per_camera:
                self.totals['no_frame'] -= 1
            self._with_frame[cam] += 1
            t_f, seq = item[0], item[1]
            job.offsets[cam] = t_f - job.t_ref
            job.per_camera[cam] = 0
            pts = xyz.copy()
            pts[:, 0] += job.v_est * (t_f - times)
            s_f = float(displacement[0] + job.v_est * (t_f - times[0]))
            view = visible_in_camera(pts, model_xyz, store.calibration, self.proj_cfg,
                                     voxel_m=self.voxel_m, occ_shift_x=s_f)
            view['visible'] &= ~job.done
            if not view['visible'].any():
                continue
            intr = store.calibration['intrinsics']
            vals = np.full(n, np.nan, np.float64)
            idx = np.flatnonzero(view['visible'])
            vals[idx] = sample_scalar(img, view['u'][idx], view['v'][idx],
                                      int(intr['width']), int(intr['height']), self.sampling)
            views.append(view)
            values.append(vals)
            used.append(cam)
            used_cam_idx.append(self._cam_index[cam])
            used_seq.append(-1 if seq is None else int(seq))
            used_tf.append(t_f)

        temp_c, valid, chosen = select_scalar(views, values, self.proj_cfg['selection'], n)
        mapped = int(valid.sum())
        if not mapped:
            return 0
        v_idx = np.flatnonzero(valid)
        cart_v = xyz[v_idx].copy()
        cart_v[:, 0] -= displacement[v_idx]
        ch_v = chosen[v_idx]
        self.voxels.add(voxel_keys(cart_v, self.voxel_m), temp_c[v_idx], np.ones(len(v_idx), bool),
                        cam_idx=np.asarray(used_cam_idx, np.int64)[ch_v],
                        frame_seq=np.asarray(used_seq, np.int32)[ch_v],
                        frame_t=np.asarray(used_tf, np.float64)[ch_v],
                        lidar_bit=self._lidar_bit(job.stream))
        for i, cam in enumerate(used):
            job.per_camera[cam] = int((chosen == i).sum())
            self.totals['per_camera'][cam] = self.totals['per_camera'].get(cam, 0) + job.per_camera[cam]
        if not job.mapped:
            self.totals['scans_mapped'] += 1
        job.done |= valid
        job.mapped += mapped
        self.totals['mapped'] += mapped
        return mapped

    def alignment(self) -> dict[str, dict]:
        """Per camera: scans offered, how many had a usable frame of it, how many still wait for it, and the
        newest frame time received.

        What tells "nothing hot" from "no temperature measured": a camera that is silent, late or refused
        shows up here as scans without a frame, whatever the other camera did.
        """
        return {s: dict(scans=self.totals['scans'], with_frame=self._with_frame[s], waiting=self.waiting(s),
                        newest_t=self.stores[s].newest_t)
                for s in self.cameras}

    def _resolve_cart_center_x(self, rows: np.ndarray, cart_center_x: float | None,
                               extent_percentiles: tuple[float, float]) -> float:
        if cart_center_x is not None:
            return float(cart_center_x)
        if not len(rows):
            return 0.0
        p_lo, p_hi = float(extent_percentiles[0]), float(extent_percentiles[1])
        lo_x = float(np.percentile(rows[:, 0], p_lo))
        hi_x = float(np.percentile(rows[:, 0], p_hi))
        return 0.5 * (lo_x + hi_x)

    def cloud_thermal(self, rows: np.ndarray, keys: np.ndarray, *, cart_center_x: float | None = None,
                      extent_percentiles: tuple[float, float] = (0.5, 99.5)) -> dict:
        """Compute per-voxel thermal statistics, candidate hotspots and the contract thermal layer for a cart cloud."""
        keys = np.asarray(keys, np.int64)
        n = len(keys)
        med, p90, tmax, observed, observations, vrows = self.voxels.lookup(keys)
        center_x = self._resolve_cart_center_x(rows, cart_center_x, extent_percentiles)
        hotspots = detect_hotspots(
            rows, keys, med, p90, observed,
            hotspot_cfg=self.hotspot_cfg,
            nominal_parts=self.nominal_parts,
            cart_center_x=center_x,
            evidence_fn=lambda idx: self.voxels.cluster_evidence(vrows[idx], self.cameras, self._lidar_names),
        )
        obs_any = bool(observed.any())
        range_c = [float(np.min(med[observed])), float(np.max(med[observed]))] if obs_any else [0.0, 0.0]
        layer = encode_thermal_layer(med, p90, observed, observations,
                                     range_c=range_c, hotspots=hotspots, streams=self.cameras)
        n_obs = int(observed.sum())
        return dict(
            layer=layer,
            temperature=med,
            p90=p90,
            t_max=tmax,
            observed=observed,
            observations=observations,
            hotspots=hotspots,
            summary=dict(
                available=True,
                voxels=n,
                observed=n_obs,
                coverage=float(n_obs / n) if n else None,
                hotspots=len(hotspots),
                t_reference_c=float(np.median(med[observed])) if obs_any else None,
                range_c=range_c,
                streams=list(self.cameras),
                sampling=self.sampling,
                statistic=self.hotspot_cfg['statistic'],
                accumulation_samples=self.voxels.k,
                min_observations=self.voxels.min_observations,
                max_frame_offset_s=float(self.c['max_frame_offset_s']),
                max_frame_offset_s_per_camera=dict(self.max_offset_s),
                frames_received=sum(st.received for st in self.stores.values()),
                frames_decoded=sum(st.decoded for st in self.stores.values()),
                decode_errors=sum(st.decode_errors for st in self.stores.values()),
                scans_accounted=self.totals['scans'],
                mapped_points=self.totals['mapped'],
                per_camera=dict(self.totals['per_camera']),
                # Scans that found no usable thermal frame at all, and the last scan's per-camera time
                # offsets. These are what tell a missed detection apart: a live run that maps nothing
                # either never found a frame within tolerance (scans_without_frame climbs, offsets are
                # None) or found one and projected nothing onto the cart (scans_without_frame stays put
                # while mapped_points lags). Without them the two look identical from outside, which is
                # why the intermittent live miss of 2026-12-18 could not be diagnosed.
                scans_without_frame=self.totals['no_frame'],
                scans_mapped=self.totals['scans_mapped'],
                alignment=self.alignment(),
                last_frame_offset_s=dict((self.last or {}).get('frame_offset_s') or {}),
                last_mapped_points=int((self.last or {}).get('mapped') or 0),
            ),
        )

    def thermal_layer(self, rows: np.ndarray, keys: np.ndarray, *, cart_center_x: float | None = None,
                      extent_percentiles: tuple[float, float] = (0.5, 99.5)) -> dict:
        """Contract thermal layer dict (THERMAL_LAYER_KEYS) aligned with the cloud rows/keys."""
        return self.cloud_thermal(rows, keys, cart_center_x=cart_center_x,
                                  extent_percentiles=extent_percentiles)['layer']

    def detect_cloud_hotspots(self, rows: np.ndarray, keys: np.ndarray, *, cart_center_x: float | None = None,
                              extent_percentiles: tuple[float, float] = (0.5, 99.5)) -> list[dict]:
        """Lightweight hotspot detection on a cart cloud without base64 layer encoding (for per-scan updates)."""
        keys = np.asarray(keys, np.int64)
        if not len(keys) or not self.totals['mapped']:
            return []
        med, p90, _, observed, _, vrows = self.voxels.lookup(keys)
        if not observed.any():
            return []
        center_x = self._resolve_cart_center_x(rows, cart_center_x, extent_percentiles)
        return detect_hotspots(
            rows, keys, med, p90, observed,
            hotspot_cfg=self.hotspot_cfg,
            nominal_parts=self.nominal_parts,
            cart_center_x=center_x,
            evidence_fn=lambda idx: self.voxels.cluster_evidence(vrows[idx], self.cameras, self._lidar_names),
        )
