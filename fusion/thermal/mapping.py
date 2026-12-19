"""Data-level thermal-to-LiDAR fusion (stage 9): per-voxel temperature statistics and the hotspots found in them.

Frame buffering is in frames.py, hotspot detection (step 5 below) in hotspots.py; ThermalMapper here ties them together.

Per LiDAR scan (parameters from config/fusion/fusion.yaml thermal + projection/occlusion from rgb_colour):
  1. Nearest-frame time alignment: for each thermal camera take the buffered radiometric frame closest in simulation
     time to the scan's mean foreground-point time, if within max_frame_offset_s (no interpolation, never from palette).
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

from fusion.projection import (PROJECTION_KEYS, SAMPLING_METHODS, SELECTION_RULES, sample_scalar, select_scalar,
                               visible_in_camera)
from fusion.thermal.frames import ThermalFrameStore
from fusion.thermal.hotspots import HOTSPOT_STATS, detect_hotspots
from fusion.voxel_grid import voxel_keys
from portal_core.sensors.thermal import KIND, encode_thermal_layer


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


class VoxelThermal:
    """Per cart-frame voxel: bounded float32 ring of temperature samples, exact count, robust stats and evidence.

    Stats (median, p90, max) are lazily evaluated only for rows modified since the last lookup.
    """

    def __init__(self, samples: int = 32, min_observations: int = 2):
        if int(samples) < 1:
            raise ValueError(f'thermal.accumulation_samples must be >= 1, got {samples!r}')
        if int(min_observations) < 1:
            raise ValueError(f'thermal.min_observations must be >= 1, got {min_observations!r}')
        self.k = int(samples)
        self.min_observations = int(min_observations)
        self.keys = np.zeros(0, np.int64)
        self.count = np.zeros(0, np.int64)
        self._samples = np.zeros((0, self.k), np.float32)
        self._frame_seqs = np.full((0, self.k), -1, np.int32)
        self._median = np.zeros(0, np.float32)
        self._p90 = np.zeros(0, np.float32)
        self._max = np.zeros(0, np.float32)
        self._dirty = np.zeros(0, bool)
        self._cam_mask = np.zeros(0, np.uint32)
        self._lidar_mask = np.zeros(0, np.uint32)
        self._t_first = np.zeros(0, np.float64)
        self._t_last = np.zeros(0, np.float64)
        self._sorted_keys = np.zeros(0, np.int64)
        self._sorted_rows = np.zeros(0, np.int64)

    def _find(self, keys: np.ndarray) -> np.ndarray:
        if not len(self._sorted_keys) or not len(keys):
            return np.full(len(keys), -1, np.int64)
        pos = np.minimum(np.searchsorted(self._sorted_keys, keys), len(self._sorted_keys) - 1)
        return np.where(self._sorted_keys[pos] == keys, self._sorted_rows[pos], -1)

    def _rows(self, keys: np.ndarray) -> np.ndarray:
        rows = self._find(keys)
        miss = rows < 0
        if miss.any():
            new, inv = np.unique(keys[miss], return_inverse=True)
            base = len(self.keys)
            rows[miss] = base + inv
            grow = len(new)
            new_rows = base + np.arange(grow, dtype=np.int64)
            ins = np.searchsorted(self._sorted_keys, new)
            self._sorted_keys = np.insert(self._sorted_keys, ins, new)
            self._sorted_rows = np.insert(self._sorted_rows, ins, new_rows)
            self.keys = np.concatenate([self.keys, new])
            self.count = np.concatenate([self.count, np.zeros(grow, np.int64)])
            need = len(self.keys)
            if need > len(self._samples):
                cap = max(need, 2 * len(self._samples), 1024)
                grown_s = np.zeros((cap, self.k), np.float32)
                grown_s[:len(self._samples)] = self._samples
                self._samples = grown_s
                grown_q = np.full((cap, self.k), -1, np.int32)
                grown_q[:len(self._frame_seqs)] = self._frame_seqs
                self._frame_seqs = grown_q
            self._median = np.concatenate([self._median, np.full(grow, np.nan, np.float32)])
            self._p90 = np.concatenate([self._p90, np.full(grow, np.nan, np.float32)])
            self._max = np.concatenate([self._max, np.full(grow, np.nan, np.float32)])
            self._dirty = np.concatenate([self._dirty, np.zeros(grow, bool)])
            self._cam_mask = np.concatenate([self._cam_mask, np.zeros(grow, np.uint32)])
            self._lidar_mask = np.concatenate([self._lidar_mask, np.zeros(grow, np.uint32)])
            self._t_first = np.concatenate([self._t_first, np.full(grow, np.inf, np.float64)])
            self._t_last = np.concatenate([self._t_last, np.full(grow, -np.inf, np.float64)])
        return rows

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
        order = np.argsort(rows, kind='stable')
        r = rows[order]
        u_rows, start, size = np.unique(r, return_index=True, return_counts=True)
        rank = np.arange(len(r)) - np.repeat(start, size)
        keep = rank >= np.repeat(size, size) - self.k
        slot = (self.count[r] + rank) % self.k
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
        self.proj_cfg = {}
        for k in PROJECTION_KEYS:
            if k in cfg:
                self.proj_cfg[k] = cfg[k]
            elif projection_cfg is not None and k in projection_cfg:
                self.proj_cfg[k] = projection_cfg[k]
            else:
                raise KeyError(f'thermal projection config missing {k!r}')
        if self.proj_cfg['selection'] not in SELECTION_RULES:
            raise ValueError(f'thermal projection selection: expected one of {SELECTION_RULES}, '
                             f'got {self.proj_cfg["selection"]!r}')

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
        self._cam_index = {s: i for i, s in enumerate(self.cameras)}
        self._lidar_names: list[str] = []
        self._lidar_index: dict[str, int] = {}
        self.voxels = VoxelThermal(int(cfg['accumulation_samples']), int(cfg['min_observations']))
        self.last: dict | None = None
        self.totals = dict(scans=0, points=0, mapped=0, no_frame=0, per_camera={})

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
        return store.add(entry, png16=png16, raw=raw, temp_c=temp_c)

    def map_scan(self, stream: str, xyz: np.ndarray, times: np.ndarray, displacement: np.ndarray, v_est: float,
                 model_xyz: np.ndarray) -> dict:
        """Project one accumulated LiDAR scan into time-aligned thermal frames and accumulate per-voxel deg C."""
        t0 = time.perf_counter()
        n = len(xyz)
        if not self.cameras or not n:
            self.totals['scans'] += 1
            self.totals['points'] += n
            self.totals['no_frame'] += 1
            self.last = dict(available=True, points=n, mapped=0, per_camera={}, frame_offset_s={},
                             thermal_s=time.perf_counter() - t0)
            return self.last

        t_ref = float(times.mean())

        views, values, used, used_cam_idx, used_seq, used_tf, offsets = [], [], [], [], [], [], {}
        had_frame = False
        per_cam: dict[str, int] = {}
        for cam in self.cameras:
            store = self.stores[cam]
            if store.calibration is None:
                offsets[cam] = None
                continue
            item = store.nearest(t_ref, self.max_offset_s[cam])
            if item is None:
                offsets[cam] = None
                continue
            img = store.image(item)
            if img is None:
                offsets[cam] = None
                continue
            had_frame = True
            t_f, seq = item[0], item[1]
            offsets[cam] = t_f - t_ref
            per_cam[cam] = 0
            pts = xyz.copy()
            pts[:, 0] += v_est * (t_f - times)
            s_f = float(displacement[0] + v_est * (t_f - times[0]))
            view = visible_in_camera(pts, model_xyz, store.calibration, self.proj_cfg,
                                     voxel_m=self.voxel_m, occ_shift_x=s_f)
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
        if not had_frame:
            self.totals['no_frame'] += 1
        elif valid.any():
            v_idx = np.flatnonzero(valid)
            cart_v = xyz[v_idx].copy()
            cart_v[:, 0] -= displacement[v_idx]
            keys_v = voxel_keys(cart_v, self.voxel_m)
            cam_arr = np.asarray(used_cam_idx, np.int64)
            seq_arr = np.asarray(used_seq, np.int32)
            tf_arr = np.asarray(used_tf, np.float64)
            ch_v = chosen[v_idx]
            self.voxels.add(keys_v, temp_c[v_idx], np.ones(len(v_idx), bool),
                            cam_idx=cam_arr[ch_v],
                            frame_seq=seq_arr[ch_v],
                            frame_t=tf_arr[ch_v],
                            lidar_bit=self._lidar_bit(stream))

        mapped = int(valid.sum())
        for i, cam in enumerate(used):
            per_cam[cam] = int((chosen == i).sum())
        for cam, cnt in per_cam.items():
            self.totals['per_camera'][cam] = self.totals['per_camera'].get(cam, 0) + cnt
        self.totals['scans'] += 1
        self.totals['points'] += n
        self.totals['mapped'] += mapped
        self.last = dict(available=True, points=n, mapped=mapped, per_camera=per_cam,
                         frame_offset_s=offsets, thermal_s=time.perf_counter() - t0)
        return self.last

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
