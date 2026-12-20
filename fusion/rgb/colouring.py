"""Data-level RGB-to-LiDAR fusion: colour motion-compensated LiDAR returns from the RGB instrument cameras.

Per LiDAR scan (all parameters from config/fusion/fusion.yaml rgb_colour):
  1. For each RGB camera take the recorded frame nearest in simulation time to the scan's mean point time, if it lies
     within max_frame_offset_s. Frames are never interpolated or reused across acquisitions.
  2. Motion compensation: a return acquired at t_i is where the cart surface was at t_i. At the frame time t_f that
     surface sits v_est * (t_f - t_i) further along +X (estimated along-track motion, never truth).
  3. Project through the frame's recorded intrinsics, extrinsics and OpenCV distortion (portal_core.calibration.pinhole.project_points).
  4. Occlusion: a per-camera depth buffer (zbuffer_width_cells across, aspect from the image) of the accumulated cart
     model plus this scan's returns, both at frame time. Each occluder's dilation radius in cells is derived from its
     projected voxel footprint (zbuffer_dilate_voxels * accumulate_voxel_m at that depth, capped by
     zbuffer_max_dilate_cells) so side and top cameras both close 1 cm voxel gaps without fixed cell tuning. A return
     farther than the buffer depth + occlusion_tolerance_m is hidden from that camera.
  5. Camera choice per return (selection rule): 'nearest' = smallest depth (finest pixel footprint), 'centre' = smallest
     normalized radius from the principal point (least distortion), 'weighted' = mean over all visible cameras with
     weights 1 / depth^2.
  6. Sampling ('sampling'): nearest pixel or bilinear interpolation of the reduced frame (JPEG at sample_width_px,
     lossless PNG arrays at lossless_sample_width_px).
  7. Returns seen by no camera stay uncoloured; nothing is invented. Colour is accumulated per cart-frame voxel (same
     keys as the geometry accumulator) with an exact observation count, as a running mean ('accumulation: mean') or a
     robust per-channel median / trimmed mean over a bounded ring of the most recent accumulation_samples
     observations per voxel.
"""
from __future__ import annotations

import importlib.util
import logging
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from fusion.projection import (SAMPLING_METHODS, SELECTION_RULES, motion_compensate_to_frame,
                               resolve_projection, sample_corners, selection_weights, visible_in_camera)
from fusion.rgb.frames import FrameStore, JPEG_DECODERS
from fusion.rgb.scheduler import DECODE_POLICIES, ColourJob, FrameScheduler
from fusion.rgb.voxels import VoxelColours
from fusion.voxel_grid import voxel_keys


logger = logging.getLogger(__name__)


def sample_colours(image: np.ndarray, u: np.ndarray, v: np.ndarray, width: int, height: int,
                   method: str = 'nearest') -> np.ndarray:
    """Colour at full-resolution pixel coordinates (u, v) from an image possibly reduced in size.

    The pixel geometry is `fusion.projection.sample_corners`, shared with the scalar (radiometric)
    sampler so the half-pixel convention cannot differ between the two modalities. What stays here is
    the combination: 'nearest' takes the containing pixel; 'bilinear' interpolates the four surrounding
    pixel centres (clamp to edge) in the image's sRGB values, as two horizontal lerps then one vertical
    one. That order is deliberate -- it is what the recorded colours were produced with, and the
    four-weight form the scalar sampler uses rounds differently in the last bits.
    """
    if method not in SAMPLING_METHODS:
        raise ValueError(f'rgb_colour.sampling: expected one of {SAMPLING_METHODS}, got {method!r}')
    kind, a, b = sample_corners(u, v, width, height, image.shape[:2], method)
    if kind == 'nearest':
        return image[a, b, :3].astype(np.float64)
    y0, y1, x0, x1 = a
    wx, wy = b[0][:, None], b[1][:, None]
    img = image[..., :3]
    top = (1.0 - wx) * img[y0, x0] + wx * img[y0, x1]
    bottom = (1.0 - wx) * img[y1, x0] + wx * img[y1, x1]
    return (1.0 - wy) * top + wy * bottom


def select_colours(views: list[dict], colours: list[np.ndarray], rule: str, n: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Combine per-camera visibility into one colour per point by the configured rule.

    Returns (rgb float (N, 3), coloured bool (N,), chosen camera index (N,), -1 = none; 'weighted' reports the
    highest-weight camera).

    The rule itself is `fusion.projection.selection_weights`, shared with the scalar (thermal) selector
    so 'nearest', 'centre' and 'weighted' mean one thing across both modalities. The combination stays
    here because it is not the same: a colour is three channels and there is no such thing as a
    no-data RGB pixel, so visibility alone decides, where the scalar path must also exclude NaN.
    """
    if rule not in SELECTION_RULES:
        raise ValueError(f'rgb_colour.selection: expected one of {SELECTION_RULES}, got {rule!r}')
    rgb = np.zeros((n, 3))
    if not views:
        return rgb, np.zeros(n, bool), np.full(n, -1)
    vis = np.stack([vw['visible'] for vw in views])                  # (C, N)
    coloured = vis.any(axis=0)
    w, chosen = selection_weights(views, vis, rule)
    cols = np.stack(colours)                                         # (C, N, 3)
    if w is not None:
        tot = w.sum(axis=0)
        rgb[coloured] = (np.einsum('cn,cnk->nk', w, cols)[coloured] / tot[coloured, None])
        return rgb, coloured, chosen
    idx = np.flatnonzero(coloured)
    rgb[idx] = cols[chosen[idx], idx]
    return rgb, coloured, chosen


class RgbColouriser:
    """Online RGB colouring of the cart-frame fused cloud (one instance per acquisition, owned by OnlineLidarFusion).

    Which frame each camera contributes and when a queued scan becomes colourable is
    fusion/rgb/scheduler.py (`decode_policy`, the bounded FIFO, prefetching); the per-voxel colour
    accumulator is fusion/rgb/voxels.py. What stays here is stage 8 itself -- motion compensation,
    projection, sampling, selection -- and the pass summary.

    stable_count > 0: returns whose voxel already holds that many colour observations are not re-projected (their
    colour is stable); they still update the voxel's observation range and are counted as skipped_stable.
    """

    def __init__(self, manifest: dict, cfg: dict, voxel_m: float, sensor_origins: dict[str, np.ndarray],
                 *, projection_cfg: dict):
        self.c = cfg
        # fusion.projection plus this modality's own overrides. Required, and resolved the same way the
        # thermal mapper resolves it: the eight projection keys used to live in this block alone, which
        # is how the thermal projection ended up inheriting them (2026-12-19).
        self.proj_cfg = resolve_projection(projection_cfg, cfg.get('projection'))
        # Validated here as well as in FrameScheduler, deliberately: an unknown decode_policy must be
        # refused before a thread pool and a frame store per camera have been built for it.
        self.policy = cfg.get('decode_policy', 'on_arrival')
        if self.policy not in DECODE_POLICIES:
            raise ValueError(f'rgb_colour.decode_policy: expected one of {DECODE_POLICIES}, got {self.policy!r}')
        self.stable_count = int(cfg.get('stable_count', 0))
        self.max_pending = max(1, int(cfg.get('max_pending_scans', 8)))
        self.voxel_m = voxel_m
        self.sensor_origins = sensor_origins
        calib = manifest.get('calibration') or {}
        self.cameras = sorted(s for s, v in (manifest.get('streams') or {}).items() if v.get('kind') == 'rgb')
        threads = int(cfg['decode_threads'])
        self._executor = (ThreadPoolExecutor(threads, thread_name_prefix='rgb-decode')
                          if threads > 0 and self.cameras else None)
        decoder = cfg.get('jpeg_decoder', 'pil')
        if decoder not in JPEG_DECODERS:
            raise ValueError(f'rgb_colour.jpeg_decoder: expected one of {JPEG_DECODERS}, got {decoder!r}')
        if decoder == 'opencv' and importlib.util.find_spec('cv2') is None:
            logger.warning('rgb_colour.jpeg_decoder opencv requested but cv2 is not installed; using PIL')
            decoder = 'pil'
        self.jpeg_decoder = decoder
        self.sampling = cfg.get('sampling', 'nearest')
        if self.sampling not in SAMPLING_METHODS:
            raise ValueError(f'rgb_colour.sampling: expected one of {SAMPLING_METHODS}, got {self.sampling!r}')
        self.lossless_width_px = int(cfg.get('lossless_sample_width_px') or cfg['sample_width_px'])
        self.stores = {s: FrameStore(s, calib.get(s), cfg['frame_buffer_s'], cfg['sample_width_px'], self._executor,
                                     decode_on_arrival=self.policy == 'on_arrival', jpeg_decoder=decoder,
                                     lossless_width_px=self.lossless_width_px)
                       for s in self.cameras}
        self.voxels = VoxelColours(cfg.get('accumulation', 'mean'), int(cfg.get('accumulation_samples', 32)),
                                   float(cfg.get('trim_fraction', 0.25)))
        self.last: dict | None = None
        self.totals = dict(scans=0, points=0, coloured=0, no_frame=0, pending_skips=0, skipped_stable=0,
                           deferred=0, max_queue=0, prefetched=0, dropped_overflow=0, dropped_reset=0,
                           evicted=0, per_camera={})
        # The scheduler writes its counters straight into self.totals, so the pass summary below keeps
        # reporting the same fields it did when the queue lived in this class.
        self.scheduler = FrameScheduler(self.policy, stores=self.stores, cameras=self.cameras,
                                        executor=self._executor, max_frame_offset_s=cfg['max_frame_offset_s'],
                                        max_pending=self.max_pending, counters=self.totals,
                                        run_job=self._run_job)

    def close(self) -> None:
        if self._executor is not None:
            self._executor.shutdown(wait=False, cancel_futures=True)

    def add_frame(self, stream: str, entry: dict, *, jpeg: bytes | None = None, rgb: np.ndarray | None = None) -> bool:
        store = self.stores.get(stream)
        if store is None or (jpeg is None and rgb is None):
            return False
        if entry.get('camera') is not None:
            store.set_calibration(entry['camera'])
        received = store.received
        store.add(entry, jpeg=jpeg, rgb=rgb)
        if store.received > received:
            self.scheduler.prefetch(store)
        return True

    @property
    def pending_jobs(self) -> int:
        return self.scheduler.pending

    def colour_scan(self, stream: str, xyz: np.ndarray, times: np.ndarray, displacement: np.ndarray, v_est: float,
                    model_xyz: np.ndarray) -> dict:
        """Colour one accumulated scan. xyz: portal-frame returns, times: their acquisition times, displacement: cart
        displacement at each return's time, model_xyz: cart-frame voxel positions (occluders).

        Returns this call's colouring statistics: with on_demand, 'deferred' tells whether this scan was queued, and
        'coloured' / 'per_camera' cover every scan completed during the call (queued earlier scans included).
        """
        t0 = time.perf_counter()
        n = len(xyz)
        job = ColourJob(stream, xyz, times, displacement, v_est, model_xyz, float(times.mean()) if n else 0.0)
        if n:
            self.scheduler.note_scan_time(stream, job.t_ref)
        done, deferred = self.scheduler.submit(job)
        stats = FrameScheduler.merge(done)
        own = next((d for j, d in done if j is job), None)
        self.last = dict(available=True, points=n, coloured=stats['coloured'], per_camera=stats['per_camera'],
                         frame_offset_s=own['frame_offset_s'] if own else self.scheduler.offsets_of(job),
                         pending_skips=job.pending_skips, deferred=deferred, completed_scans=len(done),
                         pending_scans=self.scheduler.pending, skipped_stable=stats['skipped_stable'],
                         colour_s=time.perf_counter() - t0)
        return self.last

    def flush(self, timeout_s: float | None = None) -> int:
        """Wait for queued scans' frame decodes and colour them (end of pass). Returns the number completed; their
        statistics are kept in the pass totals (summary per_camera / coloured_points)."""
        return len(self.scheduler.drain(block=True, timeout_s=timeout_s))

    def drain(self) -> int:
        """Colour queued scans whose frames have finished decoding, without blocking (call when no new scan arrives,
        e.g. a stationary tail or an idle gateway). Returns the number completed."""
        return len(self.scheduler.drain(block=False))

    def discard_pending(self) -> int:
        """Drop queued scans without colouring them (acquisition reset / shutdown): their returns still record the
        observation range, never colour. Returns the number dropped (also counted as dropped_reset)."""
        return self.scheduler.discard_pending()

    # Stage-8 steps ----------------------------------------------------------------------------------------------

    def _stable_mask(self, keys: np.ndarray) -> np.ndarray:
        """Returns whose voxel colour is already stable (>= stable_count colour observations); none when disabled."""
        if self.stable_count <= 0:
            return np.zeros(len(keys), bool)
        return self.voxels.counts(keys) >= self.stable_count

    def _run_job(self, job: ColourJob) -> dict:
        """Project, occlusion-test, sample and select colour for one scan, then accumulate it per voxel."""
        xyz, times, displacement, v_est, n = job.xyz, job.times, job.displacement, job.v_est, len(job.xyz)
        cart = xyz.copy()
        cart[:, 0] -= displacement
        keys = voxel_keys(cart, self.voxel_m)
        stable = self._stable_mask(keys)
        active = np.flatnonzero(~stable)
        views, colours, used, offsets = [], [], [], {}
        for cam in self.cameras:
            item, img = job.items.get(cam), job.images.get(cam)
            if item is None or img is None or not len(active):
                offsets[cam] = None
                continue
            store = self.stores[cam]
            t_f = item[0]
            pts, occ = motion_compensate_to_frame(xyz[active], times[active], displacement[0], times[0], v_est, t_f,
                                                  job.model_xyz)
            view = visible_in_camera(pts, occ, store.calibration, self.proj_cfg, voxel_m=self.voxel_m)
            intr = store.calibration['intrinsics']
            col = np.zeros((len(active), 3))
            if view['visible'].any():
                idx = np.flatnonzero(view['visible'])
                col[idx] = sample_colours(img, view['u'][idx], view['v'][idx], int(intr['width']), int(intr['height']),
                                          self.sampling)
            views.append(view)
            colours.append(col)
            used.append(cam)
            offsets[cam] = t_f - job.t_ref
        rgb_a, coloured_a, chosen_a = select_colours(views, colours, self.proj_cfg['selection'], len(active))
        rgb, coloured, chosen = np.zeros((n, 3)), np.zeros(n, bool), np.full(n, -1)
        rgb[active], coloured[active], chosen[active] = rgb_a, coloured_a, chosen_a
        if not views:
            self.totals['no_frame'] += 1
        origin = self.sensor_origins.get(job.stream)
        ranges = (np.linalg.norm(xyz - origin, axis=1) if origin is not None else np.full(n, np.nan))
        self.voxels.add(keys, ranges, rgb, coloured)
        per_cam = {cam: int((chosen == i).sum()) for i, cam in enumerate(used)}
        for cam, k in per_cam.items():
            self.totals['per_camera'][cam] = self.totals['per_camera'].get(cam, 0) + k
        self.totals['scans'] += 1
        self.totals['points'] += n
        self.totals['coloured'] += int(coloured.sum())
        self.totals['pending_skips'] += job.pending_skips
        self.totals['skipped_stable'] += int(stable.sum())
        return dict(coloured=int(coloured.sum()), per_camera=per_cam, frame_offset_s=offsets,
                    skipped_stable=int(stable.sum()))

    def cloud_colours(self, keys: np.ndarray) -> dict:
        rgb, count, rng = self.voxels.lookup(keys)
        coloured = count > 0
        n = len(keys)
        return dict(rgb=rgb, count=count, range_m=rng, coloured=coloured,
                    summary=dict(available=True, voxels=n, coloured=int(coloured.sum()),
                                 coverage=float(coloured.mean()) if n else None,
                                 selection=self.proj_cfg['selection'], cameras=list(self.cameras),
                                 sampling=self.sampling, accumulation=self.voxels.accumulation,
                                 accumulation_samples=self.voxels.k if self.voxels.robust else None,
                                 trim_fraction=(self.voxels.trim_fraction
                                                if self.voxels.accumulation == 'trimmed_mean' else None),
                                 sample_width_px=self.c['sample_width_px'],
                                 lossless_sample_width_px=self.lossless_width_px,
                                 frames_decoded=sum(st.decoded for st in self.stores.values()),
                                 decode_s_total=sum(st.decode_s for st in self.stores.values()),
                                 decode_pending_skips=self.totals['pending_skips'],
                                 decode_policy=self.policy, jpeg_decoder=self.jpeg_decoder, frames_received=sum(st.received for st in self.stores.values()),
                                 deferred_scans=self.totals['deferred'], pending_scans=self.scheduler.pending,
                                 max_queued_scans=self.totals['max_queue'], frames_prefetched=self.totals['prefetched'],
                                 stable_count=self.stable_count, skipped_stable=self.totals['skipped_stable'],
                                 scans_accounted=self.totals['scans'], coloured_points=self.totals['coloured'],
                                 per_camera=dict(self.totals['per_camera']), max_pending_scans=self.max_pending,
                                 dropped_overflow=self.totals['dropped_overflow'],
                                 dropped_reset=self.totals['dropped_reset'], evicted_frames=self.totals['evicted'],
                                 decode_errors=sum(st.decode_errors for st in self.stores.values()),
                                 max_frame_offset_s=self.c['max_frame_offset_s']))
