"""Online dual-LiDAR fusion inside the gateway (fusion/online.py, unchanged algorithm).

Scans reach the worker through an unbounded queue: fusion never loses a scan to a slow browser. One fusion instance per
acquisition (a new meta starts a new one). Results and periodic cart-cloud previews go to a callback together with the
acquisition identity they were computed for, so the gateway can reject results that finish after a reset.
"""
from __future__ import annotations

import logging
import queue
import threading
import time

import numpy as np

from fusion.online import OnlineLidarFusion

from .state import downsample_stride, encode_f32

logger = logging.getLogger(__name__)
_STOP = object()


def cloud_dimensions(cloud: np.ndarray) -> dict | None:
    """Extent of the accumulated cart-frame cloud along x (length), y (width), z (height), metres."""
    if len(cloud) == 0:
        return None
    lo, hi = cloud[:, :3].min(axis=0), cloud[:, :3].max(axis=0)
    ext = hi - lo
    return dict(length_m=float(ext[0]), width_m=float(ext[1]), height_m=float(ext[2]),
                min=[float(v) for v in lo], max=[float(v) for v in hi], definition='extent of accumulated cart-frame voxels')


def cart_bbox_portal(dimensions: dict | None, displacement: float | None, *, v_est: float | None,
                     v_scan: float | None, t: float) -> dict | None:
    """Estimated cart 3D bounding box in the portal frame, derived strictly from online fusion output (never truth)."""
    if dimensions is None or displacement is None:
        return None
    lo = dimensions['min']
    hi = dimensions['max']
    dx = float(displacement)
    min_p = [float(lo[0]) + dx, float(lo[1]), float(lo[2])]
    max_p = [float(hi[0]) + dx, float(hi[1]), float(hi[2])]
    center_p = [0.5 * (min_p[i] + max_p[i]) for i in range(3)]
    return dict(frame='portal', min=min_p, max=max_p, center=center_p,
                length_m=float(dimensions['length_m']), width_m=float(dimensions['width_m']),
                height_m=float(dimensions['height_m']), v_est=v_est, v_scan=v_scan,
                t=float(t), source='fusion_estimate')


class FusionWorker:
    def __init__(self, lidar_cfg: dict, fusion_cfg: dict, portal_cfg: dict, background, *, cloud_every_scans: int,
                 cloud_max_points: int, max_background_points: int | None = None, want_removed_bg=None, on_result):
        if background is not None and max_background_points is None:
            raise ValueError('FusionWorker: max_background_points (from viewer.display.max_background_points) is required when background is enabled')
        self.lidar_cfg, self.fusion_cfg, self.portal_cfg, self.background = lidar_cfg, fusion_cfg, portal_cfg, background
        self.cloud_every, self.cloud_max, self.on_result = cloud_every_scans, cloud_max_points, on_result
        self.max_bg_points = max_background_points
        self._want_removed_bg = want_removed_bg
        self.q: queue.Queue = queue.Queue()
        self.fusion: OnlineLidarFusion | None = None
        self.acq = None
        self.processed = 0
        self.errors = 0
        self._last_dims: dict | None = None
        self._window_t_end: float | None = None
        self._window_disps: dict[str, float] = {}
        self._last_display_disp: float | None = None
        self._travel_sign: int | None = None
        self.budget_s = fusion_cfg['lidar_online']['latency_budget_s']
        self.thread = threading.Thread(target=self._run, daemon=True, name='fusion')
        self.thread.start()

    def new_epoch(self, meta: dict, acq: dict) -> None:
        self.q.put(('meta', meta, acq))

    def submit(self, scan: dict, acq: dict) -> None:
        self.q.put(('scan', scan, acq))

    def backlog(self) -> int:
        return self.q.qsize()

    def _run(self):
        while True:
            item = self.q.get()
            if item is _STOP:
                return
            kind, data, acq = item
            try:
                if kind == 'meta':
                    self.acq, self.processed, self._last_dims = acq, 0, None
                    self._window_t_end, self._window_disps = None, {}
                    self._last_display_disp, self._travel_sign = None, None
                    self.fusion = None
                    if data.get('pass_id') and data.get('devices'):
                        self.fusion = OnlineLidarFusion(data, self.lidar_cfg, self.fusion_cfg, self.portal_cfg, self.background)
                elif self.fusion is not None and acq == self.acq:
                    self._process(data, acq)
            except Exception:  # noqa: BLE001 - keep serving; the error is visible in the gateway log and health
                self.errors += 1
                logger.exception('fusion failed on %s', kind)

    def _display_displacement(self, stream: str, t_end: float, raw_disp: float | None,
                              track_t: float | None, v_est: float | None) -> float | None:
        """Display-only portal displacement projected to the common scan-window t_end and coalesced per window.

        OnlineLidarFusion evaluates track_t at each sensor's foreground mean time, which alternates by ~80 ms between
        opposite-yaw LiDARs in the same [t_start, t_end] window. Projecting to t_end and coalescing per window keeps
        the rendered cloud and bbox monotonic without altering any fusion estimate (v_est, L/W/H, M1 metrics).
        """
        if raw_disp is None:
            return None
        if track_t is not None and v_est is not None:
            s_end = float(raw_disp) + float(v_est) * (float(t_end) - float(track_t))
        else:
            s_end = float(raw_disp)
        w_key = round(float(t_end), 6)
        if self._window_t_end is None or w_key > self._window_t_end:
            self._window_t_end = w_key
            self._window_disps = {stream: s_end}
        elif w_key == self._window_t_end:
            self._window_disps[stream] = s_end
        else:
            return self._last_display_disp if self._last_display_disp is not None else s_end
        s_win = float(np.mean(list(self._window_disps.values())))
        if v_est is not None and abs(float(v_est)) > 1e-2:
            self._travel_sign = 1 if float(v_est) >= 0 else -1
        if self._last_display_disp is not None and self._travel_sign is not None:
            s_win = max(s_win, self._last_display_disp) if self._travel_sign > 0 else min(s_win, self._last_display_disp)
        self._last_display_disp = s_win
        return s_win

    def _process(self, scan: dict, acq: dict) -> None:
        r = self.fusion.process(scan)
        t_extra0 = time.perf_counter()
        self.processed += 1
        disp_display = self._display_displacement(r['stream'], r['t_end'], r.get('displacement'),
                                                  r.get('track_t'), r['v_est'])
        cloud = None
        if self.processed % self.cloud_every == 0:
            c = self.fusion.cart_cloud()
            dims = cloud_dimensions(c)
            if dims is not None:
                self._last_dims = dims
            k = downsample_stride(len(c), self.cloud_max) if len(c) else 1
            sel = c[::k]
            cloud = dict(points=int(len(c)), shown=int(len(sel)), frame='cart',
                         xyz_b64=encode_f32(sel[:, :3]) if len(sel) else '',
                         source_b64=encode_f32(sel[:, 3]) if len(sel) else '',
                         sources=list(self.fusion._source_index), dimensions=dims,
                         displacement=disp_display, t_end=r['t_end'])
        elif self._last_dims is None and r['accumulated'] > 0:
            dims = cloud_dimensions(self.fusion.cart_cloud())
            if dims is not None:
                self._last_dims = dims
        removed_bg = None
        want_bg = True if self._want_removed_bg is None else bool(self._want_removed_bg())
        if want_bg and self.background is not None and hasattr(self.fusion, 'last_removed_background'):
            try:
                bg = self.fusion.last_removed_background()
                bk = downsample_stride(len(bg), self.max_bg_points) if len(bg) else 1
                sel_bg = bg[::bk]
                removed_bg = dict(stream=r['stream'], t_end=r['t_end'], frame='portal',
                                  points=int(len(bg)), shown=int(len(sel_bg)),
                                  xyz_b64=encode_f32(sel_bg) if len(sel_bg) else '')
            except Exception:  # noqa: BLE001 - display diagnostic must never drop a fusion result
                logger.warning('removed_bg display prep failed on %s; emitting fusion result without it', r['stream'], exc_info=True)
                removed_bg = None
        bbox = cart_bbox_portal(self._last_dims, disp_display, v_est=r['v_est'], v_scan=r['v_scan'], t=r['t_end'])
        extra_s = time.perf_counter() - t_extra0
        pub_wall = scan.get('published_wall')
        latency_ms = (time.time() - pub_wall) * 1e3 if pub_wall is not None else r['latency_s'] * 1e3
        result = dict(stream=r['stream'], t_start=r['t_start'], t_end=r['t_end'], points=r['points'],
                      foreground=r['foreground'], v_scan=r['v_scan'], v_est=r['v_est'],
                      displacement=disp_display, track_displacement=r.get('displacement'), track_t=r.get('track_t'),
                      bbox_portal=bbox, alerts=[], removed_bg=removed_bg,
                      accumulated=r['accumulated'],
                      proc_ms=(r['proc_s'] + extra_s) * 1e3, latency_ms=latency_ms, budget_ms=self.budget_s * 1e3,
                      processed=self.processed, backlog=self.backlog(), background=self.background is not None)
        self.on_result(result, cloud, acq)

    def close(self):
        self.q.put(_STOP)
        self.thread.join(5.0)
