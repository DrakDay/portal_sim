"""Online dual-LiDAR fusion inside the gateway (fusion/online.py, unchanged algorithm).

Scans reach the worker through an unbounded queue: fusion never loses a scan to a slow browser. One fusion instance per
acquisition (a new meta starts a new one). Results and periodic cart-cloud previews go to a callback together with the
acquisition identity they were computed for, so the gateway can reject results that finish after a reset.
"""
from __future__ import annotations

import logging
import queue
import threading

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


class FusionWorker:
    def __init__(self, lidar_cfg: dict, fusion_cfg: dict, portal_cfg: dict, background, *, cloud_every_scans: int,
                 cloud_max_points: int, on_result):
        self.lidar_cfg, self.fusion_cfg, self.portal_cfg, self.background = lidar_cfg, fusion_cfg, portal_cfg, background
        self.cloud_every, self.cloud_max, self.on_result = cloud_every_scans, cloud_max_points, on_result
        self.q: queue.Queue = queue.Queue()
        self.fusion: OnlineLidarFusion | None = None
        self.acq = None
        self.processed = 0
        self.errors = 0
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
                    self.acq, self.processed = acq, 0
                    self.fusion = None
                    if data.get('pass_id') and data.get('devices'):
                        self.fusion = OnlineLidarFusion(data, self.lidar_cfg, self.fusion_cfg, self.portal_cfg, self.background)
                elif self.fusion is not None and acq == self.acq:
                    self._process(data, acq)
            except Exception:  # noqa: BLE001 - keep serving; the error is visible in the gateway log and health
                self.errors += 1
                logger.exception('fusion failed on %s', kind)

    def _process(self, scan: dict, acq: dict) -> None:
        r = self.fusion.process(scan)
        self.processed += 1
        result = dict(stream=r['stream'], t_start=r['t_start'], t_end=r['t_end'], points=r['points'],
                      foreground=r['foreground'], v_scan=r['v_scan'], v_est=r['v_est'], accumulated=r['accumulated'],
                      proc_ms=r['proc_s'] * 1e3, latency_ms=r['latency_s'] * 1e3, budget_ms=self.budget_s * 1e3,
                      processed=self.processed, backlog=self.backlog(), background=self.background is not None)
        cloud = None
        if self.processed % self.cloud_every == 0:
            c = self.fusion.cart_cloud()
            k = downsample_stride(len(c), self.cloud_max) if len(c) else 1
            sel = c[::k]
            cloud = dict(points=int(len(c)), shown=int(len(sel)), frame='cart',
                         xyz_b64=encode_f32(sel[:, :3]) if len(sel) else '',
                         source_b64=encode_f32(sel[:, 3]) if len(sel) else '',
                         sources=list(self.fusion._source_index), dimensions=cloud_dimensions(c), t_end=r['t_end'])
        self.on_result(result, cloud, acq)

    def close(self):
        self.q.put(_STOP)
        self.thread.join(5.0)
