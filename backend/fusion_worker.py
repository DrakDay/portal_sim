"""Online dual-LiDAR fusion worker inside the gateway (relays fusion/online.py outputs only).

Scans reach the worker through an unbounded queue: fusion never loses a scan to a slow browser. One fusion instance per
acquisition (a new meta starts a new one). All fusion quantities (v_est, robust L/W/H dimensions, portal bbox, and
window-aligned displacement, per-voxel RGB colour, observed flag and colour coverage) are computed inside fusion/; this
module only hands current-acquisition RGB frames to fusion in arrival order (same queue as the scans) and relays results
and downsampled display clouds together with the acquisition identity so the gateway can reject results that finish
after a reset.
"""
from __future__ import annotations

import logging
import queue
import threading
import time

import numpy as np

from fusion.online import OnlineLidarFusion
from portal_core import profiling
from portal_core.sensors.thermal import encode_thermal_layer

from backend.state import downsample_stride, encode_f32, encode_u8

logger = logging.getLogger(__name__)
_STOP = object()


class FusionWorker:
    def __init__(self, lidar_cfg: dict, fusion_cfg: dict, portal_cfg: dict, background, *, cloud_every_scans: int,
                 cloud_max_points: int, cloud_max_hz: float | None = None, max_background_points: int | None = None,
                 want_removed_bg=None, on_result, clock=time.monotonic, compute_device: str | None = None):
        if background is not None and max_background_points is None:
            raise ValueError('FusionWorker: max_background_points (from viewer.display.max_background_points) is required when background is enabled')
        self.lidar_cfg, self.fusion_cfg, self.portal_cfg, self.background = lidar_cfg, fusion_cfg, portal_cfg, background
        self.cloud_every, self.cloud_max, self.on_result = cloud_every_scans, cloud_max_points, on_result
        self._cloud_min_interval_s = (1.0 / float(cloud_max_hz)) if (cloud_max_hz is not None and cloud_max_hz > 0) else 0.0
        self._last_cloud_wall: float | None = None
        self._clock = clock
        self.max_bg_points = max_background_points
        self.compute_device = compute_device
        self._want_removed_bg = want_removed_bg
        self.q: queue.Queue = queue.Queue()
        self.fusion: OnlineLidarFusion | None = None
        self.acq = None
        self.processed = 0
        self.errors = 0
        self.budget_s = fusion_cfg['lidar_online']['latency_budget_s']
        # Deferred RGB colour (fusion decode_policy on_demand) can finish after the last scan of a pass: while fusion
        # reports pending colour work and no message arrives, poll at this interval and publish the completed cloud.
        self.pending_poll_s = (fusion_cfg.get('rgb_colour') or {}).get('pending_poll_s')
        # The same for scans waiting for a late thermal frame (fusion/thermal/mapping.py).
        self.thermal_poll_s = (fusion_cfg.get('thermal') or {}).get('pending_poll_s')
        self.colour_dropped = 0                       # pending colour scans dropped at reset/shutdown (never re-used)
        self.previews_dropped = 0                     # viewer-only frames (recorded: False) kept out of fusion
        self.late_clouds = 0                          # cloud-only updates published after deferred colour completed
        self._last_r: dict | None = None
        self._last_out: dict | None = None            # the last result published, re-sent when late evidence changes it
        self._images_seen: dict[str, float] = {}      # acoustic stream -> end time of the last sound image relayed
        self.thread = threading.Thread(target=self._run, daemon=True, name='fusion')
        self.thread.start()

    def new_epoch(self, meta: dict, acq: dict) -> None:
        self.q.put(('meta', meta, acq, profiling.get().now_ns()))

    def submit(self, scan: dict, acq: dict) -> None:
        self.q.put(('scan', scan, acq, profiling.get().now_ns()))

    def submit_frame(self, frame: dict, acq: dict) -> None:
        """Instrument RGB frame of the current acquisition (entry with sim_t and recorded camera, JPEG bytes).

        A frame marked `recorded: False` is DROPPED here, not queued. Those are the viewer-only previews
        the gantry cameras keep streaming while the recording is sealed or the cart is outside its window
        ([USER 2026-12-20], sim/acquisition/rgb.py `_publish_live`): no PNG exists beside them, no
        manifest accounts for them, and they carry no acquisition sequence number. Letting one through
        would have fusion decode it and colour cart voxels from a frame that is not a sample -- during a
        dispatch, from a camera pointed at a cart that is no longer there. Dropped at the door rather
        than inside `_run`, so it costs neither a queue slot nor a JPEG decode. The thermal path removes
        its `radiometric` grid for the same reason (sim/acquisition/thermal.py `_publish_live`).
        """
        if frame.get('entry', {}).get('recorded') is False:
            self.previews_dropped += 1
            return
        self.q.put(('frame', frame, acq, profiling.get().now_ns()))

    def submit_audio(self, block: dict, acq: dict) -> None:
        """One block of an acoustic array of the current acquisition (stream, entry, samples)."""
        self.q.put(('audio', block, acq, profiling.get().now_ns()))

    def backlog(self) -> int:
        return self.q.qsize()

    def _pending_colour(self) -> int:
        return int(getattr(self.fusion, 'pending_colour', 0) or 0) if self.fusion is not None else 0

    def _poll_s(self) -> float | None:
        """How long to wait for a message before completing deferred work; None = nothing is pending."""
        waits = [self.pending_poll_s if self._pending_colour() else None,
                 self.thermal_poll_s if getattr(self.fusion, 'pending_thermal', 0) or self._evidence_changed() else None]
        return min((w for w in waits if w), default=None)

    def _evidence_changed(self) -> bool:
        """Whether the thermal or acoustic counts differ from those last published. A frame can end a wait without
        mapping anything (the camera has passed the scan), and the inspection must hear of that too."""
        if self._last_out is None:
            return False
        for method, key, fields in (('thermal_alignment', 'thermal_alignment', ('with_frame', 'waiting')),
                                    ('acoustic_coverage', 'acoustic_coverage', ('waiting',))):
            if hasattr(self.fusion, method):
                now, sent = ({s: [c[f] for f in fields] for s, c in (counts or {}).items()}
                             for counts in (getattr(self.fusion, method)(), self._last_out.get(key)))
                if now != sent:
                    return True
        return False

    def _run(self):
        while True:
            try:
                item = self.q.get(timeout=self._poll_s())
            except queue.Empty:
                self._idle()
                continue
            if item is _STOP:
                return
            kind, data, acq, t_submit = item
            prof = profiling.get()
            if prof.enabled:
                prof.interval(f'fusion.queue_wait.{kind}', t_submit, cat='fusion')
                prof.counter('fusion.backlog', dict(items=self.q.qsize()), cat='fusion')
            try:
                if kind == 'meta':
                    with prof.span('fusion.new_epoch', cat='fusion'):
                        self._close_fusion()                  # pending colour of the old acquisition is dropped, counted
                        self.acq, self.processed, self._last_r, self._last_cloud_wall = acq, 0, None, None
                        self._last_out, self._images_seen = None, {}
                        if data.get('pass_id') and data.get('devices'):
                            self.fusion = OnlineLidarFusion(data, self.lidar_cfg, self.fusion_cfg, self.portal_cfg,
                                                            self.background, compute_device=self.compute_device)
                elif kind == 'frame':
                    if self.fusion is not None and acq == self.acq and hasattr(self.fusion, 'add_frame'):
                        try:
                            with prof.span('fusion.add_frame', cat='fusion', stream=data['entry']['stream']):
                                self.fusion.add_frame(data['entry']['stream'], data['entry'], jpeg=data.get('jpeg'))
                        except Exception:  # noqa: BLE001 - bad RGB frame must not disrupt scan processing
                            logger.warning('fusion add_frame failed; ignoring frame', exc_info=True)
                elif kind == 'audio':
                    if self.fusion is not None and acq == self.acq and hasattr(self.fusion, 'add_audio'):
                        with prof.span('fusion.add_audio', cat='fusion', stream=data['stream']):
                            self.fusion.add_audio(data['stream'], data['entry'], data['samples'])
                elif self.fusion is not None and acq == self.acq:
                    self._process(data, acq)
            except Exception:  # noqa: BLE001 - keep serving; the error is visible in the gateway log and health
                self.errors += 1
                logger.exception('fusion failed on %s', kind)

    def _idle(self) -> None:
        """No message while work is pending: complete it and publish what changed for this acquisition.

        Late heat or sound can change the alert, so the last result is sent again with its new conclusion: the
        inspection waits for it (backend/inspection_host.py). Late colour changes the cloud alone.
        """
        try:
            if self.fusion is None or self._last_r is None:
                return
            mapped = self.fusion.drain_thermal() if getattr(self.fusion, 'pending_thermal', 0) else 0
            result = None
            if mapped or self._evidence_changed():
                result = self._last_out = dict(self._last_out, **self.fusion.late_update(self._last_r['t_end']))
            coloured = self.fusion.drain_colour() if self._pending_colour() else 0
            if not (mapped or coloured):
                if result is not None:
                    self.on_result(dict(result), None, self.acq)
                return
            with profiling.get().span('fusion.cloud', cat='fusion', idle=True):
                cloud, _ = self._cloud(self._last_r)
            self.late_clouds += 1
            self.on_result(None if result is None else dict(result), cloud, self.acq)
        except Exception:  # noqa: BLE001 - keep serving
            self.errors += 1
            logger.exception('completing deferred fusion work failed')

    def _cloud(self, r: dict) -> tuple[dict, dict | None]:
        """Display cloud from fusion outputs (relay only) and the refreshed portal bbox."""
        bbox = r.get('bbox_portal')
        colour = None
        colour_unavailable_reason = None
        if hasattr(self.fusion, 'coloured_cart_cloud'):
            try:
                c, colour = self.fusion.coloured_cart_cloud()
            except Exception as exc:  # noqa: BLE001 - colour failure must never drop geometry cloud
                logger.warning('coloured_cart_cloud failed; emitting geometry cloud without colour', exc_info=True)
                c = self.fusion.cart_cloud()
                colour = None
                colour_unavailable_reason = f'{type(exc).__name__}: {exc}'
        else:
            c = self.fusion.cart_cloud()
        dims = self.fusion.cart_dimensions(c) if hasattr(self.fusion, 'cart_dimensions') else None
        if hasattr(self.fusion, 'cart_bbox_portal'):
            bbox = self.fusion.cart_bbox_portal(t=r['t_end'], v_scan=r['v_scan'])
        k = downsample_stride(len(c), self.cloud_max) if len(c) else 1
        sel = c[::k]
        cloud = dict(points=int(len(c)), shown=int(len(sel)), frame='cart',
                     xyz_b64=encode_f32(sel[:, :3]) if len(sel) else '',
                     source_b64=encode_f32(sel[:, 3]) if len(sel) else '',
                     sources=self.fusion.source_names, dimensions=dims,
                     displacement=r.get('displacement'), t_end=r['t_end'])
        if colour is not None:                        # relay fusion's per-voxel colour; nothing computed here
            try:
                cloud.update(rgb_b64=encode_u8(colour['rgb'][::k]) if len(sel) else '',
                             coloured_b64=encode_u8(colour['coloured'][::k]) if len(sel) else '',
                             range_b64=encode_f32(colour['range_m'][::k]) if len(sel) else '',
                             colour=colour['summary'])
            except Exception as exc:  # noqa: BLE001 - colour relay error must never drop geometry cloud
                logger.warning('fusion cloud colour relay failed; emitting geometry cloud without colour', exc_info=True)
                colour_unavailable_reason = f'{type(exc).__name__}: {exc}'
        if colour_unavailable_reason is not None:
            cloud['colour'] = dict(available=False, error=colour_unavailable_reason)
        if hasattr(self.fusion, 'thermal_cart_cloud') and getattr(self.fusion, 'thermal_cameras', None):
            cloud['thermal'] = self._thermal_layer(c, k)
        return cloud, bbox

    def _thermal_layer(self, c, k: int) -> dict | None:
        """Fusion's contract thermal layer for the displayed points (relay only: the same stride as the cloud)."""
        try:
            rows, thermal = self.fusion.thermal_cart_cloud()
            if thermal is None:
                return None
            if len(rows) != len(c) or not np.array_equal(rows[:, :3], c[:, :3]):
                raise ValueError('thermal cloud rows differ from the displayed cart cloud')
            # Fusion's own per-voxel arrays, strided and re-encoded for the display cloud. Until Commit
            # 4.1 (2026-12-20) this decoded `thermal['layer']` -- base64 that fusion had just encoded
            # from these very arrays -- to get back what the result already carries beside it. Same
            # numbers, same contract keys, one encode instead of an encode, a decode and an encode.
            src = thermal['layer']
            out = encode_thermal_layer(thermal['temperature'][::k], thermal['p90'][::k],
                                       thermal['observed'][::k], thermal['observations'][::k],
                                       range_c=src['range_c'], hotspots=src['hotspots'], streams=src['streams'])
            # Forward fusion's own thermal summary (frames received/decoded, scans mapped, coverage,
            # per-camera points, decode errors). Without it a live run that maps no thermal data looks
            # exactly like one with nothing hot in front of it, and the difference cannot be told from
            # the browser or an API snapshot -- which is what made the 2026-12-18 live/replay
            # discrepancy undiagnosable. Diagnostics only; the layer itself is unchanged.
            summary = thermal.get('summary')
            if summary is not None:
                out['summary'] = summary
            return out
        except Exception as exc:  # noqa: BLE001 - thermal relay error must never drop the geometry cloud
            logger.warning('fusion thermal layer relay failed; cloud without thermal', exc_info=True)
            return dict(available=False, error=f'{type(exc).__name__}: {exc}')

    def _process(self, scan: dict, acq: dict) -> None:
        prof = profiling.get()
        with prof.span('fusion.process', cat='fusion', stream=scan.get('stream')) as span:
            r = self.fusion.process(scan)
            span.set(points=r.get('points'), foreground=r.get('foreground'))
        self._last_r = r
        t_extra0 = time.perf_counter()
        self.processed += 1
        cloud = None
        bbox = r.get('bbox_portal')
        now_mono = self._clock()
        due_cloud = (self.processed % self.cloud_every == 0) and (
            self._cloud_min_interval_s <= 0.0
            or self._last_cloud_wall is None
            or (now_mono - self._last_cloud_wall) >= self._cloud_min_interval_s
        )
        if due_cloud:
            self._last_cloud_wall = now_mono
            with prof.span('fusion.cloud', cat='fusion'):
                cloud, bbox = self._cloud(r)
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
        extra_s = time.perf_counter() - t_extra0
        pub_wall = scan.get('published_wall')
        latency_ms = (time.time() - pub_wall) * 1e3 if pub_wall is not None else r['latency_s'] * 1e3
        result = dict(stream=r['stream'], t_start=r['t_start'], t_end=r['t_end'], points=r['points'],
                      foreground=r['foreground'], v_scan=r['v_scan'], v_est=r['v_est'],
                      displacement=r.get('displacement'), track_displacement=r.get('track_displacement'),
                      track_t=r.get('track_t'), bbox_portal=bbox, alert=r.get('alert'),
                      # The alert's sidecar (measured value, threshold, interval, abstentions): fusion's own
                      # output, relayed so the inspection's findings can say how hot and since when.
                      alert_diagnostics=r.get('alert_diagnostics'),
                      # Per thermal camera, scans with and without a frame: the inspection states what is missing.
                      thermal_alignment=r.get('thermal_alignment'), evidence_t=r.get('evidence_t'),
                      # Sound per axle end, and per array what was and was not measured.
                      acoustic_levels=r.get('acoustic_levels'), acoustic_coverage=r.get('acoustic_coverage'),
                      removed_bg=removed_bg,
                      accumulated=r['accumulated'], colour=r.get('colour'),
                      proc_ms=(r['proc_s'] + extra_s) * 1e3, latency_ms=latency_ms, budget_ms=self.budget_s * 1e3,
                      processed=self.processed, backlog=self.backlog(), background=self.background is not None)
        if 'thermal_hotspots' in r:
            result['thermal_hotspots'] = r['thermal_hotspots']
        # Every object the scan was segmented into, the cart included (`is_cart` marks it). The
        # single-object fields above still describe the cart alone, so nothing that reads them changes;
        # this is what lets the viewer show that a robot walking through the corridor was told apart
        # from the cart rather than fused into it. Geometry only -- small enough to send per scan.
        if r.get('tracks'):
            result['tracks'] = [dict(t) for t in r['tracks']]
        self._last_out = dict(result, removed_bg=None)
        if hasattr(self.fusion, 'acoustic_images'):
            try:
                images = self.fusion.acoustic_images(self._images_seen)
                self._images_seen.update({s: im['t_end'] for s, im in images.items()})
                result['acoustic_images'] = images       # popped by GatewayState.on_fusion: an event of its own
            except Exception:  # noqa: BLE001 - a picture must never drop a fusion result
                logger.warning('sound image failed; emitting the fusion result without it', exc_info=True)
        if prof.enabled and pub_wall is not None:
            prof.latency_since_wall('scan.publish_to_fusion_result', pub_wall)
            result['_origin_wall'] = pub_wall            # popped by Gateway._on_fusion (end-to-end delay to the browser)
            result['_received_wall'] = scan.get('received_wall')
        self.on_result(result, cloud, acq)

    def close(self):
        self.q.put(_STOP)
        self.thread.join(5.0)
        self._close_fusion()

    def _close_fusion(self) -> None:
        fusion, self.fusion = self.fusion, None
        discard = getattr(fusion, 'discard_colour', None)
        if discard is not None:
            try:
                dropped = discard()
            except Exception:  # noqa: BLE001 - shutdown must proceed
                dropped = 0
                logger.warning('discarding pending colour work failed', exc_info=True)
            if dropped:
                self.colour_dropped += dropped
                logger.info('acquisition ended with %d scan(s) still waiting for RGB decodes; dropped (not coloured)',
                            dropped)
        close = getattr(fusion, 'close', None)
        if close is not None:
            close()
