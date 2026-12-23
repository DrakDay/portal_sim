"""Gateway core (pure, no sockets, no Isaac): turns live-channel messages into browser events and device health.

The same message format arrives from the simulator (live) and from a recorded pass (replay). Every event carries the
source ('live' or 'replay'), the acquisition identity (generation + epoch) and the pass ID. Samples and fusion results
carry the identity they were produced under; anything from another acquisition is rejected and counted, never shown
as current (a late epoch-1 result after a reset, a scan of a restarted simulator's earlier session). Missing data stays missing: health reports gaps,
drops, age and state, never a neighbouring sample in place of a missing one.
"""
from __future__ import annotations

import base64
import time

import numpy as np

from backend.calibration_meta import placement, vfov_bounds_deg
from portal_core.live.metrics import RateMeter, missing_periods
from portal_core.runs.view_recording import add_phase
from portal_core.sensors.payload_streams import default_streams

LIVE, REPLAY = 'live', 'replay'


def encode_f32(array: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(array, dtype='<f4').tobytes()).decode()


def encode_u8(array: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(array, dtype=np.uint8).tobytes()).decode()


def downsample_stride(n: int, max_points: int) -> int:
    return max(1, -(-n // max_points))


def scan_preview(points: np.ndarray, sensor_to_portal: np.ndarray | None, max_points: int) -> dict:
    """Display copy of one scan: ring-stratified 1:k subsampling (unbiased across all rings regardless of k) in
    the portal frame (sensor frame if no calibration), plus full-resolution statistics."""
    n = int(len(points))
    k = downsample_stride(n, max_points)
    if k > 1 and n > 0:
        # Group stably by ring before striding so power-of-2 strides never alias against ring count.
        order = np.argsort(points['ring'], kind='stable')
        sel = points[order[::k]]
    else:
        sel = points
    xyz = np.stack([sel['x'], sel['y'], sel['z']], axis=1).astype(np.float64)
    frame = 'sensor'
    if sensor_to_portal is not None:
        T = np.asarray(sensor_to_portal, float)
        xyz = xyz @ T[:3, :3].T + T[:3, 3]
        frame = 'portal'
    r = np.sqrt(points['x'].astype(float) ** 2 + points['y'] ** 2 + points['z'] ** 2) if n else np.zeros(0)
    r_sel = np.sqrt(sel['x'].astype(float) ** 2 + sel['y'] ** 2 + sel['z'] ** 2) if len(sel) else np.zeros(0)
    i_sel = sel['intensity'].astype(np.float32) if len(sel) else np.zeros(0, np.float32)
    return dict(points=n, shown=int(len(sel)), stride=k, frame=frame, xyz_b64=encode_f32(xyz),
                range_b64=encode_f32(r_sel) if len(sel) else '',
                intensity_b64=encode_f32(i_sel) if len(sel) else '',
                range_m=[float(r.min()), float(r.max())] if n else None,
                rings=int(len(np.unique(points['ring']))) if n else 0,
                intensity=[float(points['intensity'].min()), float(points['intensity'].max())] if n else None)


class DeviceHealth:
    """Per-stream counters and measured rates for the current epoch."""

    def __init__(self, stream: str, kind: str, rate_window_s: float, *, nominal_period_s: float | None = None,
                 instrument: bool = True, seq_stride: int = 1):
        """seq_stride: recorded-frame sequence step between delivered frames (thermal live preview: every n-th frame)."""
        self.stream, self.kind, self.instrument = stream, kind, instrument
        self.seq_stride = max(1, int(seq_stride))
        self.nominal_period_s = nominal_period_s
        self.rate = RateMeter(rate_window_s)
        self.received = 0
        self.missing = 0                    # gaps in the sequence (scan periods or frame numbers) on the live chain
        self.last_t: float | None = None    # sim time of the last sample
        self.last_seq: int | None = None
        self.last_wall: float | None = None
        self.latency_s: float | None = None
        self.extra: dict = {}

    def sample(self, *, sim_t: float | None, wall: float, latency_s: float | None, seq: int | None = None) -> None:
        k = self.seq_stride
        if self.kind in ('rgb', 'thermal', 'acoustic') and seq is not None and self.last_seq is None:
            self.missing += max(0, -(-seq // k) - 1)          # frames before the first delivered one
        if self.kind == 'lidar' and sim_t is not None:
            self.missing += missing_periods(self.last_t, sim_t, self.nominal_period_s or 0.0)
        if seq is not None and self.last_seq is not None and seq > self.last_seq + k:
            self.missing += (seq - self.last_seq) // k - 1
        self.received += 1
        self.last_t, self.last_wall, self.latency_s = sim_t, wall, latency_s
        if seq is not None:
            self.last_seq = seq
        self.rate.tick(wall)

    def summary(self, now: float, stale_after_s: float, sim_state: str | None = None) -> dict:
        """state: ok / stale (no new sample for stale_after_s while the source runs) / no data; when the source is not
        running, an old sample is labelled with the source state (paused, completed, idle) instead of stale."""
        age = None if self.last_wall is None else now - self.last_wall
        if self.last_wall is None:
            state = 'no data'
        elif age <= stale_after_s:
            state = 'ok'
        else:
            state = 'stale' if sim_state in (None, 'running') else sim_state
        return dict(stream=self.stream, kind=self.kind, instrument=self.instrument, state=state, received=self.received,
                    missing=self.missing, rate_hz=self.rate.rate(now), last_sim_t=self.last_t, age_s=age,
                    latency_s=self.latency_s, nominal_hz=None if not self.nominal_period_s else 1.0 / self.nominal_period_s,
                    **self.extra)


class GatewayState:
    """Routing: on_* methods return a list of (event, payload) for the browser hub."""

    def __init__(self, source: str, instruments: list[dict], *, viewer_cfg, now=time.time,
                 robot_streams: list[str] | None = None):
        """robot_streams: the payload heads to register devices for, from `payload_streams(sensors.ptz)`.
        None keeps the pair the gateway used to hard-code, so a caller that has no PTZ configuration
        (a test fixture, an old manifest replayed) behaves as before."""
        if source not in (LIVE, REPLAY):
            raise ValueError(f'unknown source {source!r}')
        self.source, self.instruments, self.cfg, self.now = source, instruments, viewer_cfg, now
        self.robot_streams = list(default_streams() if robot_streams is None else robot_streams)
        self.epoch, self.generation, self.pass_id, self.meta = None, None, None, None
        self.rejected = dict(scan=0, frame=0, audio=0, fusion=0)      # samples of an obsolete acquisition
        self.status: dict | None = None
        self.devices: dict[str, DeviceHealth] = {}
        self.fusion_last: dict | None = None
        self.fusion_cloud: dict | None = None
        self.last_frame: dict | None = None
        self.last_frames: dict[str, dict] = {}
        self._last_raw_frames: dict[str, dict] = {}
        self.last_scans: dict[str, dict] = {}
        self._last_raw_scans: dict[str, dict] = {}
        self.last_removed_bg: dict[str, dict] = {}
        self.last_acoustic: dict[str, dict] = {}            # stream -> fusion's latest sound image
        self.phases: list[dict] = []                        # when the robot changed step (view_recording.add_phase)
        self.phases_known = False                           # a replay names them all up front
        self.max_points_per_scan: int = int(viewer_cfg.browser.max_points_per_scan)
        self.sim_connected = False

    # ---- metadata --------------------------------------------------------------------------------------------------
    @property
    def acq(self) -> dict:
        return dict(generation=self.generation, epoch=self.epoch)

    def is_current(self, acq: dict | None) -> bool:
        return self.meta is not None and acq == self.acq

    def _new_epoch(self, meta: dict, acq: dict) -> None:
        self.meta, self.pass_id = meta, meta.get('pass_id')
        self.generation, self.epoch = acq.get('generation'), acq.get('epoch')
        self.devices, self.last_scans, self._last_raw_scans, self.last_removed_bg = {}, {}, {}, {}
        self.fusion_last = self.fusion_cloud = self.last_frame = None
        self.last_frames, self._last_raw_frames, self.last_acoustic = {}, {}, {}
        self.phases, self.phases_known = list(meta.get('phases') or []), meta.get('phases') is not None
        w = self.cfg.rate_window_s
        for stream, dev in sorted((meta.get('devices') or {}).items()):
            period = dev.get('scan_period_ns')
            if dev.get('kind') == 'rgb':
                period = 1e9 / dev['profile']['fps']
            if dev.get('kind') == 'acoustic':
                period = 1e9 * dev['effective']['block_s']
            stride = 1
            if dev.get('kind') == 'thermal':
                eff = dev.get('effective') or {}
                sinfo = (meta.get('streams') or {}).get(stream) or {}
                fps = sinfo.get('preview_hz') or sinfo.get('frames_per_sim_s') or eff.get('fps')
                if fps:
                    period = 1e9 / float(fps)
                    if sinfo.get('preview_hz') and eff.get('fps'):     # delivered preview: every n-th recorded seq
                        stride = max(1, round(float(eff['fps']) / float(sinfo['preview_hz'])))
            self.devices[stream] = DeviceHealth(stream, dev.get('kind', 'unknown'), w, seq_stride=stride,
                                                nominal_period_s=period * 1e-9 if period else None)
        pres = (meta.get('streams') or {}).get('presentation')
        if pres is not None:
            rate = pres.get('frames_per_sim_s')
            self.devices['presentation'] = DeviceHealth('presentation', 'presentation', w, instrument=False,
                                                        nominal_period_s=1.0 / rate if rate else None)
        # The inspection robot's payload cameras. Registered from `self.robot_streams` and not from meta, because
        # they are not instruments and meta has no stream of theirs. They have no nominal rate, so a gap between
        # dispatches is not a dropped frame.
        for stream in self.robot_streams:
            self.devices.setdefault(stream, DeviceHealth(stream, 'robot', w, instrument=False))

    def envelope(self) -> dict:
        return dict(source=self.source, generation=self.generation, epoch=self.epoch, pass_id=self.pass_id)

    def on_meta(self, meta: dict, acq: dict) -> list:
        self._new_epoch(meta, acq)
        return [('meta', dict(self.envelope(), streams=meta.get('streams'), devices=self._device_meta(),
                              time_base=meta.get('time_base'), phases=self.phases))]

    def _device_meta(self) -> dict:
        out = {}
        calibs = self.meta.get('calibration') or {}
        for stream, dev in (self.meta.get('devices') or {}).items():
            hw = dev.get('hardware') or {}
            cal = calibs.get(stream) or {}
            origin, rpy_deg = placement(cal)
            out[stream] = dict(kind=dev.get('kind'), frame_id=cal.get('frame_id'),
                               model=dev.get('model'), profile=dev.get('profile'),
                               effective=dev.get('effective'), synthesis=dev.get('synthesis'),
                               intrinsics=cal.get('intrinsics'), pose=cal.get('pose'),
                               origin=origin, rpy_deg=rpy_deg, vfov_bounds_deg=vfov_bounds_deg(dev),
                               native_channels=dev.get('native_channels'), scan_period_ns=dev.get('scan_period_ns'),
                               revision=hw.get('revision'), channels=hw.get('channels'), rotation_hz=hw.get('rotation_hz'),
                               horizontal_resolution=hw.get('horizontal_resolution'), min_range_m=hw.get('min_range_m'))
        return out

    # ---- samples ---------------------------------------------------------------------------------------------------
    def _build_scan_payload(self, stream: str, raw: dict) -> dict:
        entry = raw['entry']
        preview = scan_preview(raw['points'], raw['calib'], self.max_points_per_scan)
        return dict(self.envelope(), stream=stream, t_start=entry['t_start'], t_end=entry['t_end'],
                    published_wall=raw['published_wall'], received_wall=raw['received_wall'], **preview)

    def _build_frame_payload(self, raw: dict) -> dict:
        return dict(self.envelope(), **raw['entry'], received_wall=raw['received_wall'],
                    jpeg_b64=base64.b64encode(raw['jpeg']).decode())

    def latest_scan_payload(self, stream: str) -> dict | None:
        cached = self.last_scans.get(stream)
        if cached is not None:
            return cached
        raw = self._last_raw_scans.get(stream)
        if raw is None:
            return None
        payload = self._build_scan_payload(stream, raw)
        self.last_scans[stream] = payload
        return payload

    def latest_frame_payload(self, stream: str) -> dict | None:
        cached = self.last_frames.get(stream)
        if cached is not None:
            return cached
        raw = self._last_raw_frames.get(stream)
        if raw is None:
            return None
        payload = self._build_frame_payload(raw)
        self.last_frames[stream] = payload
        if stream == 'presentation':
            self.last_frame = payload
        return payload

    def on_scan(self, scan: dict, *, include_preview: bool = True) -> list:
        if not self.is_current(scan.get('acq')):
            self.rejected['scan'] += 1
            return []
        stream, entry, pts = scan['stream'], scan['entry'], scan['points']
        dev = self.devices.get(stream)
        if dev is None:                                  # stream not announced by the current meta
            return []
        latency = scan['received_wall'] - scan['published_wall'] if scan.get('published_wall') else None
        dev.sample(sim_t=entry['t_start'], wall=scan['received_wall'], latency_s=latency)
        dev.extra['points'] = int(len(pts))
        calib = (self.meta.get('calibration') or {}).get(stream, {}).get('sensor_to_portal')
        raw = dict(entry=entry, points=pts, calib=calib,
                   published_wall=scan.get('published_wall'),
                   received_wall=scan['received_wall'])
        self._last_raw_scans[stream] = raw
        self.last_scans.pop(stream, None)
        if not include_preview:
            return []
        payload = self._build_scan_payload(stream, raw)
        self.last_scans[stream] = payload
        return [('scan', payload)]

    def set_max_points_per_scan(self, max_points: int) -> list:
        """Update display-only scan point budget and re-decimate cached latest scans (never alters fusion)."""
        self.max_points_per_scan = int(max_points)
        events = []
        for stream, raw in sorted(self._last_raw_scans.items()):
            payload = self._build_scan_payload(stream, raw)
            self.last_scans[stream] = payload
            events.append(('scan', payload))
        return events

    def on_frame(self, frame: dict, *, include_jpeg: bool = True) -> list:
        entry = frame['entry']
        if not self.is_current(frame.get('acq')):        # a late frame of an earlier acquisition is not current
            self.rejected['frame'] += 1
            return []
        stream = entry.get('stream', 'presentation')  # V1 presentation entries have no stream field
        dev = self.devices.get(stream)
        if dev is None:
            return []
        # A thermal frame published between previews carries temperatures for fusion and no picture
        # (entry['preview'] is False). It is not a delivery to the VIEWER, so it does not count towards
        # the displayed rate and is never broadcast; counting it would make the health panel claim a
        # preview rate twice what the browser actually receives.
        if entry.get('preview') is False:
            return []
        rendered_wall = entry.get('rendered_wall')
        latency = (frame['received_wall'] - rendered_wall) if rendered_wall is not None else None
        dev.sample(sim_t=entry.get('sim_t'), wall=frame['received_wall'],
                   latency_s=latency, seq=entry.get('seq'))
        raw = dict(entry=entry, jpeg=frame['jpeg'], received_wall=frame['received_wall'])
        self._last_raw_frames[stream] = raw
        self.last_frames.pop(stream, None)
        if stream == 'presentation':
            self.last_frame = None
        if not include_jpeg:
            return []
        payload = self._build_frame_payload(raw)
        self.last_frames[stream] = payload
        if stream == 'presentation':
            self.last_frame = payload
        return [('frame', payload)]

    def on_audio(self, block: dict) -> list:
        """One acoustic block: device health. The waveform is for fusion; browsers never receive it."""
        if not self.is_current(block.get('acq')):
            self.rejected['audio'] += 1
            return []
        dev, entry = self.devices.get(block['stream']), block['entry']
        if dev is not None:
            latency = block['received_wall'] - block['published_wall'] if block.get('published_wall') else None
            dev.sample(sim_t=entry['t_end'], wall=block['received_wall'], latency_s=latency, seq=entry['seq'])
        return []

    def on_status(self, status: dict) -> list:
        self.status = dict(status)
        if not self.phases_known:
            self.phases = add_phase(self.phases, status.get('sim_t'), status.get('mission'))
        return [('status', dict(self.envelope(), **status, sim_connected=self.sim_connected, phases=self.phases))]

    def on_fusion(self, result: dict, cloud: dict | None, acq: dict | None) -> list:
        if not self.is_current(acq):                     # computed for an earlier acquisition
            self.rejected['fusion'] += 1
            return []
        events = []
        if result is not None:                           # None: cloud-only update (e.g. colour completed after the pass)
            for stream, image in (result.pop('acoustic_images', None) or {}).items():
                self.last_acoustic[stream] = dict(self.envelope(), stream=stream, **image)
                events.append(('acoustic', self.last_acoustic[stream]))
            self.fusion_last = dict(self.envelope(), **result)
            rbg = result.get('removed_bg')
            if rbg is not None and rbg.get('stream'):
                self.last_removed_bg[rbg['stream']] = rbg
            events.append(('fusion', self.fusion_last))
        if cloud is not None:
            self.fusion_cloud = dict(self.envelope(), **cloud)
            events.append(('fusion_cloud', self.fusion_cloud))
        return events

    def on_connection(self, connected: bool, reason: str | None = None) -> list:
        self.sim_connected = connected
        return [('connection', dict(self.envelope(), sim_connected=connected, reason=reason))]

    # ---- health / snapshot -----------------------------------------------------------------------------------------
    def health(self) -> dict:
        now = self.now()
        sim_state = (self.status or {}).get('state')
        out = {s: d.summary(now, self.cfg.stale_after_s, sim_state) for s, d in self.devices.items()}
        # Configured instruments that are not on the live channel are shown as missing, never filled in.
        for inst in self.instruments:
            if inst['id'] not in out:
                out[inst['id']] = dict(stream=inst['id'], kind=inst['type'], instrument=True, state='not captured',
                                       received=0, missing=None, rate_hz=None, last_sim_t=None, age_s=None,
                                       latency_s=None, nominal_hz=None,
                                       reason='not on the live channel (switched off, or not recorded)')
        if 'presentation' not in out:
            out['presentation'] = dict(stream='presentation', kind='presentation', instrument=False, state='not captured',
                                       received=0, missing=None, rate_hz=None, last_sim_t=None, age_s=None, latency_s=None,
                                       nominal_hz=None, reason='this source carries no presentation frames'
                                       if self.source == REPLAY else 'no presentation stream announced yet')
        return dict(self.envelope(), devices=out, wall=now)

    def snapshot(self) -> dict:
        """Everything a (re)connecting browser needs to show the current state at once."""
        frames = {s: p for s in sorted(set(self.last_frames) | set(self._last_raw_frames))
                  if (p := self.latest_frame_payload(s)) is not None}
        scans = {s: p for s in sorted(set(self.last_scans) | set(self._last_raw_scans))
                 if (p := self.latest_scan_payload(s)) is not None}
        return dict(self.envelope(), sim_connected=self.sim_connected, status=self.status,
                    meta=None if self.meta is None else dict(streams=self.meta.get('streams'), devices=self._device_meta(),
                                                             time_base=self.meta.get('time_base')),
                    phases=self.phases, health=self.health(), fusion=self.fusion_last, fusion_cloud=self.fusion_cloud,
                    frame=frames.get('presentation', self.last_frame), frames=frames, scans=scans,
                    removed_bg=self.last_removed_bg, acoustic=self.last_acoustic,
                    display_options=dict(max_points_per_scan=self.max_points_per_scan))
