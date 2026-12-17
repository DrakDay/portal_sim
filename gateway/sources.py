"""Message sources for the gateway: the live simulator, or a recorded pass replayed in the same message format.

Both call on_message(msg) with dicts shaped like portal_core.live.LiveSource.iter_messages() and expose
control(cmd, args) -> ack. The live source forwards control to the simulator and returns the simulator's own ack (the
state change has happened). The replay source applies the same state machine to its own cursor.
"""
from __future__ import annotations

import logging
import socket
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor

from portal_core import Run, profiling
from portal_core.live import LiveSource, acquisition
from portal_core.live.control import (IDLE, PASS_COMPLETE, REPLAY_COMMANDS, RUNNING, CommandRejected, ControlClient,
                                      Pacer, ack, next_state)
from portal_core.live.metrics import RtfMeter
from portal_core.sensors.thermal import live_frame, preview_every, preview_hz

logger = logging.getLogger(__name__)


class LiveLink:
    """Subscribes to the simulator's live channel and reconnects whenever the simulator restarts."""

    def __init__(self, live_cfg, on_message, on_connection, *, ack_timeout_s: float):
        self.cfg, self.on_message, self.on_connection = live_cfg, on_message, on_connection
        self.ack_timeout_s = ack_timeout_s
        self.control_client = ControlClient(live_cfg.host, live_cfg.control_port, connect_timeout_s=live_cfg.connect_attempt_timeout_s)
        self.stopped = False
        self._src: LiveSource | None = None
        self.thread = threading.Thread(target=self._run, daemon=True, name='live-link')

    def start(self):
        self.thread.start()

    def _run(self):
        while not self.stopped:
            try:
                src = LiveSource(self.cfg.host, self.cfg.port, connect_timeout_s=self.cfg.connect_timeout_s, settings=self.cfg)
            except OSError as exc:
                if self.stopped:
                    return
                self.on_connection(False, f'simulator live channel unavailable: {exc}')
                time.sleep(self.cfg.connect_poll_s)
                continue
            if self.stopped:
                src.sock.close()
                return
            self._src = src
            self.on_connection(True, None)
            self.on_message(dict(type='meta', meta=src.manifest, epoch=src.epoch, generation=src.generation,
                                 acq=acquisition(src.generation, src.epoch), received_wall=time.time()))
            reason = 'simulator closed the live channel'
            try:
                for msg in src.iter_messages():
                    self.on_message(msg)
            except (OSError, ValueError) as exc:
                reason = f'live channel error: {exc}'
            self.on_connection(False, reason)

    def control(self, cmd: str, args: dict, request_id: str) -> dict:
        if cmd in REPLAY_COMMANDS:                     # never forwarded: the simulator cannot jump in time
            return dict(type='ack', id=request_id, cmd=cmd, ok=False, state=None, epoch=None, pass_id=None,
                        error=f'{cmd} is only available when replaying a recorded pass', applied={})
        return self.control_client.request(cmd, args, timeout_s=self.ack_timeout_s, request_id=request_id)

    def close(self):
        self.stopped = True
        self.control_client.close()
        src = self._src
        if src is not None:                            # unblock the reader thread of the live channel
            try:
                src.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


class ReplaySource:
    """Replays runs/<pass_id>/ scans at a requested rate (sim s per wall s; None = as fast as possible).

    Controls: start (from the beginning), pause, resume, reset (back to the beginning, new epoch), speed, seek. 'view'
    is rejected: the recorded pass has no presentation frames (M1 recordings), and replay never renders new ones.
    seek {t}: a new epoch that re-delivers every recorded item with time <= t as fast as possible (fusion is incremental,
    so its state at t can only be rebuilt from the start of the pass), then holds paused; resume continues paced.

    Every emission (meta, status, scan) happens while holding self.lock, the lock control() takes: a command is
    acknowledged only after any scan already being delivered has been delivered, and no scan of an earlier epoch is
    delivered after a reset or pause is acknowledged. Scans carry the acquisition identity they were read under.
    """

    def __init__(self, run: Run, on_message, *, rate: float | None, status_hz: float, rtf_window_s: float,
                 thermal_palettes: dict | None = None, prepare_threads: int = 1, lookahead_items: int = 1):
        """thermal_palettes: sensors.thermal.palettes, used when the recording's device profile predates them.
        prepare_threads / lookahead_items (viewer.replay): recorded items are loaded and encoded ahead of delivery on
        worker threads; delivery order, content and acquisition identity are unchanged."""
        self.run, self.on_message = run, on_message
        self._pool = ThreadPoolExecutor(max_workers=int(prepare_threads), thread_name_prefix='replay-prepare')
        self._lookahead = max(1, int(lookahead_items))
        self._prepared: dict[int, object] = {}             # item index -> Future of its prepared data (one epoch)
        self._prepared_epoch: int | None = None
        self.status_period = 1.0 / status_hz
        self.pacer = Pacer(rate)
        self.rtf = RtfMeter(rtf_window_s)
        self.state, self.epoch = IDLE, 0
        self.generation = uuid.uuid4().hex[:12]              # this replay session (acquisition identity)
        self.items = sorted((e['t_end'], s, e) for s in run.lidar_streams for e in run.scans(s))
        self.items += [(e['sim_t'], s, e) for s in run.rgb_streams for e in run.frames(s)]
        # Thermal (M3): published like the live channel (contract "Live (D6)"): every preview_every-th recorded frame,
        # iron JPEG + radiometric grid, preview settings from the recorded device profile.
        self.thermal_preview = {}
        for s in run.thermal_streams:
            prof = run.manifest['devices'][s]['profile']
            pv = prof['preview']
            every = preview_every(prof['fps'], pv['rate_hz'])
            stops = (prof.get('palettes') or thermal_palettes or {}).get(pv['palette'])
            if stops is None:
                raise ValueError(f"{s}: palette {pv['palette']!r} not in the recorded profile or sensors.thermal.palettes")
            self.thermal_preview[s] = (pv, stops)
            self.items += [(e['sim_t'], s, e) for e in run.frames(s) if int(e['seq']) % every == 0]
        self.items.sort(key=lambda item: (item[0], item[1]))
        self.cursor = 0
        self.sim_t: float | None = None
        self.seek_to: float | None = None                   # pending seek target (pass time); None = not seeking
        self.lock = threading.Condition()
        self.stopped = False
        self.thread = threading.Thread(target=self._run, daemon=True, name='replay')

    def start(self):
        with self.lock:
            self._emit_meta()
        self.thread.start()

    def _emit_meta(self):
        meta = dict(self.run.manifest)
        streams = dict(meta.get('streams') or {})
        for s in self.thermal_preview:                     # what this replay delivers (as live; review M3 r1)
            prof = meta['devices'][s]['profile']
            streams[s] = dict(streams[s], preview_hz=preview_hz(prof['fps'], prof['preview']['rate_hz']))
        meta['streams'] = streams
        self.on_message(dict(type='meta', meta=meta, epoch=self.epoch, generation=self.generation,
                             acq=acquisition(self.generation, self.epoch), received_wall=time.time()))

    def status(self) -> dict:
        return dict(state=self.state, epoch=self.epoch, generation=self.generation, pass_id=self.run.pass_id, sim_t=self.sim_t,
                    rtf_measured=self.rtf.value(), rtf_window_s=self.rtf.span_s(), requested_rate=self.pacer.rate,
                    preset=None, progress=self.cursor / len(self.items) if self.items else None,
                    pass_sim_s=self.items[-1][0] if self.items else None, wall=time.time(),
                    presentation='not recorded in this pass', seeking=self.seek_to)

    def _emit_status(self):
        """Caller holds self.lock."""
        self.on_message(dict(type='status', status=self.status(), received_wall=time.time(), published_wall=time.time()))

    def control(self, cmd: str, args: dict, request_id: str) -> dict:
        from portal_core.live.control import Command
        command = Command(request_id, cmd, args)
        with self.lock:
            try:
                if cmd in ('view', 'camera'):
                    raise CommandRejected('replay has no recorded presentation frames for this pass; views cannot change')
                new = next_state(self.state, cmd)
                if cmd in ('start', 'reset', 'seek'):
                    self.epoch += 1
                    self.cursor, self.sim_t = 0, None
                    self.seek_to = args['t'] if cmd == 'seek' else None
                    self._emit_meta()
                if cmd == 'speed':
                    self.pacer.set_rate(args['rate'])
                if cmd in ('start', 'resume', 'speed'):
                    self.pacer.reanchor()
                self.rtf.reset()
                self.state = new
                self.lock.notify_all()
                result = ack(command, ok=True, state=self.state, epoch=self.epoch, pass_id=self.run.pass_id,
                             applied=dict(args))
            except CommandRejected as exc:
                result = ack(command, ok=False, state=self.state, epoch=self.epoch, pass_id=self.run.pass_id, error=str(exc))
            self._emit_status()
        return result

    def _prepare(self, item):
        """Load / encode one recorded item (worker thread): scan points, RGB display JPEG or thermal live frame."""
        _, stream, entry = item
        if stream in self.thermal_preview:
            pv, stops = self.thermal_preview[stream]
            return live_frame(dict(entry, stream=stream), self.run.load_thermal_c(stream, entry),
                              self.run.manifest['calibration'][stream], pv, time.time(), stops)
        if stream in self.run.rgb_streams:
            return self.run.frame_jpeg(stream, entry)
        return self.run.load_scan(stream, entry)

    def _prepared_data(self, epoch: int, index: int):
        """Prepared data of items[index], keeping the next lookahead_items in flight (replay thread only)."""
        if self._prepared_epoch != epoch:
            for f in self._prepared.values():
                f.cancel()
            self._prepared, self._prepared_epoch = {}, epoch
        for k in [k for k in self._prepared if k < index]:
            del self._prepared[k]
        for k in range(index, min(len(self.items), index + self._lookahead)):
            if k not in self._prepared:
                self._prepared[k] = self._pool.submit(self._prepare, self.items[k])
        return self._prepared[index].result()

    def _run(self):
        last_status = 0.0
        while not self.stopped:
            with self.lock:
                seeking = self.seek_to is not None
                index = self.cursor
                if seeking:
                    item = self.items[self.cursor] if self.cursor < len(self.items) else None
                    if item is None or item[0] > self.seek_to:
                        self.seek_to, item, seeking = None, None, False      # reached: hold paused at the target
                        self._emit_status()
                    epoch = self.epoch
                elif self.state != RUNNING:
                    self.lock.wait(self.status_period)
                    item = None
                else:
                    item = self.items[self.cursor] if self.cursor < len(self.items) else None
                    if item is None:
                        self.state = next_state(self.state, PASS_COMPLETE)
                    epoch = self.epoch
            if item is not None:
                t_end, stream, entry = item
                delay = 0.0 if seeking else self.pacer.delay(t_end, time.perf_counter())
                if delay > 0:
                    with self.lock:
                        self.lock.wait(delay)
                        if self.state != RUNNING or self.epoch != epoch:
                            continue
                is_rgb = stream in self.run.rgb_streams
                is_thermal = stream in self.thermal_preview
                with profiling.get().span('replay.prepare_wait', cat='replay', stream=stream):
                    data = self._prepared_data(epoch, index)
                now = time.time()
                if is_thermal:
                    th_entry, data = data
                    th_entry = dict(th_entry, rendered_wall=now)
                with self.lock:                          # check and deliver atomically w.r.t. control()
                    if self.epoch != epoch or (self.state != RUNNING and not (seeking and self.seek_to is not None)):
                        continue
                    self.cursor += 1
                    self.sim_t = t_end
                    self.rtf.add(t_end, time.perf_counter())
                    if is_thermal:
                        frame_entry = dict(th_entry, generation=self.generation, epoch=epoch, pass_id=self.run.pass_id,
                                           instrument=True)
                        self.on_message(dict(type='frame', acq=acquisition(self.generation, epoch),
                                             entry=frame_entry, jpeg=data, received_wall=now, published_wall=now))
                    elif is_rgb:
                        frame_entry = dict(entry, stream=stream, generation=self.generation, epoch=epoch,
                                           pass_id=self.run.pass_id, rendered_wall=now,
                                           camera=self.run.manifest['calibration'][stream],
                                           jpeg_bytes=len(data), instrument=True)
                        self.on_message(dict(type='frame', acq=acquisition(self.generation, epoch),
                                             entry=frame_entry, jpeg=data, received_wall=now, published_wall=now))
                    else:
                        self.on_message(dict(type='scan', acq=acquisition(self.generation, epoch), stream=stream, entry=entry,
                                             points=data, received_wall=now, published_wall=now))
            if time.perf_counter() - last_status >= self.status_period or item is None:
                last_status = time.perf_counter()
                with self.lock:
                    self._emit_status()

    def close(self):
        self.stopped = True
        with self.lock:
            self.lock.notify_all()
        self._pool.shutdown(wait=False, cancel_futures=True)
        self.thread.join(2.0)



def discover_runs(runs_root) -> list[dict]:
    """Recorded passes under runs_root with a manifest, newest first. Observation manifest keys only (no plan, labels or
    truth): pass_id, created_utc, stream count per kind, completed flag."""
    from pathlib import Path
    out = []
    for d in sorted(Path(runs_root).glob('*/manifest.json')):
        try:
            run = Run(d.parent)
        except (OSError, ValueError, KeyError):
            continue
        kinds: dict[str, int] = {}
        for info in (run.manifest.get('streams') or {}).values():
            k = info.get('kind') if isinstance(info, dict) else None
            if k:
                kinds[k] = kinds.get(k, 0) + 1
        diag = run.manifest.get('capture_diagnostics') or {}
        out.append(dict(pass_id=run.pass_id, created_utc=run.manifest.get('created_utc'), streams=kinds,
                        completed=diag.get('completed', True) is not False, end_reason=diag.get('end_reason')))
    out.sort(key=lambda r: (r['created_utc'] or '', r['pass_id']), reverse=True)
    return out
