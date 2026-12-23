"""A recorded pass replayed in the live message format (seek, rate, prefetch).

Discovery of recorded passes moved to `backend/sources/discovery.py` with Commit 4.1 (2026-12-20);
`discover_runs` is re-exported here for the callers that import it from this module.
"""
from __future__ import annotations

import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor

from backend.sources.discovery import discover_runs  # noqa: F401 - re-exported for existing importers
from backend.sources.protocol import audio_message, frame_message, meta_message, scan_message, status_message
from portal_core import Run, profiling
from portal_core.live.control import CommandRejected, IDLE, PASS_COMPLETE, Pacer, RUNNING, ack, next_state
from portal_core.live.metrics import RtfMeter
from portal_core.runs.view_recording import ViewRecording, add_phase
from portal_core.sensors.thermal import live_frame, preview_every, preview_hz


MISSION_ITEM = '(mission)'         # the stream name of the robot's recorded states among the replayed items
NO_VIEW = 'not recorded in this pass'


class ReplaySource:
    """Replays runs/<pass_id>/ scans at a requested rate (sim s per wall s; None = as fast as possible).

    Controls: start (from the beginning), pause, resume, reset (back to the beginning, new epoch), speed, seek. 'view'
    is rejected: the pictures were rendered while recording, and replay never renders new ones.
    seek {t}: a new epoch that re-delivers every recorded item with time <= t as fast as possible (fusion is incremental,
    so its state at t can only be rebuilt from the start of the pass), then holds paused; resume continues paced.

    What the viewer was shown (portal_core/runs/view_recording.py: the simulator's picture, the robot's pictures and where
    it was) is replayed on the same clock. A pass saved without it says so in the status.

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
        self.items += [(e['t_end'], s, e) for s in run.acoustic_streams for e in run.audio_blocks(s)]
        self.view = ViewRecording.load(run.dir)
        self.view_streams: set[str] = set()
        self.mission: dict = dict(active=False)             # the robot's state at the replay position
        self.phases: list[dict] = []                        # when the robot changed step, over the whole recording
        if self.view is not None:
            self._add_view_items()
        self.items.sort(key=lambda item: (item[0], item[1]))
        self.cursor = 0
        self.sim_t: float | None = None
        self.seek_to: float | None = None                   # pending seek target (pass time); None = not seeking
        self.lock = threading.Condition()
        self.stopped = False
        self.thread = threading.Thread(target=self._run, daemon=True, name='replay')

    def _add_view_items(self) -> None:
        latest: dict[str, dict] = {}
        for record in self.view.frames:
            stream = record['entry'].get('stream', 'presentation')
            self.view_streams.add(stream)
            if stream in latest:
                latest[stream]['next_t'] = record['t']      # a seek past next_t need not deliver the earlier picture
            latest[stream] = record
            self.items.append((record['t'], stream, record))
        for record in self.view.missions:
            self.items.append((record['t'], MISSION_ITEM, record))
            self.phases = add_phase(self.phases, record['t'], record['mission'])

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
        if self.view is not None:
            streams.update(self.view.streams)
        meta['streams'], meta['phases'] = streams, self.phases
        self.on_message(meta_message(meta, self.generation, self.epoch))

    def status(self) -> dict:
        return dict(state=self.state, epoch=self.epoch, generation=self.generation, pass_id=self.run.pass_id, sim_t=self.sim_t,
                    rtf_measured=self.rtf.value(), rtf_window_s=self.rtf.span_s(), requested_rate=self.pacer.rate,
                    preset=None, progress=self.cursor / len(self.items) if self.items else None,
                    pass_sim_s=self.items[-1][0] if self.items else None, wall=time.time(),
                    mission=self.mission, presentation=None if self.view is not None else NO_VIEW, seeking=self.seek_to)

    def _emit_status(self):
        """Caller holds self.lock."""
        self.on_message(status_message(self.status()))

    def control(self, cmd: str, args: dict, request_id: str) -> dict:
        from portal_core.live.control import Command
        command = Command(request_id, cmd, args)
        with self.lock:
            try:
                if cmd in ('view', 'camera'):
                    raise CommandRejected('a replay shows the pictures as they were recorded; views cannot change')
                new = next_state(self.state, cmd)
                if cmd in ('start', 'reset', 'seek'):
                    self.epoch += 1
                    self.cursor, self.sim_t, self.mission = 0, None, dict(active=False)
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

    # ---- per modality ----------------------------------------------------------------------------------------------
    # One recorded modality is read, then delivered, by the pair of methods named here. Until Commit 4.1
    # (2026-12-20) both halves were an `if is_thermal / elif is_rgb / else` chain, one in `_prepare` and
    # one in `_run`'s delivery block, and the two had to be kept in step by hand.
    MODALITIES = dict(thermal=('_prepare_thermal', '_deliver_thermal'),
                      rgb=('_prepare_rgb', '_deliver_rgb'),
                      acoustic=('_prepare_audio', '_deliver_audio'),
                      lidar=('_prepare_scan', '_deliver_scan'),
                      view=('_prepare_view', '_deliver_view'),
                      mission=('_prepare_mission', '_deliver_mission'))

    def modality_of(self, stream: str) -> str:
        """Which recorded modality a stream is replayed as. Thermal first: a thermal stream is a camera
        too, and `run.rgb_streams` is about the colour heads only."""
        if stream == MISSION_ITEM:
            return 'mission'
        if stream in self.view_streams:
            return 'view'
        if stream in self.thermal_preview:
            return 'thermal'
        if stream in self.run.rgb_streams:
            return 'rgb'
        if stream in self.run.acoustic_streams:
            return 'acoustic'
        return 'lidar'

    def _prepare_thermal(self, stream: str, entry: dict):
        pv, stops = self.thermal_preview[stream]
        return live_frame(dict(entry, stream=stream), self.run.load_thermal_c(stream, entry),
                          self.run.manifest['calibration'][stream], pv, time.time(), stops)

    def _prepare_rgb(self, stream: str, entry: dict):
        return self.run.frame_jpeg(stream, entry)

    def _prepare_scan(self, stream: str, entry: dict):
        return self.run.load_scan(stream, entry)

    def _prepare_view(self, stream: str, record: dict):
        seek_to = self.seek_to
        if seek_to is not None and record.get('next_t', float('inf')) <= seek_to:
            return None                                     # a later picture of this stream follows before the target
        return self.view.jpeg(record)

    def _prepare_mission(self, stream: str, record: dict):
        return record['mission']

    def _prepare_audio(self, stream: str, entry: dict):
        return self.run.load_audio(stream, entry)

    def _deliver_view(self, stream: str, record: dict, data, epoch: int, now: float) -> None:
        if data is None:
            return
        entry = dict(record['entry'], generation=self.generation, epoch=epoch, pass_id=self.run.pass_id,
                     rendered_wall=now)
        self.on_message(frame_message(entry, data, self.generation, epoch, wall=now))

    def _deliver_mission(self, stream: str, record: dict, data, epoch: int, now: float) -> None:
        self.mission = data                                 # sent with the next status

    def _deliver_audio(self, stream: str, entry: dict, data, epoch: int, now: float) -> None:
        self.on_message(audio_message(stream, entry, data, self.generation, epoch, wall=now))

    def _deliver_thermal(self, stream: str, entry: dict, data, epoch: int, now: float) -> None:
        th_entry, jpeg = data
        frame_entry = dict(th_entry, rendered_wall=now, generation=self.generation, epoch=epoch,
                           pass_id=self.run.pass_id, instrument=True)
        self.on_message(frame_message(frame_entry, jpeg, self.generation, epoch, wall=now))

    def _deliver_rgb(self, stream: str, entry: dict, data, epoch: int, now: float) -> None:
        frame_entry = dict(entry, stream=stream, generation=self.generation, epoch=epoch,
                           pass_id=self.run.pass_id, rendered_wall=now,
                           camera=self.run.manifest['calibration'][stream],
                           jpeg_bytes=len(data), instrument=True)
        self.on_message(frame_message(frame_entry, data, self.generation, epoch, wall=now))

    def _deliver_scan(self, stream: str, entry: dict, data, epoch: int, now: float) -> None:
        self.on_message(scan_message(stream, entry, data, self.generation, epoch, wall=now))

    def _prepare(self, item):
        """Load / encode one recorded item (worker thread): scan points, RGB display JPEG or thermal live frame."""
        _, stream, entry = item
        return getattr(self, self.MODALITIES[self.modality_of(stream)][0])(stream, entry)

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
                deliver = getattr(self, self.MODALITIES[self.modality_of(stream)][1])
                with profiling.get().span('replay.prepare_wait', cat='replay', stream=stream):
                    data = self._prepared_data(epoch, index)
                now = time.time()
                with self.lock:                          # check and deliver atomically w.r.t. control()
                    if self.epoch != epoch or (self.state != RUNNING and not (seeking and self.seek_to is not None)):
                        continue
                    self.cursor += 1
                    self.sim_t = t_end
                    self.rtf.add(t_end, time.perf_counter())
                    deliver(stream, entry, data, epoch, now)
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
