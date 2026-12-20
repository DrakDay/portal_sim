"""Image cadence and display encoding, independent of Isaac and presentation cameras."""
from __future__ import annotations

import io
import math

import numpy as np

from portal_core import profiling


def probe_event_updates(step_update: int, hold_updates: int, max_period: int = 1) -> list[int]:
    """Updates at which the render-latency probe changes the cart pose.

    Lives here, not in sim/, so the configuration validation can size the warm-up budget without
    importing the simulator (portal_core imports nothing else).
    `sim.acquisition.render_latency.RenderLatencyProbe.event_updates` is the one caller that acts on it.

    Two changes (offset on, offset off) suffice while frames land every update or every 2nd: an odd
    `hold_updates` then puts them on different update phases. From period 3 up, two changes cannot pin
    the latency at all -- one change at lag m only bounds it to [m-k+1, m], two lags differ by at most
    one, and the bounds never intersect in exactly one integer (measured 2026-12-19: hold_updates 8, 9,
    10 and 11 all ambiguous at 20 Hz). So the cart is stepped max_period times, with a constant gap that
    walks the events through every update phase.

    max_period is the longest frame period of the run, but every shorter period is measured from the
    same events, so the schedule has to cover each one's phases too -- the probe runs one camera per
    tick rate. A gap chosen only against max_period can stand still modulo a divisor of it: at 20 Hz
    (period 3) a gap of 10 puts every event on an odd update, so thermal's 30 Hz (period 2) sees one
    phase and the pass fails (measured 2026-12-19, the first live pass of the RGB 20 Hz path). A gap
    coprime to lcm(1..max_period) walks every period at once, so max_period events cover all residues
    of each: at 60 Hz updates, 20 Hz RGB and 30 Hz thermal that is updates 7, 18, 29 (verified for
    max_period 3..8 and latencies 0..5).
    """
    start, hold = int(step_update), int(hold_updates)
    if max_period < 3:
        return [start, start + hold]
    # hold keeps each pose visible long enough for the slowest sensor to deliver a frame; the gap grows
    # from it to the first value coprime to the periods, which is what shifts the phase every event.
    cycle = math.lcm(*range(1, max_period + 1))
    gap = max(hold, 1)
    while math.gcd(gap, cycle) != 1:
        gap += 1
    return [start + i * gap for i in range(max_period)]


class FrameSchedule:
    """Select at most one real acquisition per cadence slot in [start, end).

    expected_nominal: cadence slots in the window. With step (the timeline update period), expected counts only the
    slots that contain at least one render instant start + k * step: a camera rate that is not a divisor of the timeline
    rate can leave the last, partial slot without any render (e.g. 23 Hz on a 60 Hz timeline). That slot is reported as
    not renderable, never as a lost frame.
    """

    def __init__(self, start: float, end: float, fps: float, step: float | None = None):
        if not all(math.isfinite(v) for v in (start, end, fps)) or fps <= 0 or end <= start:
            raise ValueError('image schedule requires finite start < end and positive fps')
        if step is not None and not (math.isfinite(step) and step > 0):
            raise ValueError('image schedule step must be a positive finite timeline period')
        self.start, self.end, self.fps = start, end, fps
        # Slot / window tolerance. Frame times lie on the timeline grid (or the cadence grid without step) but arrive
        # quantized to integer nanoseconds and, with render-state time (2026-12-14), shifted by a float latency such as
        # 2/60 s: a frame exactly on a slot boundary can land a few ns early. A fixed 1 ns tolerance put such a 30 Hz
        # thermal frame into the previous, already used slot (same_slot; 200/201 kept, review M3 round 1). The
        # tolerance is 1e-3 of the grid period: far above timestamp quantization and float error, far below any period.
        self.tolerance_s = (step if step is not None else 1.0 / fps) * 1e-3
        self.expected_nominal = math.ceil((end - start) * fps - 1e-8)
        self.last_slot = -1
        self.received = 0
        if step is None:
            self.expected = self.expected_nominal
        else:
            slots, k = set(), 0
            while True:
                t = start + k * step
                if t >= end - self.tolerance_s:
                    break
                slots.add(self._slot(t))
                k += 1
            self.expected = len(slots)

    def _slot(self, sim_t: float) -> int:
        # ReferenceTime is quantized to integer nanoseconds. Apply its precision in seconds,
        # before converting to slots; a fixed slot epsilon loses valid 30 Hz frames at ...666 ns.
        return math.floor((sim_t - self.start + self.tolerance_s) * self.fps)

    def peek(self, sim_t: float) -> int | None:
        """Sequence number (slot + 1) if sim_t opens a new cadence slot, else None. Does not change the schedule."""
        if not math.isfinite(sim_t) or sim_t < self.start - self.tolerance_s or sim_t >= self.end - self.tolerance_s:
            return None
        slot = self._slot(sim_t)
        return None if slot <= self.last_slot else slot + 1

    def commit(self, seq: int) -> None:
        """Accept the frame peek() returned seq for."""
        if seq - 1 <= self.last_slot:
            raise ValueError('frame schedule: sequence already used')
        self.last_slot = seq - 1
        self.received += 1

    def select(self, sim_t: float) -> int | None:
        seq = self.peek(sim_t)
        if seq is not None:
            self.commit(seq)
        return seq

    @property
    def missing(self) -> int:
        return self.expected - self.received


def encode_jpeg(rgb: np.ndarray, quality: int) -> bytes:
    """JPEG of an HxWx3 RGB or HxWx4 RGBA uint8 image (alpha dropped)."""
    from PIL import Image
    output = io.BytesIO()
    image = Image.fromarray(np.ascontiguousarray(rgb))
    if image.mode == 'RGBA':
        image = image.convert('RGB')
    image.save(output, 'JPEG', quality=quality)
    return output.getvalue()


class PngSink:
    """Runs RunWriter.write_rgb_frame PNG work on a thread pool with back-pressure (never drops).

    threads == 0 encodes on the caller's thread. submit() blocks while max_pending frames are queued; the blocked time
    is accounted (wait_s). drain() waits for every frame and returns the failures as (stream, file, exception) without
    raising, so the caller can drop those index entries and mark the pass incomplete.
    """

    def __init__(self, threads: int, max_pending: int):
        import threading
        from concurrent.futures import ThreadPoolExecutor
        self.executor = ThreadPoolExecutor(max_workers=threads, thread_name_prefix='rgb-png') if threads else None
        self.slots = threading.BoundedSemaphore(max_pending)
        self.pending: list = []
        self.failures: list = []
        self.wait_s = 0.0
        self.bytes = 0
        self.written = 0

    def submit(self, writer, stream: str, rgb: np.ndarray, entry: dict, compress_level: int) -> None:
        import time
        if self.executor is None:
            try:
                writer.write_rgb_frame(stream, rgb, entry, compress_level=compress_level)
                self.written += 1
            except OSError as exc:
                self.failures.append((stream, writer.frame_index[stream][-1]['file'], exc))
            return
        t0 = time.perf_counter()
        prof = profiling.get()
        t0_ns = prof.now_ns()
        self.slots.acquire()
        self.wait_s += time.perf_counter() - t0
        if prof.enabled:
            prof.interval('rgb.png_backpressure', t0_ns, cat='sim', stream=stream)
        try:
            future = writer.write_rgb_frame(stream, rgb, entry, compress_level=compress_level, executor=self.executor)
        except BaseException:
            self.slots.release()
            raise
        future.add_done_callback(lambda _f: self.slots.release())
        self.pending.append((stream, writer.frame_index[stream][-1]['file'], future))

    def drain(self) -> list:
        pending, self.pending = self.pending, []
        for stream, name, future in pending:
            try:
                self.bytes += future.result()
                self.written += 1
            except Exception as exc:  # noqa: BLE001 - reported per frame; the pass is marked incomplete by the caller
                self.failures.append((stream, name, exc))
        return list(self.failures)

    def close(self) -> list:
        """Drain (never leaves a worker error unretrieved) and stop the workers. Returns all failures."""
        failures = self.drain()
        if self.executor is not None:
            self.executor.shutdown(wait=True)
            self.executor = None
        return failures

    claimed = False

    def take_failures(self) -> list:
        """The caller reports these (index cleanup, completed=false); log_unclaimed() then stays silent."""
        self.claimed = True
        return list(self.failures)

    def log_unclaimed(self) -> int:
        """Cleanup path: log every failure nobody took with take_failures(). Returns how many were logged."""
        if self.claimed or not self.failures:
            return 0
        import logging
        log = logging.getLogger('portal_core.sensors.image_stream')
        for stream, name, exc in self.failures:
            log.error('RGB %s/%s: PNG write failed (pass not finished): %s: %s', stream, name, type(exc).__name__, exc)
        self.claimed = True
        return len(self.failures)


class JpegPublisher:
    """Live display JPEG off the loop, one per pass: bounded queue, oldest waiting frame dropped and counted.
    capacity 0 = inline. Encode/publish errors are counted and logged; close() reports frames still pending."""

    def __init__(self, publisher, quality: int, capacity: int):
        import logging
        import threading
        from collections import deque
        self.log = logging.getLogger('portal_core.sensors.image_stream')
        self.publisher, self.quality, self.capacity = publisher, quality, capacity
        self.q, self.cv = deque(), threading.Condition()
        self.dropped = self.published = self.errors = self.pending_at_close = 0
        self.last_error: str | None = None
        self.closed = False
        self.thread = None
        if capacity:
            self.thread = threading.Thread(target=self._run, name='rgb-jpeg', daemon=True)
            self.thread.start()

    def _publish(self, rgb: np.ndarray, entry: dict) -> None:
        try:
            with profiling.get().span('rgb.jpeg_encode', cat='sim', stream=entry.get('stream')):
                jpeg = encode_jpeg(rgb, self.quality)
            self.publisher.publish_frame(dict(entry, jpeg_bytes=len(jpeg)), jpeg)
            self.published += 1
        except Exception as exc:  # noqa: BLE001 - live display only; recorded data are unaffected
            self.errors += 1
            self.last_error = f'{type(exc).__name__}: {exc}'
            if self.errors == 1:
                self.log.exception('live RGB JPEG encode/publish failed (further failures counted only)')

    def submit(self, rgb: np.ndarray, entry: dict) -> None:
        if self.thread is None:
            self._publish(rgb, entry)
            return
        with self.cv:
            if self.closed:
                self.dropped += 1
                return
            if len(self.q) >= self.capacity:
                self.q.popleft()
                self.dropped += 1
            self.q.append((rgb, entry))
            self.cv.notify()

    def _run(self) -> None:
        while True:
            with self.cv:
                while not self.q and not self.closed:
                    self.cv.wait()
                if not self.q:
                    return
                rgb, entry = self.q.popleft()
                self.busy = True
            try:
                self._publish(rgb, entry)
            finally:
                with self.cv:
                    self.busy = False
                    self.cv.notify_all()

    busy = False

    def close(self, timeout_s: float) -> None:
        """Publish what is queued (until timeout_s), then stop; frames still queued or in flight count as pending."""
        with self.cv:
            self.closed = True
            self.cv.notify_all()
        if self.thread is not None:
            self.thread.join(timeout_s)
            with self.cv:
                self.pending_at_close = len(self.q) + (1 if self.thread.is_alive() and self.busy else 0)
                self.q.clear()
            if self.pending_at_close:
                self.log.warning('live RGB JPEG: %d frame(s) not published at close', self.pending_at_close)

    def counters(self) -> dict:
        return dict(published=self.published, dropped=self.dropped, errors=self.errors,
                    pending_at_close=self.pending_at_close, last_error=self.last_error)


class DeliveryGate:
    """Per-camera, per-pass acceptance of delivered frames (pixels and reference time from one writer payload).

    Every delivery is kept (returns its sequence number) or counted under exactly one reason. A persistent wrong-shape
    buffer (max_bad consecutive) raises: that is a render-product/configuration fault, never a cadence gap.
    """

    REASONS = ('no_reference_time', 'repeated_reference_time', 'outside_window', 'same_slot', 'empty_buffer',
               'shape_mismatch')

    def __init__(self, schedule: FrameSchedule, shape: tuple[int, int], max_bad: int, *, dtype=np.uint8,
                 channels: tuple[int, ...] | None = (3, 4)):
        """channels: allowed last-axis sizes of an (H, W, C) buffer; None = 2-D (H, W) buffer (e.g. segmentation)."""
        self.schedule, self.shape, self.max_bad = schedule, tuple(shape), max_bad
        self.dtype, self.channels = np.dtype(dtype), channels
        self.counters = dict(delivered=0, kept=0, **{r: 0 for r in self.REASONS})
        self.last_ref = None
        # The reference time of the delivery BEFORE the one `accept` is holding, for `unusable`. Neither
        # `last_ref` nor "the previous delivery" will do: the viewer path always asks about the frame
        # `accept` has just seen, so comparing against that frame's own time makes every preview a
        # repeat of itself (caught by test_unusable_compares_against_the_previous_delivery_not_this_one).
        self.prev_ref_seen = None
        self._ref_seen = None
        self.bad_run = 0
        self.last_skip: str | None = None

    def unusable(self, ref, data) -> str | None:
        """Why this delivery could not be shown at all, or None when its pixels are usable.

        Ask it about the delivery `accept` has just been given, which is how both capture classes use
        it; the repeat check is against the delivery before that one.

        For the VIEWER-only path: a frame the cadence gate rejects is still worth showing (the cart is
        outside its window, or the recording is sealed, and the operator is watching a dispatch), but a
        frame with no reference time, a repeat of the last one, an empty buffer or the wrong shape is
        worth nothing to anybody. Without this the preview path re-submitted every such delivery to a
        worker and a publisher, which is log noise at the camera's full rate for frames that cannot be
        drawn.

        The gate's own rules, deliberately: these are exactly the `accept` checks that do not depend on
        the cadence window, and one definition of a broken buffer is what keeps the preview from
        disagreeing with the recording about which frames were faulty. Pure predicate -- it counts
        nothing and changes no state, so calling it never affects what `accept` does with the same
        delivery.
        """
        if not ref or not ref[1]:
            return 'no_reference_time'
        if (int(ref[0]), int(ref[1])) == self.prev_ref_seen:
            return 'repeated_reference_time'
        a = None if data is None else np.asarray(data)
        if a is None or a.size == 0:
            return 'empty_buffer'
        if (a.shape[:2] != self.shape or a.dtype != self.dtype
                or (a.ndim != 2 if self.channels is None else (a.ndim != 3 or a.shape[2] not in self.channels))):
            return 'shape_mismatch'
        return None

    def _skip(self, reason: str, detail: str = '') -> None:
        self.counters[reason] += 1
        self.last_skip = reason + (f' {detail}' if detail else '')

    def accept(self, ref, data, to_sim_t) -> tuple[int, float] | None:
        """(seq, sim_t) when the frame opens a new cadence slot and its buffer is valid; else None (counted)."""
        c = self.counters
        c['delivered'] += 1
        if not ref or not ref[1]:
            return self._skip('no_reference_time')
        ref = (int(ref[0]), int(ref[1]))
        repeated = ref == self.last_ref
        # Before the return, and shifting rather than overwriting: `unusable` is asked about THIS
        # delivery, so it must compare against the one before it.
        self.prev_ref_seen, self._ref_seen = self._ref_seen, ref
        if repeated:
            return self._skip('repeated_reference_time')
        self.last_ref = ref
        sim_t = float(to_sim_t(ref))
        s = self.schedule
        if not s.start - s.tolerance_s <= sim_t < s.end - s.tolerance_s:
            return self._skip('outside_window')
        seq = s.peek(sim_t)
        if seq is None:
            return self._skip('same_slot')              # another render inside an already kept cadence slot
        data = None if data is None else np.asarray(data)
        if data is None or data.size == 0:
            return self._skip('empty_buffer')
        if (data.shape[:2] != self.shape or data.dtype != self.dtype
                or (data.ndim != 2 if self.channels is None else (data.ndim != 3 or data.shape[2] not in self.channels))):
            self.bad_run += 1
            self._skip('shape_mismatch', f'{data.dtype} {data.shape} != {self.shape}')
            if self.bad_run >= self.max_bad:
                raise RuntimeError(f'{self.bad_run} consecutive buffers {data.dtype} {data.shape}, expected {self.dtype} '
                                   f'{self.shape} x {self.channels} channels (render product resolution mismatch)')
            return None
        self.bad_run = 0
        s.commit(seq)
        c['kept'] += 1
        return seq, sim_t

    @property
    def anomalies(self) -> int:
        """Skips that indicate a fault rather than normal cadence (logged by the caller)."""
        c = self.counters
        return c['no_reference_time'] + c['empty_buffer'] + c['shape_mismatch']

