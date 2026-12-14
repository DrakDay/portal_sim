"""Image cadence and display encoding, independent of Isaac and presentation cameras."""
from __future__ import annotations

import io
import math

import numpy as np


class FrameSchedule:
    """Select at most one real acquisition per cadence slot in [start, end)."""

    def __init__(self, start: float, end: float, fps: float):
        if not all(math.isfinite(v) for v in (start, end, fps)) or fps <= 0 or end <= start:
            raise ValueError('image schedule requires finite start < end and positive fps')
        self.start, self.end, self.fps = start, end, fps
        self.expected = math.ceil((end - start) * fps - 1e-8)
        self.last_slot = -1
        self.received = 0

    def peek(self, sim_t: float) -> int | None:
        """Sequence number (slot + 1) if sim_t opens a new cadence slot, else None. Does not change the schedule."""
        if not math.isfinite(sim_t) or sim_t < self.start - 1e-9 or sim_t >= self.end - 1e-9:
            return None
        # ReferenceTime is quantized to integer nanoseconds. Apply its precision in seconds,
        # before converting to slots; a fixed slot epsilon loses valid 30 Hz frames at ...666 ns.
        tolerance_s = 1e-9 + 4 * max(math.ulp(sim_t), math.ulp(self.start))
        slot = math.floor((sim_t - self.start + tolerance_s) * self.fps)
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
    is accounted (wait_s). drain() waits for every frame and re-raises the first worker error.
    """

    def __init__(self, threads: int, max_pending: int):
        import threading
        from concurrent.futures import ThreadPoolExecutor
        self.executor = ThreadPoolExecutor(max_workers=threads, thread_name_prefix='rgb-png') if threads else None
        self.slots = threading.BoundedSemaphore(max_pending)
        self.futures: list = []
        self.wait_s = 0.0
        self.bytes = 0

    def submit(self, writer, stream: str, rgb: np.ndarray, entry: dict, compress_level: int) -> None:
        import time
        if self.executor is None:
            writer.write_rgb_frame(stream, rgb, entry, compress_level=compress_level)
            return
        t0 = time.perf_counter()
        self.slots.acquire()
        self.wait_s += time.perf_counter() - t0
        try:
            future = writer.write_rgb_frame(stream, rgb, entry, compress_level=compress_level, executor=self.executor)
        except BaseException:
            self.slots.release()
            raise
        future.add_done_callback(lambda _f: self.slots.release())
        self.futures.append(future)

    def drain(self) -> None:
        futures, self.futures = self.futures, []
        for f in futures:
            self.bytes += f.result()

    def close(self) -> None:
        if self.executor is not None:
            self.executor.shutdown(wait=True)


class JpegPublisher:
    """Live display JPEG off the loop: bounded queue, oldest waiting frame dropped and counted. capacity 0 = inline."""

    def __init__(self, publisher, quality: int, capacity: int):
        import threading
        from collections import deque
        self.publisher, self.quality, self.capacity = publisher, quality, capacity
        self.q, self.cv = deque(), threading.Condition()
        self.dropped = self.published = 0
        self.closed = False
        self.thread = None
        if capacity:
            self.thread = threading.Thread(target=self._run, name='rgb-jpeg', daemon=True)
            self.thread.start()

    def _publish(self, rgb: np.ndarray, entry: dict) -> None:
        jpeg = encode_jpeg(rgb, self.quality)
        self.publisher.publish_frame(dict(entry, jpeg_bytes=len(jpeg)), jpeg)
        self.published += 1

    def submit(self, rgb: np.ndarray, entry: dict) -> None:
        if self.thread is None:
            self._publish(rgb, entry)
            return
        with self.cv:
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
            try:
                self._publish(rgb, entry)
            except Exception as exc:  # noqa: BLE001 - live display only; recorded data are unaffected
                print(f'[rgb] live JPEG publish failed: {exc}', flush=True)

    def close(self, timeout_s: float = 5.0) -> None:
        with self.cv:
            self.closed = True
            self.cv.notify()
        if self.thread is not None:
            self.thread.join(timeout_s)
