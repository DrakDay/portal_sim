"""Presentation frames -> JPEG on a worker thread -> live channel. No Isaac Sim imports."""
from __future__ import annotations

import io
import threading
import time
from collections import deque

import numpy as np

from portal_core import LivePublisher, profiling


class FrameEncoder:
    """JPEG encoding off the simulation thread. Bounded: when full, the oldest waiting frame is dropped and counted."""

    def __init__(self, publisher: LivePublisher, quality: int, capacity: int):
        from PIL import Image                                   # Isaac Sim's bundled Pillow
        self.Image, self.publisher, self.quality = Image, publisher, quality
        self.q, self.capacity, self.cv = deque(), capacity, threading.Condition()
        self.dropped = self.encoded = 0
        self.encode_ms: deque = deque(maxlen=200)
        self.closed = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def submit(self, rgba: np.ndarray, entry: dict) -> None:
        with self.cv:
            if len(self.q) >= self.capacity:
                self.q.popleft()
                self.dropped += 1
            self.q.append((rgba, entry))
            self.cv.notify()

    def _run(self):
        while True:
            with self.cv:
                while not self.q and not self.closed:
                    self.cv.wait()
                if self.closed and not self.q:
                    return
                rgba, entry = self.q.popleft()
            t0 = time.perf_counter()
            buf = io.BytesIO()
            with profiling.get().span('presentation.jpeg', cat='sim'):
                self.Image.fromarray(np.ascontiguousarray(rgba[..., :3])).save(buf, 'JPEG', quality=self.quality)
            ms = (time.perf_counter() - t0) * 1e3
            self.encode_ms.append(ms)
            self.encoded += 1
            self.publisher.publish_frame(dict(entry, encode_ms=round(ms, 2), jpeg_bytes=buf.tell()), buf.getvalue())

    def close(self):
        with self.cv:
            self.closed = True
            self.cv.notify()
        self.thread.join(2.0)


def encode_jpeg_preview(image: np.ndarray, quality: int, max_width: int) -> tuple[bytes, int, int]:
    """Reduce an image to at most `max_width` and encode it as JPEG. Returns (jpeg, width, height).

    For the inspection robot's payload frames (2026-12-18). Its RGB camera is 4K, far more than a browser
    panel needs, and the user asked for the split explicitly: a thumbnail to the viewer, the
    full-resolution PNG on disk. Reduction is by an integer factor so it is a plain box average with no
    resampling artefacts, and the browser gets pixels that line up with the stored frame.

    Called on the simulation thread, which is acceptable because it happens twice per mission rather than
    once per update like the presentation camera.
    """
    from PIL import Image

    rgb = np.ascontiguousarray(image[..., :3])
    height, width = rgb.shape[:2]
    k = max(1, width // max(1, int(max_width)))
    if k > 1:
        h, w = (height // k) * k, (width // k) * k
        rgb = rgb[:h, :w].reshape(h // k, k, w // k, k, 3).mean(axis=(1, 3)).astype(np.uint8)
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, 'JPEG', quality=int(quality))
    return buf.getvalue(), int(rgb.shape[1]), int(rgb.shape[0])
