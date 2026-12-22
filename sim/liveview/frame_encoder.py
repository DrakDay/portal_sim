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

    def __init__(self, publisher: LivePublisher, quality: int, capacity: int, max_width: int | None = None):
        """max_width: reduce frames to it on the worker and report the size that was sent."""
        from PIL import Image                                   # Isaac Sim's bundled Pillow
        self.Image, self.publisher, self.quality = Image, publisher, quality
        self.max_width = max_width
        self.q, self.capacity, self.cv = deque(), capacity, threading.Condition()
        self.dropped = self.encoded = 0
        self.encode_ms: deque = deque(maxlen=200)
        self.closed = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def submit(self, rgba, entry: dict) -> None:
        """rgba: the image, or a function that makes it on the worker (None from it = no frame to send)."""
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
            if callable(rgba):
                rgba = rgba()
                if rgba is None:
                    continue
            buf = io.BytesIO()
            if self.max_width is not None:
                rgba = reduce_to_width(rgba, self.max_width)
                entry = dict(entry, width=int(rgba.shape[1]), height=int(rgba.shape[0]))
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


def reduce_to_width(image: np.ndarray, max_width: int) -> np.ndarray:
    """An image (H, W, 3 or 4) as RGB of at most `max_width`, reduced by a whole factor.

    A whole factor makes it a plain box average with no resampling artefacts, and the browser gets pixels that line
    up with the full-resolution frame. cv2 rather than a numpy mean: 0.7 ms against 50 ms for a 1080p frame.
    """
    height, width = image.shape[:2]
    k = max(1, width // max(1, int(max_width)))
    if k > 1:
        import cv2
        image = cv2.resize(image[:(height // k) * k, :(width // k) * k], (width // k, height // k),
                           interpolation=cv2.INTER_AREA)
    return np.ascontiguousarray(image[..., :3])


def encode_jpeg_preview(image: np.ndarray, quality: int, max_width: int) -> tuple[bytes, int, int]:
    """Reduce an image to at most `max_width` and encode it as JPEG. Returns (jpeg, width, height).

    For the inspection robot's payload frames (2026-12-18). Its RGB camera is 4K, far more than a browser
    panel needs, and the user asked for the split explicitly: a thumbnail to the viewer, the
    full-resolution PNG on disk.

    Called on the simulation thread, which is acceptable because it happens twice per mission rather than
    once per update like the presentation camera.
    """
    from PIL import Image

    rgb = reduce_to_width(image, max_width)
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, 'JPEG', quality=int(quality))
    return buf.getvalue(), int(rgb.shape[1]), int(rgb.shape[0])
