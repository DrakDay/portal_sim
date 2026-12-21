"""The buffering every instrument frame store does: keep recent frames in simulation time, find the nearest.

Both modality stores (fusion/rgb/frames.py FrameStore, fusion/thermal/frames.py ThermalFrameStore) buffer
the frames of one camera for the current acquisition and answer "which frame is nearest this scan?".
Everything above that differs -- RGB decodes JPEG at a reduced DCT scale on a thread pool, thermal
decodes PNG16 to degrees Celsius lazily on the calling thread -- so what is shared here is the buffer
and nothing else.

Pure NumPy-free Python; no Isaac Sim, no truth access.
"""
from __future__ import annotations

import logging
import math
from collections import deque

logger = logging.getLogger(__name__)


def nearest_frame(frames, t: float, max_offset_s: float):
    """The buffered frame closest in time to t if it lies within max_offset_s, else None.

    frames: items whose first element is the frame time; of two equally close frames the earlier one is
    kept. A linear scan, deliberately: the buffer holds one camera's frames for frame_buffer_s (a
    handful at 30 Hz), and bisecting a deque costs more than it saves at that size.
    """
    best = None
    for item in frames:
        dt = abs(item[0] - t)
        if dt <= max_offset_s and (best is None or dt < abs(best[0] - t)):
            best = item
    return best


class TimedFrameStore:
    """Recent frames of one camera, keyed by simulation time, for the current acquisition only.

    Holds the buffer and the two rules both modalities share:
      * a frame at or before the newest buffered time is REFUSED. Out of order or repeated, the first
        delivery is the one kept -- a later duplicate of a frame already fused would be counted twice.
        (The thermal store replaces this rule: it inserts a late frame by time, because its scans wait.)
      * a frame older than keep_s behind the newest is evicted, with `_on_evict` to let a subclass drop
        whatever it cached alongside (a decoded array, a pending future).

    A subclass decides what an item holds and how it is decoded. `_make_item(entry, ...)` builds the
    tuple, whose first element must be the frame time.
    """

    def __init__(self, stream: str, keep_s: float):
        self.stream = stream
        self.keep_s = float(keep_s)
        self.frames: deque = deque()
        self.received = 0

    def _on_evict(self, item) -> None:
        """Called for each frame dropped from the buffer; the default keeps nothing to drop."""

    def _accept_time(self, entry: dict, *, require_finite: bool = False) -> float | None:
        """The frame time of `entry`, or None when this frame must be refused.

        require_finite: thermal raises on a non-finite sim_t rather than buffering it, because a NaN
        time would never match any scan and would poison the eviction comparison for the whole pass.
        """
        t = float(entry['sim_t'])
        if require_finite and not math.isfinite(t):
            raise ValueError(f'{self.stream} frame sim_t must be finite, got {entry["sim_t"]!r}')
        if self.frames and t <= self.frames[-1][0]:
            return None
        return t

    def _append(self, item) -> None:
        """Buffer one item (first element the frame time) and evict whatever has aged out behind it."""
        self.frames.append(item)
        self.received += 1
        t = item[0]
        while self.frames and self.frames[0][0] < t - self.keep_s:
            self._on_evict(self.frames.popleft())

    def nearest(self, t: float, max_offset_s: float):
        """The buffered frame nearest t within max_offset_s, or None."""
        return nearest_frame(self.frames, t, max_offset_s)
