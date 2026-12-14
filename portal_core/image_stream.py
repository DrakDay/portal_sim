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

    def select(self, sim_t: float) -> int | None:
        if not math.isfinite(sim_t) or sim_t < self.start - 1e-9 or sim_t >= self.end - 1e-9:
            return None
        # ReferenceTime is quantized to integer nanoseconds. Apply its precision in seconds,
        # before converting to slots; a fixed slot epsilon loses valid 30 Hz frames at ...666 ns.
        tolerance_s = 1e-9 + 4 * max(math.ulp(sim_t), math.ulp(self.start))
        slot = math.floor((sim_t - self.start + tolerance_s) * self.fps)
        if slot <= self.last_slot:
            return None
        self.last_slot = slot
        self.received += 1
        return slot + 1

    @property
    def missing(self) -> int:
        return self.expected - self.received


def encode_jpeg(rgb: np.ndarray, quality: int) -> bytes:
    from PIL import Image
    output = io.BytesIO()
    Image.fromarray(np.ascontiguousarray(rgb[..., :3])).save(output, 'JPEG', quality=quality)
    return output.getvalue()
