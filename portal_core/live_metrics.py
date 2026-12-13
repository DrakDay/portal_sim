"""Measured live rates (V1). Pure; no Isaac imports. Nothing here assumes a machine-specific speed.

RtfMeter: real-time factor = simulation-time delta / wall-time delta over a sliding wall window.
RateMeter: arrivals per wall second over a sliding window, for presentation fps and per-device rates.
"""
from __future__ import annotations

from collections import deque


class RtfMeter:
    """Feed (sim_t, wall_t) while the simulation advances; value() is None until two samples span real wall time.

    Call reset() on pause, reset and new epochs so stalled intervals and timeline origins never mix.
    """

    def __init__(self, window_s: float):
        if window_s <= 0:
            raise ValueError('window_s must be positive')
        self.window_s, self.samples = window_s, deque()

    def reset(self) -> None:
        self.samples.clear()

    def add(self, sim_t: float, wall_t: float) -> None:
        if self.samples and (sim_t < self.samples[-1][0] or wall_t < self.samples[-1][1]):
            self.samples.clear()                       # time went backwards: new origin, start over
        self.samples.append((float(sim_t), float(wall_t)))
        while len(self.samples) > 2 and wall_t - self.samples[1][1] >= self.window_s:
            self.samples.popleft()

    def value(self) -> float | None:
        if len(self.samples) < 2:
            return None
        (s0, w0), (s1, w1) = self.samples[0], self.samples[-1]
        if w1 - w0 <= 0:
            return None
        return (s1 - s0) / (w1 - w0)

    def span_s(self) -> float:
        return self.samples[-1][1] - self.samples[0][1] if len(self.samples) > 1 else 0.0


class RateMeter:
    """Arrival rate (per wall second) over a sliding window; None until two arrivals."""

    def __init__(self, window_s: float):
        if window_s <= 0:
            raise ValueError('window_s must be positive')
        self.window_s, self.times = window_s, deque()

    def reset(self) -> None:
        self.times.clear()

    def tick(self, wall_t: float) -> None:
        self.times.append(float(wall_t))
        while len(self.times) > 2 and wall_t - self.times[0] > self.window_s:
            self.times.popleft()

    def rate(self, now: float | None = None) -> float | None:
        if len(self.times) < 2:
            return None
        span = self.times[-1] - self.times[0]
        if now is not None and now - self.times[-1] > self.window_s:
            return 0.0                                  # nothing arrived for a full window
        return (len(self.times) - 1) / span if span > 0 else None


def missing_periods(t_prev: float | None, t_new: float, period_s: float, tolerance: float = 0.25) -> int:
    """Scans missing between two consecutive scan start times of one device (gap in the live chain).

    Returns 0 for the first scan, for consecutive scans, and for out-of-order or repeated times. Never fills gaps.
    """
    if t_prev is None or period_s <= 0:
        return 0
    steps = (t_new - t_prev) / period_s
    return max(0, int(round(steps)) - 1) if steps > 1 + tolerance else 0
