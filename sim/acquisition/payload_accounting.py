"""What the robot payload's video recorded, and what it lost. Pure Python: no Isaac, USD or Kit.

A frame the renderer never produced is a gap: it is counted under a reason, and the recorded count does not advance past
it. "Frames recorded" and "sampling updates attempted" are reported as different numbers. Without this count, 83 % of
the 2026-12-19 mission's frames were missing from the MP4 and nothing said so (wip/explore/FINDINGS_ptz_hardcuts.md).
"""
from __future__ import annotations

# Why a sampling update produced no frame. Each is a different fault with a different fix, which is the
# point of counting them apart rather than as one "dropped" total.
REASONS = (
    'recorded',         # a frame with pixels reached the encoder
    'empty_buffer',     # the renderer had nothing ready on this sampling update
    'not_renderable',   # pixels arrived but could not be made into a picture (e.g. no thermal synthesiser)
    'rejected',         # the frame raised on its way to the encoder; the dispatch continues regardless
)


def new_counters() -> dict:
    """A fresh per-camera tally."""
    return {reason: 0 for reason in REASONS}


class VideoAccounting:
    """Per-camera delivery tally of the payload video.

    One counter table per camera, because the two heads fail independently: the thermal head lost every
    frame of its video to a shape bug while the RGB head recorded perfectly (measured 2026-12-20,
    pass_20261219_203305: 607/607 rejected).
    """

    def __init__(self, cameras=()):
        self.counters: dict[str, dict] = {which: new_counters() for which in cameras}

    def count(self, which: str, reason: str) -> None:
        """Record one sampling update's outcome for one camera."""
        if reason not in REASONS:
            raise ValueError(f'unknown video outcome {reason!r}; expected one of {REASONS}')
        self.counters.setdefault(which, new_counters())[reason] += 1

    def recorded(self, which: str) -> int:
        """How many frames this camera has recorded.

        Also the synthesiser's sequence number for the next frame: a frame the renderer never produced
        must not consume one, or the noise model advances for a frame that does not exist.
        """
        return self.counters.setdefault(which, new_counters())['recorded']

    @property
    def frames(self) -> int:
        """Frames recorded, taken over the cameras. Sampling updates that came back empty do not count."""
        if not self.counters:
            return 0
        return max(c['recorded'] for c in self.counters.values())

    def diagnostics(self, tick_rates: dict | None = None) -> dict:
        """The tally as the manifest records it: what was recorded, what was lost, and why.

        Reported so a short video can never again be mistaken for a short mission. `attempted` is how
        many sampling updates the caller asked for; `recorded` is how many carried pixels. They differ
        when the renderer had nothing ready.
        """
        rates = tick_rates or {}
        out = {}
        for which, c in self.counters.items():
            counters = dict(c)
            attempted = sum(counters.values())
            counters['attempted'] = attempted
            counters['tick_rate_hz'] = rates.get(which, 0.0)
            if attempted:
                counters['recorded_fraction'] = round(counters['recorded'] / attempted, 4)
            out[which] = counters
        return out
