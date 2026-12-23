"""The H.264 recording of one camera: the shared encoder preset and each stream's own settings.

The project records two streams per camera (PROJECT_SPEC "相机数据的两条流"): a continuous high-bitrate
video for a person to watch, and lossless frames for measurement and training. This module describes only
the first.

These are the declarations. How a stream's block and the shared preset combine is `portal_core.config.video
.resolve_video_config`, which is the only way they are ever combined: it takes the stream's OWN native
resolution, so it never sees, and can never fall back to, another device's block.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated

from .field_types import Bounds, Positive, PositiveInt, Resolution


@dataclass(frozen=True)
class VideoEncodingDefaults:
    """config/sensors/sensors.yaml `video_encoding`: the encoder preset shared by every camera.

    How to encode, not what a camera sees, and in terms every platform has: which encoder does it is
    decided per platform in portal_core/sensors/video_stream.py.
    """

    hardware: bool                # the GPU's encoder where there is one, else the CPU
    quality: Annotated[int, Bounds(0, 100)]   # constant quality; higher is sharper and larger
    max_queue: PositiveInt        # frames queued per camera; full = acquisition blocks, never drops


@dataclass(frozen=True)
class StreamVideoConfig:
    """One camera's own video settings. Every encoder field is optional: None = the shared preset.

    `resolution` None means this camera's own acquisition resolution -- NEVER another device's. A pair
    records at that size instead, which is what the portal RGB cameras do (2x2 binned: same field of
    view, a quarter of the pixels, 3.6 ms a frame against 11.8 at full resolution, measured 2026-12-18).
    `rate_hz` None means the camera's own frame rate.
    """

    enabled: bool
    resolution: Resolution | None = None
    rate_hz: Positive | None = None
    hardware: bool | None = None
    quality: Annotated[int, Bounds(0, 100)] | None = None
    max_queue: PositiveInt | None = None


@dataclass(frozen=True)
class ResolvedVideoConfig:
    """What a recorder is actually given: no None left to resolve, and no other device's values in it."""

    enabled: bool
    resolution: tuple[int, int]
    rate_hz: float
    hardware: bool
    quality: int
    max_queue: int
