"""config/sensors/rgb.yaml: the three portal RGB cameras (rgb_top, rgb_left, rgb_right)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import Bounds, Nonnegative, Positive, Resolution, Sides, Size3, Vec3
from .sensors_shared import LensDistortion, Lens
from .video import StreamVideoConfig


@dataclass(frozen=True)
class Coverage:
    across_y: Positive
    along_x: Positive


@dataclass(frozen=True)
class RgbProfile:
    resolution: Resolution
    fps: Positive


@dataclass(frozen=True)
class RgbProfiles:
    live: RgbProfile
    dataset: RgbProfile


@dataclass(frozen=True)
class RgbProfileOverride:
    """Per-camera, per-profile override; omitted fields keep the profile value."""

    resolution: Resolution | None = None
    fps: Positive | None = None


@dataclass(frozen=True)
class RgbCameraOverride:
    live: RgbProfileOverride | None = None
    dataset: RgbProfileOverride | None = None


@dataclass(frozen=True)
class RgbSensor:
    """Camera sensor (all three RGB instruments). Sensor size = resolution x pixel size; FOV follows from the lens."""

    chip: str
    shutter: Literal['global', 'rolling']
    resolution: Resolution
    pixel_size_um: Positive
    size_mm: tuple[Positive, Positive]        # nominal datasheet size; must match resolution x pixel size
    max_fps: Positive                         # at full resolution
    interface: str


RgbLens = Lens


@dataclass(frozen=True)
class RgbSideMount:
    mount_z: Sides
    mount_x: Sides
    rpy_deg: Vec3
    lens: RgbLens
    distortion: LensDistortion


@dataclass(frozen=True)
class Rgb:
    model: str
    purpose: str
    frame_origin: Literal['front_face']
    mount_y: float
    body_length: Nonnegative
    rpy_deg: Vec3
    size_xyz: Size3
    sensor: RgbSensor
    lens: RgbLens
    pixel_format: str
    distortion: LensDistortion
    coverage_requirement: Coverage
    body_length_sweep: tuple[Nonnegative, ...]
    exposure_s: Nonnegative
    jpeg_quality: Annotated[int, Bounds(1, 100)]
    png_compress_level: Annotated[int, Bounds(0, 9)]
    profiles: RgbProfiles
    camera_overrides: dict[str, RgbCameraOverride]
    # These cameras' OWN video settings; the encoder preset is sensors.video_encoding, combined by
    # portal_core.config.video.resolve_video_config. No other device reads this block.
    video: StreamVideoConfig
    side_mount: RgbSideMount
    # Same contract as Thermal.render_mode (D7): multi-tick renders at the profile fps instead of
    # every timeline update. `every_update` is the fallback and the only mode for an fps that does not
    # divide the timeline rate: multi-tick stamps such frames off the update grid (validators.sensors).
    render_mode: Literal['rtx_multitick', 'every_update'] = 'every_update'
