"""config/ui/presentation.yaml: presentation (audience) camera presets and free-view limits."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated

from .field_types import Bounds, Clip, Positive, PositiveInt, Resolution, Unsigned, Vec2, Vec3


@dataclass(frozen=True)
class PresentationPreset:
    label: str
    eye: Vec3
    target: Vec3
    focal_mm: Positive
    follow_cart: bool = False  # stationary camera; True offsets eye and target along +X by the cart's x
    # Follow the inspection robot instead: eye and target are offsets from the robot's own position, so
    # the camera travels with it in X and Y (the cart only moves in X, which is why follow_cart is a
    # scalar). For the demonstration view the user asked for, 2026-12-18. Mutually exclusive with
    # follow_cart; with no robot on the stage the preset holds at the dock.
    follow_robot: bool = False
    # follow_robot only: the camera stands on the side of the robot that faces this portal-frame point (x, y), at the
    # distance and height of `eye`. Without it the offset is fixed, and near a wall the camera ends up behind it.
    stand_toward_m: Vec2 | None = None


@dataclass(frozen=True)
class PresentationLive:
    """Live presentation stream (V1): rendered by the simulator during a pass, never an instrument."""

    rate_hz: Positive          # frames per simulated second; rounded to whole timeline updates
    encode_queue: PositiveInt  # frames waiting for JPEG encoding; the oldest is dropped when full
    still_updates: PositiveInt  # renderer updates for a still frame while time stands (paused, idle, view change)
    frame_lag_updates: Unsigned  # updates a frame read with get_data after an update lags the clock (frame_time)
    # 2026-12-19: robot_preview_width moved to sensors.ptz.preview.width. It bounds the ROBOT payload's
    # thumbnails, not this camera's frames, and sitting here is what led the payload code to borrow
    # presentation.jpeg_quality as well.


@dataclass(frozen=True)
class PresentationFreeCamera:
    """Free presentation view (orbit / pan / zoom from the viewer, command 'camera'): limits checked by the gateway and
    the simulator. Never an instrument."""

    focal_mm_range: tuple[Positive, Positive]
    distance_m_range: tuple[Positive, Positive]   # eye-target distance
    bounds_min_m: Vec3                             # eye and target inside this portal-frame box
    bounds_max_m: Vec3
    drag_still_updates: PositiveInt                # renderer updates per view change while dragging (time stands)


@dataclass(frozen=True)
class PresentationConfig:
    camera_path: str
    resolution: Resolution
    horizontal_aperture_mm: Positive
    clipping_range_m: Clip
    jpeg_quality: Annotated[int, Bounds(1, 100)]
    default_preset: str
    presets: dict[str, PresentationPreset]
    live: PresentationLive
    free_camera: PresentationFreeCamera
