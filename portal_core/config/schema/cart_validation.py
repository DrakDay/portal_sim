"""config/subjects/cart_validation.yaml: matched-camera views for tools/validate_cart.py."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import Bounds, Clip, Nonnegative, Positive, PositiveInt, Resolution, Unsigned, Vec3


@dataclass(frozen=True)
class ValidationView:
    eye: Vec3
    target: Vec3
    held_out: bool = False  # ordinary comparison view
    focal_mm: Positive | None = None  # inherit cart_validation.focal_mm


@dataclass(frozen=True)
class ReferenceDebris:
    enabled: bool
    below_flange_tolerance: Nonnegative
    low_zone_tolerance: Nonnegative
    wheel_tolerance: Nonnegative


@dataclass(frozen=True)
class CartValidationConfig:
    resolution: Resolution
    horizontal_aperture_mm: Positive
    focal_mm: Positive
    clipping_range: Clip
    warmup_frames: Unsigned
    subframes: PositiveInt
    stage_warmup_updates: Unsigned
    annotator_warmup_updates: Unsigned
    background_steps: Unsigned
    mask_source: Literal['depth', 'difference']
    mask_threshold: Annotated[int, Bounds(0, 255)]
    reference_debris: ReferenceDebris
    views: dict[str, ValidationView]
