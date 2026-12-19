"""config/subjects/cart_model.yaml: geometry and appearance of the mesh cart (input of the frozen cart asset)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import (Angle, Clip, Color, Fraction, Interval, Nonnegative, Positive, PositiveInt, Segments,
                          Unsigned, Vec2)


@dataclass(frozen=True)
class Semantic:
    wheel: str
    axle: str
    bearing: str
    frame: str
    bolster: str
    electronics_box: str


@dataclass(frozen=True)
class Wheel:
    tread_radius: Positive
    width: Positive
    flange_radius: Positive
    flange_thickness: Positive
    segments: Segments


@dataclass(frozen=True)
class Axle:
    x: Interval
    radius: Positive
    segments: Segments
    half_length: Positive


@dataclass(frozen=True)
class Bearing:
    radius: Positive
    y_range: Interval
    segments: Segments


@dataclass(frozen=True)
class SideFrame:
    center_y: Positive
    thickness: Positive
    x_range: Interval
    window_x: Interval
    top_profile: Annotated[tuple[Vec2, ...], 'profile']
    bottom_profile: Annotated[tuple[Vec2, ...], 'profile']
    window_z: Interval


@dataclass(frozen=True)
class Plate:
    x: Interval
    z: Interval


@dataclass(frozen=True)
class Bolster:
    top_plate: Plate
    web_x: Interval
    web_thickness: Positive
    web_z: Interval
    half_span_y: Positive


@dataclass(frozen=True)
class ElectronicsBox:
    x: Interval
    y: Interval
    z: Interval


@dataclass(frozen=True)
class BearingHardware:
    radius: Positive
    center_y: Positive
    length: Positive
    segments: Segments


@dataclass(frozen=True)
class AxleCollar:
    radius: Positive
    length: Positive
    gap: Nonnegative
    segments: Segments


@dataclass(frozen=True)
class FrameFasteners(BearingHardware):
    x: Interval
    z: Interval


@dataclass(frozen=True)
class Wing:
    span: Positive
    thickness: Positive
    height: Positive


@dataclass(frozen=True)
class TopFasteners:
    x: Interval
    y: Interval
    radius: Positive
    height: Positive
    segments: Segments
    wing: Wing | None = None  # plain fastener


@dataclass(frozen=True)
class TopKnob:
    x: float
    y: float
    radius: Positive
    height: Positive
    segments: Segments


@dataclass(frozen=True)
class TopButton(TopKnob):
    base_radius: Positive
    base_height: Positive


MaterialName = Literal['paint', 'cover', 'wheel', 'tread', 'steel', 'nut', 'green', 'fastener', 'button']


@dataclass(frozen=True)
class Bake:
    texel_size: Positive
    max_texture_size: PositiveInt
    padding_px: Unsigned
    query_neighbors: PositiveInt
    query_radius: Positive
    extra_sigma: Nonnegative
    back_tolerance: Nonnegative
    coverage_full: Positive
    reference_min_confidence: Fraction
    luminance_ratio_categories: tuple[MaterialName, ...]
    luminance_weights: Color
    ratio_range: Clip
    strength: Fraction
    detail_margin: Nonnegative


@dataclass(frozen=True)
class Material:
    color: Color
    metallic: Fraction
    roughness: Fraction


@dataclass(frozen=True)
class Appearance:
    bake: Bake
    materials: dict[MaterialName, Material]
    textured_categories: tuple[MaterialName, ...] = ()  # uniform PBR materials


@dataclass(frozen=True)
class Reconstruction:
    enabled: bool
    truss_opening_positive_x: tuple[Vec2, Vec2, Vec2]
    wheel_profile: Annotated[tuple[Vec2, ...], 'nonempty']
    tread_profile_segment: Unsigned
    wheel_crease_deg: Angle
    bearing_fastener: BearingHardware
    bearing_washer: BearingHardware
    axle_collar: AxleCollar
    frame_fasteners: FrameFasteners
    top_fasteners: TopFasteners
    appearance: Appearance
    top_button: TopButton | None = None  # omit the button assembly
    top_knob: TopKnob | None = None  # omit the knob


@dataclass(frozen=True)
class CartModelConfig:
    semantic: Semantic
    wheel: Wheel
    axle: Axle
    bearing: Bearing
    side_frame: SideFrame
    bolster: Bolster
    electronics_box: ElectronicsBox
    reconstruction: Reconstruction
