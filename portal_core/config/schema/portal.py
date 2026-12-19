"""config/scene/portal.yaml: measured test rig (rail, cart envelope, portal frame)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

from .field_types import Color, Fraction, Interval, Nonnegative, Positive, Segments, Sides


@dataclass(frozen=True)
class RailMaterial:
    diffuseColor: Color
    metallic: Fraction
    roughness: Fraction


@dataclass(frozen=True)
class RailProfile:
    head_thickness: Positive
    web_width: Positive
    foot_width: Positive
    foot_thickness: Positive
    material: RailMaterial


@dataclass(frozen=True)
class Rail:
    gauge: Positive
    head_width: Positive
    height: Positive
    x_range: Interval
    profile: RailProfile
    superelevation: Nonnegative


@dataclass(frozen=True)
class Motion:
    speed: Positive
    start_x: float


@dataclass(frozen=True)
class Cart:
    model: Literal['config/subjects/cart_model.yaml']
    asset: str
    width_y: Positive
    length_x: Positive
    length_x_with_wheels: Positive
    height: Positive
    motion: Motion


@dataclass(frozen=True)
class Arch:
    radius: Positive
    center_offset_y: Nonnegative
    center_z: float
    thickness_x: Positive
    segments: Segments


@dataclass(frozen=True)
class PortalFrame:
    post_inner_y: Sides
    post_size_x: Positive
    post_size_y: Positive
    beam_underside_z: Positive
    beam_size_z: Positive
    beam_size_x: Positive
    arch: Arch


@dataclass(frozen=True)
class Envelope:
    lateral_tolerance: Nonnegative
    vertical_tolerance: Nonnegative


@dataclass(frozen=True)
class RequestedMeasurements:
    frame_length: Positive
    overall_length: Positive
    wheel_diameter_approx: Positive
    axle_spacing_approx: Positive


@dataclass(frozen=True)
class PortalConfig:
    ground_z: float
    rail: Rail
    cart: Cart
    portal: PortalFrame
    envelope: Envelope
    requested_measurements: RequestedMeasurements
