"""config/lab_room.yaml: lab scan registration, measured dimensions and derived 3DGS assets."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import Bounds, Fraction, Interval, Nonnegative, Positive, PositiveInt, Vec2, Vec3


@dataclass(frozen=True)
class ScanSource:
    dir: str
    scene: str
    gaussians: str
    cameras: str
    collision_proxy: str
    scale_check: str


@dataclass(frozen=True)
class MeasuredRail:
    center_y: float
    top_z: float
    width: Positive
    x: Interval


@dataclass(frozen=True)
class PillarSides:
    plus_y: float
    minus_y: float


@dataclass(frozen=True)
class ArchCorner:
    radius: Positive
    center_minus_y_side: Vec2
    meets_pillar_z: float


@dataclass(frozen=True)
class PillarAttachments:
    inner_y: PillarSides
    z: Interval


@dataclass(frozen=True)
class CenterDevice:
    y: float
    bottom_z: float


@dataclass(frozen=True)
class MeasuredPortal:
    x: float
    pillar_inner_y: PillarSides
    inner_width: Positive
    beam_underside_z: float
    beam_top_z: float
    arch_corner: ArchCorner
    pillar_attachments: PillarAttachments
    center_device: CenterDevice


@dataclass(frozen=True)
class MeasuredCart:
    top_z: float
    x: Interval
    y: Interval


@dataclass(frozen=True)
class MeasuredRoom:
    floor_z: float
    rail_plus_y: MeasuredRail
    rail_minus_y: MeasuredRail
    rail_top_z: float
    gauge_center_to_center: Positive
    track_center_y: float
    usable_rail_x: Interval
    portal: MeasuredPortal
    cart: MeasuredCart


@dataclass(frozen=True)
class Registration:
    origin_in_room: Vec3
    yaw_deg: float
    cart_x_in_portal_frame: float


@dataclass(frozen=True)
class DerivedAsset:
    output: str


@dataclass(frozen=True)
class Box:
    name: str
    min: Vec3
    max: Vec3
    only_color: str | None = None  # select every colour
    keep_y_bands: tuple[Interval, ...] = ()  # preserve no y bands within the box


@dataclass(frozen=True)
class RedFilter:
    r_min: Fraction
    g_max: Fraction
    b_max: Fraction


@dataclass(frozen=True)
class GaussianEdit(DerivedAsset):
    colors: dict[Literal['red'], RedFilter]
    boxes: tuple[Box, ...]


@dataclass(frozen=True)
class HollowCart(GaussianEdit):
    margin: Nonnegative


@dataclass(frozen=True)
class BackgroundEdit(GaussianEdit):
    restored_for_display: tuple[Box, ...]


@dataclass(frozen=True)
class LidarRoomProxy(DerivedAsset):
    voxel_m: Positive
    min_opacity: Fraction
    max_scale_m: Positive
    smooth_sigma_voxels: Nonnegative
    iso_density: Positive
    min_component_voxels: PositiveInt
    shell_percentiles: Annotated[tuple[Annotated[float, Bounds(0, 100)], Annotated[float, Bounds(0, 100)]], 'increasing']
    exclude_boxes: tuple[str, ...]


@dataclass(frozen=True)
class LabRoomConfig:
    source: ScanSource
    measured: MeasuredRoom
    registration: Registration
    cart_display: DerivedAsset
    hollow_cart: HollowCart
    lidar_room_proxy: LidarRoomProxy | None  # explicit null disables the room proxy
    background_cleanup: BackgroundEdit
