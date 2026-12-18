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
    # 2026-12-18: x extent of the track bed in the PORTAL frame (not the room frame like the values above).
    # The waypoint standing-room rule needs it: beyond the bed's ends the centreline is clear floor.
    track_bed_x: Interval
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
class RoomUnified:
    """The one hand-built room mesh: LiDAR reflector, robot collider and clearance geometry at once.

    Authored in Blender from the same scan as the 3DGS and committed as an asset, not generated here, so
    this config only says where it is and which meshes form the named groups. Coordinates are the room
    frame; the stage applies lab_room.registration to place it in the portal frame.
    """

    source: str                                  # repository-relative path of the asset
    root_prim: str                               # the asset's own root prim, referenced under scene.paths.room_unified
    # Mesh names (direct children of root_prim) per named group. Hit classes and thermal part rules select
    # these by name, since the rails and the portal frame are no longer subtrees of their own.
    groups: dict[Annotated[str, 'identifier'], Annotated[tuple[Annotated[str, 'nonempty'], ...], 'nonempty']]


@dataclass(frozen=True)
class LabRoomConfig:
    source: ScanSource
    measured: MeasuredRoom
    registration: Registration
    cart_display: DerivedAsset
    hollow_cart: HollowCart
    room_unified: RoomUnified    # 2026-12-18: replaces the generated lidar_room_proxy
    background_cleanup: BackgroundEdit
