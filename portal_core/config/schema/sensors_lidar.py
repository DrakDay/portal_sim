"""config/sensors/lidar.yaml: the two portal LiDARs (lidar_left, lidar_right), Ouster OS0-64."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

from .field_types import Angle, Clip, Nonnegative, Positive, PositiveInt, Vec3
from .sensors_shared import SideSensor


@dataclass(frozen=True)
class RangeNoise:
    sigma_near_m: Nonnegative
    sigma_far_m: Nonnegative
    knee_m: Nonnegative
    far_m: Positive


Revision = Literal['REV7', 'REV8']


@dataclass(frozen=True)
class Lidar(SideSensor):
    frame_origin: Literal['center']
    usd_asset: str
    sim_config: str
    sim_variant: str
    hardware_revision: Revision
    channels: PositiveInt
    beam_spacing: Literal['uniform']
    vertical_fov_deg: Angle
    horizontal_resolution: PositiveInt
    rotation_hz: PositiveInt
    min_range_m: Nonnegative
    range_precision_m: dict[Revision, Clip]
    range_accuracy_m: dict[Revision, Positive]
    range_noise: RangeNoise | None
    sim_min_range_m: Positive
    aux_output_level: Literal['FULL']
    bracket_offset_xyz: Vec3 = (0, 0, 0)  # direct mount
