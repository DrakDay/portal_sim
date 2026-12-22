"""config/sensors/acoustic.yaml: the two passive microphone arrays (acoustic_left, acoustic_right)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

from .field_types import Positive, PositiveInt, Vec3
from .sensors_shared import SideSensor


@dataclass(frozen=True)
class ArrayGeometry:
    type: Literal['grid']
    rows: PositiveInt
    cols: PositiveInt
    pitch_m: Positive


@dataclass(frozen=True)
class Acoustic(SideSensor):
    frame_origin: Literal['front_face']
    bracket_offset_xyz: Vec3
    channels: PositiveInt
    sample_rate_hz: PositiveInt
    bit_depth: PositiveInt
    decimation: PositiveInt          # delivered rate = sample_rate_hz / decimation
    block_s: Positive                # length of one delivered block
    array_geometry: ArrayGeometry
