"""config/scene.yaml: stage composition, prim paths, lights, display colours, preview."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

from .field_types import Color, Nonnegative, Positive, PositiveInt, Unsigned, Vec3
from .sensors import SensorType


@dataclass(frozen=True)
class ScenePaths:
    """USD prim path conventions, resolved only by sim/scene_builder/authoring/prim_paths.py."""

    world: str
    lights: str
    ground: str
    rails: str
    portal: str
    portal_frame: str
    sensors: str
    cart: str
    cart_component: str
    environment: str
    lidar_proxy: str
    robot: str
    collision: str
    physics_scene: str


@dataclass(frozen=True)
class DisplayColors:
    white: Color
    red: Color
    steel: Color
    green: Color
    frame: Color
    rail: Color
    floor: Color
    sensor: dict[SensorType, Color]


@dataclass(frozen=True)
class StageLoad:
    warmup_updates: Unsigned
    timeout_s: Positive


@dataclass(frozen=True)
class PreviewRender:
    scale: Positive
    rt_subframes: PositiveInt
    warmup_updates: Unsigned


@dataclass(frozen=True)
class SceneConfig:
    output: str
    room_splat: bool
    architecture: Literal['single_pass']
    time_codes_per_second: Positive
    max_duration_s: Positive
    ground: bool
    ground_size_xy: tuple[Positive, Positive]
    ground_thickness: Positive
    camera_hidden_paths: tuple[str, ...]
    shadow_excluded_paths: tuple[str, ...]
    dome_light_intensity: Nonnegative
    sun_light_intensity: Nonnegative
    sun_light_rpy_deg: Vec3
    paths: ScenePaths
    display_colors: DisplayColors
    stage_load: StageLoad
    preview: PreviewRender
