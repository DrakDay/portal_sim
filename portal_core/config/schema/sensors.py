"""config/sensors/: the instrument registry, and the per-type files the loader discovers beside it.

config/sensors/sensors.yaml holds only what every device shares -- the frame convention, the USD camera
defaults, the post mount, the list of configured instruments and the machine's video encoder preset.
Each hardware type is its own file, discovered by `portal_core/config/loader.py` from the directory and
merged into this section under its stem (2026-12-19):

    rgb.yaml  thermal.yaml  lidar.yaml  acoustic.yaml   the nine portal instruments
    ptz.yaml                                            the robot's payload, a different class of device

`cfg.sensors.rgb` and `cfg.as_dict()['sensors']['rgb']` read the same as before the split.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import Nonnegative, Side
from .ptz import PtzConfig
from .sensors_acoustic import Acoustic
from .sensors_lidar import Lidar
from .sensors_rgb import Rgb
from .sensors_shared import CameraDefaults
from .sensors_thermal import Thermal
from .video import VideoEncodingDefaults


@dataclass(frozen=True)
class Frames:
    parent: Literal['world']
    prefix: str


@dataclass(frozen=True)
class SideMount:
    standoff: Nonnegative


SensorType = Literal['rgb', 'thermal', 'lidar', 'acoustic']
Mount = Literal['beam_underside', 'post_inner_face']


# Sensor types each mount can place (sim/scene_builder/portal/placement.py): the beam mount reads the rgb block's body_length/mount_y,
# the post mount reads mount_z/bracket_offset_xyz of the side-sensor blocks.
SUPPORTED_MOUNTS: dict[str, frozenset[str]] = {
    'beam_underside': frozenset({'rgb'}),
    'post_inner_face': frozenset({'rgb', 'thermal', 'lidar', 'acoustic'}),
}


@dataclass(frozen=True)
class SensorInstance:
    """One configured instrument. Parameters come from the SensorsConfig block named by type."""

    id: Annotated[str, 'identifier']
    type: SensorType
    mount: Mount
    frame: str
    side: Side | None = None  # beam-mounted instruments have no side


@dataclass(frozen=True)
class SensorsConfig:
    # --- config/sensors/sensors.yaml: shared by every device ---
    frames: Frames
    camera_defaults: CameraDefaults
    side_mount: SideMount
    instances: Annotated[tuple[SensorInstance, ...], 'nonempty']
    # The machine's encoder preset, combined with each camera's own video block by
    # portal_core.config.video.resolve_video_config. Shared on purpose: it describes the
    # encoder, not what any camera sees.
    video_encoding: VideoEncodingDefaults
    # --- one file per hardware type, discovered in config/sensors/ ---
    rgb: Rgb
    thermal: Thermal
    lidar: Lidar
    acoustic: Acoustic
    ptz: PtzConfig
