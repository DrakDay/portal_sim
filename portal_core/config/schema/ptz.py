"""config/sensors/ptz.yaml: the inspection robot's own PTZ camera pair.

Not one of the nine portal instruments. The pair takes one lossless frame each at every inspection point and
also records MP4 for the whole dispatch, the same two streams the portal cameras have. The RGB head is 1080p
([USER 2026-12-20]; 4K at the video's 30 Hz made a live mission too slow) and the thermal head has 512 lines.

Every setting of this payload is declared here. The schema has no field that is filled from another device.

No gimbal geometry is modelled ([USER 2026-12-18]): the cameras hang off the robot body and pan/tilt are their
rotation relative to it. The gimbal therefore appears in neither the LiDAR returns nor the colliders.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated

from .field_types import Bounds, Interval, Nonnegative, Positive, Resolution, Vec3
from .sensors_shared import CameraDefaults, PaletteStop
from .sensors_thermal import ThermalPreview, ThermalRecording, ThermalSynthesis
from .video import StreamVideoConfig


@dataclass(frozen=True)
class PtzRgb:
    """The payload's RGB head. One horizontal FOV at 1x zoom; zoom divides it."""

    resolution: Resolution
    hfov_deg: Positive
    video: StreamVideoConfig


@dataclass(frozen=True)
class PtzThermal:
    """The payload's thermal head: H x V FOV, and its own synthesis, recording and display settings."""

    resolution: Resolution
    fov_deg: tuple[Positive, Positive]
    netd_mk: Positive
    recording: ThermalRecording
    synthesis: ThermalSynthesis
    preview: ThermalPreview
    palettes: dict[str, tuple[PaletteStop, ...]]
    video: StreamVideoConfig


@dataclass(frozen=True)
class PtzPreview:
    """What the browser receives of the payload: a thumbnail, never the record.

    A still at every inspection point, whose full-resolution lossless frame is always written, and pictures at
    `live_rate_hz` while the robot is out, which are not written anywhere (sim/liveview/payload_view.py).
    Moved here from presentation.live.robot_preview_width / presentation.jpeg_quality on 2026-12-19:
    those describe the presentation camera, a different device.
    """

    width: Annotated[int, Bounds(1, 7680)]
    jpeg_quality: Annotated[int, Bounds(1, 100)]
    live_rate_hz: Nonnegative   # pictures per simulated second while the robot is out; 0 sends only the stills


@dataclass(frozen=True)
class PtzConfig:
    enabled: bool
    # Mount point in the robot body frame (x forward, y left, z up), relative to the articulation root.
    # Measured against the trunk bounds in robot.yaml, not against its conservative clearance box: a
    # mount inside the shell renders the inside of the shell (it looked like a white wall).
    mount_xyz_m: Vec3
    camera_defaults: CameraDefaults
    rgb: PtzRgb
    thermal: PtzThermal
    zoom_range: Interval
    preview: PtzPreview
