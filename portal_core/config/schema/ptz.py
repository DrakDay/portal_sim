"""config/sensors/ptz.yaml: the inspection robot's own PTZ camera pair (R4, 2026-12-18).

Not one of the nine portal instruments. The nine are fixed and record continuously through a pass; this
pair takes one lossless frame each while the robot stands at an inspection point, AND records
continuously to MP4 for the whole dispatch (the user's request, 2026-12-18) -- the same two-stream rule
the portal cameras follow. The user asked for 4K RGB and a 512-line thermal on 2026-12-17; the RGB head
became 1080p on 2026-12-20 because a 4K head on the video's 30 Hz tick made a live mission unacceptably
slow. Both differ from the portal's Basler and FLIR A70 on purpose -- a different class of device.

Until 2026-12-19 this payload read the portal's blocks for everything it did not declare: video
encoding and resolution from sensors.rgb.video (so ptz_rgb.mp4 came out 1224x1024 instead of
1920x1080), thermal synthesis and palette from sensors.thermal, preview width and JPEG quality from
presentation. Every one of those is declared here now, and the schema has no field that could be filled
from another device.

No gimbal geometry is modelled (the user chose this on 2026-12-18): the cameras hang off the robot body
and pan/tilt are their rotation relative to it. Enough to verify imaging, and it avoids inventing an
enclosure nobody has measured. The cost is that the gimbal appears in neither the LiDAR returns nor the
colliders.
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
