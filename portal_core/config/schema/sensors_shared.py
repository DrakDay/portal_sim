"""Types shared by more than one sensor schema module: the mount conventions and the lens distortion model.

Here rather than in one device's module so that importing, say, the thermal schema does not drag in the
RGB one. config/sensors/sensors.yaml itself (the registry) is schema/sensors.py.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import Bounds, Clip, Positive, Sides, Size3, Vec3


@dataclass(frozen=True)
class CameraDefaults:
    """Generic USD Camera parameters of one group of cameras; the focal length is derived from the FOV.

    One per device class rather than one for the project: the portal instruments and the robot's payload
    hang in different places and have different near clips.
    """

    horizontal_aperture_mm: Positive
    clipping_range_m: Clip


@dataclass(frozen=True)
class LensDistortion:
    """OpenCV pinhole (Brown-Conrady) coefficients on normalized image coordinates; all zero = ideal pinhole."""

    model: Literal['opencv_pinhole']
    k1: float
    k2: float
    p1: float
    p2: float
    k3: float


@dataclass(frozen=True)
class SideSensor:
    """A sensor bolted to the inner face of a portal post: the fields every such device shares."""

    model: str
    purpose: str
    mount_z: float | Sides
    rpy_deg: Vec3
    size_xyz: Size3


@dataclass(frozen=True)
class Lens:
    model: str
    focal_length_mm: Positive
    min_image_circle_mm: Positive             # must cover the sensor diagonal (no vignetting)


PaletteStop = tuple[Annotated[float, Bounds(0, 1)], Annotated[int, Bounds(0, 255)], Annotated[int, Bounds(0, 255)],
                    Annotated[int, Bounds(0, 255)]]
