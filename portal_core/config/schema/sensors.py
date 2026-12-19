"""config/sensors/sensors.yaml: the nine instruments, their mounts and per-type hardware parameters."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import (Angle, Bounds, Clip, Interval, Nonnegative, Positive, PositiveInt, Resolution, Side, Sides,
                          Size3, Vec3)


@dataclass(frozen=True)
class Frames:
    parent: Literal['world']
    prefix: str


@dataclass(frozen=True)
class CameraDefaults:
    horizontal_aperture_mm: Positive
    clipping_range_m: Clip


@dataclass(frozen=True)
class SideMount:
    standoff: Nonnegative


@dataclass(frozen=True)
class Coverage:
    across_y: Positive
    along_x: Positive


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
class RgbProfile:
    resolution: Resolution
    fps: Positive


@dataclass(frozen=True)
class RgbProfiles:
    live: RgbProfile
    dataset: RgbProfile


@dataclass(frozen=True)
class RgbProfileOverride:
    """Per-camera, per-profile override; omitted fields keep the profile value."""

    resolution: Resolution | None = None
    fps: Positive | None = None


@dataclass(frozen=True)
class RgbCameraOverride:
    live: RgbProfileOverride | None = None
    dataset: RgbProfileOverride | None = None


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
class RgbSensor:
    """Camera sensor (all three RGB instruments). Sensor size = resolution x pixel size; FOV follows from the lens."""

    chip: str
    shutter: Literal['global', 'rolling']
    resolution: Resolution
    pixel_size_um: Positive
    size_mm: tuple[Positive, Positive]        # nominal datasheet size; must match resolution x pixel size
    max_fps: Positive                         # at full resolution
    interface: str


@dataclass(frozen=True)
class RgbLens:
    model: str
    focal_length_mm: Positive
    min_image_circle_mm: Positive             # must cover the sensor diagonal (no vignetting)


@dataclass(frozen=True)
class RgbSideMount:
    mount_z: Sides
    mount_x: Sides
    rpy_deg: Vec3
    lens: RgbLens
    distortion: LensDistortion


@dataclass(frozen=True)
class VideoRecording:
    """The continuous H.264 stream of a camera: the main storage stream of a pass (user, 2026-12-18).

    Recorded for the whole pass, the robot's dispatch included, and never a substitute for the lossless
    frames beside it -- a trigger capture, a radiometric thermal frame and anything bound for training
    or archive stay PNG. See docs/PROJECT_SPEC.md "相机数据的两条流".
    """

    enabled: bool
    codec: str
    fallback_codec: str
    # None records at the acquisition resolution; a pair records the video at that size instead, which
    # is what the project does (2x2 binned: same field of view, a quarter of the pixels, measured 3.6 ms
    # a frame against 11.8 at full resolution). The lossless captures are unaffected.
    resolution: Resolution | None
    nvenc_params: tuple[str, ...]
    quality: Annotated[int, Bounds(0, 10)]
    max_queue: PositiveInt


@dataclass(frozen=True)
class Rgb:
    model: str
    purpose: str
    frame_origin: Literal['front_face']
    mount_y: float
    body_length: Nonnegative
    rpy_deg: Vec3
    size_xyz: Size3
    sensor: RgbSensor
    lens: RgbLens
    pixel_format: str
    distortion: LensDistortion
    coverage_requirement: Coverage
    body_length_sweep: tuple[Nonnegative, ...]
    exposure_s: Nonnegative
    jpeg_quality: Annotated[int, Bounds(1, 100)]
    png_compress_level: Annotated[int, Bounds(0, 9)]
    profiles: RgbProfiles
    camera_overrides: dict[str, RgbCameraOverride]
    video: VideoRecording
    side_mount: RgbSideMount
    # Same contract as Thermal.render_mode (D7): multi-tick renders at the profile fps instead of
    # every timeline update. `every_update` is the fallback and the only safe mode for an fps that
    # does not divide the timeline rate -- render_latency's probe requires frames on the update grid.
    render_mode: Literal['rtx_multitick', 'every_update'] = 'every_update'


@dataclass(frozen=True)
class SideSensor:
    model: str
    purpose: str
    mount_z: float | Sides
    rpy_deg: Vec3
    size_xyz: Size3


@dataclass(frozen=True)
class ThermalRecording:
    """Recorded radiometric frames (decision D3): 16-bit PNG, raw = round(T_kelvin / kelvin_per_lsb)."""

    format: Literal['png16_kelvin']
    kelvin_per_lsb: Positive


PaletteStop = tuple[Annotated[float, Bounds(0, 1)], Annotated[int, Bounds(0, 255)], Annotated[int, Bounds(0, 255)],
                    Annotated[int, Bounds(0, 255)]]


@dataclass(frozen=True)
class ThermalPreview:
    """Live display stream (decision D6): colour-mapped JPEG + radiometric grid for cursor readout."""

    rate_hz: Positive
    palette: Annotated[str, 'identifier']   # key of sensors.thermal.palettes
    range_c: Interval
    jpeg_quality: Annotated[int, Bounds(1, 100)]
    grid: Resolution                       # radiometric grid (width, height) sent with each preview frame


@dataclass(frozen=True)
class ThermalSynthesis:
    psf_sigma_px: Nonnegative              # Gaussian optics blur in pixels (0 = none)
    bolometer_tau_s: Nonnegative           # first-order detector lag; 0 = not modelled (decision D5)


@dataclass(frozen=True)
class Thermal(SideSensor):
    frame_origin: Literal['front_face']
    spectral_band_um: Clip
    resolution: Resolution
    fov_deg: tuple[Angle, Angle]
    fps: Positive
    netd_mk: Positive
    ifov_mrad: Positive
    bit_depth: PositiveInt
    min_focus_m: Positive
    distortion: LensDistortion
    recording: ThermalRecording
    preview: ThermalPreview
    synthesis: ThermalSynthesis
    render_mode: Literal['rtx_multitick', 'every_update']   # decision D7: multi-tick at fps, fallback every update
    render_fx_scale: Positive                               # RTX lens-schema focal factor so renders match the calibration
    palettes: dict[str, tuple[PaletteStop, ...]]            # display colour scales (preview JPEG, viewer)
    bracket_offset_xyz: Vec3 = (0, 0, 0)  # direct mount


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
    array_geometry: ArrayGeometry


@dataclass(frozen=True)
class SensorsConfig:
    frames: Frames
    camera_defaults: CameraDefaults
    side_mount: SideMount
    instances: Annotated[tuple[SensorInstance, ...], 'nonempty']
    rgb: Rgb
    thermal: Thermal
    lidar: Lidar
    acoustic: Acoustic
