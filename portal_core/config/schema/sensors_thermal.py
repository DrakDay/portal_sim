"""config/sensors/thermal.yaml: the two portal thermal cameras (thermal_left, thermal_right).

The robot's payload thermal head is a different device with its own schema (schema/ptz.py); nothing here
is read on its behalf, and nothing here reads another device's block.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import Angle, Bounds, Clip, Interval, Nonnegative, Positive, PositiveInt, Resolution, Vec3
from .sensors_shared import LensDistortion, PaletteStop, SideSensor
from .video import StreamVideoConfig


@dataclass(frozen=True)
class ThermalRecording:
    """Recorded radiometric frames (decision D3): 16-bit PNG, raw = round(T_kelvin / kelvin_per_lsb)."""

    format: Literal['png16_kelvin']
    kelvin_per_lsb: Positive


@dataclass(frozen=True)
class ThermalPreview:
    """Live display stream (decision D6): colour-mapped JPEG + radiometric grid for cursor readout."""

    rate_hz: Positive
    palette: Annotated[str, 'identifier']   # key of this camera's own `palettes`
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
    # This camera's OWN palette video, beside the radiometric PNG16. Its own block since 2026-12-19:
    # before that it read sensors.rgb.video, so the portal RGB switch controlled it and the Basler's
    # 1224x1024 binning was applied to a 640x480 frame.
    video: StreamVideoConfig
    bracket_offset_xyz: Vec3 = (0, 0, 0)  # direct mount
