"""RGB instrument hardware: sensor geometry, field of view, object-space footprint and the manifest device record.

Pure arithmetic on the sensors.rgb configuration block (config/sensors/sensors.yaml); no Isaac Sim, no truth access.
"""
from __future__ import annotations

import math


RGB_PROFILES = ('live', 'dataset')


def rgb_sensor_size_mm(sensor: dict) -> tuple[float, float]:
    """Active area from resolution x pixel size (the intrinsics use this; size_mm is the nominal datasheet value)."""
    w, h = sensor['resolution']
    return w * sensor['pixel_size_um'] * 1e-3, h * sensor['pixel_size_um'] * 1e-3


def rgb_fov_deg(sensor: dict, focal_length_mm: float) -> tuple[float, float]:
    """Ideal-pinhole horizontal / vertical field of view from the sensor size and the lens focal length."""
    sw, sh = rgb_sensor_size_mm(sensor)
    return (math.degrees(2 * math.atan(sw / (2 * focal_length_mm))),
            math.degrees(2 * math.atan(sh / (2 * focal_length_mm))))


def rgb_footprint_m(distance_m: float, sensor: dict, focal_length_mm: float, resolution) -> dict:
    """Object-space coverage (width x height) and pixel footprint at a working distance, for an image resolution."""
    sw, sh = rgb_sensor_size_mm(sensor)
    pitch_mm = sw / resolution[0]                       # effective pixel pitch (binning keeps the full sensor area)
    return dict(width_m=distance_m * sw / focal_length_mm, height_m=distance_m * sh / focal_length_mm,
                pixel_m=distance_m * pitch_mm / focal_length_mm)


def blur_free_exposure_s(distance_m: float, sensor: dict, focal_length_mm: float, resolution, speed_mps: float,
                         blur_px: float = 1.0) -> float:
    """Longest exposure keeping motion blur <= blur_px pixels for an object moving at speed_mps at distance_m."""
    return blur_px * rgb_footprint_m(distance_m, sensor, focal_length_mm, resolution)['pixel_m'] / speed_mps


def check_rgb_resolution(resolution, sensor_resolution) -> None:
    """Raise ValueError unless width/height are positive even integers with the sensor aspect (full field of view,
    e.g. binning) and not above the sensor resolution."""
    w, h = (int(v) for v in resolution)
    sw, sh = (int(v) for v in sensor_resolution)
    if w <= 0 or h <= 0:
        raise ValueError(f'expected positive width/height, got {w}x{h}')
    if w % 2 or h % 2:
        raise ValueError(f'expected even width/height, got {w}x{h}')
    if w * sh != h * sw:
        raise ValueError(f'{w}x{h} does not match the sensor aspect {sw}x{sh} (full field of view)')
    if w > sw or h > sh:
        raise ValueError(f'{w}x{h} exceeds the sensor resolution {sw}x{sh}')


def rgb_device_record(profile: dict, calibration: dict, optics: str) -> dict:
    """manifest devices.<rgb id>: the resolved profile and the effective acquisition values actually used."""
    intr = calibration['intrinsics']
    return dict(kind='rgb', profile=profile, output_pixel_format='rgb8', optics=optics,
                effective=dict(profile=profile['name'], resolution=[intr['width'], intr['height']], fps=profile['fps'],
                               hfov_deg=intr['hfov_deg'], fx=intr['fx'], fy=intr['fy'], cx=intr['cx'], cy=intr['cy'],
                               exposure_s=profile['exposure_s'], distortion=profile['distortion'], source=profile['source'],
                               png_compress_level=profile['png_compress_level'], jpeg_quality=profile['jpeg_quality'],
                               focal_length_mm=intr['focal_mm'], sensor_width_mm=intr['horizontal_aperture_mm'],
                               binning=profile.get('binning'), camera=profile.get('model'), lens=profile.get('lens')))
