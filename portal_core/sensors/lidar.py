"""Hardware profile applied to native simulated scans: channel subset and minimum range."""
from __future__ import annotations

import functools
import re
from dataclasses import dataclass
from math import isfinite

import numpy as np


@dataclass(frozen=True)
class DeviceParameters:
    """Effective processing settings and their provenance for one stream."""

    values: dict
    sources: dict

    def result(self) -> dict:
        return dict(values=self.values, sources=self.sources)

    def profile(self, device_meta: dict) -> LidarProfile:
        return LidarProfile.from_config(self.values, device_meta)


def resolve_lidar_devices(manifest: dict, lidar_cfg: dict, *, override: bool = False) -> dict[str, DeviceParameters]:
    """Prefer recorded hardware, with field-level fallbacks for legacy manifests."""
    resolved = {}
    for stream, meta in manifest['devices'].items():
        if meta['kind'] != 'lidar':
            continue
        hardware = meta.get('hardware') or {}
        variant = re.fullmatch(r'OS0_REV\d+_\d+ch\d+hz(\d+)res', meta.get('sim_variant') or '')
        columns = int(variant[1]) if variant else None
        period = meta.get('scan_period_ns')
        legacy = dict(rotation_hz=1e9 / period if period and period > 0 else None, horizontal_resolution=columns)
        values, sources = {}, {}
        for field in ('channels', 'min_range_m', 'rotation_hz', 'horizontal_resolution', 'revision', 'beam_spacing'):
            config_field = 'hardware_revision' if field == 'revision' else field
            if override and config_field in lidar_cfg:
                values[field], sources[field] = lidar_cfg[config_field], 'config_override'
            elif field in hardware:
                values[field], sources[field] = hardware[field], 'manifest.hardware'
            elif legacy.get(field) is not None:
                values[field], sources[field] = legacy[field], 'manifest.native'
            elif config_field in lidar_cfg:
                values[field], sources[field] = lidar_cfg[config_field], 'legacy_config_fallback'
        def validate(field, valid, required=False):
            if required and field not in values:
                raise ValueError(f'devices.{stream}.hardware.{field}: missing from recorded device and fallback')
            if field in values and not valid(values[field]):
                raise ValueError(f'devices.{stream}.hardware.{field}: invalid value')

        validate('channels', lambda x: type(x) is int and 0 < x <= 65536, required=True)
        validate('horizontal_resolution', lambda x: type(x) is int and x > 0)
        validate('min_range_m', lambda x: type(x) in (int, float) and isfinite(x) and x >= 0, required=True)
        validate('rotation_hz', lambda x: type(x) in (int, float) and isfinite(x) and x > 0, required=True)
        validate('beam_spacing', lambda x: x == 'uniform')
        resolved[stream] = DeviceParameters(values, sources)
    return resolved


def lidar_provenance(devices: dict[str, DeviceParameters]) -> dict:
    return {stream: device.result() for stream, device in devices.items()}


@dataclass(frozen=True)
class LidarProfile:
    """Emulated device. ring_elevation_deg: native channel ID -> elevation (from the capture manifest)."""
    channels: int
    min_range_m: float
    ring_elevation_deg: tuple

    @classmethod
    def from_config(cls, lidar_cfg: dict, device_meta: dict) -> 'LidarProfile':
        # Device table first (complete); measured medians miss rings that returned nothing.
        el = device_meta.get('emitter_elevation_deg_attr') or device_meta['ring_elevation_deg']
        if any(v is None for v in el):
            raise ValueError('ring elevation table incomplete; capture must record emitter_elevation_deg_attr')
        return cls(int(lidar_cfg['channels']), float(lidar_cfg['min_range_m']), tuple(el))

    def kept_rings(self) -> np.ndarray:
        """Uniform subset: native rings sorted by elevation, every k-th (k = native / channels)."""
        native = len(self.ring_elevation_deg)
        if native % self.channels:
            raise ValueError(f'{native} native rings cannot be thinned uniformly to {self.channels}')
        order = np.argsort(self.ring_elevation_deg)[::-1]          # top beam first
        return np.sort(order[::native // self.channels])

    @functools.cached_property
    def ring_lut(self) -> np.ndarray:
        """Boolean lookup by native ring ID (65536 entries covers the uint16 field)."""
        lut = np.zeros(1 << 16, bool)
        lut[self.kept_rings()] = True
        return lut


def select_mask(points: np.ndarray, profile: LidarProfile | None) -> np.ndarray:
    """Boolean mask of points the emulated device would report (ring subset and min range)."""
    if profile is None:
        return np.ones(len(points), bool)
    keep = profile.ring_lut[points['ring']]
    if profile.min_range_m > 0:
        rng = np.sqrt(points['x'].astype(float) ** 2 + points['y'] ** 2 + points['z'] ** 2)
        keep &= rng >= profile.min_range_m
    return keep


def select_points(points: np.ndarray, profile: LidarProfile | None) -> np.ndarray:
    """Apply the emulated device: drop rings outside the subset and returns closer than min_range."""
    return points[select_mask(points, profile)]


def sensor_to_portal(points: np.ndarray, T: np.ndarray) -> np.ndarray:
    """N x 3 portal-frame coordinates (float64)."""
    p = np.c_[points['x'], points['y'], points['z']].astype(float)
    return p @ T[:3, :3].T + T[:3, 3]
