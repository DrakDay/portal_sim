"""Hardware profile applied to native simulated scans: channel subset and minimum range."""
from __future__ import annotations

import functools
from dataclasses import dataclass

import numpy as np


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
