"""Apply a device profile and isolate foreground returns in the portal frame."""
from __future__ import annotations

import numpy as np

from portal_core import LidarProfile, select_points, sensor_to_portal

from .background import Background


class ScanPreprocessor:
    def __init__(self, profiles: dict[str, LidarProfile], transforms: dict[str, np.ndarray],
                 cfg: dict, portal_cfg: dict, background: Background | None):
        self.profiles = profiles
        self.transforms = transforms
        self.background = background
        cart, env = portal_cfg['cart'], portal_cfg['envelope']
        self.half_y = cart['width_y'] / 2 + env['lateral_tolerance']
        self.z_range = (cfg['corridor_z_floor_m'], cart['height'] + env['vertical_tolerance'])
        x0, x1 = cfg['corridor_x_m']
        step = cfg['motion_bin_m']
        self.x_edges = np.arange(x0, x1 + step, step)

    def process(self, stream: str, points: np.ndarray) -> tuple[np.ndarray, np.ndarray, int]:
        """Return foreground XYZ, aligned acquisition times, and the device-filtered point count."""
        selected = select_points(points, self.profiles[stream])
        xyz = sensor_to_portal(selected, self.transforms[stream])
        z0, z1 = self.z_range
        keep = (np.abs(xyz[:, 1]) <= self.half_y) & (xyz[:, 2] >= z0) & (xyz[:, 2] <= z1)
        keep &= (xyz[:, 0] >= self.x_edges[0]) & (xyz[:, 0] <= self.x_edges[-1])
        # Limit the background lookup to points inside the corridor.
        if self.background is not None:
            idx = np.flatnonzero(keep)
            keep[idx[self.background.contains(xyz[idx])]] = False
        return xyz[keep], selected['t'][keep], len(selected)

    def removed_background(self, stream: str, points: np.ndarray) -> np.ndarray:
        """Return portal-frame XYZ of device-selected points matched by the static background model."""
        if self.background is None or len(points) == 0:
            return np.zeros((0, 3), dtype=np.float64)
        selected = select_points(points, self.profiles[stream])
        if len(selected) == 0:
            return np.zeros((0, 3), dtype=np.float64)
        xyz = sensor_to_portal(selected, self.transforms[stream])
        mask = self.background.contains(xyz)
        return xyz[mask]
