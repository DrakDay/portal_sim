"""Apply a device profile and isolate foreground returns in the portal frame."""
from __future__ import annotations

import numpy as np

from portal_core import LidarProfile, select_mask

from fusion.lidar.background import Background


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
        self.last_removed_bg = np.zeros((0, 3), dtype=np.float64)

    def process(self, stream: str, points: np.ndarray) -> tuple[np.ndarray, np.ndarray, int]:
        """Return foreground XYZ, aligned acquisition times, and the device-filtered point count."""
        # Same result as sensor_to_portal(select_points(...)) without copying every field of the structured scan.
        mask = select_mask(points, self.profiles[stream])
        T = self.transforms[stream]
        p = np.column_stack([points['x'][mask], points['y'][mask], points['z'][mask]]).astype(float)
        xyz = p @ T[:3, :3].T + T[:3, 3]
        times = points['t'][mask]
        z0, z1 = self.z_range
        keep = (np.abs(xyz[:, 1]) <= self.half_y) & (xyz[:, 2] >= z0) & (xyz[:, 2] <= z1)
        keep &= (xyz[:, 0] >= self.x_edges[0]) & (xyz[:, 0] <= self.x_edges[-1])
        # Limit the background lookup to points inside the corridor and cache the matched subset for display.
        if self.background is not None:
            idx = np.flatnonzero(keep)
            bg_mask = self.background.contains(xyz[idx])
            self.last_removed_bg = xyz[idx[bg_mask]]
            keep[idx[bg_mask]] = False
        else:
            self.last_removed_bg = np.zeros((0, 3), dtype=np.float64)
        return xyz[keep], times[keep], int(mask.sum())
