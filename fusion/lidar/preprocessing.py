"""Apply a device profile, segment the scan into objects, and isolate the cart's returns.

Until 2026-12-18 this module answered "which returns are the cart?" by geometry alone: keep whatever
falls inside a narrow corridor over the track, then drop whatever the empty-track background also
contains. Everything surviving was handed to the cart pipeline, which made "the cart" mean "anything in
the corridor that was not there during the empty-track pass" -- so an inspection robot walking past was
fused into the cart cloud.

Now the scan is segmented into objects and only the cart's cluster feeds the cart pipeline; the other
clusters come back as tracks. See fusion/lidar/clustering.py for how the objects are found and
fusion/lidar/tracking.py for why the identification asks "is this the cart?" rather than "what is
this?".

Background subtraction is kept, but demoted. It no longer decides what the cart is -- it only removes
returns already known to be static before clustering, which is cheap and keeps the walls from being
re-clustered every scan. Fusion works without it (`background=None`), at some cost in clustering time.
"""
from __future__ import annotations

import numpy as np

from portal_core import LidarProfile, select_mask

from fusion.lidar.background import Background
from fusion.lidar.clustering import segment
from fusion.lidar.tracking import CartIdentifier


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
        self.seg = cfg.get('segmentation') or {}
        self.segmentation_enabled = bool(self.seg.get('enabled'))
        self._identifier = CartIdentifier(portal_cfg, self.seg) if self.segmentation_enabled else None
        self.last_tracks: list[dict] = []

    def process(self, stream: str, points: np.ndarray, t_end: float | None = None
                ) -> tuple[np.ndarray, np.ndarray, int]:
        """Return the cart's XYZ, the aligned acquisition times, and the device-filtered point count.

        Other objects found in the scan are left in `last_tracks` rather than returned: the stages that
        follow (motion, accumulation, colour, thermal) are all about the cart, and handing them a second
        object would corrupt exactly the measurements this split exists to protect.

        `t_end` is the scan's end time; segmentation uses it to measure how fast each tracked object is
        travelling, which is what separates the cart from anything standing beside it.
        """
        mask = select_mask(points, self.profiles[stream])
        T = self.transforms[stream]
        p = np.column_stack([points['x'][mask], points['y'][mask], points['z'][mask]]).astype(float)
        xyz = p @ T[:3, :3].T + T[:3, 3]
        times = points['t'][mask]
        if not self.segmentation_enabled:
            return self._corridor(xyz, times, int(mask.sum()))
        return self._segmented(xyz, times, int(mask.sum()), t_end)

    def _corridor(self, xyz, times, profile_points):
        """The pre-2026-12-18 path: corridor box then background subtraction. Kept for comparison runs."""
        z0, z1 = self.z_range
        keep = (np.abs(xyz[:, 1]) <= self.half_y) & (xyz[:, 2] >= z0) & (xyz[:, 2] <= z1)
        keep &= (xyz[:, 0] >= self.x_edges[0]) & (xyz[:, 0] <= self.x_edges[-1])
        keep = self._subtract_background(xyz, keep)
        self.last_tracks = []
        return xyz[keep], times[keep], profile_points

    def _segmented(self, xyz, times, profile_points, t_end):
        s = self.seg
        # Coarse box first, purely to bound the clustering cost. It is deliberately much wider than the
        # old corridor so that an object beside the track is still clustered and reported as a track
        # instead of being silently discarded before anything can see it.
        keep = ((np.abs(xyz[:, 1]) <= s['prefilter_abs_y_m'])
                & (xyz[:, 2] <= s['prefilter_z_max_m'])
                & (xyz[:, 0] >= self.x_edges[0]) & (xyz[:, 0] <= self.x_edges[-1]))
        keep = self._subtract_background(xyz, keep)
        idx = np.flatnonzero(keep)
        clusters, _ = segment(xyz[idx], ground_z=s['ground_z_m'], ground_tolerance=s['ground_tolerance_m'],
                              voxel_m=s['cluster_voxel_m'], min_points=s['cluster_min_points'])
        track_ids = None if t_end is None else self._identifier.track(clusters, float(t_end))
        best, reasons = self._identifier.choose(clusters, track_ids)
        self.last_tracks = [
            c.as_dict(track_id=None if track_ids is None else track_ids[i],
                      vx=None if track_ids is None else self._identifier.speed_of(track_ids[i]),
                      is_cart=(i == best),
                      rejected=None if i == best else '; '.join(reasons[i]))
            for i, c in enumerate(clusters)
        ]
        if best is None:
            empty = np.zeros((0, 3), dtype=np.float64)
            return empty, times[:0], profile_points
        members = idx[clusters[best].index]
        return xyz[members], times[members], profile_points

    def _subtract_background(self, xyz: np.ndarray, keep: np.ndarray) -> np.ndarray:
        """Drop returns the empty-track pass already contains, and cache them for display."""
        if self.background is None:
            self.last_removed_bg = np.zeros((0, 3), dtype=np.float64)
            return keep
        idx = np.flatnonzero(keep)
        bg_mask = self.background.contains(xyz[idx])
        self.last_removed_bg = xyz[idx[bg_mask]]
        keep = keep.copy()
        keep[idx[bg_mask]] = False
        return keep
