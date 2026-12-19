"""fusion/lidar/preprocessing.py: hardware profile, corridor and background removal of one scan.

These cases cover the corridor path, which 2026-12-18 kept alongside segmentation for comparison runs.
They feed handfuls of individually placed returns, which cannot be clustered into objects -- the
segmentation path is exercised against whole recorded scans in test_segmentation.py instead -- so each
one turns segmentation off explicitly rather than inheriting whatever config/fusion/fusion.yaml currently says.
"""
from __future__ import annotations

import unittest

import numpy as np

from fusion.lidar.background import Background
from fusion.lidar.preprocessing import ScanPreprocessor
from fusion.voxel_grid import voxel_keys
from portal_core import LIDAR_DTYPE, LidarProfile
from portal_core.config import load_config
from tests.fixtures.repository import CFG


class ScanPreprocessorTests(unittest.TestCase):
    def test_keeps_times_aligned_after_profile_corridor_and_background(self):
        cfg = load_config(environ={}).as_dict()
        profile = LidarProfile(1, 0.2, (15.0, -15.0))
        transform = np.eye(4)
        transform[0, 3] = 0.5
        points = np.zeros(5, dtype=LIDAR_DTYPE)
        points['x'] = [0.25, 0.65, 0.65, 0.5, 0.1]
        points['y'] = [0, 1.5, 0, 0, 0]
        points['z'] = 0.125
        points['ring'] = [0, 0, 0, 1, 0]
        points['t'] = [1.000000001, 1.01, 1.02, 1.03, 1.04]
        background = Background(voxel_keys(np.array([[1.15, 0.0, 0.125]]), 0.1), 0.1, {})
        online = {**cfg['fusion']['lidar_online'],
                  'segmentation': {**cfg['fusion']['lidar_online']['segmentation'], 'enabled': False}}
        stage = ScanPreprocessor({'left': profile}, {'left': transform}, online,
                                 cfg['portal'], background)
        xyz, times, count = stage.process('left', points)
        self.assertEqual(count, 3)
        np.testing.assert_array_equal(xyz, [[0.75, 0, 0.125]])
        np.testing.assert_array_equal(times, points['t'][:1])
        self.assertEqual(times.dtype, np.float64)

    def test_preprocessor_caches_removed_bg_from_single_pass(self):
        from fusion.lidar.background import Background
        from fusion.voxel_grid import voxel_keys
        from fusion.lidar.preprocessing import ScanPreprocessor
        from portal_core import LidarProfile

        profiles = {'lidar_left': LidarProfile(channels=16, min_range_m=0.05, ring_elevation_deg=tuple(range(16)))}
        transforms = {'lidar_left': np.eye(4)}
        portal_cfg = dict(cart=dict(width_y=0.94, height=0.27, length_x=0.59),
                          envelope=CFG.as_dict()['portal']['envelope'])
        bg = Background(voxel_keys(np.array([[0.05, 0.25, 0.15]], dtype=np.float64), 0.1), voxel=0.1, source={})
        online = {**CFG.as_dict()['fusion']['lidar_online']}
        online['segmentation'] = {**online['segmentation'], 'enabled': False}
        pre = ScanPreprocessor(profiles, transforms, online, portal_cfg, bg)
        pts = np.zeros(3, LIDAR_DTYPE)
        # point 0: inside bg voxel (0,2,1) -> corridor & background; point 1: foreground inside corridor;
        # point 2: outside corridor (x=5.0)
        pts['x'] = [0.05, 0.35, 5.0]
        pts['y'] = [0.25, 0.05, 0.0]
        pts['z'] = [0.15, 0.25, 0.15]
        pts['t'] = [1.0, 1.0, 1.0]
        pts['intensity'] = [0.3, 0.3, 0.3]
        pts['ring'] = [1, 1, 1]
        fg, _t, n_sel = pre.process('lidar_left', pts)
        self.assertEqual(n_sel, 3)
        self.assertEqual(len(fg), 1)
        np.testing.assert_allclose(fg[0], [0.35, 0.05, 0.25], atol=1e-6)
        self.assertEqual(len(pre.last_removed_bg), 1)
        np.testing.assert_allclose(pre.last_removed_bg[0], [0.05, 0.25, 0.15], atol=1e-6)
