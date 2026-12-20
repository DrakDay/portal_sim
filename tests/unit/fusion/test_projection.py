"""fusion/projection.py: the occlusion z-buffer shared by the RGB and thermal stages."""
from __future__ import annotations

import unittest

import numpy as np

from fusion.projection import depth_buffer, dilate_cells_for_depth, visible_in_camera
from tests.fixtures.rgb_colouring import H, W, down_camera, projection, shipped_camera_calibrations


class DepthBuffer(unittest.TestCase):
    """Occlusion z-buffer: nearest depth per cell, dilation scaled by depth."""

    def test_depth_buffer_min_and_dilation(self):
        grid, scale = depth_buffer(np.array([10.0, 10.5]), np.array([10.0, 10.2]), np.array([2.0, 1.0]), W, H, 32, 0)
        self.assertEqual(grid[5, 5], 1.0)
        self.assertEqual(np.isfinite(grid).sum(), 1)
        grid, _ = depth_buffer(np.array([10.0]), np.array([10.0]), np.array([1.0]), W, H, 32, 1)
        self.assertEqual(np.isfinite(grid).sum(), 9)
        view = visible_in_camera(np.array([[0.0, 0.0, 0.0], [5.0, 0.0, 0.0]]), np.zeros((0, 3)),
                                 down_camera([0, 0, 2.0]), projection(), voxel_m=0.01)
        self.assertEqual(view['visible'].tolist(), [True, False])               # outside the image

    def test_dilate_cells_scales_with_depth_and_respects_cap(self):
        calibs = shipped_camera_calibrations('dataset')
        left_intr = calibs['rgb_left']['intrinsics']
        top_intr = calibs['rgb_top']['intrinsics']
        left_scale = 128 / float(left_intr['width'])
        top_scale = 128 / float(top_intr['width'])
        r_left = dilate_cells_for_depth(np.array([0.227, 0.90]), left_intr['fx'], left_intr['fy'], left_scale, 0.0075, 12)
        r_top = dilate_cells_for_depth(np.array([0.669]), top_intr['fx'], top_intr['fy'], top_scale, 0.0075, 12)
        self.assertGreater(int(r_left[0]), int(r_top[0]))      # close side camera needs wider cell radius than top
        self.assertGreater(int(r_left[0]), int(r_left[1]))     # near surface dilates more cells than far surface
        r_cap = dilate_cells_for_depth(np.array([0.05]), left_intr['fx'], left_intr['fy'], left_scale, 0.01, 12)
        self.assertEqual(int(r_cap[0]), 12)
        r_zero = dilate_cells_for_depth(np.array([0.227]), left_intr['fx'], left_intr['fy'], left_scale, 0.0, 12)
        self.assertEqual(int(r_zero[0]), 0)
