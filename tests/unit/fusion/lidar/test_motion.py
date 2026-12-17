"""fusion/lidar/motion.py: 1-DoF motion from profile correlation and registration."""
from __future__ import annotations

import unittest
from unittest.mock import patch

import numpy as np

from fusion.lidar.motion import MotionEstimator
from fusion.voxel_grid import voxel_keys
from portal_core.config import load_config


class MotionEstimatorTests(unittest.TestCase):
    def setUp(self):
        cfg = load_config(environ={}, overrides={'fusion': {'lidar_online': {
            'min_foreground_points': 3, 'motion_bin_m': 0.125,
        }}}).as_dict()['fusion']['lidar_online']
        self.motion = MotionEstimator(cfg, np.arange(-2, 2.125, 0.125), (-0.02, 0.3), {'slow': 10, 'fast': 20})
        self.fg = np.array([[-0.4375, 0.0, 0.05], [-0.1875, 0.0, 0.14], [0.3125, 0.0, 0.1]])

    def test_bootstrap_uses_same_stream_and_compensates_each_point_time(self):
        empty_model = np.empty(0, dtype=np.int64)
        times = np.array([1.0, 1.02, 1.04])
        moved = self.fg + [0.25, 0.0, 0.0]
        self.assertEqual(self.motion.estimate('slow', self.fg, times, empty_model), (None, None))
        self.assertEqual(self.motion.estimate('fast', self.fg, times + 0.25, empty_model), (None, None))
        speed, displacement = self.motion.estimate('slow', moved, times + 0.5, empty_model)
        self.assertAlmostEqual(speed, 0.5, places=2)
        np.testing.assert_allclose(displacement, speed * (times - times.min()))

    def test_registration_speed_uses_each_stream_rotation_rate(self):
        self.motion.v_est = 0.25
        self.motion.track = (0.0, 0.0)
        model = voxel_keys(self.fg, 0.01)
        with patch.object(self.motion, '_register', return_value=0.01):
            for stream in ('slow', 'fast'):
                self.motion.estimate(stream, self.fg, np.full(3, 0.1), model)
            slow_speed, _ = self.motion.estimate('slow', self.fg, np.full(3, 0.13), model)
            fast_speed, _ = self.motion.estimate('fast', self.fg, np.full(3, 0.13), model)
        self.assertIsNone(slow_speed)  # 30 ms < half of a 10 Hz period.
        self.assertIsNotNone(fast_speed)  # 30 ms > half of a 20 Hz period.
        self.assertAlmostEqual(fast_speed, 0.25 + 0.02 / 0.03)

    def test_unregistered_scan_does_not_accumulate_or_advance_track(self):
        self.motion.v_est = 0.5
        self.motion.track = (1.0, 0.25)
        model = voxel_keys(self.fg, 0.01)
        with patch.object(self.motion, '_register', return_value=None):
            v_scan, disp = self.motion.estimate('slow', self.fg, np.full(3, 1.1), model)
        self.assertIsNone(v_scan)
        self.assertIsNone(disp)
        self.assertFalse(self.motion.last_registered)
        self.assertEqual(self.motion.track, (1.0, 0.25))

    def test_stall_and_large_register_delta_freeze_accumulation(self):
        model = voxel_keys(self.fg, 0.01)
        # Large registration jump (abrupt stop overshoot > max_accumulate_register_delta_m) updates track but skips accumulation
        self.motion.v_est = 0.25
        self.motion.track = (1.0, 0.25)
        with patch.object(self.motion, '_register', return_value=-0.035):
            _, disp_jump = self.motion.estimate('slow', self.fg, np.full(3, 1.1), model)
        self.assertTrue(self.motion.last_registered)
        self.assertIsNone(disp_jump)
        self.assertAlmostEqual(self.motion.last_delta, -0.035)

        # Near-zero speed (< min_accumulate_speed_mps) freezes accumulation so stationary noise cannot build false voxels
        self.motion.v_hist = [0.01]
        self.motion.v_est = 0.01
        self.motion.track = (2.0, 0.50)
        self.motion.reg_prev['slow'] = (2.0, 0.50)
        with patch.object(self.motion, '_register', return_value=0.0):
            v_stall, disp_stall = self.motion.estimate('slow', self.fg, np.full(3, 2.1), model)
        self.assertTrue(self.motion.last_registered)
        self.assertAlmostEqual(v_stall, 0.01)
        self.assertIsNone(disp_stall)


class ProfileCorrelation(unittest.TestCase):
    """Profile correlation at the edges of the search window."""

    def test_lags_beyond_profile_length_are_zero(self):
        a = np.zeros((4, 2), np.float32)
        a[1, 0] = 1
        cc = MotionEstimator._correlation(a, a, 6)
        self.assertEqual(len(cc), 13)
        np.testing.assert_array_equal(cc[:2], [0.0, 0.0])
        np.testing.assert_array_equal(cc[-2:], [0.0, 0.0])
