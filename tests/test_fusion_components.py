"""Focused tests for the online stages and the shared scan merge."""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from fusion.accumulation import CartAccumulator
from fusion.background import Background, voxel_keys
from fusion.motion import MotionEstimator
from fusion.preprocessing import ScanPreprocessor
from portal_core import LIDAR_DTYPE, LidarProfile, Run, RunWriter
from portal_core.config import load_config
from portal_core.lidar import resolve_lidar_devices
from portal_core.truth import HitClasses, sensor_ids_from_instances
from tools.pointcloud_view import load_frames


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
        stage = ScanPreprocessor({'left': profile}, {'left': transform}, cfg['fusion']['lidar_online'],
                                 cfg['portal'], background)
        xyz, times, count = stage.process('left', points)
        self.assertEqual(count, 3)
        np.testing.assert_array_equal(xyz, [[0.75, 0, 0.125]])
        np.testing.assert_array_equal(times, points['t'][:1])
        self.assertEqual(times.dtype, np.float64)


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


class CartAccumulatorTests(unittest.TestCase):
    def test_counts_each_voxel_once_per_scan_and_preserves_first_observation(self):
        acc = CartAccumulator(voxel_m=0.1, min_observations=2)
        points = np.array([[0.32, 0.0, 0.13], [0.44, 0.0, 0.13], [0.67, 0.0, 0.13]])
        self.assertEqual(acc.add(points, np.array([0.20, 0.30, 0.30]), source=0), 2)
        self.assertEqual(acc.cloud().shape, (0, 4))
        self.assertEqual(acc.add(np.array([[0.41, 0, 0.13]]), np.array([0.28]), source=1), 0)
        np.testing.assert_allclose(acc.cloud(), [[0.12, 0, 0.13, 0]])
        np.testing.assert_allclose(acc.cloud(1), [[0.12, 0, 0.13, 0], [0.37, 0, 0.13, 0]])
        np.testing.assert_array_equal(acc.model_keys, sorted(acc.keys))


class ScanMergeTests(unittest.TestCase):
    def test_viewer_preserves_source_ring_and_hit_alignment_across_scans(self):
        streams = ('lidar_left', 'lidar_right')
        points = np.zeros(2, dtype=LIDAR_DTYPE)
        points['x'], points['ring'], points['t'] = [0.25, 0.5], [0, 1], [1.0, 1.05]
        device = dict(kind='lidar', native_channels=2, emitter_elevation_deg_attr=[10.0, -10.0],
                      hardware=dict(channels=1))
        with tempfile.TemporaryDirectory() as temp:
            writer = RunWriter(Path(temp))
            calibration = {}
            for i, stream in enumerate(streams):
                transform = np.eye(4)
                transform[1, 3] = i
                calibration[stream] = dict(sensor_to_portal=transform.tolist())
                writer.write_lidar_scan(stream, points, 1.0, 1.1, {})
                writer.write_lidar_hits(stream, 1.0, np.array([i, 1 - i], dtype=np.uint16))
            writer.write_hit_prims({'0': '<GS>', '1': '/World/Cart/test'})
            writer.finish(dict(streams={s: dict(kind='lidar') for s in streams},
                               devices=dict.fromkeys(streams, device), calibration=calibration))
            run = Run(Path(temp) / writer.pass_id)
            config = load_config(environ={})
            cfg = config.as_dict()
            devices = resolve_lidar_devices(run.manifest, cfg['sensors']['lidar'])
            crop = dict(min=[-2, -2, -2], max=[2, 2, 2])
            classes = HitClasses(config.hit_classes, cfg['scene']['paths'], sensor_ids=sensor_ids_from_instances(cfg['sensors']['instances']))
            names, (frame,) = load_frames(run, False, crop, 0, 1, devices=devices, hit_classes=classes)
        self.assertEqual(names, list(streams))
        np.testing.assert_array_equal(frame['xyz'], [[250, 0, 0], [250, 1000, 0]])
        np.testing.assert_array_equal(frame['src'], [0, 1])
        np.testing.assert_array_equal(frame['ring'], [0, 0])
        np.testing.assert_array_equal(frame['cls'], [0, 1])
        self.assertEqual(frame['counts'], dict.fromkeys(streams, 1))
