"""Focused tests for the online stages and the shared scan merge."""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from fusion.lidar.accumulation import CartAccumulator
from fusion.lidar.background import Background
from fusion.voxel_grid import voxel_keys
from fusion.lidar.motion import MotionEstimator
from fusion.lidar.preprocessing import ScanPreprocessor
from portal_core import LIDAR_DTYPE, LidarProfile, Run, RunWriter
from portal_core.config import load_config
from portal_core.sensors.lidar import resolve_lidar_devices
from portal_core.runs.truth import HitClasses, sensor_ids_from_instances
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


class EndOfPassAccumulationTests(unittest.TestCase):
    def test_abrupt_stop_and_corridor_exit_keep_cart_length_and_pose_stable(self):
        from fusion.online import OnlineLidarFusion
        from portal_core.config import ConfigError

        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'fusion': {'lidar_online': {'min_accumulate_speed_mps': -0.1}}})
        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'fusion': {'lidar_online': {'max_accumulate_register_delta_m': 0.0}}})

        cfg = load_config(environ={}).as_dict()
        lidar_cfg = cfg['sensors']['lidar']
        portal_cfg = dict(cart=dict(width_y=cfg['portal']['cart']['width_y'],
                                    height=cfg['portal']['cart']['height']),
                          envelope=cfg['portal']['envelope'])
        elev = list(np.linspace(-44.5, 44.5, 64))
        manifest = {
            'pass_id': 'pass_exit_unit',
            'devices': {
                s: {'kind': 'lidar', 'scan_period_ns': 100_000_000, 'emitter_elevation_deg_attr': elev,
                    'hardware': {'channels': 64, 'min_range_m': 0.0, 'rotation_hz': 10.0}}
                for s in ('lidar_left', 'lidar_right')
            },
            'calibration': {
                s: {'frame_id': f'portal/{s}', 'sensor_to_portal': np.eye(4).tolist()}
                for s in ('lidar_left', 'lidar_right')
            },
        }
        rng = np.random.default_rng(7)
        body = np.column_stack([rng.uniform(-0.38, 0.38, 400),
                                rng.uniform(-0.45, 0.45, 400),
                                rng.uniform(0.02, 0.27, 400)])

        # (a) Fast cart (0.6 m/s) abruptly stops for 2.5 s -> registration loses lock; cloud must NOT smear to 2.5 m
        #     and window displacement must freeze rather than dead-reckon into space.
        f_fast = OnlineLidarFusion(manifest, lidar_cfg, cfg['fusion'], portal_cfg, None)
        mid_L = None
        disp_at_stop = None
        for w in range(45):
            t0 = 1.0 + 0.1 * w
            for stream, off in (('lidar_left', 0.085), ('lidar_right', 0.015)):
                t_pts = t0 + off + np.linspace(-0.005, 0.005, len(body))
                x_cart = np.where(t_pts <= 3.0, -0.8 + 0.6 * (t_pts - 1.0), -0.8 + 0.6 * 2.0)
                pts = np.zeros(len(body), LIDAR_DTYPE)
                pts['x'], pts['y'], pts['z'] = body[:, 0] + x_cart, body[:, 1], body[:, 2]
                pts['t'], pts['ring'], pts['intensity'] = t_pts, np.arange(len(body)) % 64, 0.4
                r = f_fast.process(dict(stream=stream, entry=dict(t_start=t0, t_end=t0 + 0.1), points=pts, published_wall=0.0))
            if w == 15:
                mid_L = f_fast.cart_dimensions()['length_m']
            if w == 22:
                disp_at_stop = r['displacement']
        end_dims = f_fast.cart_dimensions()
        self.assertIsNotNone(mid_L)
        self.assertAlmostEqual(end_dims['length_m'], mid_L, delta=0.02)
        self.assertAlmostEqual(f_fast.results[-1]['displacement'], disp_at_stop, delta=0.02)

        # (b) Normal 0.25 m/s pass followed by 1.5 s stationary tail with stray corridor noise far from the cart:
        #     accumulation freezes once stopped, so neither robust nor raw length grows.
        f_stop = OnlineLidarFusion(manifest, lidar_cfg, cfg['fusion'], portal_cfg, None)
        stray_rail = np.array([[-1.45, 0.40, 0.005], [-1.44, 0.40, 0.005], [-1.46, 0.40, 0.005]])
        mid_L_s = None
        vox_before_tail = None
        for w in range(40):
            t0 = 1.0 + 0.1 * w
            for stream, off in (('lidar_left', 0.085), ('lidar_right', 0.015)):
                t_pts = t0 + off + np.linspace(-0.005, 0.005, len(body))
                x_cart = np.where(t_pts <= 3.5, -0.8 + 0.25 * (t_pts - 1.0), -0.8 + 0.25 * 2.5)
                xyz = np.column_stack([body[:, 0] + x_cart, body[:, 1], body[:, 2]])
                tt = t_pts
                if w >= 26:  # stationary tail with leaked static rail hits 1.5 m behind the cart
                    xyz = np.vstack([xyz, stray_rail])
                    tt = np.concatenate([tt, np.full(len(stray_rail), t0 + off)])
                pts = np.zeros(len(xyz), LIDAR_DTYPE)
                pts['x'], pts['y'], pts['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
                pts['t'], pts['ring'], pts['intensity'] = tt, np.arange(len(xyz)) % 64, 0.4
                f_stop.process(dict(stream=stream, entry=dict(t_start=t0, t_end=t0 + 0.1), points=pts, published_wall=0.0))
            if w == 20:
                mid_L_s = f_stop.cart_dimensions()['length_m']
            if w == 27:
                vox_before_tail = len(f_stop.cart_cloud())
        c_stop = f_stop.cart_cloud()
        dims_stop = f_stop.cart_dimensions(c_stop)
        raw_L_stop = float(c_stop[:, 0].max() - c_stop[:, 0].min())
        self.assertAlmostEqual(dims_stop['length_m'], mid_L_s, delta=0.02)
        self.assertAlmostEqual(raw_L_stop, mid_L_s, delta=0.03)
        self.assertEqual(len(c_stop), vox_before_tail)               # zero voxels added while stopped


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
