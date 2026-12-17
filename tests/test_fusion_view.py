"""Deterministic unit tests for the unified Fusion View (projection, alignment/stale, replay auto-switch, layers, config)."""
from __future__ import annotations

import base64
import json
import shutil
import subprocess
import threading
import unittest
from pathlib import Path

import numpy as np

from portal_core import LIDAR_DTYPE
from portal_core.calibration.presentation import all_presentation_presets_calibration, presentation_camera_calibration
from portal_core.calibration.pinhole import camera_intrinsics, look_at_pose, project_point, rotmat_to_rpy_deg
from portal_core.config import ConfigError, load_config

ROOT = Path(__file__).resolve().parents[1]
CFG = load_config(environ={})


class OrbitPresetMatchesPresentation(unittest.TestCase):
    """User 2026-12-16: the 3D fusion default view looks from the same side as the Isaac overview camera."""

    def test_default_orbit_follows_overview_direction(self):
        import math
        orbit = CFG.viewer.display.orbit_presets[0]
        ov = CFG.presentation.presets[CFG.presentation.default_preset]
        d = np.asarray(ov.eye, float) - np.asarray(ov.target, float)
        yaw = math.degrees(math.atan2(d[1], d[0]))
        pitch = math.degrees(math.atan2(d[2], math.hypot(d[0], d[1])))
        self.assertLess(abs((orbit.yaw_deg - yaw + 180.0) % 360.0 - 180.0), 3.0, (orbit.yaw_deg, yaw))
        self.assertLess(abs(orbit.pitch_deg - pitch), 3.0, (orbit.pitch_deg, pitch))


def run_node(script: str, *args: str):
    node = shutil.which('node')
    if node is None:
        raise unittest.SkipTest('node not on PATH (optional test dependency for viewer JS unit tests)')
    proc = subprocess.run([node, '-e', script, *args], capture_output=True, text=True,
                          encoding='utf-8', errors='strict', check=False)
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout or '').strip()
        raise AssertionError(f'node exited with code {proc.returncode}: {detail}')
    return json.loads(proc.stdout)


class CameraCalibrationAndProjectionTests(unittest.TestCase):
    def test_known_camera_projects_known_3d_points_to_exact_pixels(self):
        # Camera at (+2, 0, 0) looking at (0, 0, 0) with world +Z up:
        # forward = (-1, 0, 0), right = forward x up = (0, +1, 0), cam_up = (0, 0, +1).
        intr = camera_intrinsics(1280, 720, focal_mm=12.0, horizontal_aperture_mm=20.955)
        pose = look_at_pose([2.0, 0.0, 0.0], [0.0, 0.0, 0.0])
        cam = dict(intrinsics=intr, pose=pose)
        fx = 1280.0 * 12.0 / 20.955
        self.assertAlmostEqual(intr['fx'], fx, places=9)
        self.assertAlmostEqual(intr['fy'], fx, places=9)
        self.assertEqual((intr['cx'], intr['cy']), (640.0, 360.0))

        # Target at optical centre (depth = 2.0 m)
        u, v, d = project_point([0.0, 0.0, 0.0], cam)
        self.assertAlmostEqual(u, 640.0, places=9)
        self.assertAlmostEqual(v, 360.0, places=9)
        self.assertAlmostEqual(d, 2.0, places=9)

        # +0.5 m along camera +right (world +Y) shifts pixel right by fx * 0.5 / 2.0
        u_r, v_r, d_r = project_point([0.0, 0.5, 0.0], cam)
        self.assertAlmostEqual(u_r, 640.0 + fx * 0.25, places=9)
        self.assertAlmostEqual(v_r, 360.0, places=9)
        self.assertAlmostEqual(d_r, 2.0, places=9)

        # +0.5 m along world +Z shifts pixel UP (smaller v) by fy * 0.5 / 2.0
        u_u, v_u, _ = project_point([0.0, 0.0, 0.5], cam)
        self.assertAlmostEqual(u_u, 640.0, places=9)
        self.assertAlmostEqual(v_u, 360.0 - fx * 0.25, places=9)

        # Behind camera returns None
        self.assertIsNone(project_point([2.5, 0.0, 0.0], cam))

    def test_presentation_camera_calibration_uses_config_and_follow_offset(self):
        pc = CFG.as_dict()['presentation']
        ov0 = presentation_camera_calibration(pc, 'overview', offset_x=0.0)
        ov1 = presentation_camera_calibration(pc, 'overview', offset_x=0.75)
        self.assertEqual(ov0['pose'], ov1['pose'])                # stationary preset ignores offset_x
        self.assertFalse(ov0['instrument'])
        self.assertEqual(ov0['frame'], 'portal')

        cf0 = presentation_camera_calibration(pc, 'cart_follow', offset_x=0.0)
        cf1 = presentation_camera_calibration(pc, 'cart_follow', offset_x=0.75)
        self.assertTrue(cf0['follow_cart'])
        self.assertAlmostEqual(cf1['pose']['eye'][0] - cf0['pose']['eye'][0], 0.75, places=9)
        self.assertAlmostEqual(cf1['pose']['target'][0] - cf0['pose']['target'][0], 0.75, places=9)
        self.assertEqual(cf1['pose']['eye'][1:], cf0['pose']['eye'][1:])

        all_cams = all_presentation_presets_calibration(pc)
        self.assertEqual(set(all_cams), set(pc['presets']))
        with self.assertRaises(KeyError):
            presentation_camera_calibration(pc, 'no_such_preset')

    def test_rotmat_to_rpy_deg_round_trip_and_gimbal_lock(self):
        from sim.scene_builder.authoring.geometry import rotmat_rpy_deg
        for rpy in ([0.0, 0.0, -90.0], [0.0, 0.0, 90.0], [15.5, -22.25, 37.5], [-170.0, 40.0, -135.0],
                    [0.0, 90.0, 0.0], [0.0, -90.0, 0.0], [10.0, 90.0, 25.0]):
            R = rotmat_rpy_deg(*rpy)
            got = rotmat_to_rpy_deg(R)
            R_rebuilt = rotmat_rpy_deg(*got)
            np.testing.assert_allclose(R_rebuilt, R, atol=1e-9)
            if abs(rpy[1]) < 89.0:
                np.testing.assert_allclose(got, rpy, atol=1e-9)


class FusionOverlayDataTests(unittest.TestCase):
    def test_cart_bbox_portal_is_derived_from_fusion_estimate_only(self):
        from fusion.lidar.accumulation import cart_bbox_portal
        dims = dict(length_m=0.76, width_m=0.94, height_m=0.27, min=[-0.98, -0.47, 0.0], max=[-0.22, 0.47, 0.27])
        bbox = cart_bbox_portal(dims, displacement=0.60, v_est=0.25, v_scan=0.24, t=2.8)
        self.assertEqual(bbox['source'], 'fusion_estimate')
        self.assertEqual(bbox['frame'], 'portal')
        np.testing.assert_allclose(bbox['min'], [-0.38, -0.47, 0.0])
        np.testing.assert_allclose(bbox['max'], [0.38, 0.47, 0.27])
        np.testing.assert_allclose(bbox['center'], [0.0, 0.0, 0.135])
        self.assertIsNone(cart_bbox_portal(None, 0.6, v_est=0.25, v_scan=0.25, t=1.0))
        self.assertIsNone(cart_bbox_portal(dims, None, v_est=0.25, v_scan=0.25, t=1.0))

    def test_shared_cloud_dimensions_rejects_leaked_rail_voxel_and_matches_m1(self):
        import tempfile
        from evaluation.m1_lidar import fusion_section
        from fusion.lidar.accumulation import cart_bbox_portal, cloud_dimensions

        # Dense 0.77 x 0.94 x 0.27 m cart cloud (2000 voxels) + 1 far leaked rail voxel at x = -2.258 m
        rng = np.random.default_rng(42)
        cart_pts = np.column_stack([
            rng.uniform(-1.16, -0.39, 2000),
            rng.uniform(-0.47, 0.47, 2000),
            rng.uniform(0.0, 0.27, 2000),
            np.zeros(2000),
        ])
        leaked_rail = np.array([[-2.2585, 0.3939, -0.0022, 0.0]])
        cloud = np.vstack([cart_pts, leaked_rail])

        pcts = CFG.fusion.lidar_online.extent_percentiles
        dims = cloud_dimensions(cloud, pcts)
        self.assertIsNotNone(dims)
        self.assertAlmostEqual(dims['length_m'], 0.77, delta=0.025)
        self.assertAlmostEqual(dims['width_m'], 0.94, delta=0.025)
        self.assertAlmostEqual(dims['height_m'], 0.27, delta=0.015)
        self.assertGreater(dims['min'][0], -1.20)                    # leaked -2.258m voxel excluded
        bbox = cart_bbox_portal(dims, displacement=1.20, v_est=0.25, v_scan=0.25, t=6.0)
        self.assertAlmostEqual(bbox['length_m'], dims['length_m'], places=9)
        self.assertAlmostEqual(bbox['min'][0], dims['min'][0] + 1.20, places=9)
        self.assertAlmostEqual(bbox['max'][0], dims['max'][0] + 1.20, places=9)

        with self.assertRaises(ValueError):
            cloud_dimensions(cloud, (99.5, 0.5))
        with self.assertRaisesRegex(ConfigError, 'increasing'):
            load_config(environ={}, overrides={'fusion': {'lidar_online': {'extent_percentiles': [99.5, 0.5]}}})

        # Confirm evaluation/m1_lidar.py::fusion_section uses the exact same shared function
        with tempfile.TemporaryDirectory() as tmp:
            tdir = Path(tmp)
            cart_dir = tdir / 'pass_fake'
            fdir = cart_dir / 'fusion_online_replay'
            fdir.mkdir(parents=True)
            manifest = dict(pass_id='pass_fake', plan=dict(motion_window_s=[1.0, 7.0], speed_mps=0.25, x_start=-0.8, x_end=0.8))
            (cart_dir / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
            res_json = dict(summary=dict(mode='replay', pass_id='pass_fake', scans=1,
                                         per_period_ms_p95=10.0, per_period_ms_max=10.0,
                                         periods_over_budget=0, budget_ms=100.0,
                                         latency_ms_p50=5.0, latency_ms_p95=5.0),
                            scans=[dict(t_start=3.0, v_est=0.25)])
            (fdir / 'results.json').write_text(json.dumps(res_json), encoding='utf-8')
            np.save(fdir / 'cart_cloud.npy', cloud)
            sec = fusion_section(cart_dir, fdir, [[-0.38, -0.47, 0.0], [0.39, 0.47, 0.27]],
                                 resources=CFG.resources, motion_margin_s=0.5, extent_percentiles=pcts)
            self.assertEqual(sec['cart_cloud']['extent_p0_5_p99_5_m'],
                             [round(dims['length_m'], 3), round(dims['width_m'], 3), round(dims['height_m'], 3)])

    def test_scan_preview_includes_per_point_range_and_intensity(self):
        from backend.state import scan_preview
        pts = np.zeros(4, LIDAR_DTYPE)
        pts['x'] = [1.0, 0.0, 3.0, 0.0]
        pts['y'] = [0.0, 2.0, 4.0, 0.0]
        pts['z'] = [0.0, 0.0, 0.0, 0.5]
        pts['intensity'] = [0.1, 0.2, 0.3, 0.4]
        prev = scan_preview(pts, np.eye(4), max_points=10)
        ranges = np.frombuffer(base64.b64decode(prev['range_b64']), '<f4')
        intens = np.frombuffer(base64.b64decode(prev['intensity_b64']), '<f4')
        np.testing.assert_allclose(ranges, [1.0, 2.0, 5.0, 0.5], atol=1e-6)
        np.testing.assert_allclose(intens, [0.1, 0.2, 0.3, 0.4], atol=1e-6)

    def test_client_config_and_display_schema_validation(self):
        from backend.client_config import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass='pass_0004', replay_pass=None)
        self.assertEqual(len(cc['instruments']), len(CFG.sensors.instances))
        self.assertIn('display', cc)
        self.assertEqual(cc['display']['alignment_warn_s'], CFG.viewer.display.alignment_warn_s)
        self.assertEqual(cc['display']['intensity_color_range'], list(CFG.viewer.display.intensity_color_range))
        self.assertEqual(cc['display']['fusion_bbox_fill_alpha'], CFG.viewer.display.fusion_bbox_fill_alpha)
        self.assertEqual(cc['display']['sensor_fov']['rgb_depth_m'], CFG.viewer.display.sensor_fov.rgb_depth_m)
        self.assertEqual(cc['display']['sensor_fov']['max_hfov_deg'], CFG.viewer.display.sensor_fov.max_hfov_deg)
        self.assertEqual(cc['display']['rgb_frustum']['top_plane_depth_m'], CFG.viewer.display.rgb_frustum.top_plane_depth_m)
        self.assertEqual(cc['display']['rgb_frustum']['side_plane_depth_m'], CFG.viewer.display.rgb_frustum.side_plane_depth_m)
        self.assertEqual(cc['display']['rgb_frustum']['default_opacity'], CFG.viewer.display.rgb_frustum.default_opacity)
        self.assertEqual(cc['display']['rgb_frustum']['grid_subdivisions'], CFG.viewer.display.rgb_frustum.grid_subdivisions)
        self.assertEqual(cc['display']['overlays'], dict(
            lidar_fov=False, rgb_frustum_outlines=False, coverage=False, sensor_markers=True))
        unc = cc['display']['uncoloured']
        self.assertEqual(unc['color'], CFG.viewer.display.uncoloured.color)
        self.assertEqual(unc['opacity'], CFG.viewer.display.uncoloured.opacity)
        self.assertEqual(unc['point_size_px'], CFG.viewer.display.uncoloured.point_size_px)
        # Default uncoloured style must be a muted dark/slate neutral, semi-transparent, and smaller than coloured points.
        rgb_u = [int(unc['color'][i:i + 2], 16) for i in (1, 3, 5)]
        self.assertLess(max(rgb_u), 160)
        self.assertLess(unc['opacity'], 0.85)
        self.assertGreater(unc['opacity'], 0.0)
        self.assertLess(unc['point_size_px'], 2.6)
        rgb_insts = [i for i in cc['instruments'] if i['type'] == 'rgb']
        self.assertGreater(len(rgb_insts), 0)
        for ri in rgb_insts:
            self.assertIsNotNone(ri['intrinsics'])
        self.assertIn('preset_cameras', cc['presentation'])
        self.assertIn('portal', cc)

        with self.assertRaisesRegex(ConfigError, 'hex colour'):
            load_config(environ={}, overrides={'viewer': {'display': {'colors': {'fusion_bbox': 'yellow'}}}})
        with self.assertRaisesRegex(ConfigError, 'increasing'):
            load_config(environ={}, overrides={'viewer': {'display': {'range_color_m': [3.0, 1.0]}}})
        with self.assertRaisesRegex(ConfigError, 'increasing'):
            load_config(environ={}, overrides={'viewer': {'display': {'intensity_color_range': [0.5, 0.1]}}})
        with self.assertRaisesRegex(ConfigError, 'fusion_bbox_fill_alpha'):
            load_config(environ={}, overrides={'viewer': {'display': {'fusion_bbox_fill_alpha': 1.5}}})
        with self.assertRaisesRegex(ConfigError, 'rgb_depth_m'):
            load_config(environ={}, overrides={'viewer': {'display': {'sensor_fov': {'rgb_depth_m': -0.5}}}})
        with self.assertRaisesRegex(ConfigError, 'top_plane_depth_m'):
            load_config(environ={}, overrides={'viewer': {'display': {'rgb_frustum': {'top_plane_depth_m': 0.0}}}})
        with self.assertRaisesRegex(ConfigError, 'default_opacity'):
            load_config(environ={}, overrides={'viewer': {'display': {'rgb_frustum': {'default_opacity': 1.5}}}})
        with self.assertRaisesRegex(ConfigError, 'grid_subdivisions'):
            load_config(environ={}, overrides={'viewer': {'display': {'rgb_frustum': {'grid_subdivisions': 0}}}})
        with self.assertRaisesRegex(ConfigError, 'lidar_fov'):
            load_config(environ={}, overrides={'viewer': {'display': {'overlays': {'lidar_fov': 'yes'}}}})
        with self.assertRaisesRegex(ConfigError, 'unknown key'):
            load_config(environ={}, overrides={'viewer': {'display': {'overlays': {'unknown_toggle': True}}}})
        with self.assertRaisesRegex(ConfigError, 'hex colour'):
            load_config(environ={}, overrides={'viewer': {'display': {'uncoloured': {'color': 'slate'}}}})
        with self.assertRaisesRegex(ConfigError, 'opacity'):
            load_config(environ={}, overrides={'viewer': {'display': {'uncoloured': {'opacity': 1.5}}}})
        with self.assertRaisesRegex(ConfigError, 'point_size_px'):
            load_config(environ={}, overrides={'viewer': {'display': {'uncoloured': {'point_size_px': 0.0}}}})
        with self.assertRaisesRegex(ConfigError, 'unknown key'):
            load_config(environ={}, overrides={'viewer': {'display': {'uncoloured': {'glow': True}}}})
        ov_cfg = load_config(environ={}, overrides={'viewer': {'display': {'overlays': {
            'lidar_fov': True, 'rgb_frustum_outlines': True, 'coverage': True, 'sensor_markers': False,
        }}}})
        cc_ov = build_client_config(ov_cfg, source_kind='live', bg_pass=None, replay_pass=None)
        self.assertEqual(cc_ov['display']['overlays'], dict(
            lidar_fov=True, rgb_frustum_outlines=True, coverage=True, sensor_markers=False))

    def test_fusion_worker_removed_bg_exception_still_emits_result(self):
        from backend.fusion_worker import FusionWorker

        emitted = []
        worker = FusionWorker(CFG.as_dict()['sensors']['lidar'], CFG.as_dict()['fusion'],
                              dict(cart=dict(width_y=0.94, height=0.27), envelope=CFG.as_dict()['portal']['envelope']),
                              background=object(), cloud_every_scans=10, cloud_max_points=100,
                              max_background_points=100, want_removed_bg=lambda: True,
                              on_result=lambda res, cloud, acq: emitted.append((res, cloud, acq)))
        try:
            class _StubFusion:
                _source_index = {'lidar_left': 0}

                def process(self, scan):
                    return dict(stream=scan['stream'], t_start=1.0, t_end=1.1, points=100, foreground=42,
                                v_scan=0.25, v_est=0.25, displacement=0.30, track_displacement=0.30, track_t=1.05,
                                bbox_portal=dict(frame='portal', min=[0.0, -0.4, 0.0], max=[0.6, 0.4, 0.25],
                                                 center=[0.3, 0.0, 0.125], length_m=0.6, width_m=0.8, height_m=0.25,
                                                 v_est=0.25, v_scan=0.25, t=1.1, source='fusion_estimate'),
                                accumulated=50, proc_s=0.002, latency_s=0.003)

                def cart_cloud(self):
                    return np.array([[-0.3, -0.4, 0.0, 0.0], [0.3, 0.4, 0.25, 0.0]], dtype=np.float64)

                def last_removed_background(self):
                    raise RuntimeError('forced removed_bg display error')

            worker.fusion = _StubFusion()
            acq = dict(generation='g1', epoch=1)
            worker.acq = acq
            with self.assertLogs('backend.fusion_worker', level='WARNING') as cm:
                worker._process(dict(stream='lidar_left'), acq)
            self.assertTrue(any('removed_bg display prep failed' in m for m in cm.output))
            self.assertEqual(len(emitted), 1)
            res, _cloud, got_acq = emitted[0]
            self.assertEqual(got_acq, acq)
            self.assertEqual(res['v_est'], 0.25)
            self.assertEqual(res['foreground'], 42)
            self.assertIsNotNone(res['bbox_portal'])
            self.assertIsNone(res['removed_bg'])
            self.assertEqual(worker.errors, 0)
            self.assertGreaterEqual(res['proc_ms'], 2.0)
        finally:
            worker.close()

    def test_fusion_worker_removed_bg_on_demand_and_requires_max_points(self):
        from backend.app import Gateway
        from backend.fusion_worker import FusionWorker

        with self.assertRaisesRegex(ValueError, 'max_background_points'):
            FusionWorker(CFG.as_dict()['sensors']['lidar'], CFG.as_dict()['fusion'],
                         dict(cart=dict(width_y=0.94, height=0.27), envelope=CFG.as_dict()['portal']['envelope']),
                         background=object(), cloud_every_scans=10, cloud_max_points=100,
                         max_background_points=None, on_result=lambda *a: None)

        requested = [False]
        emitted = []
        bg_calls = [0]
        worker = FusionWorker(CFG.as_dict()['sensors']['lidar'], CFG.as_dict()['fusion'],
                              dict(cart=dict(width_y=0.94, height=0.27), envelope=CFG.as_dict()['portal']['envelope']),
                              background=object(), cloud_every_scans=10, cloud_max_points=100,
                              max_background_points=100, want_removed_bg=lambda: requested[0],
                              on_result=lambda res, cloud, acq: emitted.append(res))
        try:
            class _StubFusion:
                _source_index = {'lidar_left': 0}

                def process(self, scan):
                    return dict(stream=scan['stream'], t_start=1.0, t_end=1.1, points=10, foreground=5,
                                v_scan=0.2, v_est=0.2, displacement=0.1, track_t=1.05,
                                accumulated=5, proc_s=0.001, latency_s=0.001)

                def cart_cloud(self):
                    return np.empty((0, 4), dtype=np.float64)

                def last_removed_background(self):
                    bg_calls[0] += 1
                    return np.array([[0.0, 0.1, 0.2], [0.1, 0.2, 0.3]], dtype=np.float64)

            worker.fusion = _StubFusion()
            acq = dict(generation='g1', epoch=1)
            worker.acq = acq
            worker._process(dict(stream='lidar_left'), acq)
            self.assertEqual(bg_calls[0], 0)
            self.assertIsNone(emitted[-1]['removed_bg'])

            requested[0] = True
            worker._process(dict(stream='lidar_left'), acq)
            self.assertEqual(bg_calls[0], 1)
            self.assertEqual(emitted[-1]['removed_bg']['points'], 2)
            self.assertEqual(emitted[-1]['removed_bg']['shown'], 2)
        finally:
            worker.close()

        gw = Gateway('replay', viewer_cfg=CFG.viewer, presets={}, instruments=[])
        code, body = gw.set_display_options({'removed_bg': True})
        self.assertEqual((code, body['removed_bg']), (200, True))
        self.assertTrue(gw.removed_bg_requested)
        gw.state.last_removed_bg['lidar_left'] = {'points': 2}
        code, body = gw.set_display_options({'removed_bg': False})
        self.assertEqual((code, body['removed_bg']), (200, False))
        self.assertEqual(gw.state.last_removed_bg, {})
        code, _ = gw.set_display_options({'removed_bg': 'yes'})
        self.assertEqual(code, 400)
        code, body = gw.set_display_options({'removed_bg': True, 'unknown_field': 123})
        self.assertEqual(code, 400)
        self.assertIn('unknown', body['error'])

    def test_scan_point_budget_validation_config_bounds_and_unbiased_rings(self):
        from backend.app import Gateway
        from backend.state import scan_preview

        # Config cross-field bounds for viewer.browser point budget
        with self.assertRaisesRegex(ConfigError, 'max_points_per_scan'):
            load_config(environ={}, overrides={'viewer': {'browser': {'min_points_per_scan': 10000, 'max_points_per_scan': 8000}}})
        with self.assertRaisesRegex(ConfigError, 'max_points_per_scan'):
            load_config(environ={}, overrides={'viewer': {'browser': {'max_points_per_scan': 80000, 'max_points_per_scan_cap': 64000}}})
        with self.assertRaisesRegex(ConfigError, 'points_per_scan_step'):
            load_config(environ={}, overrides={'viewer': {'browser': {'points_per_scan_step': 100000, 'max_points_per_scan_cap': 64000}}})

        # Gateway POST /api/display budget validation & re-decimation of cached scan
        gw = Gateway('replay', viewer_cfg=CFG.viewer, presets={}, instruments=[])
        lo = CFG.viewer.browser.min_points_per_scan
        hi = CFG.viewer.browser.max_points_per_scan_cap
        self.assertEqual(gw.set_display_options({})[0], 400)
        self.assertEqual(gw.set_display_options({'max_points_per_scan': lo - 1})[0], 400)
        self.assertEqual(gw.set_display_options({'max_points_per_scan': hi + 1})[0], 400)
        self.assertEqual(gw.set_display_options({'max_points_per_scan': True})[0], 400)
        self.assertEqual(gw.set_display_options({'max_points_per_scan': 8000.5})[0], 400)
        self.assertEqual(gw.set_display_options({'max_points_per_scan': lo, 'bogus': 1})[0], 400)

        # Feed a 128-ring x 1000-col scan (128,000 pts) where naive points[::64] would drop 126 of 128 rings
        n_rings, n_cols = 128, 1000
        pts = np.zeros(n_rings * n_cols, LIDAR_DTYPE)
        pts['ring'] = np.tile(np.arange(n_rings, dtype=np.uint16), n_cols)
        pts['x'] = np.linspace(0.5, 2.5, len(pts), dtype=np.float32)
        pts['y'] = 0.2
        pts['z'] = 0.1

        # Verify ring-stratified scan_preview is unbiased across all 128 rings even at stride=64 (budget=2000)
        prev_low = scan_preview(pts, None, max_points=2000)
        self.assertEqual((prev_low['points'], prev_low['stride']), (128000, 64))
        self.assertLessEqual(prev_low['shown'], 2000)
        # Reconstruct ring distribution directly from the same deterministic ring-stratified rule
        order = np.argsort(pts['ring'], kind='stable')
        sel_rings = pts['ring'][order[::prev_low['stride']]]
        counts = np.bincount(sel_rings, minlength=n_rings)
        self.assertEqual(int((counts > 0).sum()), n_rings)
        self.assertLessEqual(int(counts.max() - counts.min()), 1)

        # Verify Gateway updates budget and re-decimates cached scan immediately
        acq = dict(generation='g1', epoch=1)
        meta = dict(pass_id='p1', devices=dict(lidar_left=dict(kind='lidar')), calibration={})
        gw.on_message(dict(type='meta', meta=meta, epoch=1, generation='g1', acq=acq))
        gw.on_message(dict(type='scan', acq=acq, stream='lidar_left',
                           entry=dict(t_start=1.0, t_end=1.1), points=pts, received_wall=10.0, published_wall=10.0))
        self.assertEqual(gw.state.last_scans['lidar_left']['shown'], 8000)
        code, body = gw.set_display_options({'max_points_per_scan': 32000})
        self.assertEqual((code, body['max_points_per_scan']), (200, 32000))
        self.assertEqual(gw.state.last_scans['lidar_left']['shown'], 32000)
        self.assertEqual(gw.state.last_scans['lidar_left']['stride'], 4)

    def test_preprocessor_caches_removed_bg_from_single_pass(self):
        from fusion.lidar.background import Background
        from fusion.voxel_grid import voxel_keys
        from fusion.lidar.preprocessing import ScanPreprocessor
        from portal_core import LidarProfile

        profiles = {'lidar_left': LidarProfile(channels=16, min_range_m=0.05, ring_elevation_deg=tuple(range(16)))}
        transforms = {'lidar_left': np.eye(4)}
        portal_cfg = dict(cart=dict(width_y=0.94, height=0.27), envelope=CFG.as_dict()['portal']['envelope'])
        bg = Background(voxel_keys(np.array([[0.05, 0.25, 0.15]], dtype=np.float64), 0.1), voxel=0.1, source={})
        pre = ScanPreprocessor(profiles, transforms, CFG.as_dict()['fusion']['lidar_online'], portal_cfg, bg)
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

    def test_replay_calibration_uses_manifest_not_working_tree(self):
        from backend.client_config import build_client_config
        from backend.state import GatewayState
        from sim.scene_builder.authoring.geometry import rotmat_rpy_deg

        # Deliberately different pose from config/scene_calibration.json
        alt_origin = [0.25, 1.15, 0.45]
        alt_rpy = [12.0, -18.0, 35.0]
        T = np.eye(4)
        T[:3, :3] = rotmat_rpy_deg(*alt_rpy)
        T[:3, 3] = alt_origin
        manifest = {
            'pass_id': 'pass_test_cal',
            'devices': {
                'lidar_left': {
                    'kind': 'lidar',
                    'scan_period_ns': 100_000_000,
                    'hardware': {'channels': 16, 'rotation_hz': 10.0, 'min_range_m': 0.2},
                },
            },
            'calibration': {
                'lidar_left': {
                    'frame_id': 'portal/lidar_left',
                    'sensor_to_portal': T.tolist(),
                },
            },
            'streams': {},
        }
        cc = build_client_config(CFG, source_kind='replay', bg_pass=None, replay_pass='pass_test_cal',
                                 replay_manifest=manifest)
        by_id = {i['id']: i for i in cc['instruments']}
        np.testing.assert_allclose(by_id['lidar_left']['origin'], alt_origin, atol=1e-9)
        np.testing.assert_allclose(by_id['lidar_left']['rpy_deg'], alt_rpy, atol=1e-9)
        self.assertEqual(by_id['lidar_left']['calibration_source'], 'manifest')
        self.assertIsNone(by_id['lidar_left']['fov_deg'])
        self.assertIsNone(by_id['rgb_top']['origin'])
        self.assertIsNone(by_id['rgb_top']['rpy_deg'])
        self.assertEqual(by_id['rgb_top']['calibration_source'], 'not_recorded')

        # Replay LiDAR vertical FOV strictly from manifest elevation table (never working-tree vertical_fov_deg)
        manifest_elev = json.loads(json.dumps(manifest))
        manifest_elev['devices']['lidar_left']['emitter_elevation_deg_attr'] = [-20.0, 0.0, 20.0]
        cc_elev = build_client_config(CFG, source_kind='replay', bg_pass=None, replay_pass='pass_test_cal',
                                      replay_manifest=manifest_elev)
        by_id_elev = {i['id']: i for i in cc_elev['instruments']}
        self.assertEqual(by_id_elev['lidar_left']['fov_deg'], [360.0, 40.0])

        st = GatewayState('replay', cc['instruments'], viewer_cfg=CFG.viewer)
        evts = st.on_meta(manifest, dict(generation='replay', epoch=1))
        meta_evt = evts[0][1]
        np.testing.assert_allclose(meta_evt['devices']['lidar_left']['origin'], alt_origin, atol=1e-9)
        np.testing.assert_allclose(meta_evt['devices']['lidar_left']['rpy_deg'], alt_rpy, atol=1e-9)

    def test_online_fusion_window_displacement_monotonic_and_preserves_reversal(self):
        from fusion.online import OnlineLidarFusion

        cdict = CFG.as_dict()
        lidar_cfg = cdict['sensors']['lidar']
        portal_cfg = dict(cart=dict(width_y=cdict['portal']['cart']['width_y'],
                                    height=cdict['portal']['cart']['height']),
                          envelope=cdict['portal']['envelope'])
        elev = list(np.linspace(-44.5, 44.5, 64))
        manifest = {
            'pass_id': 'pass_win_test',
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
        fusion = OnlineLidarFusion(manifest, lidar_cfg, cdict['fusion'], portal_cfg, None)

        # Forward motion: lidar_left sweeps at t_start+89ms (+4.5mm), lidar_right at t_start+9ms (-4.5mm)
        v_fwd = 0.25
        raw_disps, win_disps = [], []
        for w in range(6):
            t_start = 6.0 + 0.1 * w
            t_end = t_start + 0.1
            for stream, offset_s, bias_m in (('lidar_left', 0.089, +0.0045), ('lidar_right', 0.009, -0.0045)):
                tt = t_start + offset_s
                raw_d = v_fwd * (tt - 1.0) + bias_m
                raw_disps.append(raw_d)
                win_disps.append(fusion._update_window_displacement(stream, t_end, (tt, raw_d), v_fwd))

        self.assertLess(float(np.diff(raw_disps).min()), -0.025)         # raw input reproduces A-B-A-B jump
        pub_fwd = [d for d in win_disps if d is not None]
        self.assertGreaterEqual(len(pub_fwd), 6)
        self.assertGreaterEqual(float(np.diff(pub_fwd).min()), -1e-9)    # window-aligned displacement is monotonic
        # Completed final window matches true s(t_end = 6.6) = 0.25 * 5.6 = 1.400 m to <1mm
        self.assertAlmostEqual(pub_fwd[-1], v_fwd * (6.6 - 1.0), delta=0.001)

        # Genuine direction reversal (-0.25 m/s) is NOT hidden by any monotonic clamp!
        s_turn = pub_fwd[-1]
        t_turn = 6.6
        rev_disps = []
        v_rev = -0.25
        for w in range(4):
            t_start = t_turn + 0.1 * w
            t_end = t_start + 0.1
            for stream, offset_s, bias_m in (('lidar_left', 0.089, -0.004), ('lidar_right', 0.009, +0.004)):
                tt = t_start + offset_s
                raw_d = s_turn + v_rev * (tt - t_turn) + bias_m
                rev_disps.append(fusion._update_window_displacement(stream, t_end, (tt, raw_d), v_rev))
        self.assertLess(rev_disps[-1], s_turn - 0.09)
        self.assertLessEqual(float(np.diff(rev_disps).max()), 1e-9)

    def test_fusion_worker_preserves_bit_identical_online_fusion_estimates(self):
        from fusion.lidar.accumulation import cloud_dimensions
        from fusion.online import OnlineLidarFusion
        from backend.fusion_worker import FusionWorker

        cdict = CFG.as_dict()
        lidar_cfg = cdict['sensors']['lidar']
        portal_cfg = dict(cart=dict(width_y=cdict['portal']['cart']['width_y'],
                                    height=cdict['portal']['cart']['height']),
                          envelope=cdict['portal']['envelope'])
        elev = list(np.linspace(-44.5, 44.5, 64))
        manifest = {
            'pass_id': 'pass_synth_eq',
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
        body = np.column_stack([rng.uniform(-0.4, 0.4, 240), rng.uniform(-0.3, 0.3, 240), rng.uniform(0.05, 0.25, 240)])
        scans = []
        for w in range(8):
            t0 = 1.0 + 0.1 * w
            for stream, offset_s in (('lidar_left', 0.085), ('lidar_right', 0.015)):
                t_pts = t0 + offset_s + np.linspace(-0.005, 0.005, len(body))
                pts = np.zeros(len(body), LIDAR_DTYPE)
                pts['x'] = body[:, 0] + 0.25 * (t_pts - 1.0)
                pts['y'] = body[:, 1]
                pts['z'] = body[:, 2]
                pts['t'] = t_pts
                pts['ring'] = np.arange(len(body)) % 64
                pts['intensity'] = 0.4
                scans.append(dict(stream=stream, entry=dict(t_start=t0, t_end=t0 + 0.1), points=pts, published_wall=0.0))

        pcts = CFG.fusion.lidar_online.extent_percentiles
        direct = OnlineLidarFusion(manifest, lidar_cfg, cdict['fusion'], portal_cfg, None)
        direct_results = [direct.process(sc) for sc in scans]
        direct_dims = cloud_dimensions(direct.cart_cloud(), pcts)

        emitted = []
        worker = FusionWorker(lidar_cfg, cdict['fusion'], portal_cfg, None, cloud_every_scans=10,
                              cloud_max_points=5000, on_result=lambda res, cloud, acq: emitted.append(res))
        try:
            acq = dict(generation='g1', epoch=1)
            worker.fusion = OnlineLidarFusion(manifest, lidar_cfg, cdict['fusion'], portal_cfg, None)
            worker.acq = acq
            for sc in scans:
                worker._process(sc, acq)
            worker_dims = worker.fusion.cart_dimensions()
        finally:
            worker.close()

        self.assertEqual(len(emitted), len(direct_results))
        for d_res, w_res in zip(direct_results, emitted):
            self.assertEqual(w_res['v_est'], d_res['v_est'])
            self.assertEqual(w_res['v_scan'], d_res['v_scan'])
            self.assertEqual(w_res['foreground'], d_res['foreground'])
            self.assertEqual(w_res['accumulated'], d_res['accumulated'])
            self.assertEqual(w_res['displacement'], d_res['displacement'])
            self.assertEqual(w_res['track_displacement'], d_res['track_displacement'])
            self.assertEqual(w_res['track_t'], d_res['track_t'])
        self.assertEqual(worker_dims, direct_dims)

    def test_browser_client_fusion_queue_keyed_globally_while_scans_stay_per_stream(self):
        from backend.api.hub import BrowserClient

        client = BrowserClient(dict(scan=4, frame=2, fusion=16, status=8))
        client.push('fusion', dict(stream='lidar_left', processed=10, displacement=1.20))
        client.push('fusion', dict(stream='lidar_right', processed=11, displacement=1.22))
        client.push('fusion', dict(stream='lidar_left', processed=12, displacement=1.25))
        client.push('scan', dict(stream='lidar_left', t_start=6.0))
        client.push('scan', dict(stream='lidar_right', t_start=6.0))
        client.push('scan', dict(stream='lidar_left', t_start=6.1))

        drained = []
        while True:
            item = client.get(0.001)
            if item is None:
                break
            drained.append(item)

        fusion_evts = [p for ev, p in drained if ev == 'fusion']
        scan_evts = [p for ev, p in drained if ev == 'scan']
        self.assertEqual(len(fusion_evts), 1)
        self.assertEqual(fusion_evts[0]['processed'], 12)
        self.assertEqual(len(scan_evts), 2)
        self.assertEqual({p['stream']: p['t_start'] for p in scan_evts}, {'lidar_left': 6.1, 'lidar_right': 6.0})


class ViewerProjectionJsTests(unittest.TestCase):
    def test_js_projection_matches_python_across_all_presets(self):
        pc = CFG.as_dict()['presentation']
        cams = all_presentation_presets_calibration(pc)
        test_pts = [[0.0, 0.0, 0.15], [0.35, 0.42, 0.26], [-0.30, -0.40, 0.05], [0.0, 0.833, 1.084]]
        expected = {}
        for name, cam in cams.items():
            expected[name] = [project_point(pt, cam) for pt in test_pts]
        script = r"""
const P = require(process.argv[1]);
const payload = JSON.parse(process.argv[2]);
const out = {};
for (const [name, cam] of Object.entries(payload.cams)) {
  out[name] = payload.pts.map(pt => {
    const h = P.projectPoint(pt, cam);
    return h ? [h.u, h.v, h.depth] : null;
  });
}
const rect = P.fitAspectRect(1600, 900, 1280, 720);
const behind = P.projectPoint([10, 0, 0], {
  intrinsics: { width: 1280, height: 720, fx: 700, fy: 700, cx: 640, cy: 360 },
  pose: P.lookAtPose([2, 0, 0], [0, 0, 0]),
});
const corners = P.sensorFrustumCorners([0, 0.79, 0.34], [0, 0, -90], 90, 60, 0.7);
console.log(JSON.stringify({ out, rect, behind, cornersLen: corners.length }));
"""
        res = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'), json.dumps(dict(cams=cams, pts=test_pts)))
        for name, exp_list in expected.items():
            for exp, got in zip(exp_list, res['out'][name]):
                if exp is None:
                    self.assertIsNone(got)
                else:
                    np.testing.assert_allclose(got, exp, atol=1e-9)
        self.assertEqual(res['rect'], dict(x=0, y=0, w=1600, h=900))
        self.assertIsNone(res['behind'])
        self.assertEqual(res['cornersLen'], 4)

    def test_js_orbit_from_pose_matches_presentation_presets_and_handedness(self):
        pc = CFG.as_dict()['presentation']
        ov = presentation_camera_calibration(pc, 'overview')
        script = r"""
const P = require(process.argv[1]);
const ov = JSON.parse(process.argv[2]);
const orb = P.orbitFromPose(ov.pose.eye, ov.pose.target);
const cam3d = P.makeOrbitCamera(orb, 1280, 720);
const pts = {
  cartStart: [-0.8, 0.0, 0.15],
  cartEnd:   [+0.8, 0.0, 0.15],
  lidarLeft: [0.0, +0.79, 0.37],
  lidarRight:[0.0, -0.84, 0.33],
};
const projOv = {}, proj3d = {};
for (const [k, pt] of Object.entries(pts)) {
  projOv[k] = P.projectPoint(pt, ov);
  proj3d[k] = P.projectPoint(pt, cam3d);
}
const p = cam3d.pose;
const det = (
  p.right[0] * (p.up[1] * (-p.forward[2]) - p.up[2] * (-p.forward[1])) -
  p.right[1] * (p.up[0] * (-p.forward[2]) - p.up[2] * (-p.forward[0])) +
  p.right[2] * (p.up[0] * (-p.forward[1]) - p.up[1] * (-p.forward[0]))
);
console.log(JSON.stringify({ orb, eye3d: p.eye, target3d: p.target, right3d: p.right, det, projOv, proj3d }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'), json.dumps(ov))
        np.testing.assert_allclose(r['eye3d'], ov['pose']['eye'], atol=1e-9)
        np.testing.assert_allclose(r['target3d'], ov['pose']['target'], atol=1e-9)
        np.testing.assert_allclose(r['right3d'], ov['pose']['right'], atol=1e-9)
        self.assertAlmostEqual(r['det'], 1.0, places=9)
        # Same screen side ordering in both presentation overview and Pure 3D
        self.assertEqual(r['projOv']['cartStart']['u'] > r['projOv']['cartEnd']['u'],
                         r['proj3d']['cartStart']['u'] > r['proj3d']['cartEnd']['u'])
        self.assertEqual(r['projOv']['lidarLeft']['u'] > r['projOv']['lidarRight']['u'],
                         r['proj3d']['lidarLeft']['u'] > r['proj3d']['lidarRight']['u'])

    def test_js_blind_zone_footprint_radius_and_coverage_layer_default_off(self):
        script = r"""
const P = require(process.argv[1]);
const L = require(process.argv[2]);
// Horizontal LiDAR at height h = 1.0 m above floorZ = -0.3 m with +-45 deg vertical FOV -> footprint radius == h == 1.0 m
const g45 = P.lidarBlindZoneGeometry({
  origin: [0.0, 0.8, 0.7], rpyDeg: [0, 0, -90],
  elMinDeg: -45.0, elMaxDeg: 45.0, floorZ: -0.3, upperHeightM: 0.9, segments: 48,
});
const rads45 = g45.lowerRing.map(p => Math.hypot(p[0] - 0.0, p[1] - 0.8));
const zs45 = g45.lowerRing.map(p => p[2]);
// Arbitrary mount height h = 0.65 m with -30 deg lower elevation -> radius == 0.65 / tan(30 deg)
const g30 = P.lidarBlindZoneGeometry({
  origin: [0.1, -0.8, 0.35], rpyDeg: [0, 0, 90],
  elMinDeg: -30.0, elMaxDeg: 30.0, floorZ: -0.30, upperHeightM: 0.60, segments: 36,
});
const layers = L.createLayerState();
console.log(JSON.stringify({
  h45: g45.mountHeightAboveFloorM,
  rLow45: g45.lowerRadiusM,
  rUp45: g45.upperRadiusM,
  rLow45Min: Math.min(...rads45),
  rLow45Max: Math.max(...rads45),
  z45Min: Math.min(...zs45),
  z45Max: Math.max(...zs45),
  rLow30: g30.lowerRadiusM,
  coverageDefaultOn: layers.coverage.on,
}));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'), str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertAlmostEqual(r['h45'], 1.0, places=9)
        self.assertAlmostEqual(r['rLow45'], 1.0, places=9)
        self.assertAlmostEqual(r['rLow45Min'], 1.0, places=9)
        self.assertAlmostEqual(r['rLow45Max'], 1.0, places=9)
        self.assertAlmostEqual(r['z45Min'], -0.3, places=9)
        self.assertAlmostEqual(r['z45Max'], -0.3, places=9)
        self.assertAlmostEqual(r['rUp45'], 0.9, places=9)
        self.assertAlmostEqual(r['rLow30'], 0.65 / np.tan(np.radians(30.0)), places=9)
        self.assertFalse(r['coverageDefaultOn'])

    def test_js_rgb_image_plane_grid_matches_python_pixel_ray_and_distortion(self):
        from portal_core.calibration.pinhole import instrument_camera_calibration, pixel_ray
        from portal_core.sensors.instruments import rgb_acquisition_parameters
        from sim.scene_builder.authoring.geometry import rotmat_rpy_deg

        cdict = CFG.as_dict()
        inst = next(i for i in cdict['sensors']['instances'] if i['id'] == 'rgb_left')
        profile = rgb_acquisition_parameters(cdict['sensors'], inst, 'live')
        origin = [0.16, 0.684, 0.133]
        rpy = [0.0, 0.0, -90.0]
        T = np.eye(4)
        T[:3, :3] = rotmat_rpy_deg(*rpy)
        T[:3, 3] = origin
        cam_zero = instrument_camera_calibration(profile, cdict['sensors']['camera_defaults'], T, inst['frame'])

        profile_dist = dict(profile, distortion=dict(model='opencv_pinhole', k1=-0.08, k2=0.015, p1=0.001, p2=-0.0015, k3=0.002))
        cam_dist = instrument_camera_calibration(profile_dist, cdict['sensors']['camera_defaults'], T, inst['frame'])

        depth_m = 0.18
        subdiv = 4
        script = r"""
const P = require(process.argv[1]);
const inp = JSON.parse(process.argv[2]);
const rebuilt = P.cameraFromOriginRpy(inp.origin, inp.rpy, inp.camZero.intrinsics);
const gZero = P.cameraImagePlaneGrid(inp.camZero, inp.depthM, inp.subdiv);
const gDist = P.cameraImagePlaneGrid(inp.camDist, inp.depthM, inp.subdiv);
const roundZero = gZero.vertices.map(v => P.projectPoint(v.world, inp.camZero));
const roundDist = gDist.vertices.map(v => P.projectPoint(v.world, inp.camDist));
const raysDist = gDist.vertices.map(v => P.pixelRay(v.u, v.v, inp.camDist));
const mat = P.solveAffineTriangle([0, 0], [100, 0], [0, 80], [20, 30], [70, 55], [10, 90]);
const degen = P.solveAffineTriangle([0, 0], [10, 0], [20, 0], [0, 0], [5, 5], [10, 10]);
console.log(JSON.stringify({ rebuiltPose: rebuilt.pose, gZero, gDist, roundZero, roundDist, raysDist, mat, degen }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'),
                     json.dumps(dict(origin=origin, rpy=rpy, camZero=cam_zero, camDist=cam_dist,
                                     depthM=depth_m, subdiv=subdiv)))
        for k in ('eye', 'forward', 'right', 'up'):
            np.testing.assert_allclose(r['rebuiltPose'][k], cam_zero['pose'][k], atol=1e-9)
        self.assertEqual(len(r['gZero']['vertices']), (subdiv + 1) ** 2)
        for v, proj in zip(r['gZero']['vertices'], r['roundZero']):
            self.assertIsNotNone(proj)
            self.assertAlmostEqual(proj['u'], v['u'], places=8)
            self.assertAlmostEqual(proj['v'], v['v'], places=8)
            self.assertAlmostEqual(proj['depth'], depth_m, places=9)
        for v, proj, js_ray in zip(r['gDist']['vertices'], r['roundDist'], r['raysDist']):
            py_ray = pixel_ray(v['u'], v['v'], cam_dist)
            np.testing.assert_allclose(js_ray, py_ray, atol=1e-9)
            self.assertIsNotNone(proj)
            self.assertAlmostEqual(proj['u'], v['u'], places=6)
            self.assertAlmostEqual(proj['v'], v['v'], places=6)
            self.assertAlmostEqual(proj['depth'], depth_m, places=9)
        # Verify exact affine triangle mapping and degenerate rejection
        a, b, c, d, e, f = r['mat']
        for (su, sv), (dx, dy) in (([0, 0], [20, 30]), ([100, 0], [70, 55]), ([0, 80], [10, 90])):
            self.assertAlmostEqual(a * su + c * sv + e, dx, places=9)
            self.assertAlmostEqual(b * su + d * sv + f, dy, places=9)
        self.assertIsNone(r['degen'])


class ViewerFusionLogicJsTests(unittest.TestCase):
    def test_time_alignment_and_stale_logic(self):
        script = r"""
const L = require(process.argv[1]);
const scans = {
  lidar_left: { t_start: 2.80, t_end: 2.90, received_wall: 100.0 },
  lidar_right: { t_start: 2.80, t_end: 2.90, received_wall: 100.02 },
};
const ok = L.computeTimeAlignment({
  simState: 'running', source: 'live', viewMode: 'sim',
  frame: { sim_t: 2.867, received_wall: 100.05 }, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const warn = L.computeTimeAlignment({
  simState: 'running', source: 'live', viewMode: 'sim',
  frame: { sim_t: 3.20, received_wall: 100.05 }, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const stale = L.computeTimeAlignment({
  simState: 'running', source: 'live', viewMode: 'sim',
  frame: { sim_t: 2.867, received_wall: 100.05 }, scans, nowWall: 103.50, staleAfterS: 2.0, alignWarnS: 0.15,
});
const pausedStale = L.computeTimeAlignment({
  simState: 'paused', source: 'live', viewMode: 'sim',
  frame: { sim_t: 2.867, received_wall: 100.05 }, scans, nowWall: 105.00, staleAfterS: 2.0, alignWarnS: 0.15,
});
const missFrame = L.computeTimeAlignment({
  simState: 'running', source: 'replay', viewMode: 'sim',
  frame: null, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const fusionOk = L.computeTimeAlignment({
  simState: 'running', source: 'replay', viewMode: 'fusion',
  frame: null, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const fusionMissScans = L.computeTimeAlignment({
  simState: 'running', source: 'live', viewMode: 'fusion',
  frame: null, scans: {}, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const idle = L.computeTimeAlignment({
  simState: 'idle', source: 'live', viewMode: 'sim',
  frame: { sim_t: null, received_wall: 100.05 }, scans: {}, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
console.log(JSON.stringify({ ok, warn, stale, pausedStale, missFrame, fusionOk, fusionMissScans, idle }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual((r['ok']['status'], r['ok']['offsetMs']), ('ok', 17))
        self.assertEqual(r['warn']['status'], 'warn')
        self.assertEqual(r['stale']['status'], 'stale')
        self.assertGreater(r['stale']['maxAgeS'], 2.0)
        self.assertEqual(r['pausedStale']['status'], 'paused_stale')
        self.assertEqual((r['missFrame']['status'], r['missFrame']['frameMissing']), ('missing', True))
        self.assertEqual((r['fusionOk']['status'], r['fusionOk']['frameMissing']), ('ok', False))
        self.assertEqual((r['fusionMissScans']['status'], r['fusionMissScans']['reason']), ('missing', 'scans_missing'))
        self.assertEqual((r['idle']['status'], r['idle']['scansMissing']), ('idle', True))

    def test_two_mode_state_machine_replay_default_and_pip(self):
        script = r"""
const L = require(process.argv[1]);
const replayAuto = L.resolveViewMode({ currentMode: 'sim', userChoseMode: false, source: 'replay', metaKnown: true, hasPresentationStream: false });
const replayUserOverride = L.resolveViewMode({ currentMode: 'sim', userChoseMode: true, source: 'replay', metaKnown: true, hasPresentationStream: false });
const replayWithPres = L.resolveViewMode({ currentMode: 'sim', userChoseMode: false, source: 'replay', metaKnown: true, hasPresentationStream: true });
const liveMode = L.resolveViewMode({ currentMode: 'sim', userChoseMode: false, source: 'live', metaKnown: true, hasPresentationStream: false });
const liveUserFusion = L.resolveViewMode({ currentMode: 'fusion', userChoseMode: true, source: 'live', metaKnown: true, hasPresentationStream: true });
// RGB cameras and legacy base names are no longer valid view modes
const invalidRgb = L.resolveViewMode({ currentMode: 'rgb_top', userChoseMode: true, source: 'live', metaKnown: true, hasPresentationStream: true });
const invalidPure = L.resolveViewMode({ currentMode: 'pure3d', userChoseMode: true, source: 'live', metaKnown: true, hasPresentationStream: true });
const pip = {
  sim: L.shouldShowPiP('sim'),
  fusion: L.shouldShowPiP('fusion'),
};
console.log(JSON.stringify({ modes: L.VIEW_MODES, replayAuto, replayUserOverride, replayWithPres, liveMode, liveUserFusion, invalidRgb, invalidPure, pip }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual(r['modes'], ['sim', 'fusion'])
        self.assertEqual((r['replayAuto']['mode'], r['replayAuto']['autoSwitched']), ('fusion', True))
        self.assertIsNotNone(r['replayAuto']['notice'])
        self.assertEqual((r['replayUserOverride']['mode'], r['replayUserOverride']['autoSwitched']), ('sim', False))
        self.assertIsNotNone(r['replayUserOverride']['notice'])
        self.assertEqual((r['replayWithPres']['mode'], r['replayWithPres']['notice']), ('sim', None))
        self.assertEqual((r['liveMode']['mode'], r['liveMode']['autoSwitched']), ('sim', False))
        self.assertEqual((r['liveUserFusion']['mode'], r['liveUserFusion']['autoSwitched']), ('fusion', False))
        self.assertEqual(r['invalidRgb']['mode'], 'sim')
        self.assertEqual(r['invalidPure']['mode'], 'sim')
        self.assertEqual(r['pip'], dict(sim=True, fusion=False))

    def test_replay_mode_before_meta_to_after_meta_sequence(self):
        script = r"""
const L = require(process.argv[1]);
// Case A: replay recording WITHOUT presentation stream -> auto-switches to Fusion view
const aBefore = L.resolveViewMode({ currentMode: 'sim', userChoseMode: false, source: 'replay', metaKnown: false, hasPresentationStream: false });
const aAfter = L.resolveViewMode({ currentMode: aBefore.mode, userChoseMode: false, source: 'replay', metaKnown: true, hasPresentationStream: false });

// Case B: replay recording WITH presentation stream -> stays in Sim view
const bBefore = L.resolveViewMode({ currentMode: 'sim', userChoseMode: false, source: 'replay', metaKnown: false, hasPresentationStream: false });
const bAfter = L.resolveViewMode({ currentMode: bBefore.mode, userChoseMode: false, source: 'replay', metaKnown: true, hasPresentationStream: true });

// Case C: replay recording WITH presentation stream even if currentMode started as fusion (no user choice)
const cAfter = L.resolveViewMode({ currentMode: 'fusion', userChoseMode: false, source: 'replay', metaKnown: true, hasPresentationStream: true });

console.log(JSON.stringify({ aBefore, aAfter, bBefore, bAfter, cAfter }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual((r['aBefore']['mode'], r['aBefore']['autoSwitched'], r['aBefore']['notice']), ('sim', False, None))
        self.assertEqual((r['aAfter']['mode'], r['aAfter']['autoSwitched']), ('fusion', True))
        self.assertIsNotNone(r['aAfter']['notice'])
        self.assertEqual((r['bBefore']['mode'], r['bBefore']['autoSwitched'], r['bBefore']['notice']), ('sim', False, None))
        self.assertEqual((r['bAfter']['mode'], r['bAfter']['autoSwitched'], r['bAfter']['notice']), ('sim', False, None))
        self.assertEqual((r['cAfter']['mode'], r['cAfter']['notice']), ('sim', None))

    def test_rgb_camera_layers_state_and_missing_frame_handling(self):
        script = r"""
const L = require(process.argv[1]);
const layers = L.createLayerState();
L.syncRgbLayers(layers, ['rgb_top', 'rgb_left', 'rgb_right'], 0.85);
L.setRgbLayerEnabled(layers, 'rgb_left', false);
L.setRgbLayerOpacity(layers, 'rgb_right', 1.4);
L.setRgbLayerOpacity(layers, 'rgb_top', -0.2);
// Subsequent sync preserves existing toggles/opacities and prunes removed IDs
L.syncRgbLayers(layers, ['rgb_top', 'rgb_left'], 0.5);

const cal = { intrinsics: { width: 2448, height: 2048, fx: 1277, fy: 1277, cx: 1224, cy: 1024 }, pose: { eye: [0, 0, 1], forward: [0, 0, -1], right: [0, -1, 0], up: [1, 0, 0] } };
const ok = L.evaluateRgbLayerStatus({
  camId: 'rgb_top', frame: { seq: 12, sim_t: 2.5, received_wall: 100.0 }, isCurrentAcq: true,
  health: { state: 'ok' }, simState: 'running', nowWall: 100.2, staleAfterS: 2.0, calibration: cal,
});
const missingNoFrame = L.evaluateRgbLayerStatus({
  camId: 'rgb_left', frame: null, isCurrentAcq: false,
  health: { state: 'no data' }, simState: 'running', nowWall: 100.2, staleAfterS: 2.0, calibration: cal,
});
const missingStaleEpoch = L.evaluateRgbLayerStatus({
  camId: 'rgb_right', frame: { seq: 5, sim_t: 1.0, received_wall: 100.0 }, isCurrentAcq: false,
  health: { state: 'ok' }, simState: 'running', nowWall: 100.2, staleAfterS: 2.0, calibration: cal,
});
const notCaptured = L.evaluateRgbLayerStatus({
  camId: 'rgb_top', frame: null, isCurrentAcq: false,
  health: { state: 'not captured', reason: 'M1 recording' }, simState: 'running', nowWall: 100.2, staleAfterS: 2.0, calibration: null,
});
const staleFrame = L.evaluateRgbLayerStatus({
  camId: 'rgb_top', frame: { seq: 12, sim_t: 2.5, received_wall: 100.0 }, isCurrentAcq: true,
  health: { state: 'stale' }, simState: 'running', nowWall: 104.0, staleAfterS: 2.0, calibration: cal,
});
const pausedOldFrame = L.evaluateRgbLayerStatus({
  camId: 'rgb_top', frame: { seq: 12, sim_t: 2.5, received_wall: 100.0 }, isCurrentAcq: true,
  health: { state: 'paused' }, simState: 'paused', nowWall: 104.0, staleAfterS: 2.0, calibration: cal,
});
console.log(JSON.stringify({ rgbLayers: layers.rgb_cameras, ok, missingNoFrame, missingStaleEpoch, notCaptured, staleFrame, pausedOldFrame }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual(set(r['rgbLayers'].keys()), {'rgb_top', 'rgb_left'})
        self.assertEqual(r['rgbLayers']['rgb_top'], dict(on=False, opacity=0.0))   # frustum textures default OFF (2026-12-14)
        self.assertEqual(r['rgbLayers']['rgb_left'], dict(on=False, opacity=0.85))
        self.assertEqual((r['ok']['state'], r['ok']['hasFrame'], r['ok']['seq']), ('ok', True, 12))
        self.assertEqual((r['missingNoFrame']['state'], r['missingNoFrame']['hasFrame'], r['missingNoFrame']['hasCalibration']), ('missing', False, True))
        self.assertEqual((r['missingStaleEpoch']['state'], r['missingStaleEpoch']['hasFrame']), ('missing', False))
        self.assertEqual((r['notCaptured']['state'], r['notCaptured']['hasFrame'], r['notCaptured']['hasCalibration']), ('not_captured', False, False))
        self.assertEqual((r['staleFrame']['state'], r['staleFrame']['hasFrame'], r['staleFrame']['stale']), ('stale', True, True))
        self.assertEqual((r['pausedOldFrame']['state'], r['pausedOldFrame']['hasFrame']), ('paused_stale', True))

    def test_validate_display_config_fails_visibly_when_missing(self):
        from backend.client_config import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        script = r"""
const L = require(process.argv[1]);
const validCfg = JSON.parse(process.argv[2]);
const okRes = L.validateDisplayConfig(validCfg);
const noDisp = L.validateDisplayConfig({ source: 'live' });
const partial = JSON.parse(JSON.stringify(validCfg));
delete partial.display.intensity_color_range;
delete partial.display.sensor_fov;
delete partial.display.rgb_frustum;
delete partial.display.overlays;
delete partial.display.uncoloured;
const partialRes = L.validateDisplayConfig(partial);
const badOv = JSON.parse(JSON.stringify(validCfg));
badOv.display.overlays.lidar_fov = 'off';
badOv.display.uncoloured.opacity = 1.5;
const badOvRes = L.validateDisplayConfig(badOv);
console.log(JSON.stringify({ okRes: okRes.ok, noDisp, partialRes, badOvRes }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'), json.dumps(cc))
        self.assertTrue(r['okRes'])
        self.assertFalse(r['noDisp']['ok'])
        self.assertIn('display', r['noDisp']['missing'])
        self.assertTrue(r['noDisp']['error'])
        self.assertFalse(r['partialRes']['ok'])
        self.assertIn('display.intensity_color_range', r['partialRes']['missing'])
        self.assertIn('display.sensor_fov', r['partialRes']['missing'])
        self.assertIn('display.rgb_frustum', r['partialRes']['missing'])
        self.assertIn('display.overlays', r['partialRes']['missing'])
        self.assertIn('display.uncoloured', r['partialRes']['missing'])
        self.assertFalse(r['badOvRes']['ok'])
        self.assertIn('display.overlays.lidar_fov', r['badOvRes']['missing'])
        self.assertIn('display.uncoloured.opacity', r['badOvRes']['missing'])

    def test_layer_state_and_planned_group_collapse(self):
        script = r"""
const L = require(process.argv[1]);
const layers = L.createLayerState();
L.setLayerEnabled(layers, 'removed_bg', true);
L.setLayerEnabled(layers, 'thermal', true);        // planned: stays disabled
L.setLayerOpacity(layers, 'lidar_scan', 1.5);      // clamped to 1
L.setLayerOpacity(layers, 'lidar_accum', -0.2);    // clamped to 0
L.setLidarColorMode(layers, 'range');
L.setLidarColorMode(layers, 'invalid_mode');       // ignored
const healthNotCap = {
  thermal_left: { kind: 'thermal', state: 'not captured', received: 0 },
  acoustic_left: { kind: 'acoustic', state: 'not captured', received: 0 },
};
const healthWithThermal = {
  thermal_left: { kind: 'thermal', state: 'ok', received: 3 },
  acoustic_left: { kind: 'acoustic', state: 'not captured', received: 0 },
};
console.log(JSON.stringify({
  removed_bg_on: layers.removed_bg.on,
  thermal_on: layers.thermal.on,
  scan_opacity: layers.lidar_scan.opacity,
  accum_opacity: layers.lidar_accum.opacity,
  colorMode: layers.lidar_scan.colorMode,
  plannedCollapsedDefault: L.isPlannedGroupCollapsed(healthNotCap, null),
  plannedUserExpanded: L.isPlannedGroupCollapsed(healthNotCap, true),
  plannedAutoExpandedOnData: L.isPlannedGroupCollapsed(healthWithThermal, false),
}));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertTrue(r['removed_bg_on'])
        self.assertFalse(r['thermal_on'])
        self.assertEqual(r['scan_opacity'], 1.0)
        self.assertEqual(r['accum_opacity'], 0.0)
        self.assertEqual(r['colorMode'], 'range')
        self.assertTrue(r['plannedCollapsedDefault'])
        self.assertFalse(r['plannedUserExpanded'])
        self.assertFalse(r['plannedAutoExpandedOnData'])

    def test_wireframe_overlay_toggles_defaults_per_device_and_sim_vs_fusion(self):
        from backend.client_config import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        script = r"""
const L = require(process.argv[1]);
const cfgOverlays = JSON.parse(process.argv[2]);
const defLayers = L.createLayerState();
L.applyDisplayOverlayDefaults(defLayers, cfgOverlays);
const defaults = {
  lidar_fov: defLayers.lidar_fov.on,
  rgb_frustum_outlines: defLayers.rgb_frustum_outlines.on,
  coverage: defLayers.coverage.on,
  sensor_markers: defLayers.sensor_markers.on,
};
// Config override flips all four defaults.
const custom = L.createLayerState();
L.applyDisplayOverlayDefaults(custom, { lidar_fov: true, rgb_frustum_outlines: true, coverage: true, sensor_markers: false });
const flipped = {
  lidar_fov: custom.lidar_fov.on,
  rgb_frustum_outlines: custom.rgb_frustum_outlines.on,
  coverage: custom.coverage.on,
  sensor_markers: custom.sensor_markers.on,
};
// Per-device disable within a group only hides that device in that group.
L.setLayerEnabled(defLayers, 'lidar_fov', true);
L.setLayerDeviceEnabled(defLayers, 'lidar_fov', 'lidar_left', false);
L.setLayerDeviceEnabled(defLayers, 'sensor_markers', 'rgb_top', false);
const perDevice = {
  lidarFovLeft: L.isLayerDeviceVisible(defLayers, 'lidar_fov', 'lidar_left'),
  lidarFovRight: L.isLayerDeviceVisible(defLayers, 'lidar_fov', 'lidar_right'),
  markerTop: L.isLayerDeviceVisible(defLayers, 'sensor_markers', 'rgb_top'),
  markerLeft: L.isLayerDeviceVisible(defLayers, 'sensor_markers', 'lidar_left'),
  coverageLeftOff: L.isLayerDeviceVisible(defLayers, 'coverage', 'lidar_left'),
};
// RGB frustum outlines vs RGB texture layers in Sim view and Fusion view.
L.syncRgbLayers(defLayers, ['rgb_top', 'rgb_left'], 0.85);
const rgbOffBoth = {
  simTop: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_top', 'sim'),
  fusionTop: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_top', 'fusion'),
};
L.setLayerEnabled(defLayers, 'rgb_frustum_outlines', true);
L.setRgbLayerEnabled(defLayers, 'rgb_top', true);        // texture layer ON for rgb_top only
L.setLayerDeviceEnabled(defLayers, 'rgb_frustum_outlines', 'rgb_left', false);
const rgbMixed = {
  simTopOutlineWithTexOn: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_top', 'sim'),
  fusionTopOutlineWithTexOn: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_top', 'fusion'),
  fusionLeftHidden: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_left', 'fusion'),
  simLeftHidden: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_left', 'sim'),
};
L.setLayerDeviceEnabled(defLayers, 'rgb_frustum_outlines', 'rgb_left', true);
const rgbLeftReenabled = {
  fusionLeft: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_left', 'fusion'),
  simLeft: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_left', 'sim'),
};
console.log(JSON.stringify({ defaults, flipped, perDevice, rgbOffBoth, rgbMixed, rgbLeftReenabled }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'), json.dumps(cc['display']['overlays']))
        self.assertEqual(r['defaults'], dict(lidar_fov=False, rgb_frustum_outlines=False, coverage=False, sensor_markers=True))
        self.assertEqual(r['flipped'], dict(lidar_fov=True, rgb_frustum_outlines=True, coverage=True, sensor_markers=False))
        self.assertEqual(r['perDevice'], dict(lidarFovLeft=False, lidarFovRight=True, markerTop=False, markerLeft=True, coverageLeftOff=False))
        self.assertEqual(r['rgbOffBoth'], dict(simTop=False, fusionTop=False))
        # When rgb_top texture layer is ON in Fusion view, standalone outline yields to texture layer; in Sim view it still follows rgb_frustum_outlines.
        self.assertEqual(r['rgbMixed'], dict(simTopOutlineWithTexOn=True, fusionTopOutlineWithTexOn=False, fusionLeftHidden=False, simLeftHidden=False))
        self.assertEqual(r['rgbLeftReenabled'], dict(fusionLeft=True, simLeft=True))

    def test_uncoloured_point_style_uses_config_and_stays_distinct(self):
        from backend.client_config import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        script = r"""
const L = require(process.argv[1]);
const disp = JSON.parse(process.argv[2]);
const colSt = L.resolveFusedPointStyle(disp, 0.90, true);
const uncSt = L.resolveFusedPointStyle(disp, 0.90, false);
const customDisp = Object.assign({}, disp, { uncoloured: { color: '#1e293b', opacity: 0.2, point_size_px: 1.5 } });
const customUnc = L.resolveFusedPointStyle(customDisp, 0.80, false);
console.log(JSON.stringify({ colSt, uncSt, customUnc }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'), json.dumps(cc['display']))
        self.assertAlmostEqual(r['colSt']['alpha'], 0.90, places=6)
        self.assertIsNone(r['colSt']['color'])
        self.assertEqual(r['uncSt']['color'], cc['display']['uncoloured']['color'])
        self.assertAlmostEqual(r['uncSt']['alpha'], 0.90 * cc['display']['uncoloured']['opacity'], places=6)
        self.assertEqual(r['uncSt']['sizePx'], cc['display']['uncoloured']['point_size_px'])
        self.assertLess(r['uncSt']['alpha'], r['colSt']['alpha'])
        self.assertLess(r['uncSt']['sizePx'], r['colSt']['sizePx'])
        self.assertEqual(r['customUnc']['color'], '#1e293b')
        self.assertAlmostEqual(r['customUnc']['alpha'], 0.16, places=6)
        self.assertEqual(r['customUnc']['sizePx'], 1.5)

    def test_cloud_max_hz_config_default_and_validation(self):
        self.assertEqual(CFG.viewer.fusion.cloud_max_hz, 1.0)
        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'viewer': {'fusion': {'cloud_max_hz': 0}}})
        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'viewer': {'fusion': {'cloud_max_hz': -2.0}}})

    def test_fusion_worker_cloud_max_hz_throttles_cloud_only_not_results(self):
        from backend.fusion_worker import FusionWorker

        class FakeFusion:
            def __init__(self):
                self._source_index = ['lidar_left']
                self.n = 0

            def process(self, scan):
                self.n += 1
                t = float(scan['entry']['t_end'])
                return dict(stream=scan['stream'], t_start=t - 0.1, t_end=t, points=10, foreground=5,
                            v_scan=0.25, v_est=0.25, displacement=0.25 * t, track_displacement=0.25 * t,
                            track_t=t, bbox_portal=dict(min=[0.0, -0.4, 0.0], max=[1.0, 0.4, 0.3]),
                            accumulated=self.n * 10, proc_s=0.001, latency_s=0.002)

            def cart_cloud(self):
                return np.array([[0.1, 0.0, 0.2, 0.0]], dtype=np.float32)

        now = [100.0]
        emitted = []
        done = threading.Event()
        worker = FusionWorker(
            CFG.as_dict()['sensors']['lidar'], CFG.as_dict()['fusion'], CFG.as_dict()['portal'], None,
            cloud_every_scans=1, cloud_max_points=1000, cloud_max_hz=1.0,
            on_result=lambda res, cloud, acq: (emitted.append((res, cloud, acq)), done.set()),
            clock=lambda: now[0],
        )
        try:
            acq = dict(generation='g1', epoch=1)
            worker.acq = acq
            worker.fusion = FakeFusion()
            # 1st scan at t=100.0 -> first cloud emitted
            worker._process(dict(stream='lidar_left', entry=dict(t_start=0.0, t_end=0.1)), acq)
            # 2nd scan at t=100.4 (within 1.0 s window) -> result emitted, cloud throttled
            now[0] = 100.4
            worker._process(dict(stream='lidar_left', entry=dict(t_start=0.1, t_end=0.2)), acq)
            # 3rd scan at t=101.05 (>= 1.0 s elapsed) -> result + cloud emitted
            now[0] = 101.05
            worker._process(dict(stream='lidar_left', entry=dict(t_start=0.2, t_end=0.3)), acq)
        finally:
            worker.close()

        self.assertEqual(len(emitted), 3)
        self.assertIsNotNone(emitted[0][1])
        self.assertIsNone(emitted[1][1])
        self.assertIsNotNone(emitted[2][1])
        # Every scan's fusion pose/result is emitted unchanged regardless of cloud throttling
        self.assertEqual([r['processed'] for r, _, _ in emitted], [1, 2, 3])
        self.assertTrue(all(r['v_est'] == 0.25 and r['bbox_portal'] is not None for r, _, _ in emitted))

    def test_gateway_per_client_subscriptions_validation_isolation_and_fusion_invariance(self):
        from backend.app import Gateway

        class RecordingFusion:
            def __init__(self):
                self.scans = []
                self.frames = []
                self.epochs = []
                self.processed = 0
                self.errors = 0
                self.background = None

            def new_epoch(self, meta, acq):
                self.epochs.append((meta['pass_id'], acq))

            def submit(self, scan, acq):
                self.scans.append((scan['stream'], acq))

            def submit_frame(self, frame, acq):
                self.frames.append((frame['entry']['stream'], acq))

            def backlog(self):
                return 0

            def close(self):
                pass

        fusion_stub = RecordingFusion()
        gw = Gateway('live', viewer_cfg=CFG.viewer, presets={}, instruments=[],
                     fusion_factory=lambda _on: fusion_stub)
        acq = dict(generation='g1', epoch=1)
        meta = dict(
            pass_id='p1',
            devices=dict(lidar_left=dict(kind='lidar'), rgb_top=dict(kind='rgb', profile=dict(fps=10.0)),
                         rgb_left=dict(kind='rgb', profile=dict(fps=10.0))),
            streams=dict(presentation=dict(frames_per_sim_s=10.0)),
            calibration={},
        )
        gw.on_message(dict(type='meta', meta=meta, epoch=1, generation='g1', acq=acq))

        snap_a, client_a = gw.subscribe()
        snap_b, client_b = gw.subscribe()
        self.assertIn('client_id', snap_a)
        self.assertNotEqual(snap_a['client_id'], snap_b['client_id'])

        # Validation failures -> HTTP 400
        self.assertEqual(gw.set_display_options({'subscriptions': {'scans': False}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id']})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': 'c-unknown', 'subscriptions': {'scans': False}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'bogus': True}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'presentation': 'no'}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'scans': 1}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'rgb_streams': [123]}})[0], 400)

        # Client A mimics Fusion view with all RGB layers & raw scans OFF; Client B keeps defaults (all ON).
        code, body = gw.set_display_options({
            'client_id': snap_a['client_id'],
            'subscriptions': {'presentation': False, 'scans': False, 'rgb_streams': []},
        })
        self.assertEqual(code, 200)
        self.assertEqual(body['subscriptions'], dict(presentation=False, scans=False, rgb_streams=[]))

        pts = np.zeros(8, LIDAR_DTYPE)
        pts['x'] = 1.0
        gw.on_message(dict(type='scan', acq=acq, stream='lidar_left',
                           entry=dict(t_start=1.0, t_end=1.1), points=pts, received_wall=10.0, published_wall=10.0))
        gw.on_message(dict(type='frame', acq=acq, jpeg=b'\xff\xd8top\xff\xd9', received_wall=10.0,
                           entry=dict(stream='rgb_top', instrument=True, seq=1, sim_t=1.0, rendered_wall=10.0, width=8, height=8)))
        gw.on_message(dict(type='frame', acq=acq, jpeg=b'\xff\xd8pres\xff\xd9', received_wall=10.0,
                           entry=dict(stream='presentation', instrument=False, seq=1, sim_t=1.0, rendered_wall=10.0, width=8, height=8)))

        def drain(c):
            out = []
            while True:
                item = c.get(0.0)
                if item is None:
                    break
                out.append(item)
            return out

        ev_a = drain(client_a)
        ev_b = drain(client_b)
        self.assertEqual(ev_a, [])
        self.assertEqual([(e, p.get('stream')) for e, p in ev_b],
                         [('scan', 'lidar_left'), ('frame', 'rgb_top'), ('frame', 'presentation')])

        # Disconnect B so NO connected client subscribes to scans/RGB/presentation -> lazy encoding skips base64/preview,
        # yet DeviceHealth AND FusionWorker STILL receive every scan and RGB frame!
        gw.hub.disconnect(client_b)
        gw.on_message(dict(type='scan', acq=acq, stream='lidar_left',
                           entry=dict(t_start=1.1, t_end=1.2), points=pts, received_wall=10.1, published_wall=10.1))
        gw.on_message(dict(type='frame', acq=acq, jpeg=b'\xff\xd8top2\xff\xd9', received_wall=10.1,
                           entry=dict(stream='rgb_top', instrument=True, seq=2, sim_t=1.1, rendered_wall=10.1, width=8, height=8)))
        self.assertEqual(drain(client_a), [])
        self.assertNotIn('lidar_left', gw.state.last_scans)
        self.assertNotIn('rgb_top', gw.state.last_frames)
        self.assertEqual(gw.state.devices['lidar_left'].received, 2)
        self.assertEqual(gw.state.devices['rgb_top'].received, 2)
        self.assertEqual(len(fusion_stub.scans), 2)
        self.assertEqual(len(fusion_stub.frames), 2)

        # When Client A turns rgb_top and scans ON, gateway backfills latest cached payloads immediately.
        code, _ = gw.set_display_options({
            'client_id': snap_a['client_id'],
            'subscriptions': {'scans': True, 'rgb_streams': ['rgb_top']},
        })
        self.assertEqual(code, 200)
        backfill = drain(client_a)
        self.assertEqual([(e, p.get('stream')) for e, p in backfill], [('scan', 'lidar_left'), ('frame', 'rgb_top')])
        self.assertEqual(backfill[1][1]['seq'], 2)

    def test_js_compute_stream_subscriptions(self):
        script = r"""
const L = require(process.argv[1]);
const layers = L.createLayerState();
L.syncRgbLayers(layers, ['rgb_top', 'rgb_left', 'rgb_right'], 0.85);
const simDef = L.computeStreamSubscriptions({ page: 'overview', viewMode: 'sim', selectedDevice: null, selectedKind: null, layers });
const fusDef = L.computeStreamSubscriptions({ page: 'overview', viewMode: 'fusion', selectedDevice: null, selectedKind: null, layers });
L.setLayerEnabled(layers, 'lidar_scan', true);
L.setRgbLayerEnabled(layers, 'rgb_top', true);
const fusOneRgb = L.computeStreamSubscriptions({ page: 'overview', viewMode: 'fusion', selectedDevice: null, selectedKind: null, layers });
const simWithRgbOn = L.computeStreamSubscriptions({ page: 'overview', viewMode: 'sim', selectedDevice: null, selectedKind: null, layers });
const sensPres = L.computeStreamSubscriptions({ page: 'sensors', viewMode: 'fusion', selectedDevice: 'presentation', selectedKind: 'presentation', layers });
const sensLidar = L.computeStreamSubscriptions({ page: 'sensors', viewMode: 'fusion', selectedDevice: 'lidar_left', selectedKind: 'lidar', layers });
const sensRgb = L.computeStreamSubscriptions({ page: 'sensors', viewMode: 'fusion', selectedDevice: 'rgb_left', selectedKind: 'rgb', layers });
console.log(JSON.stringify({ simDef, fusDef, fusOneRgb, simWithRgbOn, sensPres, sensLidar, sensRgb }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual(r['simDef'], dict(presentation=True, scans=False, rgb_streams=[]))
        self.assertEqual(r['fusDef'], dict(presentation=False, scans=False, rgb_streams=[]))
        self.assertEqual(r['fusOneRgb'], dict(presentation=False, scans=True, rgb_streams=['rgb_top']))
        self.assertEqual(r['simWithRgbOn'], dict(presentation=True, scans=True, rgb_streams=[]))
        self.assertEqual(r['sensPres'], dict(presentation=True, scans=False, rgb_streams=[]))
        self.assertEqual(r['sensLidar'], dict(presentation=False, scans=True, rgb_streams=[]))
        self.assertEqual(r['sensRgb'], dict(presentation=False, scans=False, rgb_streams=['rgb_left']))


if __name__ == '__main__':
    unittest.main()
