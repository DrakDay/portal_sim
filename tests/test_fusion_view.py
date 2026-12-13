"""Deterministic unit tests for the unified Fusion View (projection, alignment/stale, replay auto-switch, layers, config)."""
from __future__ import annotations

import base64
import json
import shutil
import subprocess
import unittest
from pathlib import Path

import numpy as np

from portal_core import LIDAR_DTYPE
from portal_core.camera import (all_presentation_presets_calibration, camera_intrinsics, look_at_pose,
                                presentation_camera_calibration, project_point, rotmat_to_rpy_deg)
from portal_core.config import ConfigError, load_config

ROOT = Path(__file__).resolve().parents[1]
CFG = load_config(environ={})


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
        from sim.geometry import rotmat_rpy_deg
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
        from gateway.fusion_worker import cart_bbox_portal
        dims = dict(length_m=0.76, width_m=0.94, height_m=0.27, min=[-0.98, -0.47, 0.0], max=[-0.22, 0.47, 0.27])
        bbox = cart_bbox_portal(dims, displacement=0.60, v_est=0.25, v_scan=0.24, t=2.8)
        self.assertEqual(bbox['source'], 'fusion_estimate')
        self.assertEqual(bbox['frame'], 'portal')
        np.testing.assert_allclose(bbox['min'], [-0.38, -0.47, 0.0])
        np.testing.assert_allclose(bbox['max'], [0.38, 0.47, 0.27])
        np.testing.assert_allclose(bbox['center'], [0.0, 0.0, 0.135])
        self.assertIsNone(cart_bbox_portal(None, 0.6, v_est=0.25, v_scan=0.25, t=1.0))
        self.assertIsNone(cart_bbox_portal(dims, None, v_est=0.25, v_scan=0.25, t=1.0))

    def test_scan_preview_includes_per_point_range_and_intensity(self):
        from gateway.state import scan_preview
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
        from gateway.__main__ import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass='pass_0004', replay_pass=None)
        self.assertEqual(len(cc['instruments']), len(CFG.sensors.instances))
        self.assertIn('display', cc)
        self.assertEqual(cc['display']['alignment_warn_s'], CFG.viewer.display.alignment_warn_s)
        self.assertEqual(cc['display']['intensity_color_range'], list(CFG.viewer.display.intensity_color_range))
        self.assertEqual(cc['display']['fusion_bbox_fill_alpha'], CFG.viewer.display.fusion_bbox_fill_alpha)
        self.assertEqual(cc['display']['sensor_fov']['rgb_depth_m'], CFG.viewer.display.sensor_fov.rgb_depth_m)
        self.assertEqual(cc['display']['sensor_fov']['max_hfov_deg'], CFG.viewer.display.sensor_fov.max_hfov_deg)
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

    def test_fusion_worker_removed_bg_exception_still_emits_result(self):
        from gateway.fusion_worker import FusionWorker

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
                                v_scan=0.25, v_est=0.25, displacement=0.30, track_t=1.05,
                                accumulated=50, proc_s=0.002, latency_s=0.003)

                def cart_cloud(self):
                    return np.array([[-0.3, -0.4, 0.0, 0.0], [0.3, 0.4, 0.25, 0.0]], dtype=np.float64)

                def last_removed_background(self):
                    raise RuntimeError('forced removed_bg display error')

            worker.fusion = _StubFusion()
            acq = dict(generation='g1', epoch=1)
            worker.acq = acq
            with self.assertLogs('gateway.fusion_worker', level='WARNING') as cm:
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
        from gateway.app import Gateway
        from gateway.fusion_worker import FusionWorker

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

    def test_preprocessor_caches_removed_bg_from_single_pass(self):
        from fusion.background import Background, voxel_keys
        from fusion.preprocessing import ScanPreprocessor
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
        from gateway.__main__ import build_client_config
        from gateway.state import GatewayState
        from sim.geometry import rotmat_rpy_deg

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
        self.assertIsNone(by_id['rgb_top']['origin'])
        self.assertIsNone(by_id['rgb_top']['rpy_deg'])
        self.assertEqual(by_id['rgb_top']['calibration_source'], 'not_recorded')

        st = GatewayState('replay', cc['instruments'], viewer_cfg=CFG.viewer)
        evts = st.on_meta(manifest, dict(generation='replay', epoch=1))
        meta_evt = evts[0][1]
        np.testing.assert_allclose(meta_evt['devices']['lidar_left']['origin'], alt_origin, atol=1e-9)
        np.testing.assert_allclose(meta_evt['devices']['lidar_left']['rpy_deg'], alt_rpy, atol=1e-9)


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
        res = run_node(script, str(ROOT / 'viewer' / 'projection.js'), json.dumps(dict(cams=cams, pts=test_pts)))
        for name, exp_list in expected.items():
            for exp, got in zip(exp_list, res['out'][name]):
                if exp is None:
                    self.assertIsNone(got)
                else:
                    np.testing.assert_allclose(got, exp, atol=1e-9)
        self.assertEqual(res['rect'], dict(x=0, y=0, w=1600, h=900))
        self.assertIsNone(res['behind'])
        self.assertEqual(res['cornersLen'], 4)


class ViewerFusionLogicJsTests(unittest.TestCase):
    def test_time_alignment_and_stale_logic(self):
        script = r"""
const L = require(process.argv[1]);
const scans = {
  lidar_left: { t_start: 2.80, t_end: 2.90, received_wall: 100.0 },
  lidar_right: { t_start: 2.80, t_end: 2.90, received_wall: 100.02 },
};
const ok = L.computeTimeAlignment({
  simState: 'running', source: 'live', baseMode: 'presentation',
  frame: { sim_t: 2.867, received_wall: 100.05 }, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const warn = L.computeTimeAlignment({
  simState: 'running', source: 'live', baseMode: 'presentation',
  frame: { sim_t: 3.20, received_wall: 100.05 }, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const stale = L.computeTimeAlignment({
  simState: 'running', source: 'live', baseMode: 'presentation',
  frame: { sim_t: 2.867, received_wall: 100.05 }, scans, nowWall: 103.50, staleAfterS: 2.0, alignWarnS: 0.15,
});
const pausedStale = L.computeTimeAlignment({
  simState: 'paused', source: 'live', baseMode: 'presentation',
  frame: { sim_t: 2.867, received_wall: 100.05 }, scans, nowWall: 105.00, staleAfterS: 2.0, alignWarnS: 0.15,
});
const missFrame = L.computeTimeAlignment({
  simState: 'running', source: 'replay', baseMode: 'presentation',
  frame: null, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const missRgb = L.computeTimeAlignment({
  simState: 'running', source: 'live', baseMode: 'rgb_top',
  frame: null, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const idle = L.computeTimeAlignment({
  simState: 'idle', source: 'live', baseMode: 'presentation',
  frame: { sim_t: null, received_wall: 100.05 }, scans: {}, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
console.log(JSON.stringify({ ok, warn, stale, pausedStale, missFrame, missRgb, idle }));
"""
        r = run_node(script, str(ROOT / 'viewer' / 'fusion_logic.js'))
        self.assertEqual((r['ok']['status'], r['ok']['offsetMs']), ('ok', 17))
        self.assertEqual(r['warn']['status'], 'warn')
        self.assertEqual(r['stale']['status'], 'stale')
        self.assertGreater(r['stale']['maxAgeS'], 2.0)
        self.assertEqual(r['pausedStale']['status'], 'paused_stale')
        self.assertEqual((r['missFrame']['status'], r['missFrame']['frameMissing']), ('missing', True))
        self.assertEqual((r['missRgb']['status'], r['missRgb']['reason']), ('missing', 'rgb_not_captured'))
        self.assertEqual((r['idle']['status'], r['idle']['scansMissing']), ('idle', True))

    def test_replay_base_auto_switch_and_pip_auto_hide(self):
        script = r"""
const L = require(process.argv[1]);
const replayAuto = L.resolveBaseMode({ currentBase: 'presentation', userChoseBase: false, source: 'replay', metaKnown: true, hasPresentationStream: false });
const replayUserOverride = L.resolveBaseMode({ currentBase: 'presentation', userChoseBase: true, source: 'replay', metaKnown: true, hasPresentationStream: false });
const replayWithPres = L.resolveBaseMode({ currentBase: 'presentation', userChoseBase: false, source: 'replay', metaKnown: true, hasPresentationStream: true });
const liveMode = L.resolveBaseMode({ currentBase: 'presentation', userChoseBase: false, source: 'live', metaKnown: true, hasPresentationStream: false });
const pip = {
  presentation: L.shouldShowPiP('presentation'),
  rgb_top: L.shouldShowPiP('rgb_top'),
  pure3d: L.shouldShowPiP('pure3d'),
};
console.log(JSON.stringify({ replayAuto, replayUserOverride, replayWithPres, liveMode, pip }));
"""
        r = run_node(script, str(ROOT / 'viewer' / 'fusion_logic.js'))
        self.assertEqual((r['replayAuto']['base'], r['replayAuto']['autoSwitched']), ('pure3d', True))
        self.assertIsNotNone(r['replayAuto']['notice'])
        self.assertEqual((r['replayUserOverride']['base'], r['replayUserOverride']['autoSwitched']), ('presentation', False))
        self.assertIsNotNone(r['replayUserOverride']['notice'])
        self.assertEqual((r['replayWithPres']['base'], r['replayWithPres']['notice']), ('presentation', None))
        self.assertEqual((r['liveMode']['base'], r['liveMode']['autoSwitched']), ('presentation', False))
        self.assertEqual(r['pip'], dict(presentation=True, rgb_top=True, pure3d=False))

    def test_replay_base_before_meta_to_after_meta_sequence(self):
        script = r"""
const L = require(process.argv[1]);
// Case A: replay recording WITHOUT presentation stream
const aBefore = L.resolveBaseMode({ currentBase: 'presentation', userChoseBase: false, source: 'replay', metaKnown: false, hasPresentationStream: false });
const aAfter = L.resolveBaseMode({ currentBase: aBefore.base, userChoseBase: false, source: 'replay', metaKnown: true, hasPresentationStream: false });

// Case B: replay recording WITH presentation stream
const bBefore = L.resolveBaseMode({ currentBase: 'presentation', userChoseBase: false, source: 'replay', metaKnown: false, hasPresentationStream: false });
const bAfter = L.resolveBaseMode({ currentBase: bBefore.base, userChoseBase: false, source: 'replay', metaKnown: true, hasPresentationStream: true });

// Case C: replay recording WITH presentation stream even if currentBase started as pure3d (no user choice)
const cAfter = L.resolveBaseMode({ currentBase: 'pure3d', userChoseBase: false, source: 'replay', metaKnown: true, hasPresentationStream: true });

console.log(JSON.stringify({ aBefore, aAfter, bBefore, bAfter, cAfter }));
"""
        r = run_node(script, str(ROOT / 'viewer' / 'fusion_logic.js'))
        self.assertEqual((r['aBefore']['base'], r['aBefore']['autoSwitched'], r['aBefore']['notice']), ('presentation', False, None))
        self.assertEqual((r['aAfter']['base'], r['aAfter']['autoSwitched']), ('pure3d', True))
        self.assertIsNotNone(r['aAfter']['notice'])
        self.assertEqual((r['bBefore']['base'], r['bBefore']['autoSwitched'], r['bBefore']['notice']), ('presentation', False, None))
        self.assertEqual((r['bAfter']['base'], r['bAfter']['autoSwitched'], r['bAfter']['notice']), ('presentation', False, None))
        self.assertEqual((r['cAfter']['base'], r['cAfter']['notice']), ('presentation', None))

    def test_validate_display_config_fails_visibly_when_missing(self):
        from gateway.__main__ import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        script = r"""
const L = require(process.argv[1]);
const validCfg = JSON.parse(process.argv[2]);
const okRes = L.validateDisplayConfig(validCfg);
const noDisp = L.validateDisplayConfig({ source: 'live' });
const partial = JSON.parse(JSON.stringify(validCfg));
delete partial.display.intensity_color_range;
delete partial.display.sensor_fov;
const partialRes = L.validateDisplayConfig(partial);
console.log(JSON.stringify({ okRes: okRes.ok, noDisp, partialRes }));
"""
        r = run_node(script, str(ROOT / 'viewer' / 'fusion_logic.js'), json.dumps(cc))
        self.assertTrue(r['okRes'])
        self.assertFalse(r['noDisp']['ok'])
        self.assertIn('display', r['noDisp']['missing'])
        self.assertTrue(r['noDisp']['error'])
        self.assertFalse(r['partialRes']['ok'])
        self.assertIn('display.intensity_color_range', r['partialRes']['missing'])
        self.assertIn('display.sensor_fov', r['partialRes']['missing'])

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
        r = run_node(script, str(ROOT / 'viewer' / 'fusion_logic.js'))
        self.assertTrue(r['removed_bg_on'])
        self.assertFalse(r['thermal_on'])
        self.assertEqual(r['scan_opacity'], 1.0)
        self.assertEqual(r['accum_opacity'], 0.0)
        self.assertEqual(r['colorMode'], 'range')
        self.assertTrue(r['plannedCollapsedDefault'])
        self.assertFalse(r['plannedUserExpanded'])
        self.assertFalse(r['plannedAutoExpandedOnData'])


if __name__ == '__main__':
    unittest.main()
