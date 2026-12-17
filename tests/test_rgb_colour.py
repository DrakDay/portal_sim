"""Data-level RGB-to-LiDAR colouring (fusion/rgb/colouring.py): deterministic synthetic cameras and points. No Isaac."""
from __future__ import annotations

import ast
import base64
import io
import json
import re
import unittest
from pathlib import Path

import numpy as np

from fusion.projection import depth_buffer, dilate_cells_for_depth, visible_in_camera
from fusion.rgb.colouring import RgbColouriser, VoxelColours, select_colours
from portal_core.calibration.pinhole import project_point, project_points
from portal_core.config import load_config

from test_fusion_view import run_node

ROOT = Path(__file__).resolve().parents[1]
RED, BLUE, GREEN = (255, 0, 0), (0, 0, 255), (0, 255, 0)
W, H = 64, 48


def cfg(**over) -> dict:
    """Explicit test parameters (the shipped values live in config/fusion.yaml rgb_colour)."""
    c = dict(enabled=True, max_frame_offset_s=0.2, frame_buffer_s=1.0, selection='nearest', min_depth_m=0.05,
             image_margin_px=0, occlusion=True, zbuffer_width_cells=32, zbuffer_dilate_voxels=0.75,
             zbuffer_max_dilate_cells=12, occlusion_tolerance_m=0.03, sample_width_px=W, decode_threads=0)
    c.update(over)
    return c


def down_camera(eye, *, fx=32.0, distortion=None) -> dict:
    """Camera looking down (-Z): image right = -Y, image up = +X (so +X is towards v = 0)."""
    intr = dict(width=W, height=H, fx=fx, fy=fx, cx=W / 2, cy=H / 2)
    if distortion:
        intr['distortion'] = distortion
    return dict(intrinsics=intr, pose=dict(eye=list(eye), forward=[0.0, 0.0, -1.0], right=[0.0, -1.0, 0.0],
                                           up=[1.0, 0.0, 0.0]))


def image(colour, bottom=None) -> np.ndarray:
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = colour
    if bottom is not None:
        img[H // 2:] = bottom                     # v >= cy: points behind (-X of) the optical axis
    return img


def colouriser(cameras: dict, **over) -> RgbColouriser:
    manifest = dict(streams={c: dict(kind='rgb') for c in cameras}, calibration=dict(cameras))
    return RgbColouriser(manifest, cfg(**over), 0.01, {'lidar_left': np.array([0.0, 1.0, 0.5])})


def scan(col: RgbColouriser, xyz, *, times=None, v_est=0.0, model=None):
    xyz = np.asarray(xyz, float)
    times = np.zeros(len(xyz)) if times is None else np.asarray(times, float)
    disp = v_est * times
    model = np.zeros((0, 3)) if model is None else np.asarray(model, float)
    return col.colour_scan('lidar_left', xyz, times, disp, v_est, model)


def cloud(col: RgbColouriser, xyz, displacement=0.0):
    from fusion.voxel_grid import voxel_keys
    cart = np.asarray(xyz, float).copy()
    cart[:, 0] -= displacement
    return col.cloud_colours(voxel_keys(cart, 0.01))


class ProjectionTests(unittest.TestCase):
    def test_vectorised_projection_matches_scalar_and_known_pixels(self):
        cam = down_camera([0.0, 0.0, 2.0])
        u, v, d, ok = project_points([[0, 0, 0], [0.5, 0, 0], [0, -0.25, 1.0], [0, 0, 2.5]], cam)
        np.testing.assert_allclose(u[:3], [32.0, 32.0, 32.0 + 32 * 0.25 / 1.0])
        np.testing.assert_allclose(v[:3], [24.0, 24.0 - 32 * 0.5 / 2.0, 24.0])
        np.testing.assert_allclose(d[:3], [2.0, 2.0, 1.0])
        self.assertEqual(ok.tolist(), [True, True, True, False])              # behind the camera
        self.assertTrue(np.isnan(u[3]))
        rng = np.random.default_rng(3)
        pts = rng.uniform([-0.6, -0.6, -0.2], [0.6, 0.6, 1.5], (200, 3))
        for dist in (None, dict(k1=-0.21, k2=0.05, p1=0.001, p2=-0.002, k3=-0.004)):
            cam = down_camera([0.1, -0.05, 2.0], distortion=dist)
            u, v, d, ok = project_points(pts, cam)
            for i, p in enumerate(pts):
                ref = project_point(p, cam)
                self.assertEqual(ok[i], ref is not None)
                if ref is not None:
                    np.testing.assert_allclose((u[i], v[i], d[i]), ref, rtol=0, atol=1e-9)

    def test_projection_uses_recorded_distortion(self):
        dist = dict(k1=-0.3, k2=0.0, p1=0.0, p2=0.0, k3=0.0)
        ideal = project_points([[0.5, 0.5, 0.0]], down_camera([0, 0, 1.0]))[0][0]
        barrel = project_points([[0.5, 0.5, 0.0]], down_camera([0, 0, 1.0], distortion=dist))[0][0]
        self.assertLess(abs(barrel - W / 2), abs(ideal - W / 2))                 # barrel pulls points inward


class MotionCompensationTests(unittest.TestCase):
    def test_time_offset_moves_points_by_v_est_dt(self):
        # The return at x = -0.01 (behind the axis -> blue half) was acquired at t = 0; the frame is at t = 0.1 and the
        # cart moves +X at 0.5 m/s, so at frame time the surface is at x = +0.04 -> red half.
        for v_est, expected in ((0.5, RED), (0.0, BLUE)):
            col = colouriser({'cam': down_camera([0.0, 0.0, 2.0])})
            col.add_frame('cam', dict(sim_t=0.1), rgb=image(RED, bottom=BLUE))
            r = scan(col, [[-0.01, 0.0, 0.0]], times=[0.0], v_est=v_est)
            self.assertEqual(r['coloured'], 1)
            self.assertAlmostEqual(r['frame_offset_s']['cam'], 0.1)
            c = cloud(col, [[-0.01, 0.0, 0.0]], displacement=0.0)
            self.assertEqual(tuple(c['rgb'][0]), expected, v_est)

    def test_frame_outside_max_offset_is_not_used(self):
        col = colouriser({'cam': down_camera([0.0, 0.0, 2.0])}, max_frame_offset_s=0.05)
        col.add_frame('cam', dict(sim_t=0.3), rgb=image(RED))
        r = scan(col, [[0.0, 0.0, 0.0]], times=[0.0])
        self.assertEqual((r['coloured'], r['frame_offset_s']['cam']), (0, None))
        c = cloud(col, [[0.0, 0.0, 0.0]])
        self.assertEqual((bool(c['coloured'][0]), int(c['count'][0])), (False, 0))

    def test_nearest_frame_in_time_is_selected(self):
        col = colouriser({'cam': down_camera([0.0, 0.0, 2.0])})
        for t, colour in ((0.0, BLUE), (0.04, RED), (0.09, GREEN)):
            col.add_frame('cam', dict(sim_t=t), rgb=image(colour))
        scan(col, [[0.0, 0.0, 0.0]], times=[0.05])
        self.assertEqual(tuple(cloud(col, [[0.0, 0.0, 0.0]])['rgb'][0]), RED)


class OcclusionTests(unittest.TestCase):
    PLANE = np.array([[x, y, 1.0] for x in np.arange(-0.3, 0.3, 0.01) for y in np.arange(-0.3, 0.3, 0.01)])

    def test_point_behind_a_plane_is_not_coloured(self):
        near, far = [0.0, 0.0, 1.0], [0.02, 0.01, 0.5]                     # depth 1.0 vs 1.5 behind the plane
        col = colouriser({'cam': down_camera([0.0, 0.0, 2.0])})
        col.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
        r = scan(col, [near, far], model=self.PLANE)
        self.assertEqual(r['coloured'], 1)
        c = cloud(col, [near, far])
        self.assertEqual(c['coloured'].tolist(), [True, False])
        self.assertEqual(tuple(c['rgb'][1]), (0, 0, 0))                   # never invented

    def test_disabling_occlusion_colours_both(self):
        col = colouriser({'cam': down_camera([0.0, 0.0, 2.0])}, occlusion=False)
        col.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
        self.assertEqual(scan(col, [[0, 0, 1.0], [0.02, 0.01, 0.5]], model=self.PLANE)['coloured'], 2)

    def test_depth_buffer_min_and_dilation(self):
        grid, scale = depth_buffer(np.array([10.0, 10.5]), np.array([10.0, 10.2]), np.array([2.0, 1.0]), W, H, 32, 0)
        self.assertEqual(grid[5, 5], 1.0)
        self.assertEqual(np.isfinite(grid).sum(), 1)
        grid, _ = depth_buffer(np.array([10.0]), np.array([10.0]), np.array([1.0]), W, H, 32, 1)
        self.assertEqual(np.isfinite(grid).sum(), 9)
        view = visible_in_camera(np.array([[0.0, 0.0, 0.0], [5.0, 0.0, 0.0]]), np.zeros((0, 3)),
                                 down_camera([0, 0, 2.0]), cfg(), voxel_m=0.01)
        self.assertEqual(view['visible'].tolist(), [True, False])               # outside the image


class MultiCameraTests(unittest.TestCase):
    def setup(self, rule):
        # near: 1 m above, 0.3 m off-axis (red); far: 3 m above, on-axis (blue). Point at the origin.
        col = colouriser({'near': down_camera([0.3, 0.0, 1.0]), 'far': down_camera([0.0, 0.0, 3.0])}, selection=rule)
        col.add_frame('near', dict(sim_t=0.0), rgb=image(RED))
        col.add_frame('far', dict(sim_t=0.0), rgb=image(BLUE))
        r = scan(col, [[0.0, 0.0, 0.0]])
        return r, cloud(col, [[0.0, 0.0, 0.0]])

    def test_nearest_rule_takes_smallest_depth(self):
        r, c = self.setup('nearest')
        self.assertEqual((tuple(c['rgb'][0]), r['per_camera']), (RED, {'far': 0, 'near': 1}))

    def test_centre_rule_takes_smallest_image_radius(self):
        r, c = self.setup('centre')
        self.assertEqual((tuple(c['rgb'][0]), r['per_camera']), (BLUE, {'far': 1, 'near': 0}))

    def test_weighted_rule_inverse_square_depth(self):
        _, c = self.setup('weighted')
        np.testing.assert_allclose(c['rgb'][0].astype(float), [255 * 9 / 10, 0, 255 / 10], atol=0.5 + 1e-9)

    def test_unknown_rule_rejected(self):
        with self.assertRaises(ValueError):
            select_colours([], [], 'brightest', 0)


class UncolouredAndAccumulationTests(unittest.TestCase):
    def test_points_seen_by_no_camera_stay_uncoloured_and_flagged(self):
        col = colouriser({'cam': down_camera([0.0, 0.0, 2.0])})
        col.add_frame('cam', dict(sim_t=0.0), rgb=image(GREEN))
        pts = [[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [0.0, 0.0, 2.5]]              # in view, outside FOV, behind camera
        r = scan(col, pts)
        self.assertEqual((r['points'], r['coloured']), (3, 1))
        c = cloud(col, pts)
        self.assertEqual(c['coloured'].tolist(), [True, False, False])
        self.assertEqual(c['count'].tolist(), [1, 0, 0])
        self.assertEqual(c['summary']['coloured'], 1)
        self.assertAlmostEqual(c['summary']['coverage'], 1 / 3)
        self.assertTrue(np.isfinite(c['range_m']).all())                     # range known even when uncoloured

    def test_without_rgb_streams_nothing_is_coloured(self):
        col = colouriser({})
        r = scan(col, [[0.0, 0.0, 0.0]])
        c = cloud(col, [[0.0, 0.0, 0.0]])
        self.assertEqual((r['coloured'], c['summary']['coverage'], c['summary']['cameras']), (0, 0.0, []))

    def test_voxel_running_mean_and_count(self):
        vc = VoxelColours()
        keys = np.array([7, 7, 9])
        vc.add(keys, np.array([1.0, 0.8, 2.0]), np.array([[200, 0, 0], [100, 50, 0], [9, 9, 9]], float),
               np.array([True, True, False]))
        vc.add(np.array([7]), np.array([1.2]), np.array([[150, 100, 30]], float), np.array([True]))
        rgb, count, rng = vc.lookup(np.array([7, 9, 11]))
        self.assertEqual(rgb[0].tolist(), [150, 50, 10])
        self.assertEqual(count.tolist(), [3, 0, 0])
        self.assertEqual(rgb[1].tolist(), [0, 0, 0])                          # uncoloured observation adds no colour
        np.testing.assert_allclose(rng[:2], [0.8, 2.0])
        self.assertTrue(np.isnan(rng[2]))

    def test_frames_accumulate_per_voxel_across_scans(self):
        col = colouriser({'cam': down_camera([0.0, 0.0, 2.0])})
        col.add_frame('cam', dict(sim_t=0.0), rgb=image((200, 0, 0)))
        scan(col, [[0.0, 0.0, 0.0]], times=[0.0])
        col.add_frame('cam', dict(sim_t=0.1), rgb=image((100, 60, 0)))
        scan(col, [[0.0, 0.0, 0.0]], times=[0.1])
        c = cloud(col, [[0.0, 0.0, 0.0]])
        self.assertEqual((c['rgb'][0].tolist(), int(c['count'][0])), ([150, 30, 0], 2))

    def test_jpeg_frames_are_decoded_reduced_and_sampled(self):
        from PIL import Image
        big = np.zeros((480, 640, 3), np.uint8)
        big[:] = (0, 200, 0)
        buf = io.BytesIO()
        Image.fromarray(big).save(buf, 'JPEG', quality=95)
        cam = down_camera([0.0, 0.0, 2.0])
        cam['intrinsics'].update(width=640, height=480, fx=320.0, fy=320.0, cx=320.0, cy=240.0)
        for threads in (0, 1):
            col = colouriser({'cam': cam}, sample_width_px=160, decode_threads=threads)
            col.add_frame('cam', dict(sim_t=0.0), jpeg=buf.getvalue())
            if threads > 0:
                import time
                for _ in range(200):
                    if col.stores['cam'].decoded >= 1:
                        break
                    time.sleep(0.005)
            scan(col, [[0.0, 0.0, 0.0]])
            self.assertEqual(col.stores['cam'].image(col.stores['cam'].frames[0]).shape, (120, 160, 3))
            r, g, b = cloud(col, [[0.0, 0.0, 0.0]])['rgb'][0].tolist()
            self.assertTrue(r < 10 and abs(g - 200) < 6 and b < 10, (r, g, b))
            col.close()


class ConfigAndOnlineIntegrationTests(unittest.TestCase):
    def test_config_has_rgb_colour_block(self):
        rc = load_config().as_dict()['fusion']['rgb_colour']
        self.assertIn(rc['selection'], ('nearest', 'centre', 'weighted'))
        self.assertGreater(rc['max_frame_offset_s'], 0)

    def test_online_fusion_exposes_coloured_cloud_aligned_with_cart_cloud(self):
        from fusion.online import OnlineLidarFusion
        fusion = OnlineLidarFusion.__new__(OnlineLidarFusion)
        from fusion.lidar.accumulation import CartAccumulator
        fusion._accumulator = CartAccumulator(0.01, 1)
        fusion._colour = colouriser({'cam': down_camera([0.0, 0.0, 2.0])})
        fusion._colour.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
        xyz = np.array([[0.0, 0.0, 0.0], [5.0, 0.0, 0.0]])
        disp = np.zeros(2)
        fusion._accumulator.add(xyz, disp, 0)
        fusion._colour.colour_scan('lidar_left', xyz, np.zeros(2), disp, 0.0, fusion._accumulator.positions())
        rows, colour = fusion.coloured_cart_cloud()
        np.testing.assert_allclose(rows, fusion.cart_cloud())
        by_x = {round(r[0], 2): (bool(f), tuple(c)) for r, f, c in zip(rows, colour['coloured'], colour['rgb'])}
        self.assertEqual(by_x, {0.0: (True, RED), 5.0: (False, (0, 0, 0))})
        self.assertEqual(len(fusion._accumulator.positions()), 2)

    def test_cloud_keys_rows_match_cloud_and_keys_match_voxels(self):
        from fusion.lidar.accumulation import CartAccumulator
        from fusion.voxel_grid import voxel_keys
        rng = np.random.default_rng(1)
        acc = CartAccumulator(0.01, 2)
        for i in range(30):
            acc.add(rng.uniform(-0.2, 0.2, (400, 3)), rng.uniform(0, 0.01, 400), i % 2)
        rows, keys = acc.cloud_keys()
        np.testing.assert_array_equal(rows, acc.cloud())
        np.testing.assert_array_equal(voxel_keys(rows[:, :3], 0.01), keys)
        self.assertEqual(len(acc.positions()), len(acc.keys))


class GatewayRelayTests(unittest.TestCase):
    def test_worker_relays_frames_and_colour_without_computing(self):
        import backend.fusion_worker as fw
        from unittest.mock import patch
        seen, done = [], []

        class FakeFusion:
            _source_index = {'lidar_left': 0}

            def __init__(self, *a, **k):
                pass

            def add_frame(self, stream, entry, *, jpeg=None, rgb=None):
                seen.append(('frame', stream, entry['sim_t'], jpeg))
                return True

            def process(self, scan):
                seen.append(('scan', scan['stream']))
                return dict(stream='lidar_left', t_start=0.0, t_end=0.1, points=2, foreground=2, v_scan=0.2,
                            v_est=0.2, accumulated=2, proc_s=0.001, latency_s=0.0, colour=dict(coloured=1))

            def coloured_cart_cloud(self):
                rows = np.array([[0.0, 0, 0, 0], [0.01, 0, 0, 0]])
                return rows, dict(rgb=np.array([[1, 2, 3], [0, 0, 0]], np.uint8), coloured=np.array([True, False]),
                                  range_m=np.array([0.5, np.nan]), count=np.array([1, 0]),
                                  summary=dict(voxels=2, coloured=1, coverage=0.5, cameras=['rgb_top']))

        cfg = load_config().as_dict()
        portal = dict(cart=dict(width_y=1.0, height=0.3), envelope=cfg['portal']['envelope'])
        acq = dict(generation='g', epoch=1)
        with patch.object(fw, 'OnlineLidarFusion', FakeFusion):
            w = fw.FusionWorker(cfg['sensors']['lidar'], cfg['fusion'], portal, None, cloud_every_scans=1,
                                cloud_max_points=10, on_result=lambda r, c, a: done.append((r, c, a)))
            self.addCleanup(w.close)
            w.new_epoch(dict(pass_id='p', devices={'x': 1}), acq)
            w.submit_frame(dict(entry=dict(stream='rgb_top', sim_t=0.05), jpeg=b'J'), acq)
            w.submit_frame(dict(entry=dict(stream='rgb_top', sim_t=0.06), jpeg=b'old'), dict(generation='g', epoch=0))
            w.submit(dict(stream='lidar_left', entry=dict(t_start=0.0, t_end=0.1), published_wall=None), acq)
            for _ in range(200):
                if done:
                    break
                import time
                time.sleep(0.01)
        self.assertEqual(seen, [('frame', 'rgb_top', 0.05, b'J'), ('scan', 'lidar_left')])   # obsolete frame dropped
        result, cloud_payload, a = done[0]
        self.assertEqual((result['colour'], a), (dict(coloured=1), acq))
        self.assertEqual(base64.b64decode(cloud_payload['rgb_b64']), bytes([1, 2, 3, 0, 0, 0]))
        self.assertEqual(base64.b64decode(cloud_payload['coloured_b64']), bytes([1, 0]))
        self.assertEqual(cloud_payload['colour']['coverage'], 0.5)


class LayeringBoundaryTests(unittest.TestCase):
    """All colouring math lives in fusion/ (pure helpers in portal_core); gateway relays, viewer renders."""

    FUSION_NAMES = {'project_points', 'project_point', 'distort_normalized', 'depth_buffer', 'dilate_cells_for_depth',
                    'visible_in_camera', 'select_colours', 'sample_colours', 'voxel_keys', 'VoxelColours', 'RgbColouriser'}

    def test_gateway_uses_no_projection_or_colouring_math(self):
        offenders = []
        for path in sorted((ROOT / 'backend').rglob('*.py')):
            tree = ast.parse(path.read_text(encoding='utf-8'))
            names = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)}
            names |= {a.name for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) for a in n.names}
            names |= {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
            mods = {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.module}
            bad = sorted(names & self.FUSION_NAMES) + sorted(m for m in mods if m.startswith('fusion.') and m not in
                                                             ('fusion.online', 'fusion.lidar.background'))
            if bad:
                offenders.append(f'{path.name}: {bad}')
        self.assertEqual(offenders, [])

    def test_viewer_samples_no_pixels_and_computes_no_colour(self):
        forbidden = re.compile(r'getImageData|zbuffer|depthBuffer|max_frame_offset|occlusion_tolerance|v_est\s*\*')
        offenders = []
        for path in sorted((ROOT / 'frontend').rglob('*.js')):
            for i, line in enumerate(path.read_text(encoding='utf-8').splitlines(), 1):
                if forbidden.search(line):
                    offenders.append(f'{path.name}:{i}: {line.strip()[:80]}')
        self.assertEqual(offenders, [])

    def test_viewer_defaults_coloured_cloud_and_frusta_off(self):
        script = r"""
const L = require(process.argv[1]);
const layers = L.createLayerState();
L.syncRgbLayers(layers, ['rgb_top', 'rgb_left'], 0.85);
const def = JSON.parse(JSON.stringify({ accum: layers.lidar_accum, scan: layers.lidar_scan.on, rgb: layers.rgb_cameras }));
L.setFusedColorMode(layers, 'range'); const range = layers.lidar_accum.colorMode;
L.setFusedColorMode(layers, 'intensity'); const kept = layers.lidar_accum.colorMode;
const infos = {
  empty: L.fusedCloudColourInfo(null),
  noColour: L.fusedCloudColourInfo({ points: 5 }),
  noRgb: L.fusedCloudColourInfo({ points: 5, rgb_b64: 'AA', colour: { voxels: 5, coloured: 0, coverage: 0, cameras: [] } }),
  ok: L.fusedCloudColourInfo({ points: 4, rgb_b64: 'AA', colour: { voxels: 4, coloured: 3, coverage: 0.75, cameras: ['rgb_top'], selection: 'nearest' } }),
};
console.log(JSON.stringify({ def, range, kept, modes: L.FUSED_COLOR_MODES, infos }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual((r['def']['accum']['on'], r['def']['accum']['colorMode'], r['def']['scan']), (True, 'rgb', False))
        self.assertEqual(r['def']['rgb'], {'rgb_top': dict(on=False, opacity=0.85), 'rgb_left': dict(on=False, opacity=0.85)})
        self.assertEqual((r['range'], r['kept'], r['modes']), ('range', 'range', ['rgb', 'thermal', 'device', 'range']))
        self.assertEqual([r['infos'][k]['state'] for k in ('empty', 'noColour', 'noRgb', 'ok')],
                         ['empty', 'no_colour', 'no_rgb', 'ok'])
        self.assertEqual((r['infos']['ok']['coverage'], r['infos']['ok']['uncoloured']), (0.75, 1))


class ReviewRegressionTests(unittest.TestCase):
    """Deterministic regression tests for round-1 review findings 1-4 (each fails on 0259775, passes after fix)."""

    @staticmethod
    def _shipped_camera_calibs(profile_name: str = 'dataset') -> dict[str, dict]:
        from portal_core.calibration.pinhole import instrument_camera_calibration
        from portal_core.sensors.instruments import rgb_acquisition_parameters
        from portal_core.calibration.scene_baseline import load_scene_calibration
        from sim.scene_builder.authoring.geometry import rotmat_rpy_deg

        cfg_dict = load_config(environ={}).as_dict()
        cal_file = load_scene_calibration()
        out = {}
        for inst in cfg_dict['sensors']['instances']:
            if inst['type'] != 'rgb':
                continue
            cid = inst['id']
            prm = rgb_acquisition_parameters(cfg_dict['sensors'], inst, profile_name)
            pose = cal_file[cid]
            T = np.eye(4)
            T[:3, :3] = rotmat_rpy_deg(*pose['rpy_deg'])
            T[:3, 3] = pose['origin']
            out[cid] = instrument_camera_calibration(prm, cfg_dict['sensors']['camera_defaults'], T, inst['frame'])
        return out

    def test_finding1_shipped_cameras_never_colour_points_behind_1cm_voxel_surface(self):
        cfg_dict = load_config(environ={}).as_dict()
        rc = dict(cfg_dict['fusion']['rgb_colour'], decode_threads=0)
        voxel_m = cfg_dict['fusion']['lidar_online']['accumulate_voxel_m']
        # Cart surface occluders (1 cm voxel spacing) and targets 5 cm behind each surface.
        geometries = {
            'rgb_left': (
                np.array([[x, 0.457, z] for x in np.arange(-0.02, 0.34, voxel_m) for z in np.arange(0.01, 0.26, voxel_m)]),
                np.array([[x, 0.407, z] for x in np.arange(0.04, 0.28, 0.015) for z in np.arange(0.05, 0.22, 0.015)]),
                np.array([[0.16, 0.457, 0.133]]),
            ),
            'rgb_right': (
                np.array([[x, -0.457, z] for x in np.arange(-0.02, 0.34, voxel_m) for z in np.arange(0.01, 0.26, voxel_m)]),
                np.array([[x, -0.407, z] for x in np.arange(0.04, 0.28, 0.015) for z in np.arange(0.05, 0.22, 0.015)]),
                np.array([[0.16, -0.457, 0.133]]),
            ),
            'rgb_top': (
                np.array([[x, y, 0.266] for x in np.arange(-0.30, 0.31, voxel_m) for y in np.arange(-0.30, 0.31, voxel_m)]),
                np.array([[x, y, 0.216] for x in np.arange(-0.20, 0.21, 0.02) for y in np.arange(-0.20, 0.21, 0.02)]),
                np.array([[0.0, 0.0, 0.266]]),
            ),
        }
        for profile in ('dataset', 'live'):
            calibs = self._shipped_camera_calibs(profile)
            for cam_id, (occ, behind, front) in geometries.items():
                with self.subTest(profile=profile, camera=cam_id):
                    calib = calibs[cam_id]
                    manifest = dict(streams={cam_id: dict(kind='rgb')}, calibration={cam_id: calib})
                    col = RgbColouriser(manifest, rc, voxel_m, {'lidar_left': np.array([0.0, 0.8, 0.3])})
                    self.addCleanup(col.close)
                    img = np.full((64, 64, 3), RED, np.uint8)
                    col.add_frame(cam_id, dict(sim_t=0.0), rgb=img)
                    r_behind = scan(col, behind, model=occ)
                    self.assertEqual(r_behind['coloured'], 0,
                                     f'{cam_id} ({profile}) leaked {r_behind["coloured"]}/{len(behind)} points behind surface')
                    r_front = scan(col, front, model=occ)
                    self.assertEqual(r_front['coloured'], len(front),
                                     f'{cam_id} ({profile}) failed to colour visible front point')
                    # Also test sub-voxel jittered occluders (mimicking CartAccumulator first-point voxel storage).
                    rng = np.random.default_rng(42)
                    occ_jitter = occ + rng.uniform(0.0, voxel_m * 0.9, occ.shape)
                    r_behind_j = scan(col, behind, model=occ_jitter)
                    self.assertEqual(r_behind_j['coloured'], 0,
                                     f'{cam_id} ({profile}, jittered) leaked {r_behind_j["coloured"]}/{len(behind)} points')

    def test_finding1_dilate_cells_scales_with_depth_and_respects_cap(self):
        calibs = self._shipped_camera_calibs('dataset')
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

    def test_finding2_async_decode_never_blocks_and_uses_ready_frame_or_skips(self):
        import threading
        from unittest.mock import patch
        from fusion.rgb.frames import FrameStore

        gate = threading.Event()
        started = threading.Event()
        self.addCleanup(gate.set)

        orig_decode = FrameStore._decode

        def slow_decode(store_self, item):
            if item[0] >= 0.02:
                started.set()
                gate.wait(timeout=5.0)
            return orig_decode(store_self, item)

        cam = down_camera([0.0, 0.0, 2.0])
        with patch.object(FrameStore, '_decode', slow_decode):
            # Case A: only frame is still decoding -> colour_scan must not block; skips and counts pending.
            col = colouriser({'cam': cam}, decode_threads=1)
            self.addCleanup(col.close)
            col.add_frame('cam', dict(sim_t=0.02), rgb=image(RED))
            self.assertTrue(started.wait(timeout=2.0))
            out = {}
            t = threading.Thread(target=lambda: out.setdefault('r', scan(col, [[0.0, 0.0, 0.0]], times=[0.02])), daemon=True)
            t.start()
            t.join(timeout=0.4)
            self.assertFalse(t.is_alive(), 'colour_scan blocked on unfinished decode future')
            self.assertEqual(out['r']['coloured'], 0)
            self.assertGreaterEqual(out['r'].get('pending_skips', 0), 1)

            # Case B: earlier frame already decoded, nearer frame still decoding -> uses ready frame without blocking.
            started.clear()
            col2 = colouriser({'cam': cam}, decode_threads=1, max_frame_offset_s=0.1)
            self.addCleanup(col2.close)
            col2.add_frame('cam', dict(sim_t=0.0), rgb=image(BLUE))
            # Wait for the first (fast) frame to finish decoding.
            for _ in range(200):
                if col2.stores['cam'].decoded >= 1:
                    break
                import time
                time.sleep(0.005)
            col2.add_frame('cam', dict(sim_t=0.03), rgb=image(RED))
            self.assertTrue(started.wait(timeout=2.0))
            out2 = {}
            t2 = threading.Thread(target=lambda: out2.setdefault('r', scan(col2, [[0.0, 0.0, 0.0]], times=[0.03])), daemon=True)
            t2.start()
            t2.join(timeout=0.4)
            self.assertFalse(t2.is_alive(), 'colour_scan blocked instead of using already-decoded frame')
            self.assertEqual(out2['r']['coloured'], 1)
            self.assertEqual(tuple(cloud(col2, [[0.0, 0.0, 0.0]])['rgb'][0]), BLUE)

    def test_finding2_colour_exception_still_emits_geometry_with_colour_unavailable(self):
        import time
        from unittest.mock import patch
        from fusion.online import OnlineLidarFusion
        from portal_core import LIDAR_DTYPE
        import backend.fusion_worker as fw

        cfg_dict = load_config(environ={}).as_dict()
        lidar_cfg = cfg_dict['sensors']['lidar']
        fusion_cfg = dict(cfg_dict['fusion'], rgb_colour=dict(cfg_dict['fusion']['rgb_colour'], decode_threads=0))
        portal_cfg = dict(cart=dict(width_y=cfg_dict['portal']['cart']['width_y'],
                                    height=cfg_dict['portal']['cart']['height']),
                          envelope=cfg_dict['portal']['envelope'])
        stream = 'lidar_left'
        cam = down_camera([0.0, 0.0, 2.0])
        manifest = dict(
            pass_id='pass_err',
            streams={stream: dict(kind='lidar'), 'rgb_top': dict(kind='rgb')},
            devices={stream: dict(kind='lidar', native_channels=64,
                                  emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 64).tolist(),
                                  hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10, horizontal_resolution=512))},
            calibration={stream: dict(sensor_to_portal=np.eye(4).tolist()), 'rgb_top': cam},
        )
        rng = np.random.default_rng(7)
        xs = rng.uniform(-0.3, 0.3, 300)
        ys = rng.uniform(-0.3, 0.3, 300)
        zs = rng.uniform(0.05, 0.25, 300)

        def make_scan(t0, dx):
            pts = np.zeros(len(xs), LIDAR_DTYPE)
            pts['x'], pts['y'], pts['z'] = xs + dx, ys, zs
            pts['ring'] = np.arange(len(xs)) % 64
            pts['t'] = t0 + np.linspace(0.0, 0.09, len(xs))
            return dict(stream=stream, entry=dict(t_start=t0, t_end=t0 + 0.1), points=pts, published_wall=time.time())

        # Part A: OnlineLidarFusion.process isolates colour_scan exceptions and still emits v_est/dims/bbox.
        fusion = OnlineLidarFusion(manifest, lidar_cfg, fusion_cfg, portal_cfg, None)
        self.addCleanup(fusion.close)
        for i in range(3):
            fusion.process(make_scan(i * 0.1, i * 0.025))
        with (self.assertLogs('fusion.online', level='WARNING'),
              patch.object(fusion._colour, 'colour_scan', side_effect=RuntimeError('synthetic colour boom'))):
            res = fusion.process(make_scan(0.3, 0.075))
        self.assertIsNotNone(res['v_est'])
        self.assertIsNotNone(res['bbox_portal'])
        self.assertIsNotNone(fusion.cart_dimensions())
        self.assertIsInstance(res['colour'], dict)
        self.assertFalse(res['colour'].get('available', True))
        self.assertIn('synthetic colour boom', res['colour'].get('error', ''))

        # Part B: Corrupt JPEG does not fail fusion and is not retried across subsequent scans.
        fusion.add_frame('rgb_top', dict(sim_t=0.4), jpeg=b'not-a-valid-jpeg')
        with self.assertLogs('fusion.rgb', level='WARNING'):
            r1 = fusion.process(make_scan(0.4, 0.100))
        self.assertIsNotNone(r1['v_est'])
        err_after_first = fusion._colour.stores['rgb_top'].decode_errors
        self.assertEqual(err_after_first, 1)
        fusion.process(make_scan(0.42, 0.105))
        self.assertEqual(fusion._colour.stores['rgb_top'].decode_errors, 1)  # failed frame not retried

        # Part B2: Malformed camera calibration disables that camera cleanly without raising.
        with self.assertLogs('fusion.rgb', level='WARNING'):
            bad_col = colouriser({'bad': dict(intrinsics=dict(width=-1), pose={})})
            self.addCleanup(bad_col.close)
        bad_col.add_frame('bad', dict(sim_t=0.0), rgb=image(RED))
        self.assertEqual(scan(bad_col, [[0.0, 0.0, 0.0]])['coloured'], 0)

        # Part C: FusionWorker still emits result + geometry cloud when coloured_cart_cloud fails.
        done = []

        class FailingColourCloudFusion:
            _source_index = {'lidar_left': 0}

            def __init__(self, *a, **k):
                pass

            def process(self, sc):
                return dict(stream='lidar_left', t_start=0.0, t_end=0.1, points=2, foreground=2, v_scan=0.25,
                            v_est=0.25, displacement=0.05, bbox_portal=dict(frame='portal', length_m=0.75),
                            accumulated=2, proc_s=0.001, latency_s=0.0,
                            colour=dict(available=False, error='RuntimeError: scan colour boom'))

            def cart_cloud(self):
                return np.array([[0.0, 0.0, 0.1, 0.0], [0.5, 0.2, 0.2, 0.0]])

            def coloured_cart_cloud(self):
                raise RuntimeError('cloud colour boom')

            def cart_dimensions(self, c):
                return dict(length_m=0.5, width_m=0.2, height_m=0.1)

            def cart_bbox_portal(self, *, t, v_scan=None):
                return dict(frame='portal', length_m=0.5, t=t, v_scan=v_scan)

        acq = dict(generation='g', epoch=1)
        with (self.assertLogs('backend.fusion_worker', level='WARNING'),
              patch.object(fw, 'OnlineLidarFusion', FailingColourCloudFusion)):
            w = fw.FusionWorker(lidar_cfg, fusion_cfg, portal_cfg, None, cloud_every_scans=1,
                                cloud_max_points=10, on_result=lambda r, c, a: done.append((r, c, a)))
            self.addCleanup(w.close)
            w.new_epoch(dict(pass_id='p', devices={'lidar_left': 1}), acq)
            w.submit(dict(stream='lidar_left', entry=dict(t_start=0.0, t_end=0.1), published_wall=None), acq)
            for _ in range(200):
                if done:
                    break
                time.sleep(0.01)
        self.assertEqual(len(done), 1)
        r_out, c_out, _ = done[0]
        self.assertEqual(r_out['v_est'], 0.25)
        self.assertIsNotNone(r_out['bbox_portal'])
        self.assertFalse(r_out['colour']['available'])
        self.assertIsNotNone(c_out)
        self.assertEqual(c_out['dimensions']['length_m'], 0.5)
        self.assertFalse(c_out['colour']['available'])

    def test_finding3_run_fusion_live_feeds_instrument_rgb_frames(self):
        import contextlib
        import sys
        import tempfile
        import threading
        from dataclasses import replace
        from unittest.mock import patch
        from PIL import Image
        from portal_core import LIDAR_DTYPE, LivePublisher
        from tools import run_fusion

        cfg_obj = load_config(environ={})
        settings = replace(cfg_obj.runtime.live, subscriber_poll_s=0.01, drain_timeout_s=2.0)
        pub = LivePublisher(settings.host, 0, 16, settings=settings)
        self.addCleanup(pub.close)
        port = pub.server.getsockname()[1]

        stream = 'lidar_left'
        cam = down_camera([0.0, 0.0, 2.0])
        manifest = dict(
            pass_id='pass_live_rgb',
            streams={stream: dict(kind='lidar'), 'rgb_top': dict(kind='rgb')},
            devices={stream: dict(kind='lidar', native_channels=64,
                                  emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 64).tolist(),
                                  hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10, horizontal_resolution=512))},
            calibration={stream: dict(sensor_to_portal=np.eye(4).tolist()), 'rgb_top': cam},
        )
        pub.set_meta(manifest, epoch=1, generation='gen-live-test')

        buf = io.BytesIO()
        Image.fromarray(image(GREEN)).save(buf, 'JPEG', quality=95)
        jpeg_bytes = buf.getvalue()

        rng = np.random.default_rng(11)
        xs = rng.uniform(-0.2, 0.2, 260)
        ys = rng.uniform(-0.2, 0.2, 260)
        zs = rng.uniform(0.05, 0.25, 260)

        def publish_stream():
            for _ in range(300):
                with pub.lock:
                    if pub.clients:
                        break
                import time
                time.sleep(0.01)
            # Presentation frame (instrument=False) must be ignored; instrument RGB frame must be fed.
            pub.publish_frame(dict(stream='presentation', instrument=False, sim_t=1.05,
                                   epoch=1, generation='gen-live-test'), jpeg_bytes)
            pub.publish_frame(dict(stream='rgb_top', instrument=True, sim_t=1.15, camera=cam,
                                   epoch=1, generation='gen-live-test'), jpeg_bytes)
            import time
            time.sleep(0.05)  # allow async JPEG decode to complete before burst of synthetic scans
            for i in range(4):
                t0 = 1.0 + i * 0.1
                pts = np.zeros(len(xs), LIDAR_DTYPE)
                pts['x'], pts['y'], pts['z'] = xs + i * 0.025, ys, zs
                pts['ring'] = np.arange(len(xs)) % 64
                pts['t'] = t0 + np.linspace(0.0, 0.09, len(xs))
                pub.publish_scan(stream, dict(t_start=t0, t_end=t0 + 0.1), pts)
            pub.close()

        sender = threading.Thread(target=publish_stream, daemon=True)
        sender.start()
        with tempfile.TemporaryDirectory() as tmp:
            out_root = Path(tmp) / 'out'
            args = ['run_fusion.py', '--live', '--quiet', '--connect-timeout', '5', '--output-root', str(out_root)]
            with (patch.dict('os.environ', {'PORTAL_SIM_LIVE_PORT': str(port)}, clear=False),
                  patch.object(sys, 'argv', args), contextlib.redirect_stdout(io.StringIO())):
                run_fusion.main()
            sender.join(timeout=5.0)
            res_path = out_root / 'pass_live_rgb' / 'fusion_online_live' / 'results.json'
            data = json.loads(res_path.read_text(encoding='utf-8'))
            rc_sum = data['summary']['rgb_colour']
            self.assertEqual(rc_sum['frames_fed'], 1)
            self.assertEqual(rc_sum['source'], 'live_jpeg')
            self.assertGreater(rc_sum['coloured'], 0)
            self.assertGreater(rc_sum['coverage'], 0.0)
            self.assertTrue((out_root / 'pass_live_rgb' / 'fusion_online_live' / 'cart_cloud_rgb.npz').is_file())
        # --live --rgb-lossless must fail loudly instead of silently using JPEG.
        with (patch.object(sys, 'argv', ['run_fusion.py', '--live', '--rgb-lossless']),
              contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit)):
            run_fusion.main()

    def test_finding4_decode_counters_are_thread_safe(self):
        import threading
        from concurrent.futures import ThreadPoolExecutor
        from unittest.mock import patch
        import fusion.rgb.colouring as rc_mod
        from fusion.rgb.frames import FrameStore

        barrier = threading.Barrier(2, timeout=2.0)
        tl = threading.local()

        def synced_perf_counter():
            n = getattr(tl, 'n', 0)
            tl.n = n + 1
            if n == 0:
                return 10.0
            barrier.wait()
            return 11.0

        with ThreadPoolExecutor(max_workers=2) as pool:
            store = FrameStore('cam', down_camera([0.0, 0.0, 2.0]), 1.0, W, executor=pool)
            with patch.object(rc_mod.time, 'perf_counter', synced_perf_counter):
                store.add(dict(sim_t=0.0), rgb=image(RED))
                store.add(dict(sim_t=0.1), rgb=image(BLUE))
                pool.shutdown(wait=True)
        self.assertEqual(store.decoded, 2)
        self.assertAlmostEqual(store.decode_s, 2.0, places=6)


if __name__ == '__main__':
    unittest.main()
