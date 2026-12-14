"""Data-level RGB-to-LiDAR colouring (fusion/rgb_colour.py): deterministic synthetic cameras and points. No Isaac."""
from __future__ import annotations

import ast
import base64
import io
import json
import re
import unittest
from pathlib import Path

import numpy as np

from fusion.rgb_colour import (RgbColouriser, VoxelColours, depth_buffer, select_colours, visible_in_camera)
from portal_core.camera import project_point, project_points
from portal_core.config import load_config

from test_fusion_view import run_node

ROOT = Path(__file__).resolve().parents[1]
RED, BLUE, GREEN = (255, 0, 0), (0, 0, 255), (0, 255, 0)
W, H = 64, 48


def cfg(**over) -> dict:
    """Explicit test parameters (the shipped values live in config/fusion.yaml rgb_colour)."""
    c = dict(enabled=True, max_frame_offset_s=0.2, frame_buffer_s=1.0, selection='nearest', min_depth_m=0.05,
             image_margin_px=0, occlusion=True, zbuffer_width_cells=32, zbuffer_dilate_cells=1,
             occlusion_tolerance_m=0.03, sample_width_px=W, decode_threads=0)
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
    from fusion.background import voxel_keys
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
                                 down_camera([0, 0, 2.0]), cfg())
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
        from fusion.accumulation import CartAccumulator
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
        from fusion.accumulation import CartAccumulator
        from fusion.background import voxel_keys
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
        import gateway.fusion_worker as fw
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

    FUSION_NAMES = {'project_points', 'project_point', 'distort_normalized', 'depth_buffer', 'visible_in_camera',
                    'select_colours', 'sample_colours', 'voxel_keys', 'VoxelColours', 'RgbColouriser'}

    def test_gateway_uses_no_projection_or_colouring_math(self):
        offenders = []
        for path in sorted((ROOT / 'gateway').glob('*.py')):
            tree = ast.parse(path.read_text(encoding='utf-8'))
            names = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)}
            names |= {a.name for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) for a in n.names}
            names |= {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
            mods = {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.module}
            bad = sorted(names & self.FUSION_NAMES) + sorted(m for m in mods if m.startswith('fusion.') and m not in
                                                             ('fusion.online', 'fusion.background'))
            if bad:
                offenders.append(f'{path.name}: {bad}')
        self.assertEqual(offenders, [])

    def test_viewer_samples_no_pixels_and_computes_no_colour(self):
        forbidden = re.compile(r'getImageData|zbuffer|depthBuffer|max_frame_offset|occlusion_tolerance|v_est\s*\*')
        offenders = []
        for path in sorted((ROOT / 'viewer').glob('*.js')):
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
        r = run_node(script, str(ROOT / 'viewer' / 'fusion_logic.js'))
        self.assertEqual((r['def']['accum']['on'], r['def']['accum']['colorMode'], r['def']['scan']), (True, 'rgb', False))
        self.assertEqual(r['def']['rgb'], {'rgb_top': dict(on=False, opacity=0.85), 'rgb_left': dict(on=False, opacity=0.85)})
        self.assertEqual((r['range'], r['kept'], r['modes']), ('range', 'range', ['rgb', 'device', 'range']))
        self.assertEqual([r['infos'][k]['state'] for k in ('empty', 'noColour', 'noRgb', 'ok')],
                         ['empty', 'no_colour', 'no_rgb', 'ok'])
        self.assertEqual((r['infos']['ok']['coverage'], r['infos']['ok']['uncoloured']), (0.75, 1))


if __name__ == '__main__':
    unittest.main()
