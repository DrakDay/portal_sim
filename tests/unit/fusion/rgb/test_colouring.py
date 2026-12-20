"""fusion/rgb/colouring.py: which pixel colours which point (time alignment, occlusion, camera selection)."""
from __future__ import annotations

import io
import unittest

import numpy as np

from fusion.rgb.colouring import RgbColouriser, select_colours
from fusion.rgb.voxels import VoxelColours
from portal_core.config import load_config
from tests.fixtures.rgb_colouring import (BLUE, GREEN, RED, cloud, colouriser, down_camera, image, scan,
                                          shipped_camera_calibrations)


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

    def test_shipped_cameras_never_colour_points_behind_1cm_voxel_surface(self):
        cfg_dict = load_config(environ={}).as_dict()
        rc = dict(cfg_dict['fusion']['rgb_colour'], decode_threads=0)
        proj = cfg_dict['fusion']['projection']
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
            calibs = shipped_camera_calibrations(profile)
            for cam_id, (occ, behind, front) in geometries.items():
                with self.subTest(profile=profile, camera=cam_id):
                    calib = calibs[cam_id]
                    manifest = dict(streams={cam_id: dict(kind='rgb')}, calibration={cam_id: calib})
                    col = RgbColouriser(manifest, rc, voxel_m, {'lidar_left': np.array([0.0, 0.8, 0.3])},
                                        projection_cfg=proj)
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


class CameraCalibrationErrors(unittest.TestCase):
    def test_malformed_calibration_disables_that_camera_without_raising(self):
        with self.assertLogs('fusion.rgb', level='WARNING'):
            bad_col = colouriser({'bad': dict(intrinsics=dict(width=-1), pose={})})
            self.addCleanup(bad_col.close)
        bad_col.add_frame('bad', dict(sim_t=0.0), rgb=image(RED))
        self.assertEqual(scan(bad_col, [[0.0, 0.0, 0.0]])['coloured'], 0)
