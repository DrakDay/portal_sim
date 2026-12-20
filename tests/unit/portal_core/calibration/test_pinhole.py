"""portal_core/calibration/pinhole.py: intrinsics, lens distortion, projection and pose conventions."""
from __future__ import annotations

import json
import math
import unittest

import numpy as np

from portal_core.calibration.pinhole import (camera_intrinsics, instrument_camera_calibration, look_at_pose,
                                             project_compact, project_point, project_points, rotmat_to_rpy_deg)
from portal_core.config import load_config
from portal_core.sensors import thermal as th
from tests.fixtures.rgb_colouring import W, down_camera
from tests.fixtures.rgb_recording import TOP_T, top_camera_calibration, top_parameters
from tests.fixtures.node import run_node


class PinholeProjection(unittest.TestCase):
    """World point to pixel and pose conventions of the one camera model."""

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


class VectorisedProjection(unittest.TestCase):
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


class CompactProjection(unittest.TestCase):
    """project_compact: the occluder fast path may not become its own camera model.

    fusion/projection.py carried a transcribed copy of the projection arithmetic until 2026-12-20
    (`_project_occluders`), kept in step with this module by hand. These tests are what replaces that
    discipline, for each of its three savings: dropping the invalid rows, shifting X through the eye, and
    reusing a precomputed depth.

    What is asserted, and why it is not bit equality with `project_points`: the compact path rotates
    first and subtracts the eye afterwards (`pts @ basis - eye @ basis`), the full path subtracts first
    (`(pts - eye) @ axis`). Both are the same projection in exact arithmetic, and the compact order is
    the one that lets it skip a matmul -- but in float64 they round differently, up to ~2e-8 px under
    strong distortion (measured 2026-12-20). The recorded z-buffers were built with the compact order,
    so that is the order kept; `tests/regression/test_projection_equivalence.py` keeps it honest by
    driving its naive reference through `project_points` on both sides of the comparison.
    """

    def _cameras(self):
        radial = dict(k1=-0.21, k2=0.043, p1=0.0, p2=0.0, k3=-0.0031)          # the p1 = p2 = 0 short-circuit
        full = dict(k1=-0.18, k2=0.03, p1=0.0012, p2=-0.0008, k3=0.0)
        return [down_camera([0.1, -0.05, 2.0], distortion=d) for d in (None, radial, full)]

    def test_compact_returns_exactly_the_rows_the_full_projection_calls_valid(self):
        rng = np.random.default_rng(17)
        pts = rng.uniform([-0.6, -0.6, -0.4], [0.6, 0.6, 2.4], (400, 3))        # spans behind the camera too
        for cam in self._cameras():
            u, v, d, ok = project_points(pts, cam, min_depth_m=0.05)
            cu, cv, cd = project_compact(pts, cam, min_depth_m=0.05)
            self.assertTrue(ok.any() and not ok.all(), 'the fixture must exercise both sides of min_depth_m')
            self.assertEqual(len(cu), int(ok.sum()), 'the same rows must survive min_depth_m')
            np.testing.assert_allclose(cu, u[ok], rtol=0, atol=1e-7)
            np.testing.assert_allclose(cv, v[ok], rtol=0, atol=1e-7)
            np.testing.assert_allclose(cd, d[ok], rtol=0, atol=1e-12)

    def test_shift_x_equals_translating_the_points(self):
        rng = np.random.default_rng(18)
        pts = rng.uniform([-0.6, -0.6, 0.0], [0.6, 0.6, 1.5], (300, 3))
        for cam in self._cameras():
            for shift in (0.0, 0.37, -1.25):
                moved = pts.copy()
                moved[:, 0] += shift
                ru, rv, rd = project_compact(moved, cam, min_depth_m=0.05)
                su, sv, sd = project_compact(pts, cam, min_depth_m=0.05, shift_x=shift)
                np.testing.assert_allclose(su, ru, rtol=0, atol=1e-12)
                np.testing.assert_allclose(sv, rv, rtol=0, atol=1e-12)
                np.testing.assert_allclose(sd, rd, rtol=0, atol=1e-12)

    def test_precomputed_depth_gives_the_same_pixels(self):
        rng = np.random.default_rng(19)
        pts = rng.uniform([-0.6, -0.6, -0.4], [0.6, 0.6, 2.4], (400, 3))
        for cam in self._cameras():
            pose = cam['pose']
            fwd = np.asarray(pose['forward'], np.float64)
            eye = np.asarray(pose['eye'], np.float64)
            for shift in (0.0, 0.42):
                # Exactly what visible_in_camera has already computed for its own depth pruning.
                depths = pts @ fwd + (shift * float(fwd[0]) - float(eye @ fwd))
                bu, bv, bd = project_compact(pts, cam, min_depth_m=0.05, shift_x=shift)
                pu, pv, pd = project_compact(pts, cam, min_depth_m=0.05, shift_x=shift, depths=depths)
                np.testing.assert_allclose(pu, bu, rtol=0, atol=1e-9)
                np.testing.assert_allclose(pv, bv, rtol=0, atol=1e-9)
                np.testing.assert_allclose(pd, bd, rtol=0, atol=1e-9)

    def test_no_points_in_front_returns_three_empty_arrays(self):
        cam = down_camera([0.0, 0.0, 2.0])
        for pts in (np.zeros((0, 3)), np.array([[0.0, 0.0, 5.0], [0.0, 0.0, 9.0]])):   # empty, then all behind
            u, v, d = project_compact(pts, cam, min_depth_m=0.05)
            self.assertEqual((len(u), len(v), len(d)), (0, 0, 0))


NONZERO = dict(model='opencv_pinhole', k1=-0.21, k2=0.043, p1=0.0012, p2=-0.0008, k3=-0.0031)


class LensDistortionModel(unittest.TestCase):
    """One OpenCV pinhole model in portal_core and the viewer; zero reproduces the pinhole exactly."""

    def cam(self, distortion):
        cfg = load_config(environ={}).as_dict()['sensors']
        prm = dict(top_parameters(cfg))
        if distortion == 'absent':
            prm.pop('distortion')
        else:
            prm['distortion'] = distortion
        return instrument_camera_calibration(prm, cfg['camera_defaults'], TOP_T, 'portal/rgb_top')

    def points(self):
        rng = np.random.default_rng(20261214)
        xy = rng.uniform([-.45, -.5], [.45, .5], size=(200, 2))
        return [[x, y, z] for (x, y), z in zip(xy, rng.uniform(0, .3, size=200))]

    def test_config_default_is_zero_and_reproduces_pinhole_bit_for_bit(self):
        cfg = load_config(environ={}).as_dict()['sensors']['rgb']
        for d in (cfg['distortion'], cfg['side_mount']['distortion']):
            self.assertEqual(d['model'], 'opencv_pinhole')
            self.assertTrue(all(d[k] == 0.0 for k in ('k1', 'k2', 'p1', 'p2', 'k3')))
        zero, absent = self.cam(cfg['distortion']), self.cam('absent')
        for p in self.points():
            self.assertEqual(project_point(p, zero), project_point(p, absent))   # exact equality, not approx

    def test_nonzero_round_trip_python_and_browser_parity(self):
        from portal_core.calibration.pinhole import distort_normalized, pixel_ray, undistort_normalized
        cam = self.cam(NONZERO)
        ideal = self.cam('absent')
        pts = self.points()
        moved = 0
        for p in pts:
            u, v, depth = project_point(p, cam)
            ray = pixel_ray(u, v, cam)
            want = np.asarray(p, float) - np.asarray(cam['pose']['eye'], float)
            np.testing.assert_allclose(ray, want / np.linalg.norm(want), atol=1e-10)
            moved += abs(u - project_point(p, ideal)[0]) > 1.0
        self.assertGreater(moved, 100)          # the coefficients really distort
        for x, y in ((.4, -.3), (-.6, .2), (0.0, 0.0)):
            xd, yd = distort_normalized(x, y, NONZERO)
            np.testing.assert_allclose(undistort_normalized(xd, yd, NONZERO), (x, y), atol=1e-12)
        script = ("const p=require('./frontend/logic/projection.js'); const a=JSON.parse(process.argv[1]); "
                  "console.log(JSON.stringify(a.points.map(x=>p.projectPoint(x,a.cam))));")
        js = [[q['u'], q['v'], q['depth']] for q in run_node(script, json.dumps(dict(cam=cam, points=pts)))]
        np.testing.assert_allclose(js, [project_point(p, cam) for p in pts], rtol=0, atol=1e-9)


class OverheadCamera(unittest.TestCase):
    """rgb_top: intrinsics from lens and sensor, image axes, and the same projection in the browser."""

    def test_overhead_projection_and_browser_parity(self):
        cam = top_camera_calibration()
        intr = cam['intrinsics']
        # 2448 x 2048 (not 16:9): square pixels, fx = width x focal / sensor width, principal point at the centre.
        self.assertAlmostEqual(intr['fx'], 2448 * 3.5 / (2448 * 2.74e-3), places=9)
        self.assertEqual((intr['width'], intr['height'], intr['cx'], intr['cy']), (2448, 2048, 1224.0, 1024.0))
        self.assertEqual(intr['fy'], intr['fx'])
        cases = [[0, 0, .266], [.1, 0, .266], [0, .1, .266]]
        expected = [project_point(point, cam) for point in cases]
        np.testing.assert_allclose(expected[0], [1224, 1024, .669])
        self.assertLess(expected[1][1], 1024)  # image up is world +X
        self.assertLess(expected[2][0], 1224)  # image right is world -Y
        script = "const p=require('./frontend/logic/projection.js'); const a=JSON.parse(process.argv[1]); console.log(JSON.stringify(a.points.map(x=>p.projectPoint(x,a.cam))));"
        actual = run_node(script, json.dumps(dict(cam=cam, points=cases)))
        np.testing.assert_allclose([[p['u'], p['v'], p['depth']] for p in actual], expected)


SIDE_T = [[0, 1, 0, 0], [-1, 0, 0, .713], [0, 0, 1, .173], [0, 0, 0, 1]]   # body +X -> world -Y (left camera)


def thermal_params(cfg=None):
    cfg = cfg or load_config(environ={}).as_dict()
    inst = next(i for i in cfg['sensors']['instances'] if i['id'] == 'thermal_left')
    return th.thermal_camera_parameters(cfg['sensors'], inst), cfg


class ThermalLens(unittest.TestCase):
    """The thermal camera reaches its specified field of view through the k1 distortion term."""

    def test_spec_fov_through_distortion(self):
        prm, cfg = thermal_params()
        cal = instrument_camera_calibration(prm, cfg['sensors']['camera_defaults'], SIDE_T, 'portal/thermal_left')
        intr = cal['intrinsics']
        self.assertAlmostEqual(intr['fx'], 341.515, places=2)
        self.assertAlmostEqual(prm['vfov_deg'], 74.0, places=3)
        eye = np.array([0.0, .713, .173])
        d = 0.5                                          # point at the horizontal / vertical spec half-angles
        right_edge = eye + d * np.array([0.0, -1.0, 0.0]) + d * math.tan(math.radians(47.5)) * np.array([-1.0, 0, 0])
        top_edge = eye + d * np.array([0.0, -1.0, 0.0]) + d * math.tan(math.radians(37.0)) * np.array([0, 0, 1.0])
        u, v, _ = project_point(right_edge, cal)
        self.assertAlmostEqual(u, 640.0, places=6)
        self.assertAlmostEqual(v, 240.0, places=6)
        u, v, _ = project_point(top_edge, cal)
        self.assertAlmostEqual(u, 320.0, places=6)
        self.assertAlmostEqual(v, 0.0, places=3)                     # k1 stored to 6 decimals
