"""sim/scene_builder/authoring/geometry.py: triangulation and rotation conventions."""
from __future__ import annotations

import unittest

import numpy as np

from sim.scene_builder.authoring.geometry import ear_clip, quat_rpy_deg_wxyz, rotmat_rpy_deg


def quat_matrix(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def signed_area(poly):
    return 0.5 * sum(poly[i - 1][0] * poly[i][1] - poly[i][0] * poly[i - 1][1] for i in range(len(poly)))


class GeometryTests(unittest.TestCase):
    def check_triangulation(self, poly):
        tris = ear_clip(poly)
        self.assertEqual(len(tris), len(poly) - 2)
        self.assertEqual(sorted({i for t in tris for i in t}), list(range(len(poly))))
        areas = [signed_area([poly[i] for i in t]) for t in tris]
        self.assertTrue(all(a > 0 for a in areas), areas)                    # CCW output for either input winding
        self.assertAlmostEqual(sum(areas), abs(signed_area(poly)), places=12)

    def test_ear_clip_convex_concave_and_winding(self):
        square = [(0, 0), (1, 0), (1, 1), (0, 1)]
        l_shape = [(0, 0), (2, 0), (2, 1), (1, 1), (1, 2), (0, 2)]
        for poly in (square, square[::-1], l_shape, l_shape[::-1]):
            with self.subTest(poly=poly):
                self.check_triangulation(poly)

    def test_ear_clip_rail_profile_outline(self):
        head, foot, web, h, ht, ft = 0.038, 0.045, 0.007, 0.13, 0.018, 0.015
        outline = [(-head, 0), (head, 0), (head, -ht), (web, -ht), (web, -h + ft), (foot, -h + ft),
                   (foot, -h), (-foot, -h), (-foot, -h + ft), (-web, -h + ft), (-web, -ht), (-head, -ht)]
        self.check_triangulation(outline)

    def test_ear_clip_rejects_polygon_without_ears(self):
        with self.assertRaisesRegex(ValueError, 'not simple'):
            ear_clip([(0, 0), (1, 0), (2, 0), (3, 0)])            # degenerate: no strictly convex vertex

    def test_rotmat_conventions(self):
        np.testing.assert_allclose(rotmat_rpy_deg(0, 90, 0) @ [1, 0, 0], [0, 0, -1], atol=1e-15)   # rgb_top looks down
        np.testing.assert_allclose(rotmat_rpy_deg(0, 0, -90) @ [1, 0, 0], [0, -1, 0], atol=1e-15)  # left post looks -Y
        np.testing.assert_allclose(rotmat_rpy_deg(90, 0, 0) @ [0, 1, 0], [0, 0, 1], atol=1e-15)
        r, p, y = 10.0, -20.0, 30.0
        rx, ry, rz = rotmat_rpy_deg(r, 0, 0), rotmat_rpy_deg(0, p, 0), rotmat_rpy_deg(0, 0, y)
        np.testing.assert_allclose(rotmat_rpy_deg(r, p, y), rz @ ry @ rx, atol=1e-15)          # fixed-axis Z-Y-X

    def test_quaternion_matches_rotation_matrix(self):
        rng = np.random.default_rng(7)
        for r, p, y in rng.uniform(-180, 180, (50, 3)):
            q = np.array(quat_rpy_deg_wxyz(r, p, y))
            self.assertAlmostEqual(float(np.linalg.norm(q)), 1.0, places=12)
            m = rotmat_rpy_deg(r, p, y)
            np.testing.assert_allclose(quat_matrix(*q), m, atol=1e-12)
            self.assertAlmostEqual(float(np.linalg.det(m)), 1.0, places=12)
