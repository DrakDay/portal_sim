"""Triangles out of USD geometry: sim/scene_builder/authoring/mesh_extract.py.

Shared by the LiDAR re-cast and the robot's occupancy map, which until 2026-12-20 each triangulated USD
meshes their own way. Neither had a test of the triangulation itself -- the re-cast's was exercised only
by Isaac runs, and `occupancy.room_triangles` by nothing at all -- so the two implementations could have
disagreed without anything noticing.

The cases that matter are the ones the lab room is actually made of: quads (the floor is one box of six
of them) and n-gons from the scan. A triangulation that silently drops quads leaves an empty occupancy
map and a LiDAR that sees through the floor.
"""
from __future__ import annotations

import unittest

import numpy as np

from tests.fixtures.usd import load_pxr


def _stage():
    Sdf, Usd, UsdGeom, _ = load_pxr()
    return Usd.Stage.CreateInMemory(), UsdGeom


def _mesh(stage, UsdGeom, points, counts, indices, path='/World/mesh'):
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(points)
    m.CreateFaceVertexCountsAttr(counts)
    m.CreateFaceVertexIndicesAttr(indices)
    return m.GetPrim()


class MeshTrianglesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if load_pxr() is None:
            raise unittest.SkipTest('pxr unavailable')

    def test_a_single_triangle_comes_back_as_itself(self):
        stage, UsdGeom = _stage()
        from sim.scene_builder.authoring.mesh_extract import mesh_triangles
        prim = _mesh(stage, UsdGeom, [(0, 0, 0), (1, 0, 0), (0, 1, 0)], [3], [0, 1, 2])
        tris = mesh_triangles(prim)
        self.assertEqual(tris.shape, (1, 3, 3))
        np.testing.assert_allclose(tris[0], [[0, 0, 0], [1, 0, 0], [0, 1, 0]])

    def test_a_quad_becomes_two_triangles_covering_it(self):
        """The lab floor is quads. Dropping them leaves the occupancy map empty (measured 2026-12-18)."""
        stage, UsdGeom = _stage()
        from sim.scene_builder.authoring.mesh_extract import mesh_triangles
        prim = _mesh(stage, UsdGeom, [(0, 0, 0), (2, 0, 0), (2, 2, 0), (0, 2, 0)], [4], [0, 1, 2, 3])
        tris = mesh_triangles(prim)
        self.assertEqual(tris.shape, (2, 3, 3))
        # Fan from vertex 0: (0,1,2) and (0,2,3). Together they cover the whole 2x2 quad.
        area = sum(0.5 * abs(np.cross(t[1] - t[0], t[2] - t[0])[2]) for t in tris)
        self.assertAlmostEqual(area, 4.0, places=9)

    def test_mixed_polygon_sizes_are_all_triangulated(self):
        """Grouping by vertex count must not lose a group: the scanned room has both."""
        stage, UsdGeom = _stage()
        from sim.scene_builder.authoring.mesh_extract import mesh_triangles
        pts = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (2, 0, 0), (3, 0, 0), (3, 1, 0), (2, 1, 0),
               (5, 0, 0), (6, 0, 0), (6, 1, 0), (5.5, 2, 0), (5, 1, 0)]
        prim = _mesh(stage, UsdGeom, pts, [3, 4, 5],
                     [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11])
        # 1 + 2 + 3 triangles from a triangle, a quad and a pentagon.
        self.assertEqual(len(mesh_triangles(prim)), 6)

    def test_a_mesh_with_no_points_is_empty_not_an_error(self):
        stage, UsdGeom = _stage()
        from sim.scene_builder.authoring.mesh_extract import mesh_triangles
        prim = _mesh(stage, UsdGeom, [], [], [])
        self.assertEqual(mesh_triangles(prim).shape, (0, 3, 3))

    def test_a_non_mesh_prim_yields_nothing(self):
        stage, UsdGeom = _stage()
        from sim.scene_builder.authoring.mesh_extract import gprim_triangles
        prim = UsdGeom.Xform.Define(stage, '/World/x').GetPrim()
        self.assertEqual(gprim_triangles(prim, np.eye(4)).shape, (0, 3, 3))


class CubeTrianglesTests(unittest.TestCase):
    """The sensor housings are placeholder Cubes, and a LiDAR ray has to hit them."""

    @classmethod
    def setUpClass(cls):
        if load_pxr() is None:
            raise unittest.SkipTest('pxr unavailable')

    def test_a_cube_is_twelve_triangles_of_the_right_size(self):
        stage, UsdGeom = _stage()
        from sim.scene_builder.authoring.mesh_extract import cube_triangles
        cube = UsdGeom.Cube.Define(stage, '/World/cube')
        cube.CreateSizeAttr(2.0)
        tris = cube_triangles(cube.GetPrim())
        self.assertEqual(tris.shape, (12, 3, 3))
        # A size-2 cube spans -1..1 on every axis.
        flat = tris.reshape(-1, 3)
        np.testing.assert_allclose(flat.min(axis=0), [-1, -1, -1])
        np.testing.assert_allclose(flat.max(axis=0), [1, 1, 1])


class TransformTests(unittest.TestCase):
    """gprim_triangles applies the transform in USD's row-vector convention, as the callers rely on."""

    @classmethod
    def setUpClass(cls):
        if load_pxr() is None:
            raise unittest.SkipTest('pxr unavailable')

    def test_the_transform_is_row_vector(self):
        stage, UsdGeom = _stage()
        from sim.scene_builder.authoring.mesh_extract import gprim_triangles
        prim = _mesh(stage, UsdGeom, [(1, 0, 0), (0, 1, 0), (0, 0, 1)], [3], [0, 1, 2])
        xf = np.eye(4)
        xf[3, :3] = [10.0, 20.0, 30.0]                 # translation in ROW 3, as USD writes it
        tris = gprim_triangles(prim, xf)
        np.testing.assert_allclose(tris[0], [[11, 20, 30], [10, 21, 30], [10, 20, 31]])

    def test_identity_leaves_the_triangles_alone(self):
        stage, UsdGeom = _stage()
        from sim.scene_builder.authoring.mesh_extract import gprim_triangles, mesh_triangles
        prim = _mesh(stage, UsdGeom, [(0, 0, 0), (1, 0, 0), (0, 1, 0)], [3], [0, 1, 2])
        np.testing.assert_allclose(gprim_triangles(prim, np.eye(4)), mesh_triangles(prim))


if __name__ == '__main__':
    unittest.main()
