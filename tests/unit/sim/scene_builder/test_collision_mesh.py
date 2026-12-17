"""sim/scene_builder/environment/collision_mesh.py: the pure geometry helpers and the cache signature.

The mesh generation itself needs pxr and the 3 GB source splat, so it is exercised by building the asset (see
docs/FUSION_LOG.md 2026-12-17). What is tested here is the geometry the robot's feasibility conclusion rests on:
the boxes are closed and correctly placed, and the crop keeps exactly the triangles that are fully inside.
"""
from __future__ import annotations

import unittest

import numpy as np

from portal_core.config import load_config
from sim.scene_builder.environment.collision_mesh import _box_mesh, _crop, _merge, _portal_obstacles, _room_geometry
from sim.scene_builder.environment.signatures import collision_mesh_signature


class BoxTests(unittest.TestCase):
    def test_box_is_closed_and_spans_the_requested_extent(self):
        verts, tris = _box_mesh([-1.0, -2.0, 0.0], [1.0, 2.0, 3.0])
        self.assertEqual((len(verts), len(tris)), (8, 12))
        np.testing.assert_allclose(verts.min(0), [-1.0, -2.0, 0.0])
        np.testing.assert_allclose(verts.max(0), [1.0, 2.0, 3.0])
        # Every edge of a closed triangulated box is shared by exactly two faces.
        edges = {}
        for tri in tris:
            for a, b in ((0, 1), (1, 2), (2, 0)):
                edges[frozenset((tri[a], tri[b]))] = edges.get(frozenset((tri[a], tri[b])), 0) + 1
        self.assertTrue(all(count == 2 for count in edges.values()), 'box surface is not closed')

    def test_merge_offsets_indices_so_parts_stay_separate(self):
        a = _box_mesh([0, 0, 0], [1, 1, 1])
        b = _box_mesh([5, 5, 5], [6, 6, 6])
        verts, tris = _merge([a, b])
        self.assertEqual((len(verts), len(tris)), (16, 24))
        self.assertLess(tris.max(), len(verts))
        # The second box's triangles must address the second box's vertices.
        np.testing.assert_allclose(verts[tris[12:]].reshape(-1, 3).min(0), [5, 5, 5])


class RoomGeometryTests(unittest.TestCase):
    CFG = dict(wall_thickness_m=0.1, floor_thickness_m=0.1, walls=True)

    def test_floor_plane_sits_at_ground_z(self):
        bounds = (np.array([-3.0, -1.0, -0.4]), np.array([3.0, 4.0, 2.5]))
        verts, _ = _room_geometry(dict(self.CFG, walls=False), -0.317, bounds)
        # Floor only: its top face is exactly ground_z, so a foot lands at the same height everywhere.
        self.assertAlmostEqual(verts[:, 2].max(), -0.317, places=9)
        self.assertAlmostEqual(verts[:, 2].min(), -0.417, places=9)

    def test_walls_enclose_the_room_and_can_be_disabled(self):
        bounds = (np.array([-3.0, -1.0, -0.4]), np.array([3.0, 4.0, 2.5]))
        with_walls, tris = _room_geometry(self.CFG, -0.317, bounds)
        without, few = _room_geometry(dict(self.CFG, walls=False), -0.317, bounds)
        self.assertEqual(len(few), 12)                      # floor slab only
        self.assertEqual(len(tris), 12 * 5)                 # floor plus four walls
        # The -Y wall is the one that keeps the robot off the track side of the room.
        self.assertLessEqual(with_walls[:, 1].min(), -1.0)
        self.assertGreaterEqual(with_walls[:, 1].max(), 4.0)
        self.assertGreater(with_walls[:, 2].max(), without[:, 2].max())


class PortalObstacleTests(unittest.TestCase):
    def test_posts_and_beam_come_from_the_measurements(self):
        cfg = load_config(environ={}).as_dict()
        lab = cfg['lab_room']
        ground_z = cfg['portal']['ground_z']
        verts, tris = _portal_obstacles(lab['measured'], lab['registration'], ground_z)
        self.assertEqual(len(tris), 36)                     # two posts and the beam
        origin = np.asarray(lab['registration']['origin_in_room'], float)
        measured = lab['measured']['portal']
        # The posts stand on the floor and stop under the beam; the beam spans between them.
        self.assertAlmostEqual(verts[:, 2].min(), ground_z, places=9)
        self.assertAlmostEqual(verts[:, 2].max(), measured['beam_top_z'] - origin[2], places=9)
        # The gantry sits at the portal plane, so a route crossing x = 0 meets it.
        self.assertLess(abs(verts[:, 0].mean() - (measured['x'] - origin[0])), 0.2)
        # Inner faces at the measured post positions: this is the 1.716 m opening the robot must not squeeze into.
        inner = measured['pillar_inner_y']
        for side in (inner['plus_y'] - origin[1], inner['minus_y'] - origin[1]):
            self.assertTrue(np.any(np.isclose(verts[:, 1], side, atol=1e-6)), f'no post face at y = {side}')


class CropTests(unittest.TestCase):
    """The crop is what buys the contact budget, so it must not quietly drop geometry that matters."""

    def setUp(self):
        self.verts, self.tris = _merge([_box_mesh([0, 0, 0], [1, 1, 1]),          # inside
                                        _box_mesh([10, 10, 0], [11, 11, 1]),      # outside in xy
                                        _box_mesh([0, 0, 5], [1, 1, 6])])         # above the ceiling

    def test_keeps_only_triangles_fully_inside_the_area_and_below_the_ceiling(self):
        verts, tris = _crop(self.verts, self.tris, np.array([-1.0, -1.0]), np.array([2.0, 2.0]), 2.0)
        self.assertEqual(len(tris), 12)
        np.testing.assert_allclose(verts.min(0), [0, 0, 0])
        np.testing.assert_allclose(verts.max(0), [1, 1, 1])

    def test_reindexes_so_the_result_is_a_valid_mesh(self):
        verts, tris = _crop(self.verts, self.tris, np.array([-1.0, -1.0]), np.array([2.0, 2.0]), 2.0)
        self.assertEqual(len(verts), 8)
        self.assertLess(tris.max(), len(verts))
        self.assertGreaterEqual(tris.min(), 0)

    def test_empty_result_when_nothing_is_inside(self):
        verts, tris = _crop(self.verts, self.tris, np.array([100.0, 100.0]), np.array([101.0, 101.0]), 2.0)
        self.assertEqual((len(verts), len(tris)), (0, 0))

    def test_empty_input_is_returned_unchanged(self):
        verts, tris = _crop(np.zeros((0, 3)), np.zeros((0, 3), int), np.array([0.0, 0.0]), np.array([1.0, 1.0]), 1.0)
        self.assertEqual((len(verts), len(tris)), (0, 0))


class SignatureTests(unittest.TestCase):
    def test_tag_changes_with_every_input_that_changes_the_mesh(self):
        cfg = load_config(environ={}, overrides={'robot': {'enabled': True}})
        plain = cfg.as_dict(resolve_paths=False)
        lab, robot = plain['lab_room'], plain['robot']
        base, tag = collision_mesh_signature(lab, robot, 'assets/lab/x.usdc', 10, 20, -0.317)

        def tag_for(**kwargs) -> str:
            return collision_mesh_signature(kwargs.get('lab', lab), kwargs.get('robot', robot),
                                            kwargs.get('source', 'assets/lab/x.usdc'), kwargs.get('size', 10),
                                            kwargs.get('mtime', 20), kwargs.get('ground_z', -0.317))[1]

        self.assertEqual(tag, tag_for())
        self.assertNotEqual(tag, tag_for(source='assets/lab/other.usdc'))
        self.assertNotEqual(tag, tag_for(size=11))
        self.assertNotEqual(tag, tag_for(mtime=21))
        # The floor plane is generated at ground_z, so it must invalidate the cache.
        self.assertNotEqual(tag, tag_for(ground_z=-0.30))
        # A parameter change, a scenario obstacle and the measured portal all change the geometry.
        coarser = {'physics': dict(robot['physics'],
                                  collision_mesh=dict(robot['physics']['collision_mesh'], voxel_m=0.2))}
        self.assertNotEqual(tag, tag_for(robot=dict(robot, **coarser)))
        blocked = {'scenario': dict(robot['scenario'],
                                    obstacles=[dict(id='crate', position_xyz_m=[-1.0, 2.0, -0.317],
                                                    size_xyz_m=[0.5, 0.5, 0.5])])}
        self.assertNotEqual(tag, tag_for(robot=dict(robot, **blocked)))
        moved = dict(lab['measured'], portal=dict(lab['measured']['portal'], beam_top_z=9.0))
        self.assertNotEqual(tag, tag_for(lab=dict(lab, measured=moved)))


if __name__ == '__main__':
    unittest.main()
