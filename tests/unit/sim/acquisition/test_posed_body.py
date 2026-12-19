"""The transform that lets the LiDAR intersect a body whose pose changes per ray.

The inspection robot walks while the instruments record (the user's requirement, 2026-12-18), so it
cannot be treated as static geometry: intersecting it where it was parked would put its returns
somewhere it is not. The cart gets away with one number because it only slides along the rails; a
walking robot turns as well, so the whole rigid transform has to be undone and the normal brought back.

Checked against hand-computed answers rather than against the code's own output: a wrong transform gives
plausible ranges in the wrong place, which no smoke test would catch.

`rays_into_body` and `normals_into_world` are importable without warp, which only loads inside Kit; the
intersection itself is warp's and is exercised by the Isaac runs.
"""
from __future__ import annotations

import math
import unittest

import numpy as np


def _pose(x=0.0, y=0.0, yaw_deg=0.0, n=1):
    """(n, 4, 4) world-from-body, exactly as USD writes it.

    Row-vector convention: a body point maps to the world as `p @ M`, and the translation is row 3. Taken
    from USD itself rather than assumed -- `translate(1,2,0) + rotateZ(90)` gives rows
    [0,1,0], [-1,0,0], [0,0,1], [1,2,0], which sends body +X to world +Y.
    """
    a = math.radians(yaw_deg)
    m = np.tile(np.eye(4), (n, 1, 1))
    m[:, 0, 0] = math.cos(a); m[:, 0, 1] = math.sin(a)
    m[:, 1, 0] = -math.sin(a); m[:, 1, 1] = math.cos(a)
    m[:, 3, :3] = (x, y, 0.0)
    return m


def _import():
    """Import the two pure helpers without pulling in warp (which only loads inside Kit)."""
    from tests.fixtures.usd import load_pxr

    load_pxr()          # raycast.py imports pxr at module level; this makes it importable outside Kit
    import importlib.util
    import sys
    from pathlib import Path

    root = Path(__file__).resolve().parents[4]
    src = (root / 'sim' / 'acquisition' / 'lidar' / 'raycast.py').read_text(encoding='utf-8')
    # Everything up to the first warp use: the helpers sit above it.
    head = src[:src.index('@wp.kernel')].replace('import warp as wp', '')
    module = type(sys)('raycast_helpers')
    exec(compile(head, 'raycast.py', 'exec'), module.__dict__)
    return module.rays_into_body, module.normals_into_world


class RaysIntoBodyTests(unittest.TestCase):
    def setUp(self):
        self.rays_into_body, self.normals_into_world = _import()

    def test_an_identity_pose_leaves_a_ray_alone(self):
        o = np.array([[1.0, 2.0, 3.0]])
        d = np.array([[0.0, 0.0, -1.0]])
        ob, db = self.rays_into_body(o, d, _pose())
        np.testing.assert_allclose(ob, o, atol=1e-12)
        np.testing.assert_allclose(db, d, atol=1e-12)

    def test_translation_moves_the_origin_and_not_the_direction(self):
        """A body that has walked 3 m along +X: a ray meets it as if the ray had moved 3 m the other
        way. Direction is unchanged, because translating does not turn anything."""
        o = np.array([[3.0, 0.0, 2.0]])
        d = np.array([[0.0, 0.0, -1.0]])
        ob, db = self.rays_into_body(o, d, _pose(x=3.0))
        np.testing.assert_allclose(ob, [[0.0, 0.0, 2.0]], atol=1e-12)
        np.testing.assert_allclose(db, d, atol=1e-12)

    def test_a_quarter_turn_maps_world_plus_y_onto_body_plus_x(self):
        """The robot turned 90 deg left. USD's matrix sends body +X to world +Y (checked against USD
        itself), so a world point 2 m along +Y lies 2 m along the body's own +X."""
        o = np.array([[0.0, 2.0, 0.0]])
        d = np.array([[0.0, 1.0, 0.0]])
        ob, db = self.rays_into_body(o, d, _pose(yaw_deg=90.0))
        np.testing.assert_allclose(ob, [[2.0, 0.0, 0.0]], atol=1e-12)
        np.testing.assert_allclose(db, [[1.0, 0.0, 0.0]], atol=1e-12)

    def test_rotation_and_translation_together(self):
        """Turned 90 deg AND standing at (1, 1): checked by composing the inverse by hand."""
        o = np.array([[1.0, 3.0, 0.5]])
        d = np.array([[0.0, 1.0, 0.0]])
        ob, db = self.rays_into_body(o, d, _pose(x=1.0, y=1.0, yaw_deg=90.0))
        np.testing.assert_allclose(ob, [[2.0, 0.0, 0.5]], atol=1e-12)
        np.testing.assert_allclose(db, [[1.0, 0.0, 0.0]], atol=1e-12)

    def test_each_ray_uses_its_own_pose(self):
        """A scan's rays are emitted across a scan period and the robot keeps walking through it; one
        pose for the whole scan would smear its returns along the path it walked."""
        o = np.array([[0.0, 0.0, 1.0], [5.0, 0.0, 1.0]])
        d = np.array([[0.0, 0.0, -1.0], [0.0, 0.0, -1.0]])
        pose = np.concatenate([_pose(x=0.0), _pose(x=5.0)])
        ob, _ = self.rays_into_body(o, d, pose)
        np.testing.assert_allclose(ob, [[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]], atol=1e-12)

    def test_distance_is_preserved(self):
        """A rigid transform does not stretch anything, so a range measured in the body frame is a range
        in the world and needs no rescaling."""
        rng = np.random.default_rng(20261218)
        o = rng.normal(size=(32, 3))
        d = rng.normal(size=(32, 3))
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        pose = np.concatenate([_pose(x=rng.normal(), y=rng.normal(), yaw_deg=rng.uniform(-180, 180))
                               for _ in range(32)])
        ob, db = self.rays_into_body(o, d, pose)
        np.testing.assert_allclose(np.linalg.norm(db, axis=1), 1.0, atol=1e-12)
        # The distance between a ray's origin and a fixed world point is preserved under the map.
        p_world = np.zeros(3)
        p_body, _ = self.rays_into_body(np.tile(p_world, (32, 1)), d, pose)
        np.testing.assert_allclose(np.linalg.norm(o - p_world, axis=1),
                                   np.linalg.norm(ob - p_body, axis=1), atol=1e-10)


class NormalsIntoWorldTests(unittest.TestCase):
    def setUp(self):
        self.rays_into_body, self.normals_into_world = _import()

    def test_a_normal_comes_back_turned_by_the_body(self):
        n_body = np.array([[1.0, 0.0, 0.0]])
        out = self.normals_into_world(n_body, _pose(yaw_deg=90.0))
        np.testing.assert_allclose(out, [[0.0, 1.0, 0.0]], atol=1e-12)

    def test_translation_does_not_move_a_normal(self):
        """A normal has a direction and no position; translating the body must not change it."""
        n_body = np.array([[0.0, 0.0, 1.0]])
        out = self.normals_into_world(n_body, _pose(x=7.0, y=-4.0))
        np.testing.assert_allclose(out, n_body, atol=1e-12)

    def test_a_round_trip_returns_the_original_direction(self):
        rng = np.random.default_rng(7)
        d = rng.normal(size=(16, 3))
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        pose = np.concatenate([_pose(x=rng.normal(), y=rng.normal(), yaw_deg=rng.uniform(-180, 180))
                               for _ in range(16)])
        _, db = self.rays_into_body(np.zeros((16, 3)), d, pose)
        np.testing.assert_allclose(self.normals_into_world(db, pose), d, atol=1e-12)


if __name__ == '__main__':
    unittest.main()
