"""evaluation/surface_match.py: matching fused voxels to the reference surface. Synthetic inputs only.

The functions here were inside evaluation/colour_accuracy.py until 2026-12-20, where
evaluation/thermal_accuracy.py reached for them through a function-local import of a sibling script. These
tests pin the behaviour that both callers depend on: the match is exact, and it does not depend on the batch
size the caller happens to pass.
"""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import numpy as np

from evaluation.surface_match import closest_on_triangles, nearest_surface, truth_alignment


def unit_square(z: float = 0.0) -> np.ndarray:
    """Two triangles covering the unit square at height z."""
    return np.array([
        [[0, 0, z], [1, 0, z], [0, 1, z]],
        [[1, 0, z], [1, 1, z], [0, 1, z]],
    ], dtype=float)


class ClosestPoint(unittest.TestCase):
    def test_distance_to_a_face_an_edge_and_a_vertex(self):
        tri = unit_square()
        # Straight above the interior of the first triangle: distance is the height alone.
        d, bary = closest_on_triangles(np.array([0.2, 0.2, 0.5]), tri)
        self.assertAlmostEqual(float(np.sqrt(d[0])), 0.5, places=12)
        np.testing.assert_allclose(bary[0].sum(), 1.0, atol=1e-12)
        self.assertTrue((bary[0] >= -1e-9).all(), 'an interior hit must stay inside the triangle')
        # Beyond an edge: the closest point slides onto that edge, so the distance grows in the plane too.
        d_edge, _ = closest_on_triangles(np.array([-0.5, 0.25, 0.0]), tri)
        self.assertAlmostEqual(float(np.sqrt(d_edge[0])), 0.5, places=12)
        # Beyond a corner: distance to the vertex itself.
        d_corner, bary_corner = closest_on_triangles(np.array([-0.3, -0.4, 0.0]), tri)
        self.assertAlmostEqual(float(np.sqrt(d_corner[0])), 0.5, places=12)
        np.testing.assert_allclose(bary_corner[0], [1.0, 0.0, 0.0], atol=1e-12)


class NearestSurface(unittest.TestCase):
    def test_the_result_does_not_depend_on_the_batch_size(self):
        rng = np.random.default_rng(20261220)
        tri = np.concatenate([unit_square(0.0), unit_square(0.4)])
        points = rng.uniform(-0.2, 1.2, (60, 3))
        base = nearest_surface(points, tri, 1)
        for batch in (2, 7, 60, 500):
            with self.subTest(batch=batch):
                got = nearest_surface(points, tri, batch)
                for a, b in zip(base, got):
                    np.testing.assert_array_equal(a, b)

    def test_it_agrees_with_exhaustive_search(self):
        """The bounding-sphere pruning is an optimisation; it must not change the answer."""
        rng = np.random.default_rng(7)
        tri = rng.uniform(-1, 1, (40, 3, 3))
        valid = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) > 1e-9
        tri = tri[valid]
        points = rng.uniform(-1, 1, (25, 3))
        distances, chosen, _ = nearest_surface(points, tri, 4)
        for i, p in enumerate(points):
            exhaustive, _ = closest_on_triangles(p, tri)
            self.assertAlmostEqual(float(distances[i]), float(np.sqrt(exhaustive.min())), places=12)
            self.assertAlmostEqual(float(exhaustive[chosen[i]]), float(exhaustive.min()), places=12)

    def test_a_reference_without_usable_triangles_is_refused(self):
        degenerate = np.zeros((3, 3, 3))
        with self.assertRaisesRegex(ValueError, 'no nondegenerate triangles'):
            nearest_surface(np.zeros((1, 3)), degenerate, 1)


class TruthAlignment(unittest.TestCase):
    """The cart-frame anchor: truth_x(track_t) - track_displacement at the first accumulated scan."""

    def write_trajectory(self, tmp: str, rows: list[tuple[float, float]]) -> Path:
        path = Path(tmp) / 'cart_trajectory.csv'
        text = 't,cart_x\n' + ''.join(f'{t},{x}\n' for t, x in rows)
        path.write_text(text, encoding='utf-8')
        return path

    def test_it_anchors_on_the_first_accumulated_scan_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = self.write_trajectory(tmp, [(0.0, -0.8), (1.0, -0.8), (2.0, -0.55), (3.0, -0.30)])
            scans = [
                dict(new_accumulated=0, track_t=1.0, track_displacement=0.0),      # not accumulated: skipped
                dict(new_accumulated=12, track_t=2.0, track_displacement=0.05),    # the anchor
                dict(new_accumulated=20, track_t=3.0, track_displacement=99.0),    # later drift stays visible
            ]
            out = truth_alignment(path, scans)
            self.assertAlmostEqual(out['x_offset_m'], -0.60, places=12)
            self.assertAlmostEqual(out['t'], 2.0, places=12)

    def test_it_refuses_unusable_truth_or_a_missing_anchor(self):
        with tempfile.TemporaryDirectory() as tmp:
            good = [(0.0, -0.8), (1.0, -0.6), (2.0, -0.4)]
            path = self.write_trajectory(tmp, good)
            with self.assertRaisesRegex(ValueError, 'no accumulated scan'):
                truth_alignment(path, [dict(new_accumulated=0, track_t=1.0, track_displacement=0.0)])
            with self.assertRaisesRegex(ValueError, 'outside the truth trajectory'):
                truth_alignment(path, [dict(new_accumulated=5, track_t=9.0, track_displacement=0.0)])
            with self.assertRaisesRegex(ValueError, 'missing or outside'):
                truth_alignment(path, [dict(new_accumulated=5, track_t=None, track_displacement=0.0)])
            backwards = self.write_trajectory(tmp, [(0.0, -0.8), (2.0, -0.4), (1.0, -0.6)])
            with self.assertRaisesRegex(ValueError, 'strictly increasing'):
                truth_alignment(backwards, [dict(new_accumulated=5, track_t=1.0, track_displacement=0.0)])


if __name__ == '__main__':
    unittest.main()
