"""sim/scene_builder/cart/uv_atlas.py: the box-projection UV atlas, on plain arrays.

build_atlas was unreachable from a unit test until the 2026-12-20 split, because it sat in a module that
imports pxr. It is listed in PURE_SIM_MODULES now, so these run in any Python: the packing is pure numpy and
never touches USD.
"""
from __future__ import annotations

import unittest

import numpy as np

from sim.scene_builder.cart.uv_atlas import build_atlas

BAKE = dict(texel_size=0.01, padding_px=2, max_texture_size=2048)


def unit_cube():
    """Points, face vertex counts and indices of an axis-aligned unit cube (6 quads)."""
    points = np.array([(-.5, -.5, -.5), (.5, -.5, -.5), (.5, .5, -.5), (-.5, .5, -.5),
                       (-.5, -.5, .5), (.5, -.5, .5), (.5, .5, .5), (-.5, .5, .5)], dtype=float)
    counts = [4] * 6
    indices = [0, 3, 2, 1, 4, 5, 6, 7, 0, 1, 5, 4, 1, 2, 6, 5, 2, 3, 7, 6, 3, 0, 4, 7]
    return points, counts, indices


class AtlasShape(unittest.TestCase):
    def setUp(self):
        self.points, self.counts, self.indices = unit_cube()
        self.st, self.pos, self.normal, self.filled, self.info = build_atlas(
            self.points, self.counts, self.indices, BAKE)

    def test_one_st_per_face_vertex(self):
        """st is face-varying: one uv per face-vertex index, in the same order."""
        self.assertEqual(self.st.shape, (sum(self.counts), 2))
        self.assertEqual(self.st.dtype, np.float32)

    def test_every_uv_is_inside_the_texture(self):
        self.assertTrue((self.st >= 0.0).all() and (self.st <= 1.0).all(),
                        'a uv outside [0, 1] would sample a neighbouring chart')

    def test_the_texture_is_power_of_two_and_within_the_cap(self):
        width, height = self.info['size']
        for side in (width, height):
            self.assertEqual(side & (side - 1), 0, f'{side} is not a power of two')
            self.assertLessEqual(side, BAKE['max_texture_size'])

    def test_a_cube_splits_into_one_chart_per_face_direction(self):
        """Six quads, six outward normals, so six charts -- no two faces share a chart."""
        self.assertEqual(self.info['charts'], 6)

    def test_filled_texels_carry_a_surface_point_and_a_unit_normal(self):
        self.assertTrue(self.filled.any(), 'the atlas rasterised nothing')
        self.assertEqual(self.filled.shape, (self.info['size'][1], self.info['size'][0]))
        norms = np.linalg.norm(self.normal[self.filled], axis=1)
        np.testing.assert_allclose(norms, 1.0, atol=1e-9)
        # Every sampled point is on the cube's surface: one coordinate is at +-0.5.
        on_surface = np.isclose(np.abs(self.pos[self.filled]), 0.5, atol=1e-6).any(axis=1)
        self.assertTrue(on_surface.all(), 'a texel sampled a point off the cube surface')

    def test_normals_point_away_from_the_part_centre(self):
        """Outward orientation is what lets the splat sampler reject splats behind a surface."""
        pos, nrm = self.pos[self.filled], self.normal[self.filled]
        centre = self.points.mean(axis=0)
        self.assertTrue((np.einsum('ij,ij->i', nrm, pos - centre) > 0).all())


class AtlasAdaptsToItsBudget(unittest.TestCase):
    def test_a_small_cap_coarsens_the_texel_instead_of_overflowing(self):
        points, counts, indices = unit_cube()
        tight = dict(BAKE, max_texture_size=64)
        _st, _pos, _n, _filled, info = build_atlas(points, counts, indices, tight)
        self.assertLessEqual(max(info['size']), 64)
        self.assertGreater(info['texel_size'], BAKE['texel_size'],
                           'the texel must grow when the atlas would not fit')

    def test_a_finer_texel_yields_more_samples(self):
        points, counts, indices = unit_cube()
        coarse = build_atlas(points, counts, indices, dict(BAKE, texel_size=0.05))[3].sum()
        fine = build_atlas(points, counts, indices, dict(BAKE, texel_size=0.0125))[3].sum()
        self.assertGreater(fine, coarse)

    def test_it_is_deterministic(self):
        points, counts, indices = unit_cube()
        a = build_atlas(points, counts, indices, BAKE)
        b = build_atlas(points, counts, indices, BAKE)
        np.testing.assert_array_equal(a[0], b[0])
        np.testing.assert_array_equal(a[3], b[3])
        self.assertEqual(a[4], b[4])


if __name__ == '__main__':
    unittest.main()
