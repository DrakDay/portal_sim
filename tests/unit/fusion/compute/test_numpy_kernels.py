"""fusion/compute/numpy_kernels.py: registration scores on the dense grid and on sorted keys."""
from __future__ import annotations

import unittest
from unittest.mock import patch

import numpy as np

from fusion.compute.numpy_kernels import registration_scores
from fusion.voxel_grid import KEY_OFFSET, KEY_STRIDE, occupancy_grid, voxel_keys
from tests.fixtures.reference_fusion_loops import loop_model_keys
from tests.fixtures.registration_inputs import DELTAS, model_and_scans


class RegistrationScores(unittest.TestCase):
    """Registration scores: dense grid, sorted keys, padded grid and empty input agree."""

    def test_padded_grid_scores_equal_unpadded(self):
        acc, scans = model_and_scans(2)
        for fg, s in scans:
            np.testing.assert_array_equal(
                registration_scores(fg, s, DELTAS, 0.01, acc.model_keys, occupancy=acc.occupancy()),
                registration_scores(fg, s, DELTAS, 0.01, acc.model_keys, occupancy=occupancy_grid(acc.model_keys)))

    def test_dense_grid_and_sorted_key_paths_agree(self):
        from unittest.mock import patch
        import fusion.voxel_grid as voxel_grid
        rng = np.random.default_rng(5)
        model = loop_model_keys(rng)
        deltas = np.arange(-0.05, 0.05 + 0.00125, 0.0025)
        for _ in range(10):
            n = int(rng.integers(1, 5000))
            fg = rng.uniform([-0.7, -0.7, -0.1], [0.7, 0.7, 0.5], (n, 3))     # includes points outside the model box
            s = rng.uniform(-0.05, 0.05, n)
            dense = registration_scores(fg, s, deltas, 0.01, model)
            with patch.object(voxel_grid, '_MAX_GRID_CELLS', 0):
                np.testing.assert_array_equal(registration_scores(fg, s, deltas, 0.01, model), dense)

    def test_empty_inputs_score_zero(self):
        d = np.arange(-0.01, 0.0101, 0.005)
        np.testing.assert_array_equal(registration_scores(np.zeros((0, 3)), np.zeros(0), d, 0.01,
                                                          np.array([1], np.int64)), np.zeros(len(d)))


class PackedRangeTests(unittest.TestCase):
    def _both(self, fg, voxel_m):
        model = voxel_keys(fg, voxel_m)
        model = np.unique(model)
        s = np.zeros(len(fg))
        d = np.zeros(1)
        dense = registration_scores(fg, s, d, voxel_m, model)
        import fusion.voxel_grid as voxel_grid
        with patch.object(voxel_grid, '_MAX_GRID_CELLS', 0):
            packed = registration_scores(fg, s, d, voxel_m, model)
        return dense, packed

    def test_reviewer_case_beyond_field_range(self):
        dense, packed = self._both(np.array([[0.0, 0.4, 0.0]]), 0.00001)
        np.testing.assert_array_equal(dense, packed)
        self.assertEqual(int(dense[0]), 1)

    def test_boundary_indices(self):
        v = 0.01
        for idx in (KEY_STRIDE - 1 - KEY_OFFSET, KEY_STRIDE - KEY_OFFSET, -KEY_OFFSET, -KEY_OFFSET - 1):           # last in-range, first out, both ends
            y = (idx + 0.5) * v
            fg = np.array([[0.0, y, 0.05], [0.0, 0.0, 0.05]])
            dense, packed = self._both(fg, v)
            np.testing.assert_array_equal(dense, packed, f'index {idx}')
