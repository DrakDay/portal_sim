"""Deterministic old-vs-new equivalence of the vectorised motion and accumulation stages (no Isaac Sim)."""
from __future__ import annotations

import unittest

import numpy as np

from fusion.lidar.accumulation import CartAccumulator
from fusion.lidar.motion import MotionEstimator
from fusion.compute.numpy_kernels import registration_scores
from reference_fusion_loops import CartAccumulatorLoop, register_loop, shift_loop

PARAMS = dict(register_step_m=0.0025, register_search_m=0.05, accumulate_voxel_m=0.01, register_min_hits=1,
           motion_bin_z_m=0.02)
EST = MotionEstimator(PARAMS, np.arange(-2.5, 2.5, 0.005), (-0.02, 0.316), {'a': 10.0})


def _model(rng, n=4000):
    acc = CartAccumulatorLoop(0.01, 2)
    for _ in range(5):
        acc.add(rng.uniform([-0.4, -0.45, 0.0], [0.4, 0.45, 0.3], (n, 3)), rng.uniform(0, 0.02, n), 0)
    return acc.model_keys


class RegistrationEquivalenceTests(unittest.TestCase):
    def test_scores_and_correction_equal_the_loop_exactly(self):
        rng = np.random.default_rng(7)
        model = _model(rng)
        est = EST
        step, w = PARAMS['register_step_m'], PARAMS['register_search_m']
        deltas = np.arange(-w, w + step / 2, step)
        for trial in range(25):
            n = int(rng.integers(50, 6000))
            fg = rng.uniform([-0.5, -0.5, -0.02], [0.5, 0.5, 0.32], (n, 3))
            s = rng.uniform(-0.03, 0.03) + rng.uniform(0, 0.025, n)
            # Old loop scores, recomputed with the reference arithmetic.
            ref = []
            base = fg.copy()
            base[:, 0] -= s
            from fusion.voxel_grid import voxel_keys
            for d in deltas:
                p = base.copy()
                p[:, 0] -= d
                k = voxel_keys(p, 0.01)
                pos = np.searchsorted(model, k)
                pos[pos == len(model)] = 0
                ref.append(int((model[pos] == k).sum()))
            np.testing.assert_array_equal(registration_scores(fg, s, deltas, 0.01, model), ref)
            self.assertEqual(est._register(fg, s, model), register_loop(PARAMS, fg, s, model), f'trial {trial}')

    def test_dense_grid_and_sorted_key_paths_agree(self):
        from unittest.mock import patch
        import fusion.voxel_grid as voxel_grid
        rng = np.random.default_rng(5)
        model = _model(rng)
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


class CorrelationEquivalenceTests(unittest.TestCase):
    def test_correlation_matches_float64_loop_and_shift_matches_float32_loop(self):
        rng = np.random.default_rng(3)
        for trial in range(40):
            nx, nz = int(rng.integers(30, 1001)), int(rng.integers(1, 20))
            a = (rng.random((nx, nz)) < rng.uniform(0.01, 0.3)).astype(np.float32)
            lag = int(rng.integers(-15, 16))
            b = np.roll(a, lag, axis=0)
            b[rng.random((nx, nz)) < 0.02] = 1.0                       # extra noise in the later scan
            max_lag = int(rng.integers(1, 30))
            a64, b64 = a.astype(np.float64) - a.mean(dtype=np.float64), b.astype(np.float64) - b.mean(dtype=np.float64)
            ref = [np.sum(a64[max(0, -l):nx - max(0, l)] * b64[max(0, l):nx - max(0, -l)])
                   for l in range(-max_lag, max_lag + 1)]
            np.testing.assert_allclose(MotionEstimator._correlation(a, b, max_lag), ref, rtol=1e-12, atol=1e-9)
            old, new = shift_loop(a, b, max_lag), EST._shift(a, b, max_lag)
            self.assertEqual(old is None, new is None, f'trial {trial}')
            if old is not None:
                # float32 per-lag sums in the old loop vs exact integer overlap sums: same lag, sub-bin within 1e-3.
                self.assertAlmostEqual(old, new, delta=1e-3, msg=f'trial {trial}')

    def test_lags_beyond_profile_length_are_zero(self):
        a = np.zeros((4, 2), np.float32)
        a[1, 0] = 1
        cc = MotionEstimator._correlation(a, a, 6)
        self.assertEqual(len(cc), 13)
        np.testing.assert_array_equal(cc[:2], [0.0, 0.0])
        np.testing.assert_array_equal(cc[-2:], [0.0, 0.0])


class AccumulatorEquivalenceTests(unittest.TestCase):
    def test_vectorised_accumulator_equals_dict_loop(self):
        rng = np.random.default_rng(11)
        old, new = CartAccumulatorLoop(0.01, 2), CartAccumulator(0.01, 2)
        for scan in range(60):
            n = int(rng.integers(0, 3000))
            xyz = rng.uniform([-0.3 + 0.004 * scan, -0.4, 0.0], [0.3 + 0.004 * scan, 0.4, 0.25], (n, 3))
            disp = 0.004 * scan + rng.uniform(0, 0.003, n)
            self.assertEqual(new.add(xyz, disp, scan % 2), old.add(xyz, disp, scan % 2))
            np.testing.assert_array_equal(new.model_keys, old.model_keys)
            if scan % 7 == 0:
                np.testing.assert_array_equal(new.positions(), old.positions())
        for m in (None, 1, 2, 5):
            np.testing.assert_array_equal(new.cloud(m), old.cloud(m))
        self.assertEqual(len(new), len(old.keys))
        np.testing.assert_array_equal(new.keys, sorted(old.keys))


if __name__ == '__main__':
    unittest.main()
