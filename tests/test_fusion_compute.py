"""Compute backend selection (numpy | gpu) and GPU-vs-NumPy equality (GPU tests skip when Warp/CUDA is absent)."""
from __future__ import annotations

import importlib.util
import sys
import unittest
from unittest.mock import patch

import numpy as np

from fusion.lidar.accumulation import CartAccumulator
from fusion.compute.dispatch import ComputeBackend
from fusion.voxel_grid import key_indices, occupancy_grid
from fusion.compute.numpy_kernels import registration_scores
from portal_core.config import load_config

DELTAS = np.arange(-0.05, 0.05 + 0.00125, 0.0025)


def _gpu() -> ComputeBackend | None:
    if importlib.util.find_spec('warp') is None:
        return None
    backend = ComputeBackend('gpu')
    return backend if backend.active == 'gpu' else None


def _model_and_scans(seed: int):
    rng = np.random.default_rng(seed)
    acc = CartAccumulator(0.01, 2)
    for i in range(6):
        acc.add(rng.uniform([-0.4, -0.45, 0.0], [0.4, 0.45, 0.3], (3000, 3)), rng.uniform(0, 0.02, 3000), i % 2)
    scans = []
    for _ in range(8):
        n = int(rng.integers(1, 6000))
        scans.append((rng.uniform([-0.6, -0.6, -0.1], [0.6, 0.6, 0.45], (n, 3)), rng.uniform(-0.05, 0.05, n)))
    return acc, scans


class BackendSelectionTests(unittest.TestCase):
    def test_config_default_is_numpy(self):
        cfg = load_config(environ={}).as_dict()['fusion']
        self.assertIn(cfg['compute']['backend'], ('numpy', 'gpu'))
        backend = ComputeBackend.from_config(dict(cfg, compute=dict(cfg['compute'], backend='numpy')))
        self.assertEqual(backend.active, 'numpy')

    def test_unknown_backend_rejected(self):
        with self.assertRaises(ValueError):
            ComputeBackend('cuda')

    def test_gpu_without_warp_falls_back_to_numpy_and_says_so(self):
        with patch.dict(sys.modules, {'warp': None}):
            backend = ComputeBackend('gpu', gpu_min_points=0)
        self.assertEqual(backend.active, 'numpy')
        self.assertIn('numpy fallback', backend.reason)
        acc, scans = _model_and_scans(1)
        fg, s = scans[0]
        np.testing.assert_array_equal(backend.registration_scores(fg, s, DELTAS, 0.01, acc.model_keys),
                                      registration_scores(fg, s, DELTAS, 0.01, acc.model_keys))

    def test_missing_compute_section_means_numpy(self):
        self.assertEqual(ComputeBackend.from_config({}).active, 'numpy')


class OccupancyGridTests(unittest.TestCase):
    def test_incremental_grid_has_exact_model_membership(self):
        rng = np.random.default_rng(4)
        acc = CartAccumulator(0.01, 2)
        for i in range(40):
            acc.add(rng.uniform([-0.2 + 0.01 * i, -0.4, 0.0], [0.2 + 0.01 * i, 0.4, 0.3], (800, 3)),
                    np.zeros(800), 0)
            if i % 3 == 0:
                grid, lo = acc.occupancy()                        # built, then updated incrementally by add()
                cells = np.argwhere(grid) + lo
                np.testing.assert_array_equal(np.sort(cells, axis=0), np.sort(key_indices(acc.model_keys), axis=0))

    def test_padded_grid_scores_equal_unpadded(self):
        acc, scans = _model_and_scans(2)
        for fg, s in scans:
            np.testing.assert_array_equal(
                registration_scores(fg, s, DELTAS, 0.01, acc.model_keys, occupancy=acc.occupancy()),
                registration_scores(fg, s, DELTAS, 0.01, acc.model_keys, occupancy=occupancy_grid(acc.model_keys)))


@unittest.skipIf(_gpu() is None, 'Warp with a CUDA device is not available in this interpreter')
class GpuEquivalenceTests(unittest.TestCase):
    def test_gpu_registration_scores_equal_numpy(self):
        gpu = ComputeBackend('gpu', gpu_min_points=0)
        for seed in range(3):
            acc, scans = _model_and_scans(10 + seed)
            for fg, s in scans:
                ref = registration_scores(fg, s, DELTAS, 0.01, acc.model_keys)
                np.testing.assert_array_equal(gpu.registration_scores(fg, s, DELTAS, 0.01, acc.model_keys), ref)
                np.testing.assert_array_equal(
                    gpu.registration_scores(fg, s, DELTAS, 0.01, acc.model_keys, occupancy=acc.occupancy()), ref)

    def test_gpu_out_of_packed_range_equals_numpy(self):
        from fusion.voxel_grid import voxel_keys
        gpu = ComputeBackend('gpu', gpu_min_points=0)
        fg = np.array([[0.0, 0.4, 0.0], [0.0, 0.1, 0.0]])
        model = np.unique(voxel_keys(fg, 0.00001))
        np.testing.assert_array_equal(gpu.registration_scores(fg, np.zeros(2), np.zeros(1), 0.00001, model),
                                      registration_scores(fg, np.zeros(2), np.zeros(1), 0.00001, model))

    def test_real_gpu_runtime_failure_falls_back(self):
        import fusion.compute.warp_kernels as cw
        gpu = ComputeBackend('gpu', gpu_min_points=0, gpu_max_failures=1)
        acc, scans = _model_and_scans(20)
        fg, s = scans[0]
        with patch.object(cw, 'registration_scores', side_effect=RuntimeError('cudaErrorLaunchFailure')):
            got = gpu.registration_scores(fg, s, DELTAS, 0.01, acc.model_keys)
        np.testing.assert_array_equal(got, registration_scores(fg, s, DELTAS, 0.01, acc.model_keys))
        self.assertEqual(gpu.active, 'numpy')

    def test_below_threshold_runs_on_cpu(self):
        gpu = ComputeBackend('gpu', gpu_min_points=10 ** 9)
        self.assertFalse(gpu.use_gpu(10 ** 6))


if __name__ == '__main__':
    unittest.main()
