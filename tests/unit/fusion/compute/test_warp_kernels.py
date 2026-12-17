"""fusion/compute/warp_kernels.py: GPU kernels equal the NumPy kernels (skipped without Warp and CUDA)."""
from __future__ import annotations

import importlib.util
import unittest
from unittest.mock import patch

import numpy as np

from fusion.compute.dispatch import ComputeBackend
from fusion.compute.numpy_kernels import registration_scores
from tests.fixtures.registration_inputs import DELTAS, model_and_scans


def _gpu() -> ComputeBackend | None:
    if importlib.util.find_spec('warp') is None:
        return None
    backend = ComputeBackend('gpu')
    return backend if backend.active == 'gpu' else None


@unittest.skipIf(_gpu() is None, 'Warp with a CUDA device is not available in this interpreter')
class GpuEquivalenceTests(unittest.TestCase):
    def test_gpu_registration_scores_equal_numpy(self):
        gpu = ComputeBackend('gpu', gpu_min_points=0)
        for seed in range(3):
            acc, scans = model_and_scans(10 + seed)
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
        acc, scans = model_and_scans(20)
        fg, s = scans[0]
        with patch.object(cw, 'registration_scores', side_effect=RuntimeError('cudaErrorLaunchFailure')):
            got = gpu.registration_scores(fg, s, DELTAS, 0.01, acc.model_keys)
        np.testing.assert_array_equal(got, registration_scores(fg, s, DELTAS, 0.01, acc.model_keys))
        self.assertEqual(gpu.active, 'numpy')

    def test_below_threshold_runs_on_cpu(self):
        gpu = ComputeBackend('gpu', gpu_min_points=10 ** 9)
        self.assertFalse(gpu.use_gpu(10 ** 6))
