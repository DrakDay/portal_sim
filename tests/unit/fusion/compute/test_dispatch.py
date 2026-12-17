"""fusion/compute/dispatch.py: backend selection (numpy | gpu) and the fallback to NumPy."""
from __future__ import annotations

import sys
import unittest
from unittest.mock import patch

import numpy as np

from fusion.compute.dispatch import ComputeBackend
from fusion.compute.numpy_kernels import registration_scores
from fusion.voxel_grid import voxel_keys
from portal_core.config import load_config
from tests.fixtures.registration_inputs import DELTAS, model_and_scans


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
        acc, scans = model_and_scans(1)
        fg, s = scans[0]
        np.testing.assert_array_equal(backend.registration_scores(fg, s, DELTAS, 0.01, acc.model_keys),
                                      registration_scores(fg, s, DELTAS, 0.01, acc.model_keys))

    def test_missing_compute_section_means_numpy(self):
        self.assertEqual(ComputeBackend.from_config({}).active, 'numpy')


def _model(seed=0, n=3000):
    rng = np.random.default_rng(seed)
    return np.unique(voxel_keys(rng.uniform([-0.4, -0.45, 0.0], [0.4, 0.45, 0.3], (n, 3)), 0.01))


class GpuRuntimeFailureTests(unittest.TestCase):
    def test_runtime_gpu_failure_recomputes_on_numpy_then_disables_gpu(self):
        class Failing:
            calls = 0

            @staticmethod
            def registration_scores(*a, **k):
                Failing.calls += 1
                raise RuntimeError('synthetic CUDA launch failure')

        backend = ComputeBackend('numpy', gpu_max_failures=2)
        backend.active, backend._kernels = 'gpu', Failing                 # an initialised GPU backend that fails
        rng = np.random.default_rng(1)
        fg, s, model = rng.uniform(-0.4, 0.4, (500, 3)), np.zeros(500), _model()
        ref = registration_scores(fg, s, DELTAS, 0.01, model)
        np.testing.assert_array_equal(backend.registration_scores(fg, s, DELTAS, 0.01, model), ref)
        self.assertEqual((backend.active, backend.gpu_failures), ('gpu', 1))
        np.testing.assert_array_equal(backend.registration_scores(fg, s, DELTAS, 0.01, model), ref)
        self.assertEqual((backend.active, backend.gpu_failures), ('numpy', 2))
        self.assertIn('gpu disabled after 2', backend.describe()['reason'])
        np.testing.assert_array_equal(backend.registration_scores(fg, s, DELTAS, 0.01, model), ref)
        self.assertEqual(Failing.calls, 2)                                   # disabled: no further GPU attempts
