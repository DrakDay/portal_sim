"""Where a fusion kernel runs (config/fusion/fusion.yaml compute.backend: numpy | gpu). Unrelated to the web backend.

The fusion pipeline calls the same functions whatever the backend; this module decides where a kernel runs.
  numpy  every stage on the CPU with NumPy (reference implementation, always available)
  gpu    stages with a GPU kernel run on NVIDIA Warp (device from the caller, normally runtime.gpu_device; Warp's
         preferred device when None); everything else stays on NumPy.
         When Warp cannot be imported or the device is unavailable, the backend falls back to numpy and says so in
         ComputeBackend.active / .reason (logged once). Warp is not a hard dependency of fusion/.
A GPU kernel is used for a call only when its input size reaches compute.gpu_min_points; below that the CPU path is
faster on the measured desktop (launch and transfer overhead), see docs/SENSOR_FUSION.md "Performance budget".
GPU kernels must return exactly what the NumPy path returns (tests/unit/fusion/compute/test_warp_kernels.py).
"""
from __future__ import annotations

import logging

import numpy as np

from fusion.compute import numpy_kernels

logger = logging.getLogger(__name__)
BACKENDS = ('numpy', 'gpu')


class ComputeBackend:
    def __init__(self, backend: str = 'numpy', *, device: str | None = None, gpu_min_points: int = 0,
                 gpu_max_failures: int = 1):
        if backend not in BACKENDS:
            raise ValueError(f'fusion.compute.backend: expected one of {BACKENDS}, got {backend!r}')
        self.requested, self.device, self.gpu_min_points = backend, device, int(gpu_min_points)
        self.gpu_max_failures = max(1, int(gpu_max_failures))
        self.gpu_failures = 0
        self.last_failure: str | None = None
        self.active, self.reason = 'numpy', 'configured' if backend == 'numpy' else ''
        self._wp = None
        self._kernels = None
        if backend == 'gpu':
            try:
                import warp as wp
                if hasattr(wp, 'LOG_WARNING'):                # Warp >= 1.17; older releases use config.quiet
                    wp.config.log_level = wp.LOG_WARNING
                else:
                    wp.config.quiet = True
                wp.init()
                if not wp.is_cuda_available():
                    raise RuntimeError('Warp reports no CUDA device')
                self.device = str(wp.get_device(device))
                from fusion.compute import warp_kernels
                warp_kernels.warmup(self.device)
                self._wp, self._kernels = wp, warp_kernels
                self.active, self.reason = 'gpu', f'warp {wp.__version__} on {device}'
            except Exception as exc:  # noqa: BLE001 - any GPU setup failure falls back to the CPU reference path
                self.reason = f'gpu unavailable, numpy fallback: {type(exc).__name__}: {exc}'
                logger.warning('fusion compute backend: %s', self.reason)

    @classmethod
    def from_config(cls, fusion_cfg: dict, device: str | None = None) -> 'ComputeBackend':
        c = fusion_cfg.get('compute') or {}
        return cls(c.get('backend', 'numpy'), device=device, gpu_min_points=c.get('gpu_min_points', 0),
                   gpu_max_failures=c.get('gpu_max_failures', 1))

    def use_gpu(self, n: int) -> bool:
        return self.active == 'gpu' and n >= self.gpu_min_points

    def describe(self) -> dict:
        return dict(requested=self.requested, active=self.active, reason=self.reason, device=self.device,
                    gpu_min_points=self.gpu_min_points, gpu_failures=self.gpu_failures,
                    gpu_max_failures=self.gpu_max_failures, last_failure=self.last_failure)

    def _gpu_failed(self, kernel: str, exc: Exception) -> None:
        """Record a runtime GPU failure; after gpu_max_failures the session continues on NumPy only."""
        self.gpu_failures += 1
        self.last_failure = f'{kernel}: {type(exc).__name__}: {exc}'
        if self.gpu_failures >= self.gpu_max_failures:
            self.active = 'numpy'
            self.reason = f'gpu disabled after {self.gpu_failures} runtime failure(s), numpy fallback: {self.last_failure}'
            logger.error('fusion compute backend: %s', self.reason, exc_info=exc)
        else:
            logger.warning('fusion compute backend: GPU %s failed (%d/%d), this call recomputed on numpy',
                           kernel, self.gpu_failures, self.gpu_max_failures, exc_info=exc)

    # Kernels -----------------------------------------------------------------------------------------------------

    def registration_scores(self, fg: np.ndarray, s: np.ndarray, deltas: np.ndarray, voxel_m: float,
                            model_keys: np.ndarray, occupancy=None) -> np.ndarray:
        if not self.use_gpu(len(fg)) or not len(model_keys) or not len(fg):
            return numpy_kernels.registration_scores(fg, s, deltas, voxel_m, model_keys, occupancy=occupancy)
        try:
            return self._kernels.registration_scores(self._wp, self.device, fg, s, deltas, voxel_m, model_keys,
                                                     occupancy=occupancy)
        except Exception as exc:  # noqa: BLE001 - CUDA launch/alloc/sync failure: same result from the CPU path
            self._gpu_failed('registration_scores', exc)
            return numpy_kernels.registration_scores(fg, s, deltas, voxel_m, model_keys, occupancy=occupancy)


NUMPY = ComputeBackend('numpy')
