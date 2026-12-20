"""Frozen pre-vectorisation reference (fusion/ at main 3c30dca) for old-vs-new equivalence tests only."""
from __future__ import annotations

import numpy as np

from fusion.voxel_grid import voxel_keys
from portal_core.calibration.pinhole import DISTORTION_KEYS


def project_occluders_inline(points: np.ndarray, calib: dict, *, min_depth_m: float, shift_x: float = 0.0,
                             precomp_depth: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Frozen copy of fusion/projection.py `_project_occluders` as it stood at c6e006d, before Commit 3.1
    replaced it with portal_core.calibration.pinhole.project_compact.

    It is kept because the recorded z-buffers of every pass to date were built with exactly this
    arithmetic. The replacement is a deduplication, not a change of model, and the only way to say so
    with evidence is to keep the thing it replaced and compare against it.
    """
    if not len(points):
        empty = np.zeros(0, np.float64)
        return empty, empty, empty
    intr, pose = calib['intrinsics'], calib['pose']
    eye = np.asarray(pose['eye'], np.float64)
    eye_shifted = eye.copy()
    eye_shifted[0] -= float(shift_x)
    if precomp_depth is not None:
        depth = precomp_depth
        valid = depth >= min_depth_m
        if not valid.all():
            points = points[valid]
            depth = depth[valid]
        if not len(depth):
            empty = np.zeros(0, np.float64)
            return empty, empty, empty
        ru = np.column_stack([np.asarray(pose['right'], np.float64), np.asarray(pose['up'], np.float64)])
        xy = points @ ru - (eye_shifted @ ru)
        inv_d = 1.0 / depth
        x = xy[:, 0] * inv_d
        y = -xy[:, 1] * inv_d
    else:
        basis = np.column_stack([
            np.asarray(pose['forward'], np.float64),
            np.asarray(pose['right'], np.float64),
            np.asarray(pose['up'], np.float64),
        ])
        cam = points @ basis - (eye_shifted @ basis)
        depth = cam[:, 0]
        valid = depth >= min_depth_m
        if not valid.all():
            cam = cam[valid]
            depth = cam[:, 0]
        if not len(depth):
            empty = np.zeros(0, np.float64)
            return empty, empty, empty
        inv_d = 1.0 / depth
        x = cam[:, 1] * inv_d
        y = -cam[:, 2] * inv_d
    distortion = intr.get('distortion')
    if distortion is not None and any(float(distortion[k]) != 0.0 for k in DISTORTION_KEYS):
        k1, k2, p1, p2, k3 = (float(distortion[k]) for k in DISTORTION_KEYS)
        r2 = x * x + y * y
        radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
        if p1 == 0.0 and p2 == 0.0:
            x = x * radial
            y = y * radial
        else:
            x, y = (x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
                    y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y)
    u = intr['cx'] + intr['fx'] * x
    v = intr['cy'] + intr['fy'] * y
    return u, v, depth


def shift_loop(a: np.ndarray, b: np.ndarray, max_lag: int) -> float | None:
    a, b = a - a.mean(), b - b.mean()
    lags = np.arange(-max_lag, max_lag + 1)
    n = len(a)
    cc = np.array([np.sum(a[max(0, -l):n - max(0, l)] * b[max(0, l):n - max(0, -l)]) for l in lags])
    k = int(np.argmax(cc))
    if cc[k] <= 0:
        return None
    if 0 < k < len(cc) - 1:
        d = cc[k - 1] - 2 * cc[k] + cc[k + 1]
        return float(lags[k] + (0.5 * (cc[k - 1] - cc[k + 1]) / d if d else 0.0))
    return float(lags[k])


def register_loop(c: dict, fg: np.ndarray, s: np.ndarray, model_keys: np.ndarray) -> float | None:
    step, w, v = c['register_step_m'], c['register_search_m'], c['accumulate_voxel_m']
    deltas = np.arange(-w, w + step / 2, step)
    base = fg.copy()
    base[:, 0] -= s
    scores = []
    for d in deltas:
        p = base.copy()
        p[:, 0] -= d
        k = voxel_keys(p, v)
        pos = np.searchsorted(model_keys, k)
        pos[pos == len(model_keys)] = 0
        scores.append(int((model_keys[pos] == k).sum()))
    scores = np.asarray(scores, float)
    i = int(np.argmax(scores))
    if scores[i] < c['register_min_hits']:
        return None
    if 0 < i < len(scores) - 1:
        den = scores[i - 1] - 2 * scores[i] + scores[i + 1]
        return float(deltas[i] + (0.5 * (scores[i - 1] - scores[i + 1]) / den * step if den else 0.0))
    return float(deltas[i])


class CartAccumulatorLoop:
    def __init__(self, voxel_m: float, min_observations: int):
        self.voxel_m = voxel_m
        self.min_observations = min_observations
        self.keys: set[int] = set()
        self.model_keys = np.zeros(0, np.int64)
        self._voxels: dict[int, tuple[tuple, int]] = {}

    def add(self, xyz: np.ndarray, displacement: np.ndarray, source: int) -> int:
        cart = xyz.copy()
        cart[:, 0] -= displacement
        keys, first = np.unique(voxel_keys(cart, self.voxel_m), return_index=True)
        new = 0
        for key, i in zip(keys.tolist(), first.tolist()):
            if key in self._voxels:
                row, count = self._voxels[key]
                self._voxels[key] = (row, count + 1)
            else:
                self.keys.add(key)
                self._voxels[key] = ((*cart[i], source), 1)
                new += 1
        if new:
            self.model_keys = np.union1d(self.model_keys, keys)
        return new

    def positions(self) -> np.ndarray:
        rows = [row[:3] for row, _ in self._voxels.values()]
        return np.asarray(rows, float) if rows else np.zeros((0, 3))

    def cloud(self, min_observations: int | None = None) -> np.ndarray:
        minimum = self.min_observations if min_observations is None else min_observations
        rows = [row for row, count in self._voxels.values() if count >= minimum]
        return np.asarray(rows, float) if rows else np.zeros((0, 4))


def loop_model_keys(rng, n=4000):
    acc = CartAccumulatorLoop(0.01, 2)
    for _ in range(5):
        acc.add(rng.uniform([-0.4, -0.45, 0.0], [0.4, 0.45, 0.3], (n, 3)), rng.uniform(0, 0.02, n), 0)
    return acc.model_keys
