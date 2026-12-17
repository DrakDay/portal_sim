"""evaluation/render_latency.py: offsets between recorded and rendered state."""
from __future__ import annotations

import unittest

import numpy as np

from evaluation import render_latency as rl


DT = 1 / 60


class OffsetAnalysis(unittest.TestCase):
    def setUp(self):
        k = np.arange(120)
        t = k * DT
        x = (k // 7) * 0.1                      # jumps every 7 updates: all phases against a 6-update frame cadence
        self.traj = np.stack([t, x], 1)
        self.jumps = rl.step_jumps(self.traj)

    def test_image_offsets(self):
        lags = np.arange(-0.05, 0.15 + 1e-9, 0.001)
        stamps = np.arange(0, 2, 6 * DT)
        for true_lag, stamp_fix in ((2 * DT, 0.0), (2 * DT, 2 * DT)):
            shown = rl.pose_at(self.traj, stamps - true_lag)       # what the renderer showed at each stamp
            t_rec = stamps - stamp_fix                               # recorded stamp (render-state time when fixed)
            changed = np.r_[False, np.abs(np.diff(shown)) > 1e-9]
            f = rl.feasible(lags, rl.image_offset_violations(t_rec, changed, self.jumps, lags))
            self.assertEqual(f['best_score'], 0)
            self.assertEqual(rl.verdict(f, 0.008, True), stamp_fix > 0)

    def test_lidar_offsets(self):
        rng = np.random.default_rng(0)
        cells = (rng.integers(0, 60, (300, 3)) + 0.5) * 0.004        # a surface-like set of 300 voxel cells
        body = cells[rng.integers(0, 300, 3000)]
        t = rng.uniform(0.3, 1.9, 3000)
        lags = np.arange(-0.05, 0.15 + 1e-9, 0.002)
        for stamp_fix in (0.0, 2 * DT):
            P = body + np.c_[rl.pose_at(self.traj, t - 2 * DT), np.zeros((3000, 2))]
            f = rl.feasible(lags, rl.lidar_offset_voxels(P, t - stamp_fix, self.traj, lags, 0.004))
            self.assertEqual(rl.verdict(f, 0.008, True), stamp_fix > 0)

    def test_static_pass(self):
        frames = [np.full((8, 8, 3), 100, np.uint8)] * 5
        self.assertFalse(rl.image_changes(frames, 5.0)[1:].any())
        self.assertTrue(rl.verdict(dict(offset_independent=True), 0.008, False))


class MaskChanges(unittest.TestCase):
    """Frame-to-frame mask change used to locate the rendered state."""

    def test_mask_changes(self):
        a = np.zeros((10, 10), bool); a[2:6, 2:6] = True
        b = a.copy(); b[2, 2] = False                           # one edge pixel: noise
        c = np.roll(a, 2, axis=1)
        self.assertEqual(list(rl.mask_changes([a, b, c], 0.1)), [False, False, True])
