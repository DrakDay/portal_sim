"""Characterisation of the 1-DoF motion model on synthetic disturbed motion (evaluation/motion_robustness.py).

Deterministic synthetic fixtures. The assertions pin today's known behaviour (a limitation, not an acceptance limit):
constant speed is tracked, lateral sway is not estimated and widens the fused cart, and a sinusoidal speed is followed
with a lag (median over velocity_window_scans). The share of accumulated scans is reported by the tool but not asserted:
it depends strongly on the fixture size (wobble 0.50 at 46 scans x 3500 points, 0.74 at 34 x 2500).
"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from evaluation.motion_robustness import SCENARIOS, run_scenario  # noqa: E402
from portal_core.config import load_config  # noqa: E402

CFG = load_config(environ={}).as_dict()
BY_NAME = {s.name: s for s in SCENARIOS}


class MotionRobustnessTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.r = {n: run_scenario(BY_NAME[n], CFG) for n in ('baseline', 'sway_20mm', 'wobble')}

    def test_constant_speed_is_tracked_and_dimensions_hold(self):
        b = self.r['baseline']
        self.assertLess(b['v_rmse_mps'], 0.01)
        self.assertLess(abs(b['width_error_m']), 0.005)

    def test_lateral_sway_is_not_estimated_and_widens_the_cart(self):
        s, b = self.r['sway_20mm'], self.r['baseline']
        self.assertGreater(s['width_error_m'] - b['width_error_m'], 0.025)      # ~2 x the 20 mm amplitude
        self.assertGreater(s['voxels'], 1.5 * b['voxels'])

    def test_sinusoidal_speed_is_followed_with_lag(self):
        self.assertGreater(self.r['wobble']['v_rmse_mps'], 5 * self.r['baseline']['v_rmse_mps'])
        self.assertLess(abs(self.r['wobble']['width_error_m']), 0.005)


if __name__ == '__main__':
    unittest.main()
