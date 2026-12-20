"""sim/liveview/manifest.py `unmeasured_split`: the manifest's `other_ms_per_update`.

Why this exists. The L2 acceptance of 2026-12-20 (pass_20261220_132624) read a manifest that claimed
`other_ms_per_update: -742.37` -- a negative share of wall time, which cannot happen. The cause was not
arithmetic: the capture session accumulates `step_time` on every `cap.timed_update`, and the robot
mission does one per step outside the pass loop (sim/liveview/mission_coordinator.py), while the loop
wall handed to `loop_timing` only covered the cart's own window. 1348 updates had measured 1018 s inside
a 17.54 s window.

Two things changed: sim/liveview/session.py now times the MISSION branch the same way it times a RUNNING
step, so the two cover the same updates; and this function refuses to publish a negative duration when
they still do not. These tests pin the second, which is the guard that survives a future caller getting
the first wrong again.
"""
from __future__ import annotations

import unittest

from sim.liveview.manifest import step_timing, unmeasured_split


class WhenTheWallCoversTheUpdates(unittest.TestCase):
    def test_the_unmeasured_remainder_is_reported_per_update(self):
        other, why = unmeasured_split(wall_s=10.0, measured_s=4.0, updates=100)
        self.assertIsNone(why)
        self.assertAlmostEqual(other, 60.0)           # 6 s over 100 updates

    def test_nothing_unmeasured_is_zero_not_a_refusal(self):
        other, why = unmeasured_split(wall_s=4.0, measured_s=4.0, updates=8)
        self.assertEqual(other, 0.0)
        self.assertIsNone(why)

    def test_floating_point_noise_does_not_trip_the_guard(self):
        """measured a hair over wall by rounding must read as zero, not as a refusal."""
        other, why = unmeasured_split(wall_s=1.0, measured_s=1.0 + 1e-12, updates=10)
        self.assertIsNone(why)
        self.assertEqual(other, 0.0)

    def test_zero_updates_does_not_divide_by_zero(self):
        other, why = unmeasured_split(wall_s=2.0, measured_s=1.0, updates=0)
        self.assertIsNone(why)
        self.assertAlmostEqual(other, 1000.0)


class WhenTheWallDoesNotCoverTheUpdates(unittest.TestCase):
    def test_the_real_regression_is_refused_rather_than_reported_negative(self):
        """The numbers pass_20261220_132624 actually recorded."""
        other, why = unmeasured_split(wall_s=17.54, measured_s=1018.26, updates=1348)
        self.assertIsNone(other, 'a negative share of wall time must never be published')
        self.assertIn('17.54', why)
        self.assertIn('1018.26', why)
        self.assertIn('1348 updates', why)

    def test_the_refusal_says_which_way_the_mismatch_runs(self):
        _, why = unmeasured_split(wall_s=1.0, measured_s=5.0, updates=3)
        self.assertIn('shorter than the time measured', why)

    def test_a_manifest_built_from_a_refusal_carries_none_not_a_negative(self):
        """step_timing passes loop_timing straight through; the guard is what the manifest shows."""
        other, why = unmeasured_split(wall_s=17.54, measured_s=1018.26, updates=1348)
        loop = dict(updates=1348, other_ms_per_update=other, other_note=why)
        block = step_timing(loop_timing=loop, step_wall_s=17.54, sim_s=7.75)
        self.assertIsNone(block['loop_timing']['other_ms_per_update'])
        self.assertIn('does not cover all', block['loop_timing']['other_note'])
        self.assertEqual(block['step_wall_time_s'], 17.54)
        self.assertEqual(block['realtime_factor_step_wall'], 0.442)   # unchanged by the guard


if __name__ == '__main__':
    unittest.main()
