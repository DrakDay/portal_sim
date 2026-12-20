"""portal_core/runs/truth.py: the truth readers, beside the constants that name the files.

Four modules under evaluation/ built `truth/cart_trajectory.csv` themselves, and they disagreed on how
to parse it: icp_benchmark read it by column name with csv.DictReader while render_latency read columns
positionally with np.loadtxt. The file name had been declared here since the start, but had no reader
(2026-12-20).
"""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from portal_core.runs.truth import (CART_TRAJECTORY_FILE, THERMAL_EVENTS_FILE, TRUTH_DIR,
                                    cart_trajectory_path, load_cart_trajectory, load_thermal_events)


class CartTrajectory(unittest.TestCase):
    def setUp(self):
        self.run = Path(self.enterContext(tempfile.TemporaryDirectory()))
        (self.run / TRUTH_DIR).mkdir()

    def write(self, text: str) -> None:
        (self.run / TRUTH_DIR / CART_TRAJECTORY_FILE).write_text(text, encoding='utf-8')

    def test_the_path_is_built_from_the_declared_names(self):
        self.assertEqual(cart_trajectory_path(self.run), self.run / TRUTH_DIR / CART_TRAJECTORY_FILE)

    def test_it_reads_the_recorded_column_order(self):
        """t,cart_x -- the header portal_core/runs/writer.py writes."""
        self.write('t,cart_x\n0.016667,0.800000\n0.033333,0.790000\n0.050000,0.780000\n')
        t, x = load_cart_trajectory(self.run)
        np.testing.assert_allclose(t, [0.016667, 0.033333, 0.05])
        np.testing.assert_allclose(x, [0.8, 0.79, 0.78])
        self.assertEqual(t.dtype, np.float64)
        self.assertEqual(x.dtype, np.float64)

    def test_a_missing_file_says_which_file(self):
        with self.assertRaises(FileNotFoundError) as err:
            load_cart_trajectory(self.run)
        self.assertIn(CART_TRAJECTORY_FILE, str(err.exception))

    def test_fewer_than_two_samples_is_refused(self):
        """Every consumer interpolates x(t) and finite-differences a velocity; neither works on one row."""
        self.write('t,cart_x\n0.016667,0.800000\n')
        with self.assertRaises(ValueError):
            load_cart_trajectory(self.run)

    def test_it_reads_a_real_recording_when_one_is_present(self):
        root = Path(__file__).resolve().parents[4]
        recordings = sorted(p for p in (root / 'runs').glob('pass_*')
                            if (p / TRUTH_DIR / CART_TRAJECTORY_FILE).is_file())
        if not recordings:
            self.skipTest('no recording with a truth trajectory in runs/')
        t, x = load_cart_trajectory(recordings[-1])
        self.assertEqual(len(t), len(x))
        self.assertGreater(len(t), 1)
        self.assertTrue(np.all(np.diff(t) > 0), 'recorded time must increase')


class ThermalEvents(unittest.TestCase):
    def test_it_reads_the_events_file(self):
        run = Path(self.enterContext(tempfile.TemporaryDirectory()))
        (run / TRUTH_DIR).mkdir()
        payload = {'defects': [{'type': 'hot_bearing', 'axle': 1, 'side': 'left'}], 'streams': {}}
        (run / TRUTH_DIR / THERMAL_EVENTS_FILE).write_text(json.dumps(payload), encoding='utf-8')
        self.assertEqual(load_thermal_events(run), payload)


if __name__ == '__main__':
    unittest.main()
