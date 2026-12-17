"""portal_core/live/metrics.py: measured real-time factor, rates and missing periods."""
from __future__ import annotations

import unittest

from portal_core.live.metrics import RateMeter, RtfMeter, missing_periods


class MeasuredRateTests(unittest.TestCase):
    def test_rtf_is_sim_delta_over_wall_delta(self):
        m = RtfMeter(window_s=10.0)
        self.assertIsNone(m.value())
        for k in range(11):                                         # 0.3 sim s per wall s, nothing hardcoded
            m.add(sim_t=0.03 * k, wall_t=1000.0 + 0.1 * k)
        self.assertAlmostEqual(m.value(), 0.3)
        m.add(0.0, 1002.0)                                          # new origin (reset / new epoch): start over
        self.assertIsNone(m.value())

    def test_rtf_window_follows_speed_changes(self):
        m = RtfMeter(window_s=1.0)
        for k in range(20):
            m.add(0.1 * k, float(k) * 0.1)                          # 1.0x
        for k in range(1, 21):
            m.add(1.9 + 0.025 * k, 1.9 + 0.1 * k)                   # then 0.25x
        self.assertAlmostEqual(m.value(), 0.25, places=6)
        self.assertLessEqual(m.span_s(), 1.0 + 1e-9)
        m.reset()
        self.assertIsNone(m.value())

    def test_rate_meter(self):
        r = RateMeter(window_s=2.0)
        for k in range(21):
            r.tick(100 + k * 0.1)
        self.assertAlmostEqual(r.rate(), 10.0)
        self.assertEqual(r.rate(now=110.0), 0.0)                    # nothing for a whole window

    def test_missing_periods_counts_gaps_and_never_fills(self):
        self.assertEqual(missing_periods(None, 0.0, 0.1), 0)
        self.assertEqual(missing_periods(1.0, 1.1, 0.1), 0)
        self.assertEqual(missing_periods(1.0, 1.4, 0.1), 3)
        self.assertEqual(missing_periods(1.0, 0.9, 0.1), 0)
        self.assertEqual(missing_periods(1.0, 1.0, 0.1), 0)
