"""synth/thermal_fault_batch.py: the seeded plan of a fault batch."""
from __future__ import annotations

import unittest

from portal_core.config import load_config
from portal_core.simulator_cli import format_defect
from synth.thermal_fault_batch import plan_batch


class BatchPlan(unittest.TestCase):
    def setUp(self):
        tp = load_config(environ={}).as_dict()['temperatures']
        self.batch, self.faults = tp['batch'], tp['faults']

    def test_plan_is_seeded_and_within_config(self):
        a, b = plan_batch(self.batch, self.faults, 42), plan_batch(self.batch, self.faults, 42)
        self.assertEqual(a, b)
        self.assertNotEqual(a, plan_batch(self.batch, self.faults, 7))
        n = self.batch['passes'] * len(self.batch['types']) + self.batch['healthy_passes']
        self.assertEqual(len(a), n)
        self.assertEqual(len({e['seed'] for e in a}), n)                     # one runtime seed per pass
        for e in a:
            if e['defect'] is None:
                self.assertEqual(e['scenario'], 'healthy')
                continue
            d = e['defect']
            lo, hi = self.faults[d['type']]['delta_c']
            self.assertTrue(lo <= d['delta_c'] <= hi)
            self.assertIn(d['side'], self.batch['sides'])
            self.assertIn(d['axle'], self.batch['axles'])
        self.assertEqual(format_defect(dict(type='hot_wheel', axle=2, side='left', delta_c=31.5)), 'hot_wheel:2:left:31.5')
