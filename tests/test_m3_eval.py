"""M3 T6 (no Isaac): fault batch plan and thermal accuracy scoring."""
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from evaluation import thermal_accuracy as ta  # noqa: E402
from portal_core.config import load_config  # noqa: E402
from portal_core.simulator_cli import format_defect  # noqa: E402
from synth.thermal_fault_batch import plan_batch  # noqa: E402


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


class Scoring(unittest.TestCase):
    def test_part_errors(self):
        fused = np.array([30.0, 31.0, np.nan, 50.0, 20.0])
        truth = np.array([30.5, 30.5, 30.5, 45.0, np.nan])
        observed = np.array([True, True, False, True, True])
        groups = ['bearing', 'bearing', 'bearing', 'fault', None]
        s = ta.part_errors(fused, truth, observed, groups, 90)
        self.assertEqual(s['bearing']['voxels'], 3)
        self.assertAlmostEqual(s['bearing']['observed_fraction'], 2 / 3)
        self.assertAlmostEqual(s['bearing']['median_abs_c'], 0.5)
        self.assertAlmostEqual(s['fault']['median_signed_c'], 5.0)
        self.assertNotIn(None, s)

    def test_hotspots_detection_localisation_false_alarms(self):
        defect = dict(type='hot_bearing', axle=1, side='left', delta_c=40)
        hs = [dict(id=0, part='bearing_1_left', centroid_cart_m=[1.03, 0.46, 0.11], delta_c=40, t_peak_c=70, n_voxels=50),
              dict(id=1, part=None, centroid_cart_m=[2.0, -0.4, 0.1], side='right', delta_c=5, t_peak_c=30, n_voxels=6)]
        r = ta.score_hotspots(hs, defect, [0.0, 0.46, 0.11], 1.0, 0.1)
        self.assertEqual(r['expected_part'], 'bearing_1_left')
        self.assertTrue(r['detected'])
        self.assertAlmostEqual(r['localisation_m'], 0.03)
        self.assertTrue(r['localised'])
        self.assertEqual(r['false_alarms'], 1)
        miss = ta.score_hotspots(hs[1:], defect, [0.0, 0.46, 0.11], 1.0, 0.1)
        self.assertFalse(miss['detected'])
        healthy = ta.score_hotspots(hs, None, None, 1.0, 0.1)
        self.assertIsNone(healthy['detected'])
        self.assertEqual(healthy['false_alarms'], 2)
        self.assertEqual(ta.expected_part(dict(type='hot_wheel', axle=2, side='right')), 'wheel_2_right')

    def test_summary(self):
        def p(scen, det, loc, fa):
            return dict(scenario=scen, parts=dict(fault=dict(observed=3, observed_fraction=1.0, median_abs_c=0.1, p_abs_c=1,
                                                             max_abs_c=2, median_signed_c=-0.1)),
                        hotspots=dict(detected=det, localised=bool(det), localisation_m=loc, false_alarms=fa))
        s = ta.summarise([p('hot_bearing', True, 0.01, 0), p('hot_bearing', False, None, 1), p('healthy', None, None, 0)], 90)
        hb = s['scenarios']['hot_bearing']
        self.assertEqual((hb['detected'], hb['with_fault'], hb['false_alarms']), (1, 2, 1))
        self.assertAlmostEqual(hb['detection_rate'], 0.5)
        self.assertEqual(s['scenarios']['healthy']['with_fault'], 0)


if __name__ == '__main__':
    unittest.main()
