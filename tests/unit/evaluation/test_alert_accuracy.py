"""evaluation/alert_accuracy.py: alerts against the planned defects."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from evaluation.alert_accuracy import evaluate_pass, expected_defects, match_pass, prf, summarise
from tests.fixtures.repository import CFG


FUSION = CFG.as_dict()['fusion']
DECISION, HOTSPOT = FUSION['decision'], FUSION['thermal']['hotspot']


class AlertAccuracyTests(unittest.TestCase):
    TYPES = dict(CFG.evaluation.alert_accuracy.alert_types)

    def test_expected_defects_map_type_and_location(self):
        self.assertEqual(expected_defects([dict(type='hot_bearing', axle=1, side='left', delta_c=40.0)], self.TYPES),
                         [('bearing_overheat', 'axle_1_left')])
        self.assertEqual(expected_defects([], self.TYPES), [])
        with self.assertRaises(ValueError):
            expected_defects([dict(type='squeak', axle=1, side='left')], self.TYPES)

    def test_match_and_prf(self):
        alert = dict(defects=[dict(type='bearing_overheat', location='axle_1_left'),
                              dict(type='wheel_overheat', location='axle_2_right')])
        m = match_pass([('bearing_overheat', 'axle_1_left')], alert)
        self.assertEqual((len(m['tp']), len(m['fp']), len(m['fn'])), (1, 1, 0))
        self.assertEqual(prf(1, 1, 0), dict(tp=1, fp=1, fn=0, precision=0.5, recall=1.0, f1=2 / 3))
        self.assertEqual(prf(0, 0, 0)['precision'], None)
        wrong_side = match_pass([('bearing_overheat', 'axle_1_right')], alert)
        self.assertEqual((len(wrong_side['tp']), len(wrong_side['fn'])), (0, 1))

    def test_summary_counts_healthy_false_alarms(self):
        passes = [dict(expected=[('bearing_overheat', 'axle_1_left')], tp=[('bearing_overheat', 'axle_1_left')], fp=[], fn=[]),
                  dict(expected=[], tp=[], fp=[('wheel_overheat', 'axle_1_left')], fn=[]),
                  dict(expected=[], tp=[], fp=[], fn=[])]
        s = summarise(passes)
        self.assertEqual((s['total']['tp'], s['total']['fp'], s['healthy_passes'], s['healthy_passes_with_alerts']),
                         (1, 1, 2, 1))
        self.assertEqual(s['by_type']['wheel_overheat']['fp'], 1)

    def test_evaluate_pass_from_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, fus = Path(tmp) / 'run', Path(tmp) / 'fus'
            run.mkdir(); fus.mkdir()
            (run / 'manifest.json').write_text(json.dumps(dict(pass_id='p1', plan=dict(defects=[
                dict(type='hot_wheel', axle=2, side='right', delta_c=20.0)]))), encoding='utf-8')
            alert = dict(pass_id='p1', cart_id='p1/cart0', timestamp=7.0,
                         defects=[dict(type='wheel_overheat', component='wheel', location='axle_2_right',
                                       confidence=0.8, evidence=['thermal_right'])])
            (fus / 'alert.json').write_text(json.dumps(alert), encoding='utf-8')
            r = evaluate_pass(run, fus, self.TYPES)
            self.assertEqual((len(r['tp']), len(r['fp']), len(r['fn'])), (1, 0, 0))
            (fus / 'alert.json').write_text(json.dumps(dict(alert, pass_id='p2')), encoding='utf-8')
            with self.assertRaises(ValueError):
                evaluate_pass(run, fus, self.TYPES)

    def test_every_decision_rule_type_is_scorable(self):
        self.assertEqual(sorted(self.TYPES.values()), sorted(r['type'] for r in DECISION['rules']))
