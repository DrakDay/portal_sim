"""fusion/decision.py: hotspots to an Alert in the contract format."""
from __future__ import annotations

import unittest

from fusion.decision import ALERT_KEYS, DEFECT_KEYS, decide, hotspot_score, validate_alert
from tests.fixtures.repository import CFG


FUSION = CFG.as_dict()['fusion']
DECISION, HOTSPOT = FUSION['decision'], FUSION['thermal']['hotspot']


def hotspot(i=0, part='bearing_1_left', t_stat=60.0, t_ref=26.0, streams=('thermal_left', 'lidar_left'), **kw):
    h = dict(id=i, side='left', centroid_cart_m=[0.1, 0.46, 0.11], bbox_cart_m=dict(min=[0, 0, 0], max=[1, 1, 1]),
             centroid_rel_m=[-0.26, 0.46, 0.11], n_voxels=80, t_peak_c=t_stat + 5, t_stat_c=t_stat, t_reference_c=t_ref,
             delta_c=t_stat - t_ref, part=part, part_distance_m=None if part is None else 0.0,
             part_candidates=[dict(name='wheel_1_left', distance_m=0.0, centre_distance_m=0.06)],
             evidence=dict(streams=list(streams), frame_seqs=[1, 2], t_first=1.0, t_last=2.5), state='candidate')
    h.update(kw)
    return h


MODALITIES = {'thermal_left': 'thermal', 'thermal_right': 'thermal', 'lidar_left': 'lidar', 'lidar_right': 'lidar'}


def run_decide(hotspots, **kw):
    return decide(hotspots, pass_id='pass_0001', timestamp=3.25, decision_cfg=kw.get('cfg', DECISION),
                  hotspot_cfg=HOTSPOT, modalities=MODALITIES)


class DecisionTests(unittest.TestCase):
    def test_clean_pass_emits_empty_defects_with_contract_keys(self):
        alert, side = run_decide([])
        self.assertEqual(tuple(sorted(alert)), tuple(sorted(ALERT_KEYS)))
        self.assertEqual(alert['defects'], [])
        self.assertEqual(alert['pass_id'], 'pass_0001')
        self.assertEqual(alert['cart_id'], DECISION['cart_id_format'].format(pass_id='pass_0001', index=0))
        self.assertEqual(alert['timestamp'], 3.25)
        validate_alert(alert)
        self.assertEqual(side['hotspots'], 0)

    def test_bearing_hotspot_becomes_bearing_overheat_on_axle_location(self):
        alert, side = run_decide([hotspot()])
        validate_alert(alert)
        (d,) = alert['defects']
        self.assertEqual(tuple(sorted(d)), tuple(sorted(DEFECT_KEYS)))
        self.assertEqual((d['type'], d['component'], d['location']), ('bearing_overheat', 'bearing', 'axle_1_left'))
        self.assertEqual(d['evidence'], ['lidar_left', 'thermal_left'])
        self.assertEqual(side['defects'][0]['part_candidates'], ['wheel_1_left'])
        self.assertIn('not a probability', side['score_definition'])

    def test_score_is_excess_over_effective_threshold_clipped(self):
        thr = min(HOTSPOT['abs_threshold_c'], 26.0 + HOTSPOT['apparent_rise_c'])
        full = DECISION['score']['full_excess_c']
        score, excess = hotspot_score(hotspot(t_stat=thr + full / 2), HOTSPOT, full)
        self.assertAlmostEqual(excess, full / 2)
        self.assertAlmostEqual(score, 0.5)
        self.assertEqual(hotspot_score(hotspot(t_stat=thr + 3 * full), HOTSPOT, full)[0], 1.0)
        self.assertEqual(hotspot_score(hotspot(t_stat=thr - 1.0), HOTSPOT, full)[0], 0.0)

    def test_abstains_without_part_rule_or_thermal_evidence(self):
        hs = [hotspot(0, part=None), hotspot(1, part='axle_1'), hotspot(2, part='body_1_left'),
              hotspot(3, part='wheel_2_right', streams=('lidar_right',))]
        alert, side = run_decide(hs)
        self.assertEqual(alert['defects'], [])
        self.assertEqual([a['reason'] for a in side['abstained']],
                         ['no part', 'part name', 'no rule for component', 'no thermal evidence'])

    def test_same_location_is_one_defect_with_best_score_and_union_evidence(self):
        hs = [hotspot(0, t_stat=45.0, streams=('thermal_left',)), hotspot(1, t_stat=70.0, streams=('lidar_left',
              'thermal_left')), hotspot(2, part='wheel_2_right', t_stat=50.0, streams=('thermal_right', 'lidar_right'))]
        alert, side = run_decide(hs)
        self.assertEqual([(d['type'], d['location']) for d in alert['defects']],
                         [('bearing_overheat', 'axle_1_left'), ('wheel_overheat', 'axle_2_right')])
        self.assertEqual(alert['defects'][0]['evidence'], ['lidar_left', 'thermal_left'])
        self.assertEqual(side['defects'][0]['hotspot_ids'], [0, 1])
        self.assertEqual(side['defects'][0]['t_stat_c'], 70.0)

    def test_min_score_filters(self):
        cfg = dict(DECISION, min_score=0.99)
        thr = min(HOTSPOT['abs_threshold_c'], 26.0 + HOTSPOT['apparent_rise_c'])
        alert, side = run_decide([hotspot(t_stat=thr + 0.1)], cfg=cfg)
        self.assertEqual(alert['defects'], [])
        self.assertEqual(side['abstained'][0]['reason'], 'score below min_score')
