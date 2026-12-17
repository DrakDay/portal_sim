"""M4 thin slice: hotspots -> Alert JSON (fusion/decision.py), online wiring, gateway relay and alert evaluation."""
from __future__ import annotations

import json
import sys
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from evaluation.alert_accuracy import evaluate_pass, expected_defects, match_pass, prf, summarise  # noqa: E402
from fusion.decision import ALERT_KEYS, DEFECT_KEYS, decide, hotspot_score, validate_alert  # noqa: E402
from portal_core.config import load_config  # noqa: E402

CFG = load_config(environ={})
FUSION = CFG.as_dict()['fusion']
DECISION, HOTSPOT = FUSION['decision'], FUSION['thermal']['hotspot']
MODALITIES = {'thermal_left': 'thermal', 'thermal_right': 'thermal', 'lidar_left': 'lidar', 'lidar_right': 'lidar'}


def hotspot(i=0, part='bearing_1_left', t_stat=60.0, t_ref=26.0, streams=('thermal_left', 'lidar_left'), **kw):
    h = dict(id=i, side='left', centroid_cart_m=[0.1, 0.46, 0.11], bbox_cart_m=dict(min=[0, 0, 0], max=[1, 1, 1]),
             centroid_rel_m=[-0.26, 0.46, 0.11], n_voxels=80, t_peak_c=t_stat + 5, t_stat_c=t_stat, t_reference_c=t_ref,
             delta_c=t_stat - t_ref, part=part, part_distance_m=None if part is None else 0.0,
             part_candidates=[dict(name='wheel_1_left', distance_m=0.0, centre_distance_m=0.06)],
             evidence=dict(streams=list(streams), frame_seqs=[1, 2], t_first=1.0, t_last=2.5), state='candidate')
    h.update(kw)
    return h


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

    def test_decision_reads_no_truth(self):
        text = (ROOT / 'fusion' / 'decision.py').read_text(encoding='utf-8')
        for needle in ('truth/', 'labels.json', 'portal_core.runs.truth', "['plan']", 'import evaluation'):
            self.assertNotIn(needle, text, needle)


class OnlineAlertTests(unittest.TestCase):
    def test_every_scan_result_carries_a_contract_alert(self):
        from fusion.online import OnlineLidarFusion
        from portal_core import LIDAR_DTYPE
        d = CFG.as_dict()
        portal_cfg = dict(cart=dict(width_y=d['portal']['cart']['width_y'], height=d['portal']['cart']['height']),
                          envelope=d['portal']['envelope'])
        manifest = dict(pass_id='pass_alert', streams={'lidar_left': dict(kind='lidar')},
                        devices={'lidar_left': dict(kind='lidar', native_channels=64,
                                                    emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 64).tolist(),
                                                    hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10,
                                                                  horizontal_resolution=512))},
                        calibration={'lidar_left': dict(sensor_to_portal=np.eye(4).tolist())})
        fusion = OnlineLidarFusion(manifest, d['sensors']['lidar'], d['fusion'], portal_cfg, None)
        self.addCleanup(fusion.close)
        pts = np.zeros(300, LIDAR_DTYPE)
        pts['x'], pts['y'], pts['z'] = np.linspace(-0.3, 0.3, 300), 0.4, 0.1
        pts['t'] = np.linspace(1.0, 1.05, 300)
        r = fusion.process(dict(stream='lidar_left', entry=dict(t_start=1.0, t_end=1.1), points=pts,
                                published_wall=time.time()))
        validate_alert(r['alert'])
        self.assertEqual((r['alert']['pass_id'], r['alert']['timestamp'], r['alert']['defects']), ('pass_alert', 1.1, []))
        self.assertIn('abstained', r['alert_diagnostics'])

    def test_gateway_relays_fusion_alert_unchanged(self):
        text = (ROOT / 'backend' / 'fusion_worker.py').read_text(encoding='utf-8')
        self.assertIn("alert=r.get('alert')", text)
        self.assertNotIn('alerts=[]', text)
        self.assertNotIn('decide(', text)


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


if __name__ == '__main__':
    unittest.main()
