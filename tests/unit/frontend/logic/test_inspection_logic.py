"""frontend/logic timeline, findings, labels, series and subscriptions under Node: what the pages say about an inspection."""
from __future__ import annotations

import json
import re
import unittest

from tests.fixtures.node import run_node
from tests.fixtures.repository import CFG, ROOT

LOGIC = ROOT / 'frontend' / 'logic'

# The steps a dispatch to two points reports, as the gateway relays them.
PHASES = [dict(t=8.0, phase='undock', waypoint=None), dict(t=9.0, phase='transit', waypoint='wp_1'),
          dict(t=11.0, phase='settle', waypoint='wp_1'), dict(t=12.0, phase='capture', waypoint='wp_1'),
          dict(t=13.0, phase='transit', waypoint='wp_2'), dict(t=18.0, phase='settle', waypoint='wp_2'),
          dict(t=20.0, phase='return', waypoint=None), dict(t=24.0, phase='dock', waypoint=None), dict(t=26.0, phase=None, waypoint=None)]


def js(module: str, body: str, *args):
    return run_node(f'const M = require(process.argv[1]);\nconst [A, B] = process.argv.slice(2).map(x => JSON.parse(x));\n{body}',
                    str(LOGIC / module), *(json.dumps(a) for a in args))


class TimelineSteps(unittest.TestCase):
    def test_a_dispatch_becomes_one_step_per_walk_and_photograph(self):
        steps = js('timeline.js', 'console.log(JSON.stringify(M.steps(A, 30)));', PHASES)
        self.assertEqual([(s['kind'], s['waypoint'], s['t0'], s['t1']) for s in steps],
                         [('pass', None, 0, 8.0), ('walk', 'wp_1', 8.0, 11.0), ('shoot', 'wp_1', 11.0, 13.0),
                          ('walk', 'wp_2', 13.0, 18.0), ('shoot', 'wp_2', 18.0, 20.0), ('home', None, 20.0, 26.0)])

    def test_a_photograph_is_taken_when_the_robot_leaves_the_point(self):
        got = js('timeline.js', 'console.log(JSON.stringify([M.photos(A, 30), M.photos(A.slice(0, 4), 12.5)]));', PHASES)
        self.assertEqual(got[0], [dict(t=13.0, waypoint='wp_1'), dict(t=20.0, waypoint='wp_2')])
        self.assertEqual(got[1], [], 'the robot is still at the point')

    def test_the_step_that_is_going_on_has_no_end_yet(self):
        """Live, the last time known is now. Read as an end, it made the page say the robot was home while it stood at a point."""
        body = """
const now = 12.5, sofar = A.slice(0, 4), say = p => M.sentence({ phases: p, order: ['wp_1'], t: p[p.length - 1].t, end: p[p.length - 1].t, state: 'mission' });
console.log(JSON.stringify([M.at(M.steps(sofar, now), now).kind, say(sofar), say(A.slice(0, 2)), say(A)]));"""
        self.assertEqual(js('timeline.js', body, PHASES), ['shoot', 'Photographing at point 1', 'Robot walking to point 1', 'Robot back at the dock'])

    def test_the_sentence_says_what_is_going_on(self):
        body = """
const order = ['wp_1', 'wp_2'];
const say = (t, o = {}) => M.sentence({ phases: A, order, t, end: 30, state: 'running', cartStoppedT: 7, ...o });
console.log(JSON.stringify([say(null), say(3), say(7.5), say(10), say(12), say(22), say(28), say(3, { phases: [], end: 3 })]));"""
        self.assertEqual(js('timeline.js', body, PHASES),
                         ['Waiting for the cart', 'Cart passing', 'Cart parked', 'Robot walking to point 1', 'Photographing at point 1', 'Robot returning',
                          'Robot back at the dock', 'Pass finished'])

    def test_nothing_reported_is_nothing_drawn(self):
        self.assertEqual(js('timeline.js', 'console.log(JSON.stringify([M.steps([], 0), M.steps(null, 5)]));'),
                         [[], [dict(t0=0, t1=5, kind='pass', waypoint=None)]])


class FindingShape(unittest.TestCase):
    ALERT = dict(alert=dict(defects=[
        dict(type='bearing_overheat', component='bearing', location='axle_1_left', confidence=0.9, evidence=['thermal_left']),
        dict(type='abnormal_sound', component='unknown', location='axle_2_right', confidence=1.0, evidence=['acoustic_right'])]),
        alert_diagnostics=dict(defects=[
            dict(type='abnormal_sound', location='axle_2_right', level_db=77.5, excess_db=15.0, n_blocks=12,
                 part_candidates=['bearing_2_right', 'wheel_2_right']),
            dict(type='bearing_overheat', location='axle_1_left', t_stat_c=70.5, excess_c=32.0, delta_c=44.0, n_voxels=74,
                 part='bearing_1_left', t_first=1.9, t_last=6.7)]))

    def test_the_running_alert_and_the_report_have_one_shape(self):
        report = dict(id='f1', type='bearing_overheat', component='bearing', location='axle_1_left', value=70.5, unit='C',
                      threshold=38.5, defect_confidence=0.9, evidence=dict(streams=['thermal_left'], part='bearing_1_left',
                                                                           t_first=1.9, t_last=6.7))
        live, archived = js('findings.js', 'console.log(JSON.stringify([M.fromFusion(A), M.fromReport(B)]));', self.ALERT, report)
        self.assertEqual(dict(live[0], note=None), archived)
        self.assertEqual((live[0]['value'], live[0]['threshold'], live[0]['note']), (70.5, 38.5, dict(rise=44.0, voxels=74)))
        self.assertEqual((live[1]['value'], live[1]['threshold'], live[1]['unit']), (77.5, 62.5, 'dB'))

    def test_a_missing_value_stays_missing(self):
        bare = dict(alert=self.ALERT['alert'])
        out = js('findings.js', 'console.log(JSON.stringify([M.fromFusion(A), M.fromFusion(null)]));', bare)
        self.assertEqual([(f['value'], f['threshold']) for f in out[0]], [(None, None), (None, None)])
        self.assertEqual(out[1], [])

    def test_an_axle_end_that_was_not_heard_is_listed_without_a_level(self):
        fusion = dict(acoustic_levels=[dict(name='axle_2_right', level_db=77.5)],
                      acoustic_coverage=dict(acoustic_left=dict(unmeasured=['axle_1_left']), acoustic_right=dict(unmeasured=[])))
        self.assertEqual(js('findings.js', 'console.log(JSON.stringify(M.axleEnds(A)));', fusion),
                         [dict(name='axle_1_left', level=None), dict(name='axle_2_right', level=77.5)])


class LabelNames(unittest.TestCase):
    def test_every_defect_type_has_a_name(self):
        names = js('labels.js', 'console.log(JSON.stringify(M.DEFECT_LABEL));')
        self.assertLessEqual({rule.type for rule in CFG.fusion.decision.rules}, set(names))

    def test_places_and_parts_and_unknown_identifiers(self):
        body = """console.log(JSON.stringify([M.locationLabel('axle_2_right'), M.partLabel('bearing_1_left'), M.partLabel(null),
  M.locationLabel('roof'), M.instrumentLabel({ type: 'rgb', mount: 'beam_underside' }), M.instrumentLabel({ type: 'lidar', side: 'left' }),
  M.instrumentLabel({ type: 'radar', side: 'right' }), M.limitLabel('something new')]));"""
        self.assertEqual(js('labels.js', body), ['Axle 2 right', 'Axle 1 left bearing', 'No matching part', 'roof', 'Top camera',
                                                'Left LiDAR', 'Right radar', 'something new'])

    def test_the_limits_of_a_report_are_translated(self):
        """The report states its limits in English (orchestration/inspection.py). One reworded there fails here."""
        from orchestration.inspection import LIMITATIONS
        out = js('labels.js', 'console.log(JSON.stringify(A.map(M.limitLabel)));', list(LIMITATIONS))
        self.assertTrue(all(short != full for short, full in zip(out, LIMITATIONS)), out)


    def test_every_reason_an_inspection_ends_for_is_translated(self):
        """Reasons are written where an inspection ends. A new or reworded one fails here until the viewer has a name for it."""
        sources = [(ROOT / p).read_text(encoding='utf-8') for p in ('orchestration/inspection.py', 'backend/inspection_host.py')]
        found = re.findall(r"(?:_archive\(\w+, |\.abort\()f?(['\"])(.+?)\1", '\n'.join(sources))
        reasons = [text.replace('{', '').replace('}', '') for _, text in found]
        self.assertGreaterEqual(len(reasons), 6)
        out = js('labels.js', 'console.log(JSON.stringify(A.map(M.endReasonLabel)));', reasons)
        self.assertEqual([r for r, zh in zip(reasons, out) if r == zh], [])


class ChartSeries(unittest.TestCase):
    def test_a_replay_that_jumps_back_replaces_and_does_not_repeat(self):
        body = """
const s = M.create();
for (const [t, v] of [[1, 10], [2, 20], [3, 30], [2, 21], [1.5, 15], [NaN, 1], [4, null]]) M.push(s, 'x', t, v);
console.log(JSON.stringify([s.x, M.at(s.x, 0.5), M.at(s.x, 2.9), M.at(s.x, 9), M.at(undefined, 1)]));"""
        self.assertEqual(js('series.js', body), [[[1, 10], [1.5, 15], [2, 21], [3, 30]], None, 21, 30, None])

    def test_a_line_is_broken_where_data_is_missing(self):
        path = js('series.js', """console.log(JSON.stringify(M.path([[0, 1], [1, 1], [2, 1], [3, 1], [20, 1], [21, 1]], x => x, y => y, 20.5)));""")
        self.assertEqual(path, 'M0.0 1.0L1.0 1.0L2.0 1.0L3.0 1.0M20.0 1.0')


class PageSubscriptions(unittest.TestCase):
    BASE = dict(lidarIds=['lidar_left'], rgbIds=['rgb_top', 'rgb_left'], thermalIds=['thermal_right', 'thermal_left'], main='sim')

    def ask(self, **o):
        return js('subscriptions.js', 'console.log(JSON.stringify(M.forPage(A)));', dict(self.BASE, **o))

    def test_each_page_asks_for_what_it_shows(self):
        thermal = ['thermal_left', 'thermal_right']
        rgb = ['rgb_left', 'rgb_top']
        for page, want in dict(
                live=dict(presentation=True, scans=False, rgb_streams=rgb, thermal_streams=thermal, robot=True),
                robot=dict(presentation=True, scans=False, rgb_streams=[], thermal_streams=thermal, robot=True),
                fusion=dict(presentation=False, scans=False, rgb_streams=[], thermal_streams=thermal, robot=False),
                sensors=dict(presentation=False, scans=True, rgb_streams=rgb, thermal_streams=thermal, robot=False),
                perf=dict(presentation=False, scans=False, rgb_streams=[], thermal_streams=[], robot=False)).items():
            with self.subTest(page=page):
                self.assertEqual(self.ask(page=page), want)

    def test_a_layer_that_needs_a_stream_asks_for_it(self):
        self.assertTrue(self.ask(page='live', main='lidar_left')['scans'])
        self.assertTrue(self.ask(page='fusion', scanLayer=True)['scans'])
        self.assertEqual(self.ask(page='fusion', rgbPlanes=['rgb_top'])['rgb_streams'], ['rgb_top'])

    def test_the_gateway_accepts_every_subscription(self):
        from backend.subscriptions import SUBSCRIPTION_KEYS
        self.assertEqual(set(self.ask(page='live')), set(SUBSCRIPTION_KEYS))


if __name__ == '__main__':
    unittest.main()
