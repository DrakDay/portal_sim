"""orchestration/inspection.py: one inspection from the window to the report, every path to exactly one end.

The three acceptance paths of AMIP §17 (and §8's second-dispatch check) are plain unit tests here, because the
state machine has no I/O: findings and no dispatch, findings and a dispatch, and a dispatch refused.
"""
from __future__ import annotations

import unittest
from types import SimpleNamespace

from decision.policy import RulePolicy, conclude, dispatch
from orchestration import ABORTED, ARCHIVED, AWAITING_DECISION, MISSION, Inspection
from portal_core.inspection import validate_report

ALERT = {'pass_id': 'pass_1', 'cart_id': 'pass_1_cart_0', 'timestamp': 7.4,
         'defects': [{'type': 'bearing_overheat', 'component': 'bearing', 'location': 'axle_1_left',
                      'confidence': 1.0, 'evidence': ['lidar_left', 'thermal_left']}]}
SIDECAR = {'defects': [{'type': 'bearing_overheat', 'location': 'axle_1_left', 'part': 'bearing_1_left',
                        't_stat_c': 70.7, 'excess_c': 32.0, 't_first': 3.1, 't_last': 5.2}],
           'abstained': []}
CAPS = {'robot_enabled': True, 'payload': 'ptz', 'waypoints': [{'id': 'wp_1'}, {'id': 'wp_2'}]}
FINISHED = {'finished': True, 'failure': None, 'outcomes': {'wp_1': 'captured', 'wp_2': 'captured'},
            'captures': {'wp_1': {'rgb': 'wp_1_rgb.png', 'thermal': 'wp_1_thermal.png'}}, 'saved': False}


def make(*, max_missions=1, max_calls=4, source='live', caps=CAPS):
    return Inspection(inspection_id='insp_1', pass_id='pass_1', source=source,
                      limits=SimpleNamespace(max_missions=max_missions, max_policy_calls=max_calls,
                                             max_thermal_missing_share=0.3),
                      capabilities=caps, started_wall=0.0)


def thermal(left=126, right=126, scans=126):
    """Fusion's thermal alignment: how many of `scans` had a frame of each camera."""
    return {s: dict(scans=scans, with_frame=n, newest_t=7.4 if n else None)
            for s, n in (('thermal_left', left), ('thermal_right', right))}


def acoustic(**left):
    out = {f'acoustic_{s}': dict(blocks=67, missing=0, newest_t=7.7, waiting=False, unmeasured=[],
                                 measured=[f'axle_1_{s}', f'axle_2_{s}']) for s in ('left', 'right')}
    out['acoustic_left'].update(left)
    return out


def to_decision(insp, alert=ALERT, sidecar=SIDECAR, thermal=thermal(), acoustic=acoustic()):
    insp.cart_stopped(6.4)
    insp.window_closed(7.4, {'scans_published': {'lidar_left': 70, 'lidar_right': 70}})
    return insp.perception(alert=alert, sidecar=sidecar, through_t=7.4, caught_up=True, thermal=thermal,
                           acoustic=acoustic)


def kinds(actions):
    return [a[0] for a in actions]


def drive(insp, policy, actions, mission_summary=FINISHED):
    """Run the inspection to its end with `policy` in the seat; every mission finishes with `mission_summary`."""
    for _ in range(20):
        asks = [a for a in actions if a[0] == 'ask']
        dispatches = [a for a in actions if a[0] == 'dispatch']
        if dispatches:
            actions = insp.mission_finished(mission_summary)
        elif asks:
            actions = insp.answer(policy.decide(asks[-1][1]), by=policy.name)
        else:
            return actions
    raise AssertionError('the inspection did not end')


class AcceptancePaths(unittest.TestCase):
    def test_no_finding_concludes_without_dispatch(self):
        insp = make()
        actions = drive(insp, RulePolicy(), to_decision(insp, alert=dict(ALERT, defects=[]),
                                                        sidecar={'defects': [], 'abstained': []}))
        self.assertEqual(kinds(actions)[-1], 'archive')
        self.assertEqual(insp.state, ARCHIVED)
        self.assertEqual(insp.missions, [])
        self.assertIn('no defect', insp.report['conclusion']['summary'])
        validate_report(insp.report)

    def test_finding_dispatches_once_then_concludes(self):
        insp = make()
        first = to_decision(insp)
        self.assertEqual(kinds(first), ['ask'])
        view = first[0][1]
        self.assertEqual(view['findings'][0]['value'], 70.7)
        self.assertEqual(view['findings'][0]['threshold'], 38.7)
        self.assertEqual(view['budget']['missions_left'], 1)
        decision = RulePolicy().decide(view)
        actions = insp.answer(decision, by='rule')
        self.assertEqual(kinds(actions), ['log', 'dispatch'])
        self.assertEqual(actions[1][1]['waypoints'], ['wp_1', 'wp_2'])
        self.assertEqual(insp.state, MISSION)
        actions = drive(insp, RulePolicy(), insp.mission_finished(FINISHED))
        self.assertEqual(insp.state, ARCHIVED)
        self.assertEqual(len(insp.missions), 1)
        self.assertEqual(insp.missions[0]['outcome']['state'], 'finished')
        self.assertEqual(insp.missions[0]['outcome']['captures'], {'wp_1': ['rgb', 'thermal']})
        self.assertIn('not processed by perception', insp.report['conclusion']['summary'])
        self.assertEqual(insp.report['findings']['initial'], insp.report['findings']['final'])

    def test_second_dispatch_is_refused_and_recorded(self):
        """AMIP §8: with the default budget a second dispatch is stopped, and the report says why."""
        insp = make()
        insp.answer(RulePolicy().decide(to_decision(insp)[0][1]), by='rule')
        view = insp.mission_finished(FINISHED)[0][1]
        self.assertEqual(view['budget']['missions_left'], 0)
        actions = insp.answer(dispatch('again', waypoints=['wp_1'], targets=['f1'], question='q', completion='c'),
                              by='agent')
        self.assertNotIn('dispatch', kinds(actions))
        self.assertIn('mission budget used (1 of 1)', insp.rejections[0]['reason'])
        self.assertEqual(kinds(actions), ['log', 'ask'])
        self.assertEqual(actions[1][1]['rejections'][0]['by'], 'agent')

    def test_robot_unavailable_concludes_with_the_reason(self):
        """AMIP §17 path three: a missing capability ends in a conclusion that names what is unresolved."""
        insp = make(caps=dict(CAPS, robot_enabled=False))
        drive(insp, RulePolicy(), to_decision(insp))
        self.assertEqual(insp.missions, [])
        self.assertIn('robot is not enabled', insp.report['conclusion']['unresolved'][0])


class Checks(unittest.TestCase):
    def test_malformed_answer_is_refused_with_the_reason_and_asked_again(self):
        insp = make()
        to_decision(insp)
        actions = insp.answer({'action': 'dispatch', 'rationale': 'go'}, by='agent')
        self.assertEqual(kinds(actions), ['log', 'ask'])
        self.assertIn('malformed decision', insp.rejections[0]['reason'])

    def test_unknown_waypoint_is_refused(self):
        insp = make()
        to_decision(insp)
        insp.answer(dispatch('x', waypoints=['wp_9'], targets=[], question='q', completion='c'), by='agent')
        self.assertIn("unknown waypoint(s) ['wp_9']", insp.rejections[0]['reason'])

    def test_a_target_that_is_no_finding_and_a_repeated_waypoint_are_refused(self):
        for request, reason in ((dict(waypoints=['wp_1'], targets=['f9']), "unknown target(s) ['f9']"),
                                (dict(waypoints=['wp_1', 'wp_1'], targets=[]), 'requested twice')):
            insp = make()
            to_decision(insp)
            insp.answer(dispatch('x', **request, question='q', completion='c'), by='agent')
            self.assertIn(reason, insp.rejections[0]['reason'])
            self.assertEqual(insp.missions, [])

    def test_the_seat_is_told_when_the_images_were_not_kept(self):
        for kept in (False, True):
            insp = make()
            to_decision(insp)
            insp.answer(dispatch('x', waypoints=['wp_1'], targets=[], question='q', completion='c'), by='agent')
            view = insp.mission_finished(dict(finished=True, outcomes={'wp_1': 'captured'},
                                              captures={'wp_1': {'rgb': {'path': 'a.png'} if kept else {}}}))[0][1]
            self.assertEqual('not kept' in view['history'][0]['outcome']['perception'], not kept)
            self.assertNotIn('images', view['history'][0], 'the seat gets no file paths')
            self.assertEqual(insp.missions[0]['images'], {'wp_1': {'rgb': 'a.png'} if kept else {}})

    def test_a_camera_that_reports_an_error_took_no_image(self):
        insp = make()
        to_decision(insp)
        insp.answer(dispatch('x', waypoints=['wp_1'], targets=[], question='q', completion='c'), by='agent')
        view = insp.mission_finished(dict(finished=True, outcomes={'wp_1': 'captured'}, captures={'wp_1': {
            'rgb': {'path': 'a.png'}, 'thermal': {'error': 'no data'}}}))[0][1]
        self.assertEqual(view['history'][0]['outcome']['captures'], {'wp_1': ['rgb']})

    def test_a_capture_without_an_image_is_not_called_captured(self):
        insp = make()
        to_decision(insp)
        insp.answer(dispatch('x', waypoints=['wp_1', 'wp_2'], targets=[], question='q', completion='c'), by='agent')
        view = insp.mission_finished(dict(finished=True, outcomes={'wp_1': 'captured', 'wp_2': 'timeout'},
                                          captures={'wp_1': {'error': 'lens blocked'}}))[0][1]
        outcome = view['history'][0]['outcome']
        self.assertEqual(outcome['waypoints'], {'wp_1': 'capture_failed', 'wp_2': 'timeout'})
        self.assertEqual(outcome['perception'], 'no image was obtained')

    def test_replay_never_dispatches(self):
        insp = make(source='replay')
        drive(insp, RulePolicy(), to_decision(insp))
        self.assertEqual(insp.missions, [])
        self.assertIn('source is replay', insp.rejections[0]['reason'])
        self.assertEqual(insp.state, ARCHIVED)

    def test_cart_not_parked_refuses_dispatch(self):
        insp = make()
        insp.window_closed(7.4, None)
        insp.perception(alert=ALERT, sidecar=SIDECAR, through_t=7.4, caught_up=True)
        insp.answer(dispatch('x', waypoints=['wp_1'], targets=[], question='q', completion='c'), by='agent')
        self.assertIn('not been reported parked', insp.rejections[0]['reason'])

    def test_rounds_are_bounded_so_an_insistent_seat_still_ends(self):
        insp = make(max_calls=3)
        actions = to_decision(insp)
        for _ in range(5):
            if insp.state != AWAITING_DECISION:
                break
            actions = insp.answer({'action': 'nonsense'}, by='agent')
        self.assertEqual(insp.state, ARCHIVED)
        self.assertIn('decision rounds exhausted (3)', insp.report['end_reason'])
        self.assertEqual(len(insp.rejections), 3)

    def test_timeout_and_abort_end_the_inspection(self):
        insp = make()
        to_decision(insp)
        self.assertEqual(kinds(insp.decision_timed_out()), ['archive'])
        self.assertIn('did not answer in time', insp.report['end_reason'])
        other = make()
        other.window_closed(7.4, None)
        self.assertEqual(kinds(other.abort('the pass was reset')), ['archive'])
        self.assertEqual(other.state, ABORTED)
        self.assertEqual(other.abort('again'), [])

    def test_simulator_refusal_goes_back_to_the_seat(self):
        insp = make(max_missions=2)
        insp.answer(RulePolicy().decide(to_decision(insp)[0][1]), by='rule')
        actions = insp.mission_refused('a mission is already running')
        self.assertEqual(kinds(actions), ['ask'])
        self.assertEqual(actions[0][1]['history'][0]['outcome']['state'], 'refused_by_simulator')

    def test_late_answer_is_logged_not_applied(self):
        insp = make()
        to_decision(insp)
        insp.answer(conclude('done', 'fine', []), by='rule')
        actions = insp.answer(conclude('again', 'fine', []), by='operator')
        self.assertEqual(kinds(actions), ['log'])
        self.assertEqual(actions[0][1]['kind'], 'late_answer')

    def test_missing_perception_is_a_gap_not_health(self):
        insp = make()
        insp.cart_stopped(6.4)
        insp.window_closed(7.4, {'scans_published': {'lidar_left': 0, 'lidar_right': 70}})
        view = insp.perception(alert=None, sidecar=None, through_t=5.0, caught_up=False)[0][1]
        kinds_ = {g['kind'] for g in view['gaps']}
        self.assertEqual(kinds_, {'perception_incomplete', 'no_perception_output', 'stream_silent'})
        drive(insp, RulePolicy(), [('ask', view)])
        self.assertIn('health cannot be stated', insp.report['conclusion']['summary'])


class Sound(unittest.TestCase):
    CLEAN = dict(alert=dict(ALERT, defects=[]), sidecar={'defects': [], 'abstained': []})

    def test_a_sound_finding_is_stated_in_db(self):
        where = dict(type='abnormal_sound', location='axle_1_left')
        alert = dict(ALERT, defects=[dict(where, component='axle', confidence=1.0, evidence=['acoustic_left'])])
        sidecar = dict(defects=[dict(where, level_db=80.21, excess_db=15.0)], abstained=[])
        (finding,) = to_decision(make(), alert=alert, sidecar=sidecar)[0][1]['findings']
        self.assertEqual((finding['value'], finding['threshold'], finding['unit']), (80.21, 65.21, 'dB'))

    def test_an_axle_end_nobody_listened_to_is_unknown_not_healthy(self):
        for lost in (acoustic(unmeasured=['axle_1_left'], missing=20), acoustic(waiting=True), None):
            insp = make()
            drive(insp, RulePolicy(), to_decision(insp, **self.CLEAN, acoustic=lost))
            self.assertIn('sound is unknown', insp.report['conclusion']['summary'])
        insp = make()
        drive(insp, RulePolicy(), to_decision(insp, **self.CLEAN))
        self.assertEqual(insp.report['conclusion']['unresolved'], [])


class MissingThermal(unittest.TestCase):
    """No temperature measured must read as unknown, never as nothing found (AMIP §17, a late thermal image)."""

    CLEAN = dict(alert=dict(ALERT, defects=[]), sidecar={'defects': [], 'abstained': []})

    def gaps(self, **kw):
        return to_decision(make(), **self.CLEAN, **kw)[0][1]['gaps']

    def test_a_lost_camera_makes_the_conclusion_unknown_not_healthy(self):
        insp = make()
        drive(insp, RulePolicy(), to_decision(insp, **self.CLEAN, thermal=thermal(left=0)))
        conclusion = insp.report['conclusion']
        self.assertIn('temperature is unknown', conclusion['summary'])
        self.assertIn('126 of 126 scans', conclusion['unresolved'][0])
        self.assertIn('thermal_left', conclusion['unresolved'][0])

    def test_only_a_share_above_the_limit_is_a_gap(self):
        self.assertEqual(self.gaps(thermal=thermal(left=70, scans=100)), [])
        self.assertEqual([g['kind'] for g in self.gaps(thermal=thermal(left=69, scans=100))], ['thermal_missing'])

    def test_no_thermal_at_all_and_no_scan_mapped_are_gaps(self):
        self.assertEqual([g['kind'] for g in self.gaps(thermal=None)], ['thermal_missing'])
        self.assertEqual(len(self.gaps(thermal=thermal(0, 0, scans=0))), 2)

    def test_a_seat_that_never_answers_still_leaves_the_gap_in_the_report(self):
        insp = make()
        to_decision(insp, **self.CLEAN, thermal=thermal(left=0))
        insp.decision_timed_out()
        self.assertIn('thermal_left', insp.report['conclusion']['unresolved'][0])


if __name__ == '__main__':
    unittest.main()
