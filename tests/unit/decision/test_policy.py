"""decision/policy.py: the seat's occupants answer only valid decision documents, from the view alone."""
from __future__ import annotations

import unittest

from decision import OffPolicy, OperatorPolicy, RulePolicy, operator_dispatch, policy_for
from portal_core.inspection import VIEW_SCHEMA, validate_decision


def view(*, findings=1, missions_left=1, history=(), rejections=(), round_no=0, gaps=()):
    return dict(schema=VIEW_SCHEMA, inspection_id='insp_1', pass_id='pass_1', source='live', round=round_no,
                cart=dict(stopped_t=6.4, sealed_t=7.4, parked=True), perception=dict(through_t=7.4, caught_up=True),
                findings=[dict(id=f'f{i + 1}', type='bearing_overheat', component='bearing',
                               location=f'axle_{i + 1}_left', value=70.7, threshold=38.7, unit='C', defect_confidence=1.0,
                               measurement_confidence='not computed', association_confidence='not computed',
                               severity='unknown', evidence={}) for i in range(findings)],
                gaps=list(gaps), capabilities=dict(robot_enabled=True, payload='ptz',
                                                   waypoints=[{'id': 'wp_1'}, {'id': 'wp_2'}]),
                budget=dict(missions_max=1, missions_used=1 - missions_left, missions_left=missions_left,
                            decision_rounds_left=3),
                history=list(history), rejections=list(rejections))


class Rule(unittest.TestCase):
    def test_dispatches_every_waypoint_on_a_finding(self):
        d = RulePolicy().decide(view())
        validate_decision(d)
        self.assertEqual(d['action'], 'dispatch')
        self.assertEqual(d['request']['waypoints'], ['wp_1', 'wp_2'])
        self.assertEqual(d['request']['targets'], ['f1'])

    def test_a_sound_is_named_in_db_and_not_asked_for_a_thermal_confirmation(self):
        v = view()
        v['findings'][0].update(type='abnormal_sound', component='axle', value=80.2, threshold=65.2, unit='dB')
        d = RulePolicy().decide(v)
        validate_decision(d)
        self.assertIn('80.2 dB', d['rationale'])
        self.assertNotIn('second thermal reading', d['request']['question'])

    def test_unknown_sound_is_not_health(self):
        d = RulePolicy().decide(view(findings=0, gaps=[dict(kind='acoustic_missing', detail='x')]))
        self.assertIn('sound is unknown', d['conclusion']['summary'])

    def test_concludes_without_findings_and_names_gaps(self):
        d = RulePolicy().decide(view(findings=0, gaps=[dict(kind='stream_silent', detail='lidar_left silent')]))
        validate_decision(d)
        self.assertEqual(d['action'], 'conclude')
        self.assertIn('health cannot be stated', d['conclusion']['summary'])
        self.assertEqual(d['conclusion']['unresolved'], ['gap: lidar_left silent'])

    def test_concludes_after_its_mission(self):
        history = [dict(n=1, round=0, request={}, outcome=dict(state='finished', captures={'wp_1': ['rgb']}))]
        d = RulePolicy().decide(view(missions_left=0, history=history, round_no=1))
        validate_decision(d)
        self.assertEqual(d['action'], 'conclude')
        self.assertIn('wp_1: 1 image(s)', d['conclusion']['summary'])

    def test_concludes_when_its_request_was_just_refused(self):
        d = RulePolicy().decide(view(rejections=[dict(round=0, by='rule', reason='source is replay')], round_no=1))
        self.assertEqual(d['action'], 'conclude')
        self.assertIn('source is replay', d['conclusion']['summary'])


class Seats(unittest.TestCase):
    def test_trigger_picks_the_seat(self):
        self.assertIsInstance(policy_for('on_alert'), RulePolicy)
        self.assertIsInstance(policy_for('manual'), OperatorPolicy)
        self.assertIsInstance(policy_for('off'), OffPolicy)
        with self.assertRaises(ValueError):
            policy_for('sometimes')

    def test_operator_answers_later_and_off_never_dispatches(self):
        self.assertIsNone(OperatorPolicy().decide(view()))
        d = OffPolicy().decide(view())
        validate_decision(d)
        self.assertEqual(d['action'], 'conclude')

    def test_operator_button_is_a_valid_dispatch(self):
        d = operator_dispatch(view())
        validate_decision(d)
        self.assertEqual(d['request']['waypoints'], ['wp_1', 'wp_2'])
        self.assertEqual(operator_dispatch(view(), ['wp_2'])['request']['waypoints'], ['wp_2'])


if __name__ == '__main__':
    unittest.main()
