"""decision/agent.py: a model's answer becomes a decision, and whatever goes wrong the rule answers."""
from __future__ import annotations

import json
import logging
import threading
import unittest

from decision.agent import FALLBACK, AgentPolicy
from portal_core.inspection import validate_decision
from tests.fixtures.inspection_view import view

GO = dict(action='dispatch', rationale='wp_1 sees it', waypoints=['wp_1'], targets=['f1'], question='hot?', completion='photo')
END = dict(action='conclude', rationale='done', summary='one hot bearing', open_points=['wheel@axle_2_right not covered'])


def seat(answer, timeout_s=5.0):
    """The agent's seat on a fake model: `answer` is its text, a dict to send as JSON, or an exception to raise."""
    def ask(_system, _prompt):
        if isinstance(answer, Exception):
            raise answer
        return answer if isinstance(answer, str) else json.dumps(answer)
    return AgentPolicy(ask, timeout_s=timeout_s)


class Answers(unittest.TestCase):
    def test_the_model_sees_the_whole_view(self):
        seen = []
        AgentPolicy(lambda system, prompt: seen.append(json.loads(prompt)) or json.dumps(GO), timeout_s=5.0).decide(view())
        self.assertEqual(seen, [view()])

    def test_a_dispatch_carries_the_models_choice(self):
        d = seat(GO).decide(view())
        validate_decision(d)
        self.assertEqual(d['request'], dict(waypoints=['wp_1'], targets=['f1'], question='hot?', completion='photo'))

    def test_a_conclusion_lists_findings_and_gaps_the_model_left_out(self):
        d = seat(END).decide(view(gaps=[dict(kind='stream_silent', detail='lidar_left silent')]))
        validate_decision(d)
        lines = d['conclusion']['unresolved']
        self.assertTrue(lines[0].startswith('f1 bearing_overheat at axle_1_left'))
        self.assertEqual(lines[1:], ['gap: lidar_left silent', 'wheel@axle_2_right not covered'])

    def test_a_conclusion_says_when_images_were_not_kept(self):
        for kept, said in ((False, True), (True, False)):
            history = [dict(n=1, round=0, request=dict(waypoints=['wp_1']), outcome=dict(captures={'wp_1': ['rgb']}, images_kept=kept))]
            lines = seat(END).decide(view(history=history, missions_left=0, round_no=1))['conclusion']['unresolved']
            self.assertEqual(any('not all kept' in line for line in lines), said)

    def test_a_conclusion_says_which_waypoints_brought_no_image(self):
        history = [dict(n=1, round=0, request=dict(waypoints=['wp_1', 'wp_2']), outcome=dict(captures={'wp_1': [], 'wp_2': ['rgb']}))]
        d = seat(END).decide(view(history=history, missions_left=0, round_no=1))
        self.assertIn('mission 1, wp_1: no image was obtained', d['conclusion']['unresolved'])
        self.assertNotIn('wp_2', ' '.join(d['conclusion']['unresolved']))


class Fallback(unittest.TestCase):
    def setUp(self):
        logging.disable(logging.WARNING)
        self.addCleanup(logging.disable, logging.NOTSET)

    def assert_rule_dispatches(self, decision, why):
        validate_decision(decision)
        self.assertTrue(decision['rationale'].startswith(FALLBACK), decision['rationale'])
        self.assertIn(why, decision['rationale'])
        self.assertEqual(decision['request']['waypoints'], ['wp_1', 'wp_2'])

    def test_the_rule_answers_for_a_failing_model(self):
        self.assert_rule_dispatches(seat(ConnectionError('no route')).decide(view()), 'no route')

    def test_the_rule_answers_for_a_model_that_hangs(self):
        release = threading.Event()
        self.addCleanup(release.set)
        hung = AgentPolicy(lambda *_: release.wait(30) and '', timeout_s=0.05)
        self.assert_rule_dispatches(hung.decide(view()), 'no answer within')

    def test_the_rule_answers_for_an_unusable_answer(self):
        for bad in ('I would send the robot.', '[]', 'null', {}, dict(GO, action='shoot'), dict(GO, extra=1), dict(GO, waypoints=[]),
                    dict(GO, waypoints='wp_1'), dict(GO, rationale=''), dict(END, open_points='none'),
                    dict(END, open_points=[1]), dict(END, summary=None)):
            with self.subTest(bad=bad):
                self.assert_rule_dispatches(seat(bad).decide(view()), 'AnswerError')

    def test_one_refusal_goes_back_to_the_agent_and_two_go_to_the_rule(self):
        refusals = [dict(round=i, by='agent', reason='unknown waypoint(s)') for i in range(3)]
        self.assertEqual(seat(GO).decide(view(rejections=refusals[:1], round_no=1))['request']['waypoints'], ['wp_1'])
        self.assert_rule_dispatches(seat(GO).decide(view(rejections=refusals[:2], round_no=2)), '2 requests were refused')
        last = seat(GO).decide(view(rejections=refusals, round_no=3))      # the third was the rule's own
        self.assertEqual(last['action'], 'conclude')


if __name__ == '__main__':
    unittest.main()
