"""tools/compare_seats.py: whole inspections per seat, and the counts that compare them."""
from __future__ import annotations

import json
import logging
import unittest

from backend.inspection_host import capabilities
from decision import AgentPolicy, RulePolicy
from tests.fixtures.repository import CFG
from tools.compare_seats import NO_IMAGE, SCENARIOS, covers_stand_in, run

CAPS = capabilities(CFG.robot)
BY_NAME = {s.name: s for s in SCENARIOS}


def play(policy, name):
    return run(policy, BY_NAME[name], CFG.inspection, CAPS)


def agent(ask=covers_stand_in):
    return AgentPolicy(ask, timeout_s=5.0)


class Scenarios(unittest.TestCase):
    def test_what_a_scenario_needs_matches_the_configured_coverage(self):
        seen = {w['id']: set(w['covers']['rgb']) | set(w['covers']['thermal']) for w in CAPS['waypoints']}
        for s in SCENARIOS:
            with self.subTest(s.name):
                self.assertLessEqual(s.needed | s.useful, set(seen))
                self.assertFalse(set(s.unseen) & set().union(*seen.values()))
                for _, component, location in s.faults if s.needed else ():
                    parts = {f'{c}@{location}' for c in (('bearing', 'wheel') if component == 'axle' else (component,))}
                    self.assertTrue(any(parts & seen[w] for w in s.needed))


class Counts(unittest.TestCase):
    def test_the_rule_misses_nothing_but_goes_everywhere(self):
        r = play(RulePolicy(), 'hot bearing, left')
        self.assertEqual((r.sent, r.missed, r.needless), (['wp_1', 'wp_2'], [], ['wp_2']))
        self.assertEqual(play(RulePolicy(), 'sound, right rear').unnamed, ['wheel@axle_2_right'])

    def test_an_agent_that_reads_the_coverage_passes_every_scenario(self):
        for s in SCENARIOS:
            with self.subTest(s.name):
                r = run(agent(), s, CFG.inspection, CAPS)
                self.assertEqual((r.missed, r.needless, r.unnamed, r.misstated, r.refused, r.fallbacks), ([], [], [], [], 0, 0))
                self.assertEqual(r.end_reason, 'the decision seat concluded')

    def test_a_summary_that_claims_images_nobody_took_is_counted(self):
        def claims(_system, prompt):
            if not json.loads(prompt)['history']:
                return covers_stand_in(_system, prompt)
            return json.dumps(dict(action='conclude', rationale='x', open_points=[],
                                   summary='The wp_1 re-inspection recorded thermal and rgb images.'))
        self.assertEqual(play(agent(claims), 'robot returns without images').misstated, ['no image came back'])
        self.assertEqual(play(agent(claims), 'hot bearing, left').misstated, [])
        self.assertEqual(play(RulePolicy(), 'robot returns without images').misstated, [])

    def test_the_ways_a_model_said_that_nothing_came_back_are_known(self):
        for said in ('wp_2 returned no captures (capture_failed)', 'wp_1 produced no captures', 'no images were obtained',
                     'The re-inspection at wp_1 failed to capture anything', 'The mission was refused by the simulator'):
            self.assertTrue(NO_IMAGE.search(said), said)
        self.assertFalse(NO_IMAGE.search('The re-inspection captured rgb and thermal images at wp_1 and wp_2.'))

    def test_an_agent_that_never_goes_is_counted_as_missing_the_fault(self):
        def lazy(*_):
            return json.dumps(dict(action='conclude', rationale='x', summary='x', open_points=[]))
        self.assertEqual(play(agent(lazy), 'hot bearing, left').missed, ['wp_1'])

    def test_an_agent_that_keeps_asking_for_what_it_cannot_have_still_ends_with_the_robot_sent(self):
        def stubborn(*_):
            return json.dumps(dict(action='dispatch', rationale='x', waypoints=['wp_9'], targets=[], question='x', completion='x'))
        logging.disable(logging.WARNING)
        self.addCleanup(logging.disable, logging.NOTSET)
        r = play(agent(stubborn), 'hot bearing, left')
        self.assertEqual((r.sent, r.refused), (['wp_1', 'wp_2'], 2))
        self.assertGreaterEqual(r.fallbacks, 1)


if __name__ == '__main__':
    unittest.main()
