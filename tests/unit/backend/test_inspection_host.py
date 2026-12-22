"""backend/inspection_host.py: the simulator's lifecycle and fusion's results drive one inspection to its report.

No Isaac Sim, no simulator: statuses and fused results are fed in by hand, the robot command is a recorder, and
the clock is a variable, so the waits (perception catching up, the seat answering) are tested without sleeping.
"""
from __future__ import annotations

import json
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

from backend.app import Gateway
from backend.inspection_host import InspectionHost, capabilities
from decision import AgentPolicy, policy_for
from tests.fixtures.live_session import FakeSource, PRESETS, instruments, wait_until
from tests.fixtures.repository import CFG

LIMITS = SimpleNamespace(max_missions=1, max_policy_calls=4, perception_catchup_timeout_s=30.0,
                         decision_timeout_s=60.0, max_thermal_missing_share=0.3)
ALERT = {'pass_id': 'pass_7', 'cart_id': 'pass_7_cart_0', 'timestamp': 7.0,
         'defects': [{'type': 'bearing_overheat', 'component': 'bearing', 'location': 'axle_1_left',
                      'confidence': 1.0, 'evidence': ['lidar_left', 'thermal_left']}]}
SIDECAR = {'defects': [{'type': 'bearing_overheat', 'location': 'axle_1_left', 't_stat_c': 70.7, 'excess_c': 32.0}],
           'abstained': []}
HOME = {'finished': True, 'failure': None, 'outcomes': {'wp_1': 'captured', 'wp_2': 'captured'},
        'captures': {'wp_1': {'rgb': 'a.png'}}, 'saved': False}


def lifecycle(**kw):
    lc = dict(pass_id='pass_7', epoch=1, cart_stopped_t=None, window_closed_t=None, coverage=None,
              missions_finished=0, last_mission=None)
    lc.update(kw)
    return dict(lifecycle=lc, saving=False)


def thermal(with_frame=126, waiting=0):
    return {s: dict(scans=126, with_frame=with_frame, waiting=waiting, newest_t=7.0) for s in ('thermal_left', 'thermal_right')}


def acoustic(waiting=False):
    return {f'acoustic_{s}': dict(blocks=67, missing=0, newest_t=7.0, waiting=waiting, unmeasured=[],
                                  measured=[f'axle_1_{s}', f'axle_2_{s}']) for s in ('left', 'right')}


def result(stream, t_end, alert=ALERT, thermal=thermal(), acoustic=acoustic(), **extra):
    return dict(stream=stream, t_end=t_end, alert=alert, alert_diagnostics=SIDECAR if alert else None,
                thermal_alignment=thermal, acoustic_coverage=acoustic, **extra)


class Harness:
    def __init__(self, trigger='on_alert', source='live', control_ok=True):
        self.now = 0.0
        self.sent, self.events = [], []
        self.dir = Path(tempfile.mkdtemp(prefix='insp_test_'))
        reply = dict(ok=control_ok, cmd='mission', **({} if control_ok else dict(error='a mission is already running')))
        self.host = InspectionHost(
            limits=LIMITS, policy=policy_for(trigger), capabilities=capabilities(CFG.robot), output_root=self.dir,
            control=lambda cmd, args, rid: self.sent.append((cmd, args)) or reply,
            publish=lambda kind, payload: self.events.append((kind, payload)),
            lidar_streams=lambda: {'lidar_left': 0.1, 'lidar_right': 0.1}, source=source, clock=lambda: self.now)

    def seal_and_fuse(self, alert=ALERT):
        self.host.on_status(lifecycle(cart_stopped_t=6.4))
        self.host.on_fusion(result('lidar_left', 6.9, alert))
        self.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.0,
                                      coverage={'scans_published': {'lidar_left': 70, 'lidar_right': 70}}))
        self.host.on_fusion(result('lidar_left', 7.1, alert))
        self.host.on_fusion(result('lidar_right', 7.1, alert))

    def report(self):
        path = self.dir / self.host.current.inspection_id / 'report.json'
        wait_until(path.exists, timeout=5.0)
        return json.loads(path.read_text(encoding='utf-8'))

    def log(self):
        path = self.dir / self.host.current.inspection_id / 'decisions.jsonl'
        return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]


class Flow(unittest.TestCase):
    def test_a_finding_sends_the_robot_once_after_the_window_and_archives_on_return(self):
        h = Harness()
        h.host.on_status(lifecycle())
        h.host.on_fusion(result('lidar_left', 3.0))
        self.assertEqual(h.sent, [], 'nothing is decided while the cart is still inside its window')
        h.seal_and_fuse()
        wait_until(lambda: h.sent, timeout=5.0)
        self.assertEqual(h.sent, [('mission', {'save': False, 'waypoints': ['wp_1', 'wp_2']})])
        h.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.0, missions_finished=1, last_mission=HOME))
        report = h.report()
        self.assertEqual(report['state'], 'archived')
        self.assertEqual(report['findings']['initial'][0]['value'], 70.7)
        self.assertEqual(report['missions'][0]['outcome']['state'], 'finished')
        self.assertEqual([e['kind'] for e in h.log()], ['opened', 'view', 'round', 'view', 'round'])
        self.assertEqual(len(h.sent), 1)

    def test_an_agent_in_the_seat_sends_the_robot_only_where_it_asked_and_its_answers_are_on_record(self):
        answers = [dict(action='dispatch', rationale='wp_1 covers the left bearing', waypoints=['wp_1'], targets=['f1'],
                        question='hot?', completion='photo'),
                   dict(action='conclude', rationale='photographed', summary='one hot bearing', open_points=[])]
        h = Harness()
        h.host.policy = AgentPolicy(lambda *_: json.dumps(answers.pop(0)), timeout_s=5.0)
        h.host.on_status(lifecycle())
        h.seal_and_fuse()
        wait_until(lambda: h.sent, timeout=5.0)
        self.assertEqual(h.sent, [('mission', {'save': False, 'waypoints': ['wp_1']})])
        h.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.0, missions_finished=1, last_mission=HOME))
        report = h.report()
        self.assertEqual([r['by'] for r in report['rounds']], ['agent', 'agent'])
        self.assertEqual(report['conclusion']['summary'], 'one hot bearing')
        self.assertIn('f1 bearing_overheat', report['conclusion']['unresolved'][0])

    def test_the_judgement_waits_for_sound_that_is_still_on_its_way(self):
        h = Harness()
        h.host.on_status(lifecycle(cart_stopped_t=6.4))
        h.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.0))
        for side in ('left', 'right'):
            h.host.on_fusion(result(f'lidar_{side}', 7.0, alert=None, acoustic=acoustic(waiting=True)))
        self.assertEqual(h.host.current.state, 'awaiting_perception')
        h.host.on_fusion(result('lidar_right', 7.0))                    # the same scan again, its sound complete
        wait_until(lambda: h.sent, timeout=5.0)
        self.assertEqual(len(h.sent), 1)

    def test_the_judgement_rests_on_results_up_to_the_seal_only(self):
        h = Harness()
        h.host.on_status(lifecycle(cart_stopped_t=6.4))
        h.host.on_fusion(result('lidar_left', 6.9, alert=None))
        h.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.0))
        h.host.on_fusion(result('lidar_left', 7.2))          # after the seal: an alert raised later
        h.host.on_fusion(result('lidar_right', 7.2))
        report = h.report()
        self.assertEqual(report['findings']['initial'], [])
        self.assertEqual(report['times']['perception_through_t'], 6.9)

    def test_the_scan_in_flight_at_the_seal_is_not_waited_for(self):
        """Sealed at 7.77 s with 10 Hz LiDARs: 7.7 s is the last scan that can arrive (measured 2026-12-21)."""
        h = Harness()
        h.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.77))
        h.host.on_fusion(result('lidar_left', 7.7))
        self.assertEqual(h.host.current.state, 'awaiting_perception')
        h.host.on_fusion(result('lidar_right', 7.7))
        self.assertTrue(h.host.current.caught_up)

    def test_perception_that_never_catches_up_is_a_gap(self):
        h = Harness()
        h.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.0))
        h.host.on_fusion(result('lidar_left', 5.0, alert=None))
        h.now = 31.0
        h.host.tick()
        report = h.report()
        self.assertIn('perception_incomplete', {g['kind'] for g in report['findings']['gaps']})
        self.assertIn('health cannot be stated', report['conclusion']['summary'])

    def late(self):
        """Both LiDARs are through the window, but its thermal frames have not arrived."""
        h = Harness(trigger='off')
        h.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.0))
        for stream in ('lidar_left', 'lidar_right'):
            h.host.on_fusion(result(stream, 7.2, alert=dict(ALERT, defects=[]), evidence_t=6.4,
                                    thermal=thermal(with_frame=0, waiting=126)))
        self.assertEqual(h.host.current.state, 'awaiting_perception')
        return h

    def test_thermal_arriving_after_the_stop_is_in_time_for_the_judgement(self):
        """AMIP §17: captured inside the window, delivered after it. The same scan's result comes again."""
        h = self.late()
        h.host.on_fusion(result('lidar_right', 7.2, evidence_t=6.4))
        report = h.report()
        self.assertEqual([f['location'] for f in report['findings']['initial']], ['axle_1_left'])
        self.assertEqual(report['findings']['gaps'], [])
        self.assertEqual(report['times']['perception_through_t'], 7.0)

    def test_thermal_that_never_arrives_ends_the_wait_as_a_gap(self):
        h = self.late()
        h.now = 31.0
        h.host.tick()
        gaps = h.report()['findings']['gaps']
        self.assertEqual({g['kind'] for g in gaps}, {'thermal_missing'})
        self.assertIn('126 of them still waiting', gaps[0]['detail'])

    def test_missing_thermal_reaches_the_report(self):
        h = Harness()
        h.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.0))
        for stream in ('lidar_left', 'lidar_right'):
            h.host.on_fusion(result(stream, 7.0, alert=dict(ALERT, defects=[]), thermal=thermal(with_frame=0)))
        report = h.report()
        self.assertEqual({g['kind'] for g in report['findings']['gaps']}, {'thermal_missing'})
        self.assertIn('temperature is unknown', report['conclusion']['summary'])

    def test_a_reset_mid_inspection_aborts_it_with_the_reason(self):
        h = Harness()
        h.host.on_status(lifecycle())
        h.host.on_status(dict(lifecycle=None, saving=False))
        self.assertEqual(h.report()['state'], 'aborted')

    def test_simulator_refusal_reaches_the_seat_and_the_report(self):
        h = Harness(control_ok=False)
        h.seal_and_fuse()
        report = h.report()
        self.assertEqual(report['missions'][0]['outcome']['state'], 'refused_by_simulator')
        self.assertIn('a mission is already running', report['missions'][0]['outcome']['failure'])


class ReviewFindings(unittest.TestCase):
    """Defects the Codex review of 2026-12-21 pointed at, each pinned."""

    def test_a_seal_on_a_scan_boundary_waits_for_that_boundarys_scan(self):
        h = Harness()
        h.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.7))
        h.host.on_fusion(result('lidar_left', 7.6))
        h.host.on_fusion(result('lidar_right', 7.6))
        self.assertEqual(h.host.current.state, 'awaiting_perception', '7.6 s is one scan short of a 7.7 s seal')
        h.host.on_fusion(result('lidar_left', 7.7))
        h.host.on_fusion(result('lidar_right', 7.7))
        self.assertEqual(h.host.current.times['perception_through_t'], 7.7)

    def test_a_result_after_the_seal_cannot_become_the_basis_even_if_it_arrives_first(self):
        h = Harness()
        h.host.on_status(lifecycle(cart_stopped_t=6.4))
        h.host.on_fusion(result('lidar_left', 6.9, alert=None))
        h.host.on_fusion(result('lidar_left', 7.2))             # fused before the seal was reported
        h.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.0))
        h.host.on_fusion(result('lidar_right', 7.2))
        self.assertEqual(h.report()['times']['perception_through_t'], 6.9)

    def test_the_button_does_not_override_the_rule_seat(self):
        h = Harness(trigger='on_alert')
        ack = h.host.operator_request({})
        self.assertFalse(ack['ok'])
        self.assertIn('answers only the operator seat', ack['error'])

    def test_losing_the_simulator_aborts_the_open_inspection(self):
        h = Harness()
        h.host.on_status(lifecycle())
        h.host.on_disconnect('connection reset')
        report = h.report()
        self.assertEqual(report['state'], 'aborted')
        self.assertIn('connection reset', report['end_reason'])

    def test_home_without_images_is_not_evidence(self):
        h = Harness()
        h.seal_and_fuse()
        wait_until(lambda: h.sent, timeout=5.0)
        h.host.on_status(lifecycle(cart_stopped_t=6.4, window_closed_t=7.0, missions_finished=1, last_mission=dict(
            finished=True, failure=None, outcomes={'wp_1': 'timeout'}, captures={}, saved=True,
            acquisition_errors=['TypeError: boom'])))
        outcome = h.report()['missions'][0]['outcome']
        self.assertEqual(outcome['state'], 'finished')
        self.assertFalse(outcome['evidence_obtained'])
        self.assertEqual(outcome['recording_errors'], ['TypeError: boom'])


class Operator(unittest.TestCase):
    def test_manual_seat_waits_for_the_button_then_times_out(self):
        h = Harness(trigger='manual')
        h.seal_and_fuse()
        self.assertEqual(h.host.current.state, 'awaiting_decision')
        h.now = 61.0
        h.host.tick()
        self.assertIn('did not answer in time', h.report()['end_reason'])
        self.assertEqual(h.sent, [])

    def test_the_button_is_an_answer_checked_like_any_other(self):
        h = Harness(trigger='manual')
        self.assertFalse(h.host.operator_request({})['ok'], 'nothing waits before the window closes')
        h.seal_and_fuse()
        ack = h.host.operator_request({'waypoints': ['wp_2']})
        self.assertTrue(ack['ok'])
        wait_until(lambda: h.sent, timeout=5.0)
        self.assertEqual(h.sent[0][1]['waypoints'], ['wp_2'])

    def test_gateway_routes_the_dispatch_button_through_the_orchestrator(self):
        src = FakeSource(dict(ok=True, state='completed', epoch=1, pass_id='pass_7'))
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        g.source = src
        h = Harness(trigger='manual')
        g.attach_inspections(h.host)
        status, body = g.control(dict(cmd='mission'))
        self.assertEqual(status, 409)
        self.assertIn('nothing is waiting for a decision', body['error'])
        self.assertEqual([c for c in src.calls if c[0] == 'mission'], [], 'the simulator never sees it')


class Capabilities(unittest.TestCase):
    def test_every_bearing_can_be_looked_at_in_both_cameras(self):
        seen = [w['covers'] for w in capabilities(CFG.robot)['waypoints']]
        for camera in ('rgb', 'thermal'):
            parts = {p for c in seen for p in c[camera]}
            for location in ('axle_1_left', 'axle_1_right', 'axle_2_left', 'axle_2_right'):
                self.assertIn(f'bearing@{location}', parts, camera)

    def test_an_unknown_coverage_is_said_not_left_empty(self):
        bare = replace(CFG.robot, waypoints=(replace(CFG.robot.waypoints[0], covers=None),))
        self.assertEqual(capabilities(bare)['waypoints'][0]['covers'], 'not configured')


class Replay(unittest.TestCase):
    def test_replay_never_sends_the_robot(self):
        h = Harness(source='replay')
        h.seal_and_fuse()
        report = h.report()
        self.assertEqual(h.sent, [])
        self.assertIn('source is replay', report['rounds'][0]['verdict']['reason'])


if __name__ == '__main__':
    unittest.main()
