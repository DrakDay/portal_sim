"""portal_core/live/control.py: command validation, the state machine, the control channel and pacing."""
from __future__ import annotations

import threading
import time
import unittest

from portal_core.live.control import (BROWSER_COMMANDS, COMMANDS, COMPLETED, CommandRejected, ControlClient,
                                      ControlServer, IDLE, PASS_COMPLETE, PAUSED, Pacer, RUNNING, STOPPED, ack,
                                      frame_every_updates, free_camera_limits, next_state, parse_command)
from tests.fixtures.free_camera import CAMERA_LIMITS, COMMAND_LIMITS, VALID_CAMERA, camera_command
from tests.fixtures.live_session import PRESETS, SPEED, free_port


class ControlStateMachineTests(unittest.TestCase):
    def test_transition_table(self):
        self.assertEqual(next_state(IDLE, 'start'), RUNNING)
        self.assertEqual(next_state(COMPLETED, 'start'), RUNNING)
        self.assertEqual(next_state(RUNNING, 'pause'), PAUSED)
        self.assertEqual(next_state(PAUSED, 'resume'), RUNNING)
        for s in (IDLE, RUNNING, PAUSED, COMPLETED):
            self.assertEqual(next_state(s, 'reset'), IDLE)
            self.assertEqual(next_state(s, 'view'), s)
            self.assertEqual(next_state(s, 'speed'), s)
            self.assertEqual(next_state(s, 'shutdown'), STOPPED)
        self.assertEqual(next_state(RUNNING, PASS_COMPLETE), COMPLETED)
        for state, cmd in ((RUNNING, 'start'), (PAUSED, 'start'), (IDLE, 'pause'), (PAUSED, 'pause'), (RUNNING, 'resume'),
                           (IDLE, 'resume'), (STOPPED, 'start'), (STOPPED, 'view'), (PAUSED, PASS_COMPLETE), (IDLE, 'jump')):
            with self.assertRaises(CommandRejected):
                next_state(state, cmd)

    def test_mission_takes_the_decision_seats_waypoints(self):
        p = dict(presets=PRESETS, speed_choices=SPEED.choices, allow_unthrottled=True)
        self.assertEqual(parse_command(dict(id='a', cmd='mission', args={}), **p).args, dict(save=False))
        self.assertEqual(parse_command(dict(id='a', cmd='mission', args=dict(waypoints=['wp_2'], save=True)), **p).args,
                         dict(save=True, waypoints=['wp_2']))
        for bad in (dict(waypoints=[]), dict(waypoints='wp_1'), dict(waypoints=['']), dict(waypoints=[1]),
                    dict(other=1)):
            with self.assertRaises(CommandRejected, msg=bad):
                parse_command(dict(id='a', cmd='mission', args=bad), **p)
        with self.assertRaises(CommandRejected):
            parse_command(dict(id='a', cmd='start', args=dict(waypoints=['wp_1'])), **p)

    def test_parse_command_validates_against_config(self):
        p = dict(presets=PRESETS, speed_choices=SPEED.choices, allow_unthrottled=True)
        preset = next(iter(PRESETS))
        self.assertEqual(parse_command(dict(id='a', cmd='view', args=dict(preset=preset)), **p).args, dict(preset=preset))
        self.assertEqual(parse_command(dict(id='a', cmd='speed', args=dict(rate=SPEED.choices[0])), **p).args['rate'],
                         SPEED.choices[0])
        self.assertIsNone(parse_command(dict(id='a', cmd='speed', args=dict(rate=None)), **p).args['rate'])
        bad = [dict(cmd='start'), dict(id='', cmd='start'), dict(id='a', cmd='warp'), dict(id='a', cmd='view', args={}),
               dict(id='a', cmd='view', args=dict(preset='nope')), dict(id='a', cmd='speed', args=dict(rate=123.0)),
               dict(id='a', cmd='speed', args=dict(rate=True)), dict(id='a', cmd='start', args=dict(x=1)), 'start']
        for msg in bad:
            with self.assertRaises(CommandRejected, msg=msg):
                parse_command(msg, **p)
        with self.assertRaises(CommandRejected):
            parse_command(dict(id='a', cmd='speed', args=dict(rate=None)), **dict(p, allow_unthrottled=False))
        with self.assertRaises(CommandRejected):
            parse_command(dict(id='a', cmd='shutdown'), **p, allowed=BROWSER_COMMANDS)

    def test_control_channel_replies_only_after_the_loop_applies_the_command(self):
        server = ControlServer('127.0.0.1', 0, poll_s=0.01)
        self.addCleanup(server.close)
        state = dict(s=IDLE, applied=[])
        stop = threading.Event()

        def sim_loop():                                   # stand-in for the simulator's update loop
            while not stop.is_set():
                for req in server.wait(0.02):
                    cmd = parse_command(req.msg, presets=PRESETS, speed_choices=SPEED.choices, allow_unthrottled=True)
                    try:
                        time.sleep(0.05)                  # the state change takes time
                        state['s'] = next_state(state['s'], cmd.cmd)
                        state['applied'].append(cmd.cmd)
                        req.reply(ack(cmd, ok=True, state=state['s'], epoch=1, pass_id='p'))
                    except CommandRejected as exc:
                        req.reply(ack(cmd, ok=False, state=state['s'], epoch=1, pass_id='p', error=str(exc)))
        t = threading.Thread(target=sim_loop, daemon=True)
        t.start()
        self.addCleanup(lambda: (stop.set(), t.join(1)))
        client = ControlClient('127.0.0.1', server.port, connect_timeout_s=2)
        self.addCleanup(client.close)
        a = client.request('start', timeout_s=2)
        self.assertEqual((a['ok'], a['state'], state['applied']), (True, RUNNING, ['start']))   # applied before ack
        a = client.request('resume', timeout_s=2)
        self.assertEqual((a['ok'], a['state']), (False, RUNNING))
        self.assertIn('not allowed', a['error'])

    def test_control_client_times_out_and_reports_unavailable_simulator(self):
        server = ControlServer('127.0.0.1', 0, poll_s=0.01)          # never answers
        self.addCleanup(server.close)
        client = ControlClient('127.0.0.1', server.port, connect_timeout_s=1)
        self.addCleanup(client.close)
        with self.assertRaises(TimeoutError):
            client.request('start', timeout_s=0.2)
        with self.assertRaises(ConnectionError):
            ControlClient('127.0.0.1', free_port(), connect_timeout_s=0.5).request('start', timeout_s=0.5)

    def test_pacer_caps_the_rate_and_reanchors(self):
        p = Pacer(0.5)
        self.assertEqual(p.delay(10.0, 100.0), 0.0)                  # anchors
        self.assertAlmostEqual(p.delay(10.5, 100.2), 0.8)            # 0.5 sim s at 0.5x -> 1 s wall
        self.assertEqual(p.delay(10.5, 102.0), 0.0)                  # slower than requested: never negative
        p.reanchor()
        self.assertEqual(p.delay(50.0, 500.0), 0.0)
        p.set_rate(None)
        self.assertEqual(p.delay(1e6, 0.0), 0.0)

    def test_frame_schedule(self):
        self.assertEqual(frame_every_updates(60, 15), 4)
        self.assertEqual(frame_every_updates(60, 100), 1)
        self.assertEqual(frame_every_updates(60, 7), 9)
        with self.assertRaises(ValueError):
            frame_every_updates(60, 0)


class CameraCommandContract(unittest.TestCase):
    def test_valid_camera_is_normalised(self):
        c = parse_command(camera_command(), **COMMAND_LIMITS)
        self.assertEqual(c.args, dict(eye=[2.0, 1.5, 1.2], target=[0.0, 0.0, 0.3], focal_mm=12.0, settle=False))
        self.assertIsInstance(c.args['focal_mm'], float)
        self.assertIn('camera', COMMANDS)
        self.assertIn('camera', BROWSER_COMMANDS)

    def test_bad_camera_is_rejected(self):
        lo_d, hi_d = CAMERA_LIMITS['distance_m_range']
        lo_f, hi_f = CAMERA_LIMITS['focal_mm_range']
        far = CAMERA_LIMITS['bounds_max_m'][0] + 1.0
        bad = [dict(eye=[1, 2]), dict(eye='1,2,3'), dict(eye=[1, 2, float('nan')]), dict(eye=[True, 0, 0]),
               dict(eye=[far, 0, 0]), dict(target=[0, 0, CAMERA_LIMITS['bounds_min_m'][2] - 1]),
               dict(eye=[0, 0, 0.3 + lo_d / 2]), dict(eye=[0, 0, 0.3 + hi_d + 1]) if 0.3 + hi_d + 1 <= CAMERA_LIMITS['bounds_max_m'][2]
               else dict(eye=[min(hi_d + 1, CAMERA_LIMITS['bounds_max_m'][0]), CAMERA_LIMITS['bounds_max_m'][1], 0.3]),
               dict(focal_mm=lo_f / 2), dict(focal_mm=hi_f * 2), dict(focal_mm=True), dict(settle=1)]
        for b in bad:
            with self.assertRaises(CommandRejected, msg=b):
                parse_command(camera_command(**b), **COMMAND_LIMITS)
        with self.assertRaises(CommandRejected):                     # missing / extra keys
            parse_command(dict(id='a', cmd='camera', args=dict(eye=VALID_CAMERA['eye'], target=VALID_CAMERA['target'])), **COMMAND_LIMITS)
        with self.assertRaises(CommandRejected):
            parse_command(dict(id='a', cmd='camera', args=dict(VALID_CAMERA, roll=0)), **COMMAND_LIMITS)
        with self.assertRaisesRegex(CommandRejected, 'not configured'):
            parse_command(camera_command(), **dict(COMMAND_LIMITS, free_camera=None))

    def test_camera_keeps_the_state_and_is_refused_when_stopped(self):
        for s in (IDLE, RUNNING, PAUSED, COMPLETED):
            self.assertEqual(next_state(s, 'camera'), s)
        with self.assertRaises(CommandRejected):
            next_state(STOPPED, 'camera')

    def test_limits_must_be_increasing(self):
        fc = dict(focal_mm_range=[10, 5], distance_m_range=[0.1, 1], bounds_min_m=[0, 0, 0], bounds_max_m=[1, 1, 1])
        with self.assertRaises(ValueError):
            free_camera_limits(fc)


SEEK_LIMITS = dict(presets={'overview': {}}, speed_choices=(0.5, 1.0), allow_unthrottled=True)


class SeekContractTests(unittest.TestCase):
    def test_seek_is_a_browser_command_but_never_a_simulator_command(self):
        self.assertIn('seek', BROWSER_COMMANDS)
        self.assertNotIn('seek', COMMANDS)
        with self.assertRaises(CommandRejected):
            parse_command(dict(id='a', cmd='seek', args=dict(t=1.0)), **SEEK_LIMITS)          # simulator side (allowed=COMMANDS)

    def test_seek_arguments_are_validated(self):
        ok = parse_command(dict(id='a', cmd='seek', args=dict(t=2)), **SEEK_LIMITS, allowed=BROWSER_COMMANDS)
        self.assertEqual(ok.args, dict(t=2.0))
        for bad in (dict(), dict(t=-1.0), dict(t=True), dict(t='1'), dict(t=float('nan')), dict(t=1.0, x=1)):
            with self.assertRaises(CommandRejected, msg=bad):
                parse_command(dict(id='a', cmd='seek', args=bad), **SEEK_LIMITS, allowed=BROWSER_COMMANDS)
