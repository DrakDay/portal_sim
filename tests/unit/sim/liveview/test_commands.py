"""sim/liveview/commands.py: the operator command table, driven for real.

`CommandDispatcher` holds no Isaac and no state of its own, so these cases drive it against a stand-in
session and assert what it DID -- not how it is written. The one rule worth more than a transcription
is `needs_still`: rendering a still pauses the timeline, which stops PhysX dead, and a mission that
loses its gait does not recover.
"""
from __future__ import annotations

import unittest

from portal_core.live.control import (COMPLETED, IDLE, MISSION, PAUSED, RUNNING, STOPPED, Command,
                                      CommandRejected)
from sim.liveview.commands import HANDLERS, STILL_AFTER, CommandDispatcher, needs_still


class _Timeline:
    def __init__(self):
        self.playing, self.calls = False, []

    def play(self):
        self.playing = True
        self.calls.append('play')

    def pause(self):
        self.playing = False
        self.calls.append('pause')

    def is_playing(self):
        return self.playing


class _Pacer:
    def __init__(self):
        self.rate, self.calls = None, []

    def set_rate(self, rate):
        self.rate = rate
        self.calls.append(('set_rate', rate))

    def reanchor(self):
        self.calls.append('reanchor')


class _Rtf:
    def __init__(self):
        self.resets = 0

    def reset(self):
        self.resets += 1


class _Session:
    """The attributes the dispatcher touches, and a record of every call it made."""

    def __init__(self, state=IDLE):
        self.state, self.epoch, self.pass_id, self.pass_ = state, 0, None, None
        self.timeline, self.pacer, self.rtf = _Timeline(), _Pacer(), _Rtf()
        self.mission, self.continuous_mission = None, False
        self.pending_mission = None
        self.preset, self.free_cam, self.cart_x = 'overview', None, 1.0
        self.pc = dict(free_camera=dict(drag_still_updates=2), presets={'overview': {}, 'side': {}})
        self.plan = type('P', (), dict(cart_x=staticmethod(lambda t: 0.0)))()
        self.calls: list = []
        self.finish_result = (None, None)

    def _start_pass(self, *, save=False):
        self.calls.append(('start_pass', save))

    def _start_mission(self, *, save, waypoints=None):
        self.calls.append(('start_mission', save))
        return dict(mission=dict(waypoints=1))

    def cart_window_open(self):
        p = self.pass_
        return (self.state == RUNNING and p is not None
                and self.mission is None and p['updates'] < p['n_updates'])

    def queue_mission(self, *, save, waypoints=None):
        self.calls.append(('queue_mission', save))
        already = self.pending_mission is not None
        self.pending_mission = dict(save=save, waypoints=waypoints)
        p = self.pass_
        return dict(queued=True, already_queued=already, pass_id=self.pass_id,
                    updates_remaining=max(0, p['n_updates'] - p['updates']) if p else 0)

    def _finish_pass(self, reason):
        self.calls.append(('finish_pass', reason))
        return self.finish_result

    def _restore_view_after_mission(self):
        self.calls.append('restore_view')

    @property
    def missions(self):
        """The coordinator's one method the dispatcher calls: the timeline a dispatch started goes back."""
        session = self

        class _Missions:
            def release_timeline(self):
                session.calls.append('release_timeline')
        return _Missions()

    def _set_pose(self, x):
        self.calls.append(('set_pose', x))

    def _publish_meta(self):
        self.calls.append('publish_meta')

    def _publish_status(self, force=False):
        self.calls.append(('publish_status', force))

    def _render_still(self, updates=None):
        self.calls.append(('render_still', updates))


def _dispatcher(state=IDLE):
    session = _Session(state)
    return session, CommandDispatcher(session, commands=('start', 'pause', 'resume', 'mission', 'reset',
                                                         'shutdown', 'speed', 'view', 'camera'),
                                      presets=session.pc['presets'], free_limits={})


def _cmd(name, **args):
    return Command(id='c1', cmd=name, args=args)


class StillRenderRule(unittest.TestCase):
    """A still render pauses the timeline. While time advances that freezes PhysX permanently."""

    def test_never_while_time_advances(self):
        for state in (RUNNING, MISSION, STOPPED):
            for name in STILL_AFTER:
                with self.subTest(state=state, cmd=name):
                    self.assertFalse(needs_still(state, name))

    def test_a_mission_is_the_case_that_cost_a_run(self):
        """2026-12-18: a view dragged during a mission froze the robot mid-transit for the rest of the run."""
        self.assertFalse(needs_still(MISSION, 'camera'))
        self.assertFalse(needs_still(MISSION, 'view'))

    def test_yes_when_time_is_not_advancing(self):
        for state in (IDLE, PAUSED, COMPLETED):
            for name in STILL_AFTER:
                with self.subTest(state=state, cmd=name):
                    self.assertTrue(needs_still(state, name))

    def test_only_commands_that_change_what_is_seen(self):
        for name in ('start', 'resume', 'speed', 'mission', 'shutdown'):
            with self.subTest(cmd=name):
                self.assertFalse(needs_still(IDLE, name))


class Applying(unittest.TestCase):
    def test_the_transition_is_checked_before_anything_changes(self):
        """A command the state forbids must leave the session exactly as it was."""
        session, d = _dispatcher(IDLE)
        with self.assertRaises(CommandRejected):
            d.apply(_cmd('pause'))                 # IDLE has no pause
        self.assertEqual((session.state, session.calls), (IDLE, []))

    def test_start_runs_the_pass_and_moves_the_state(self):
        session, d = _dispatcher(IDLE)
        d.apply(_cmd('start', save=True))
        self.assertEqual(session.state, RUNNING)
        self.assertIn(('start_pass', True), session.calls)

    def test_pause_stops_the_clock_and_resets_the_meter(self):
        session, d = _dispatcher(RUNNING)
        session.timeline.playing = True
        d.apply(_cmd('pause'))
        self.assertEqual((session.state, session.timeline.playing, session.rtf.resets), (PAUSED, False, 1))

    def test_resume_reanchors_before_playing(self):
        """Re-anchored first, or the pacer tries to catch up the time spent paused."""
        session, d = _dispatcher(PAUSED)
        d.apply(_cmd('resume'))
        self.assertEqual(session.pacer.calls, ['reanchor'])
        self.assertTrue(session.timeline.playing)

    def test_speed_and_view_and_camera_report_what_they_set(self):
        session, d = _dispatcher(IDLE)
        self.assertEqual(d.apply(_cmd('speed', rate=2.0))['rate'], 2.0)
        self.assertEqual(session.pacer.rate, 2.0)
        applied = d.apply(_cmd('view', preset='side', settle=True))
        self.assertEqual((applied['preset'], session.preset, session.free_cam), ('side', 'side', None))
        cam = dict(eye=[1, 2, 3], target=[0, 0, 0], focal_mm=24.0, settle=True)
        applied = d.apply(_cmd('camera', **cam))
        self.assertEqual(applied['camera'], dict(eye=[1, 2, 3], target=[0, 0, 0], focal_mm=24.0))

    def test_a_drag_renders_fewer_updates_than_a_settled_view(self):
        session, d = _dispatcher(IDLE)
        d.apply(_cmd('camera', eye=[1, 2, 3], target=[0, 0, 0], focal_mm=24.0, settle=False))
        self.assertIn(('render_still', 2), session.calls)      # drag_still_updates
        session.calls.clear()
        d.apply(_cmd('camera', eye=[1, 2, 3], target=[0, 0, 0], focal_mm=24.0, settle=True))
        self.assertIn(('render_still', None), session.calls)   # the configured default

    def test_reset_writes_the_pass_bumps_the_epoch_and_reposes_the_cart(self):
        session, d = _dispatcher(RUNNING)
        session.pass_ = dict(x=1)
        session.pass_id = 'pass_1'
        from pathlib import Path
        session.finish_result = (Path('runs/pass_1'), None)
        applied = d.apply(_cmd('reset'))
        self.assertEqual((applied['saved'], applied['written']), (True, str(Path('runs/pass_1'))))
        self.assertEqual((session.epoch, session.pass_id, session.pass_), (1, None, None))
        self.assertIn(('finish_pass', 'reset'), session.calls)
        self.assertIn('publish_meta', session.calls)

    def test_a_write_error_is_reported_without_blocking_the_transition(self):
        """The state changed; the pass simply failed to write. Both facts must reach the operator."""
        session, d = _dispatcher(RUNNING)
        session.pass_ = dict(x=1)
        session.finish_result = (None, 'disk full')
        applied = d.apply(_cmd('reset'))
        self.assertEqual(applied['error'], 'disk full')
        self.assertEqual(applied['saved'], False)
        self.assertEqual(session.state, IDLE)

    def test_shutdown_ends_a_running_mission_and_restores_the_view(self):
        session, d = _dispatcher(MISSION)
        session.mission = type('M', (), dict(close=lambda self: dict(outcomes={'wp_1': 'captured'})))()
        session.continuous_mission = True
        applied = d.apply(_cmd('shutdown'))
        self.assertEqual(applied['mission'], dict(outcomes={'wp_1': 'captured'}))
        self.assertIsNone(session.mission)
        self.assertFalse(session.continuous_mission)
        self.assertIn('restore_view', session.calls)

    def test_reset_does_not_bump_the_epoch_on_shutdown(self):
        """Shutdown ends the process; a new epoch would be one nothing can record into."""
        session, d = _dispatcher(RUNNING)
        session.pass_ = dict(x=1)
        d.apply(_cmd('shutdown'))
        self.assertEqual(session.epoch, 0)

    def test_every_allowed_command_has_a_handler(self):
        from portal_core.live.control import COMMANDS

        missing = sorted(set(COMMANDS) - set(HANDLERS))
        self.assertFalse(missing, f'no handler for {missing}: the command would be accepted and do nothing')


class Acknowledging(unittest.TestCase):
    class _Req:
        def __init__(self, msg):
            self.msg, self.replies = msg, []

        def reply(self, payload):
            self.replies.append(payload)

    def test_an_unparsable_request_is_rejected_with_its_own_id(self):
        session, d = _dispatcher(IDLE)
        session.viewer = type('V', (), dict(speed=type('S', (), dict(choices=(1.0,), allow_unthrottled=False))()))()
        req = self._Req(dict(id='r9', cmd='nonsense'))
        d.handle([req])
        ack = req.replies[0]
        self.assertEqual((ack['ok'], ack['id']), (False, 'r9'))
        self.assertTrue(ack['error'])

    def test_a_handler_that_raises_is_reported_and_the_loop_survives(self):
        session, d = _dispatcher(IDLE)
        session.viewer = type('V', (), dict(speed=type('S', (), dict(choices=(1.0,), allow_unthrottled=False))()))()

        def _boom(*a, **k):
            raise RuntimeError('writer exploded')

        session._start_pass = _boom
        req = self._Req(dict(id='r1', cmd='start'))
        with self.assertLogs('sim.liveview.commands', 'ERROR'):
            d.handle([req])
        ack = req.replies[0]
        self.assertFalse(ack['ok'])
        self.assertIn('writer exploded', ack['error'])
        self.assertIn(('publish_status', True), session.calls)


class QueuingAMidWindowDispatch(unittest.TestCase):
    """[USER 2026-12-20, plan A] A `mission` asked for while the cart is still inside its window waits.

    What it fixes. On pass_20261220_132624 the alert came at t=2.17 s of a 1.0->7.4 s window. Dispatching
    there and then sealed the gantry early AND built a PhysicsScene (8 substeps an update) mid-pass: RGB
    held a clean 0.050 s cadence to t=2.267 and then collapsed to 0.25-0.30 s for the rest of the pass,
    88 of 134 frames lost, LiDAR stopped at t=2.067. The cart now finishes undisturbed and the robot goes
    out the moment the window closes -- same pass_id, same timeline, same manifest.
    """

    def running(self, *, updates=10, n_updates=100):
        session, d = _dispatcher(RUNNING)
        session.pass_id = 'pass_0001'
        session.pass_ = dict(updates=updates, n_updates=n_updates)
        return session, d

    def test_a_dispatch_inside_the_window_is_queued_not_started(self):
        session, d = self.running()
        applied = d.apply(_cmd('mission', save=True))
        self.assertTrue(applied['queued'])
        self.assertEqual(session.pending_mission, dict(save=True, waypoints=None))
        self.assertNotIn(('start_mission', True), session.calls,
                         'the robot must not go out while the cart is still passing')

    def test_the_session_stays_running_so_the_cart_finishes(self):
        session, d = self.running()
        d.apply(_cmd('mission', save=True))
        self.assertEqual(session.state, RUNNING,
                         'queuing must not move the session to MISSION: the pass loop keeps stepping')

    def test_the_ack_says_it_was_queued_and_how_much_window_is_left(self):
        session, d = self.running(updates=30, n_updates=100)
        applied = d.apply(_cmd('mission', save=True))
        self.assertTrue(applied['queued'])
        self.assertFalse(applied['already_queued'])
        self.assertEqual(applied['updates_remaining'], 70)
        self.assertEqual(applied['pass_id'], 'pass_0001')

    def test_save_is_carried_through_the_queue(self):
        session, d = self.running()
        d.apply(_cmd('mission', save=False))
        self.assertEqual(session.pending_mission, dict(save=False, waypoints=None))

    def test_queuing_twice_is_idempotent_and_says_so(self):
        """Fusion raises an alert per scan, so the gateway may ask more than once."""
        session, d = self.running()
        first = d.apply(_cmd('mission', save=True))
        second = d.apply(_cmd('mission', save=True))
        self.assertFalse(first['already_queued'])
        self.assertTrue(second['already_queued'])
        self.assertEqual(session.pending_mission, dict(save=True, waypoints=None))
        self.assertEqual(session.state, RUNNING)
        self.assertEqual([c for c in session.calls if c == 'start_mission'], [])

    def test_a_dispatch_after_the_window_closed_still_goes_out_at_once(self):
        """The flush updates, and any manual dispatch once the cart is parked: unchanged behaviour."""
        session, d = self.running(updates=100, n_updates=100)
        applied = d.apply(_cmd('mission', save=True))
        self.assertNotIn('queued', applied)
        self.assertIn(('start_mission', True), session.calls)
        self.assertEqual(session.state, MISSION)
        self.assertIsNone(session.pending_mission)

    def test_a_dispatch_with_no_pass_at_all_goes_out_at_once(self):
        session, d = _dispatcher(COMPLETED)
        applied = d.apply(_cmd('mission', save=True))
        self.assertNotIn('queued', applied)
        self.assertIn(('start_mission', True), session.calls)
        self.assertEqual(session.state, MISSION)

    def test_a_dispatch_while_the_robot_is_already_out_is_not_queued(self):
        session, d = self.running()
        session.mission = object()
        applied = d.apply(_cmd('mission', save=True))
        self.assertNotIn('queued', applied)


class AQueueDoesNotOutliveItsPass(unittest.TestCase):
    """Item 3 of plan A: a queued dispatch belongs to the pass it was asked for."""

    def running_with_queue(self):
        session, d = _dispatcher(RUNNING)
        session.pass_id = 'pass_0001'
        session.pass_ = dict(updates=10, n_updates=100)
        d.apply(_cmd('mission', save=True))
        self.assertIsNotNone(session.pending_mission)
        return session, d

    def test_reset_cancels_the_queue(self):
        session, d = self.running_with_queue()
        applied = d.apply(_cmd('reset'))
        self.assertIsNone(session.pending_mission)
        self.assertTrue(applied['queued_mission_cancelled'])

    def test_shutdown_cancels_the_queue(self):
        session, d = self.running_with_queue()
        applied = d.apply(_cmd('shutdown'))
        self.assertIsNone(session.pending_mission)
        self.assertTrue(applied['queued_mission_cancelled'])

    def test_a_reset_without_a_queue_says_nothing_about_one(self):
        session, d = _dispatcher(RUNNING)
        session.pass_ = dict(updates=10, n_updates=100)
        applied = d.apply(_cmd('reset'))
        self.assertNotIn('queued_mission_cancelled', applied)


if __name__ == '__main__':
    unittest.main()
