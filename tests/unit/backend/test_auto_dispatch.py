"""backend/robot_dispatch.py: sending the inspection robot out when fusion's alert says to.

Why the gateway and not the simulator. The simulator must not dispatch on its own alert -- that would be
deciding something that is not its to decide (the user's architecture, 2026-12-18) -- and fusion runs in
this process rather than in the simulator, so the gateway is the first place that both sees an alert and
can send a command.

Every one of these runs without Isaac Sim, a simulator or an alert feed: the decision is pure
(portal_core/robot/trigger.py) and the relay is a FakeSource that records what it was asked to send.
"""
from __future__ import annotations

import unittest

from backend.app import Gateway
from portal_core.live.control import COMPLETED, RUNNING
from tests.fixtures.live_session import FakeSource, PRESETS, instruments, wait_until
from tests.fixtures.repository import CFG


def alert(defects=1, pass_id='pass_0042'):
    return {'pass_id': pass_id, 'cart_id': f'{pass_id}_cart_0', 'timestamp': 12.5,
            'defects': [{'type': 'bearing_overheat', 'component': 'bearing', 'location': 'axle_1_left',
                         'confidence': 0.9, 'evidence': ['thermal_left']} for _ in range(defects)]}


def fusion_result(alert_obj):
    """A fusion result as FusionWorker emits it; only the fields the dispatch reads have to be real."""
    return dict(stream='lidar_left', t_start=0.0, t_end=0.1, points=10, foreground=5, v_scan=0.5,
                v_est=0.5, alert=alert_obj, accumulated=10, proc_ms=1.0, latency_ms=2.0,
                budget_ms=100.0, processed=1, backlog=0, background=True)


class AutoDispatchTests(unittest.TestCase):
    def gateway(self, source, *, trigger='on_alert', source_kind='live'):
        g = Gateway(source_kind, viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        g.source = source
        g.arm_robot_dispatch(trigger)
        return g

    def dispatched(self, src):
        """The mission commands the gateway sent. The dispatch runs on its own thread."""
        wait_until(lambda: [c for c in src.calls if c[0] == 'mission'], timeout=5.0)
        return [c for c in src.calls if c[0] == 'mission']

    def test_an_alert_with_a_defect_sends_the_robot(self):
        src = FakeSource(dict(ok=True, state=COMPLETED, epoch=1, pass_id='pass_0042'))
        g = self.gateway(src)
        g._on_fusion(fusion_result(alert()), None, {})
        calls = self.dispatched(src)
        self.assertEqual(len(calls), 1)
        self.assertEqual(calls[0][0], 'mission')
        # Saved: a dispatch nobody kept is a demonstration with no record of what the robot saw.
        self.assertTrue(calls[0][1]['save'])

    def test_one_cart_dispatches_once_however_many_alerts_its_pass_raises(self):
        """Alerts arrive once per LiDAR scan while the cart is still passing, so a pass raises tens."""
        src = FakeSource(dict(ok=True, state=COMPLETED, epoch=1, pass_id='pass_0042'))
        g = self.gateway(src)
        for _ in range(25):
            g._on_fusion(fusion_result(alert()), None, {})
        self.dispatched(src)
        if g.robot.thread is not None:
            g.robot.thread.join(timeout=5.0)
        self.assertEqual(len([c for c in src.calls if c[0] == 'mission']), 1)

    def test_the_next_cart_dispatches_again(self):
        src = FakeSource(dict(ok=True, state=COMPLETED, epoch=1, pass_id='x'))
        g = self.gateway(src)
        g._on_fusion(fusion_result(alert(pass_id='pass_0042')), None, {})
        self.dispatched(src)
        g.robot.thread.join(timeout=5.0)
        g._on_fusion(fusion_result(alert(pass_id='pass_0043')), None, {})
        wait_until(lambda: len([c for c in src.calls if c[0] == 'mission']) == 2, timeout=5.0)
        self.assertEqual(len([c for c in src.calls if c[0] == 'mission']), 2)

    def test_an_alert_without_defects_sends_nothing(self):
        src = FakeSource(dict(ok=True, state=COMPLETED))
        g = self.gateway(src)
        g._on_fusion(fusion_result(alert(defects=0)), None, {})
        self.assertEqual(src.calls, [])

    def test_a_result_without_an_alert_sends_nothing(self):
        src = FakeSource(dict(ok=True, state=RUNNING))
        g = self.gateway(src)
        g._on_fusion(fusion_result(None), None, {})
        self.assertEqual(src.calls, [])

    def test_manual_and_off_never_auto_dispatch(self):
        for trigger in ('manual', 'off'):
            with self.subTest(trigger=trigger):
                src = FakeSource(dict(ok=True, state=COMPLETED))
                g = self.gateway(src, trigger=trigger)
                g._on_fusion(fusion_result(alert()), None, {})
                self.assertEqual(src.calls, [])

    def test_a_gateway_that_was_never_armed_does_not_dispatch(self):
        """A configuration with the robot off: the trigger stays None."""
        src = FakeSource(dict(ok=True, state=COMPLETED))
        g = self.gateway(src, trigger=None)
        g._on_fusion(fusion_result(alert()), None, {})
        self.assertEqual(src.calls, [])

    def test_a_rejected_dispatch_lets_a_later_alert_try_again(self):
        """The simulator refuses a dispatch before the timeline has run. Nothing went out, so the next
        alert of that pass must be allowed to try rather than the cart being written off."""
        src = FakeSource(dict(ok=False, state='idle', error='dispatch needs the timeline to have run'))
        g = self.gateway(src)
        g._on_fusion(fusion_result(alert()), None, {})
        self.dispatched(src)
        g.robot.thread.join(timeout=5.0)
        self.assertIsNone(g.robot.dispatched_pass)
        g._on_fusion(fusion_result(alert()), None, {})
        wait_until(lambda: len([c for c in src.calls if c[0] == 'mission']) == 2, timeout=5.0)
        self.assertEqual(len([c for c in src.calls if c[0] == 'mission']), 2)

    def test_a_dispatch_that_raises_does_not_take_the_gateway_down(self):
        src = FakeSource(exc=ConnectionError('simulator gone'))
        g = self.gateway(src)
        g._on_fusion(fusion_result(alert()), None, {})
        self.dispatched(src)
        g.robot.thread.join(timeout=5.0)
        self.assertIsNone(g.robot.dispatched_pass)      # nothing went out; a later alert may try again


class SourceGateTests(unittest.TestCase):
    """A replay must never dispatch, however real its recorded alert is (defect fixed 2026-12-20).

    The decision used to read the trigger alone. Replaying a pass that alerted therefore sent the robot
    out for a cart that went by hours ago -- and because the composer armed the trigger only when the
    process STARTED live, the same bug cut the other way: a gateway started in replay and switched to
    live never dispatched at all.
    """

    def gateway(self, source, *, trigger='on_alert', source_kind='live'):
        g = Gateway(source_kind, viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        g.source = source
        g.arm_robot_dispatch(trigger)
        return g

    def test_a_replay_gateway_does_not_dispatch_on_a_recorded_alert(self):
        src = FakeSource(dict(ok=True, state=COMPLETED, epoch=1, pass_id='pass_0042'))
        g = self.gateway(src, source_kind='replay')
        self.assertEqual(g.robot.trigger, 'on_alert', 'the trigger is configured even in replay')
        self.assertFalse(g.robot.armed(), 'but it is not armed: the source is not live')
        g._on_fusion(fusion_result(alert()), None, {})
        self.assertEqual(src.calls, [])
        self.assertEqual(g.robot.refused_not_live, 1, 'and the refusal is counted, not silent')

    def test_switching_to_live_arms_a_gateway_that_started_in_replay(self):
        g = self.gateway(FakeSource(dict(ok=True, state=COMPLETED)), source_kind='replay')
        self.assertFalse(g.robot.armed())
        g.robot.switch_source('live')
        self.assertTrue(g.robot.armed(), 'a browser switching to live must arm the dispatch')

    def test_switching_to_replay_disarms_a_gateway_that_started_live(self):
        src = FakeSource(dict(ok=True, state=COMPLETED, epoch=1, pass_id='pass_0042'))
        g = self.gateway(src)
        self.assertTrue(g.robot.armed())
        g.robot.switch_source('replay')
        self.assertFalse(g.robot.armed())
        g._on_fusion(fusion_result(alert()), None, {})
        self.assertEqual(src.calls, [], 'the recorded alert of the replay sends nothing')

    def test_a_source_switch_forgets_which_pass_was_dispatched(self):
        """A new source is a new pass; the old pass id must not be able to refuse the new one a dispatch."""
        src = FakeSource(dict(ok=True, state=COMPLETED, epoch=1, pass_id='pass_0042'))
        g = self.gateway(src)
        g._on_fusion(fusion_result(alert(pass_id='pass_0042')), None, {})
        self.dispatched(src)
        g.robot.thread.join(timeout=5.0)
        self.assertEqual(g.robot.dispatched_pass, 'pass_0042')
        g.robot.switch_source('live')                    # a restarted simulator, same pass numbering
        self.assertIsNone(g.robot.dispatched_pass)
        g._on_fusion(fusion_result(alert(pass_id='pass_0042')), None, {})
        wait_until(lambda: len([c for c in src.calls if c[0] == 'mission']) == 2, timeout=5.0)
        self.assertEqual(len([c for c in src.calls if c[0] == 'mission']), 2)

    def test_switch_source_tells_the_dispatcher(self):
        """The gateway's own switch path, not just the dispatcher's method."""
        g = self.gateway(FakeSource(dict(ok=True, state=COMPLETED)))
        g.set_source_factory(lambda kind, p, om, oc: (FakeSource(dict(ok=True, state=COMPLETED)), {}))
        code, _ = g.switch_source(dict(kind='replay', **{'pass': 'pass_0001'}))
        self.assertEqual(code, 200)
        self.assertEqual(g.robot.source, 'replay')
        self.assertFalse(g.robot.armed())

    def dispatched(self, src):
        wait_until(lambda: [c for c in src.calls if c[0] == 'mission'], timeout=5.0)
        return [c for c in src.calls if c[0] == 'mission']


class DispatchIsVisibleAtRuntime(unittest.TestCase):
    """The L2 acceptance of 2026-12-20 could not read `refused_not_live` from the running gateway:
    RobotDispatcher.stats() existed but nothing called it, so the only evidence that a replay had
    refused to dispatch was this file. Gateway.stats() feeds /api/snapshot's `gateway` block and the
    `health` event, so these assert on the shape a browser actually receives."""

    gateway = AutoDispatchTests.gateway
    dispatched = AutoDispatchTests.dispatched

    def test_the_gateway_reports_the_dispatcher(self):
        g = self.gateway(FakeSource(dict(ok=True, state=COMPLETED)))
        robot = g.stats()['robot']
        self.assertEqual(robot['trigger'], 'on_alert')
        self.assertEqual(robot['source'], 'live')
        self.assertTrue(robot['armed'])
        for key in ('dispatches', 'failures', 'refused_not_live'):
            self.assertEqual(robot[key], 0, key)

    def test_a_replay_refusal_is_readable_from_the_gateway_stats(self):
        src = FakeSource(dict(ok=True, state=COMPLETED, epoch=1, pass_id='pass_0042'))
        g = self.gateway(src, source_kind='replay')
        self.assertEqual(g.stats()['robot']['refused_not_live'], 0)
        g._on_fusion(fusion_result(alert()), None, {})
        self.assertEqual(src.calls, [], 'the replay must not dispatch')
        self.assertEqual(g.stats()['robot']['refused_not_live'], 1,
                         'and the refusal must be readable without opening the process')
        self.assertFalse(g.stats()['robot']['armed'])

    def test_a_real_dispatch_is_counted_in_the_gateway_stats(self):
        src = FakeSource(dict(ok=True, state=RUNNING, epoch=1, pass_id='pass_0042'))
        g = self.gateway(src)
        g._on_fusion(fusion_result(alert()), None, {})
        self.dispatched(src)
        g.robot.thread.join(timeout=5.0)
        stats = g.stats()['robot']
        self.assertEqual(stats['dispatches'], 1)
        self.assertEqual(stats['refused_not_live'], 0)
        self.assertEqual(stats['dispatched_pass'], 'pass_0042')


if __name__ == '__main__':
    unittest.main()
