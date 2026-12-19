"""portal_core/robot/trigger.py: alert -> dispatch decision, and the mission record on disk."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from portal_core.config import load_config
from portal_core.robot.mission import MissionState, plan_mission
from portal_core.robot.trigger import (MISSION_FILE, SCHEMA, dispatch_once, dispatch_reason, mission_record,
                                       should_dispatch, validate_mission_record, write_mission)


def alert(defects=1):
    return {'pass_id': 'pass_0042', 'cart_id': 'pass_0042_cart_0', 'timestamp': 12.5,
            'defects': [{'type': 'bearing_overheat', 'component': 'bearing', 'location': f'axle_{i}_left',
                         'confidence': 0.8, 'evidence': ['thermal_left']} for i in range(defects)]}


def finished_mission():
    cfg = load_config(environ={}, overrides={'robot': {'enabled': True}})
    plan = plan_mission(cfg.robot)
    state = MissionState(plan)
    t = 0.0
    for _ in range(200_000):
        if state.finished:
            break
        p = state.phase
        pose = (p.target_xyz_m[0], p.target_xyz_m[1], p.target_xyz_m[2] + 0.55) if p else (0.0, 0.0, 0.0)
        state.update(t, pose, p.target_yaw_deg if p else 0.0)
        t += 1 / 60
    return state.as_dict()


class DispatchTests(unittest.TestCase):
    def test_on_alert_dispatches_for_an_alert_with_defects(self):
        self.assertTrue(should_dispatch(alert(), 'on_alert'))

    def test_an_alert_with_no_defects_flags_nothing(self):
        self.assertFalse(should_dispatch(alert(defects=0), 'on_alert'))

    def test_no_alert_never_dispatches(self):
        self.assertFalse(should_dispatch(None, 'on_alert'))

    def test_manual_and_off_do_not_dispatch_on_their_own(self):
        for trigger in ('manual', 'off'):
            with self.subTest(trigger=trigger):
                self.assertFalse(should_dispatch(alert(), trigger))

    def test_the_reason_names_what_was_flagged(self):
        reason = dispatch_reason(alert(defects=2), 'on_alert')
        self.assertIn('2 defect', reason)
        self.assertIn('bearing_overheat', reason)


class DispatchOnceTests(unittest.TestCase):
    """One cart dispatches the robot once, however many alerts its pass produces.

    Alerts arrive once per LiDAR scan while the cart is still passing (fusion/online.py emits one per
    scan result), so an alerting pass produces tens of them. Without this the robot would be dispatched
    again on every scan.
    """

    def test_the_first_alert_of_a_pass_dispatches(self):
        go, reason = dispatch_once(alert(), 'on_alert', already_dispatched_pass=None)
        self.assertTrue(go)
        self.assertIn('bearing_overheat', reason)

    def test_a_later_alert_of_the_same_pass_does_not(self):
        go, reason = dispatch_once(alert(), 'on_alert', already_dispatched_pass='pass_0042')
        self.assertFalse(go)
        self.assertIn('already dispatched', reason)
        self.assertIn('pass_0042', reason)

    def test_the_next_cart_dispatches_again(self):
        go, _ = dispatch_once(alert(), 'on_alert', already_dispatched_pass='pass_0041')
        self.assertTrue(go)

    def test_an_alert_without_defects_never_dispatches_whatever_was_before(self):
        for seen in (None, 'pass_0041', 'pass_0042'):
            with self.subTest(already=seen):
                go, _ = dispatch_once(alert(defects=0), 'on_alert', already_dispatched_pass=seen)
                self.assertFalse(go)

    def test_manual_does_not_auto_dispatch_even_for_the_first_alert(self):
        go, reason = dispatch_once(alert(), 'manual', already_dispatched_pass=None)
        self.assertFalse(go)
        self.assertIn('manual', reason)

    def test_the_reason_explains_a_non_dispatch(self):
        self.assertIn('off', dispatch_reason(alert(), 'off'))
        self.assertIn('interface', dispatch_reason(alert(), 'manual'))
        self.assertIn('no alert', dispatch_reason(None, 'on_alert'))
        self.assertIn('no defects', dispatch_reason(alert(defects=0), 'on_alert'))


class RecordTests(unittest.TestCase):
    def setUp(self):
        self.mission = finished_mission()

    def test_the_record_references_the_alert_rather_than_copying_it(self):
        """Two copies of the alert could disagree; the decision stage already writes the alert itself."""
        record = mission_record(self.mission, pass_id='pass_0042', alert=alert(defects=3),
                                trigger='on_alert', dispatched=True, reason='because')
        self.assertEqual(record['trigger']['alert']['defects'], 3)
        self.assertEqual(record['trigger']['alert']['cart_id'], 'pass_0042_cart_0')
        self.assertNotIn('evidence', json.dumps(record['trigger']['alert']))

    def test_a_record_without_an_alert_is_valid(self):
        record = mission_record(self.mission, pass_id='pass_0042', alert=None,
                                trigger='manual', dispatched=True, reason='from the interface')
        validate_mission_record(record)
        self.assertIsNone(record['trigger']['alert'])

    def test_written_where_observations_live_not_under_truth(self):
        """Every pose in the record is the robot's own odometry, not ground truth."""
        record = mission_record(self.mission, pass_id='pass_0042', alert=alert(),
                                trigger='on_alert', dispatched=True, reason='because')
        with tempfile.TemporaryDirectory() as tmp:
            path = write_mission(Path(tmp), record)
            self.assertEqual(path.name, MISSION_FILE)
            self.assertEqual(path.parent.name, 'robot')
            self.assertFalse((Path(tmp) / 'truth').exists())
            written = json.loads(path.read_text(encoding='utf-8'))
            self.assertEqual(written['schema'], SCHEMA)
            self.assertEqual(written['mission']['outcomes'], self.mission['outcomes'])


class ValidationTests(unittest.TestCase):
    def setUp(self):
        self.record = mission_record(finished_mission(), pass_id='p', alert=None,
                                     trigger='manual', dispatched=True, reason='r')

    def test_a_missing_key_is_rejected(self):
        broken = dict(self.record)
        del broken['mission']
        with self.assertRaisesRegex(ValueError, 'expected keys'):
            validate_mission_record(broken)

    def test_a_wrong_schema_is_rejected(self):
        broken = dict(self.record, schema='something.else/9')
        with self.assertRaisesRegex(ValueError, 'schema'):
            validate_mission_record(broken)

    def test_a_capture_at_an_unplanned_waypoint_is_rejected(self):
        """An image attributed to a waypoint the mission never had cannot be interpreted."""
        broken = json.loads(json.dumps(self.record))
        broken['mission']['captures'][0]['waypoint_id'] = 'wp_does_not_exist'
        with self.assertRaisesRegex(ValueError, 'unknown waypoint'):
            validate_mission_record(broken)

    def test_writing_a_malformed_record_fails_before_it_reaches_disk(self):
        broken = dict(self.record, schema='wrong/1')
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                write_mission(Path(tmp), broken)
            self.assertFalse((Path(tmp) / 'robot').exists())


if __name__ == '__main__':
    unittest.main()
