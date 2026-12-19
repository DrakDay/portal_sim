"""Decide whether an alert dispatches the inspection robot, and write the mission record.

Pure: no Isaac Sim, no USD, no truth. The alert comes from `fusion/decision.py`, which itself reads only
fusion's own output, so dispatching never depends on labels or injected defect parameters.

The mission record is an *observation*, not truth: every pose in it is the robot's own articulation pose, which a
real robot would report from odometry. It is therefore written next to the instrument streams in
`runs/<pass_id>/robot/`, never through the truth writer.
"""
from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path

MISSION_DIR = 'robot'
MISSION_FILE = 'mission.json'
SCHEMA = 'portal_sim.robot_mission/1'


def should_dispatch(alert: dict | None, trigger: str) -> bool:
    """Whether this alert should send the robot out, under `robot.mission.trigger`.

    `on_alert` dispatches for any alert that reports at least one defect: the robot's job is to take a closer look
    at what the portal flagged, and an alert with no defects flags nothing. `manual` and `off` never dispatch on
    their own -- `manual` is dispatched from the interface instead, `off` not at all.
    """
    if trigger != 'on_alert' or not alert:
        return False
    return bool(alert.get('defects'))


def dispatch_reason(alert: dict | None, trigger: str) -> str:
    """Why the robot was or was not dispatched, for the mission record and the log. One short line."""
    if trigger == 'off':
        return 'robot.mission.trigger is off'
    if trigger == 'manual':
        return 'robot.mission.trigger is manual: dispatched only from the interface'
    if not alert:
        return 'no alert'
    if not alert.get('defects'):
        return 'alert reports no defects'
    defects = alert['defects']
    where = ', '.join(sorted({f"{d.get('type')}@{d.get('location')}" for d in defects}))
    return f'alert with {len(defects)} defect(s): {where}'


def mission_record(mission: dict, *, pass_id: str, alert: dict | None, trigger: str,
                   dispatched: bool, reason: str) -> dict:
    """The record written to runs/<pass_id>/robot/mission.json.

    `mission` is `MissionState.as_dict()` (possibly with the driver's physics counters). The alert is referenced
    by its identity, not copied: the alert itself is already written by the decision stage, and duplicating it
    here would create two records that can disagree.
    """
    return {
        'schema': SCHEMA,
        'pass_id': pass_id,
        'created_utc': datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ'),
        'trigger': {'configured': trigger, 'dispatched': dispatched, 'reason': reason,
                    'alert': None if not alert else {'pass_id': alert.get('pass_id'),
                                                     'cart_id': alert.get('cart_id'),
                                                     'timestamp': alert.get('timestamp'),
                                                     'defects': len(alert.get('defects') or ())}},
        'mission': mission,
    }


def write_mission(run_dir: Path, record: dict) -> Path:
    """Write the mission record under the pass directory. Returns the path written."""
    validate_mission_record(record)
    out = Path(run_dir) / MISSION_DIR
    out.mkdir(parents=True, exist_ok=True)
    path = out / MISSION_FILE
    path.write_text(json.dumps(record, indent=1), encoding='utf-8', newline='\n')
    return path


def validate_mission_record(record: dict) -> None:
    """Contract check, so a malformed record fails where it is written rather than where it is read."""
    expected = {'schema', 'pass_id', 'created_utc', 'trigger', 'mission'}
    if set(record) != expected:
        raise ValueError(f'mission record: expected keys {sorted(expected)}, got {sorted(record)}')
    if record['schema'] != SCHEMA:
        raise ValueError(f'mission record: schema {record["schema"]!r}, expected {SCHEMA!r}')
    trigger = record['trigger']
    for key in ('configured', 'dispatched', 'reason', 'alert'):
        if key not in trigger:
            raise ValueError(f'mission record trigger: missing {key!r}')
    mission = record['mission']
    for key in ('plan', 'captures', 'outcomes', 'finished'):
        if key not in mission:
            raise ValueError(f'mission record mission: missing {key!r}')
    # Every capture must name a waypoint the plan actually contains: a record that reports an image from a
    # waypoint the mission never had cannot be interpreted.
    planned = {p['waypoint_id'] for p in mission['plan']['phases'] if p.get('waypoint_id')}
    for capture in mission['captures']:
        if capture['waypoint_id'] not in planned:
            raise ValueError(f'mission record: capture at unknown waypoint {capture["waypoint_id"]!r}')


def dispatch_once(alert: dict | None, trigger: str, *, already_dispatched_pass: str | None) -> tuple[bool, str]:
    """Whether THIS alert should dispatch now, and why. (dispatch, reason).

    Alerts arrive once per LiDAR scan while the cart is still passing (fusion/online.py), so an alerting
    pass produces many of them and all but the first must be ignored: the robot is already out, or has
    already been out for this cart. `already_dispatched_pass` is the pass_id a dispatch was last issued
    for; a new pass_id dispatches again, the same one never does.

    Pure, so the decision is testable without a gateway, a simulator or an alert feed.
    """
    if not should_dispatch(alert, trigger):
        return False, dispatch_reason(alert, trigger)
    pass_id = (alert or {}).get('pass_id')
    if already_dispatched_pass is not None and already_dispatched_pass == pass_id:
        return False, f'already dispatched for {pass_id}'
    return True, dispatch_reason(alert, trigger)
