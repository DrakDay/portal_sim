"""The recorded mission: runs/<pass_id>/robot/mission.json, its shape and its check.

Pure: no Isaac Sim, no USD, no truth. Whether to dispatch is no longer decided here: the decision seat
(decision/) answers and the orchestrator (orchestration/) checks the answer (2026-12-21).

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

