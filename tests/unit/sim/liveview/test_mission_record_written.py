"""A saved dispatch writes runs/<pass_id>/robot/mission.json.

[USER 2026-12-20] `portal_core.robot.trigger.write_mission` existed, was tested and was promised by the
comments in mission_phase.py and session.py, but no production code ever called it: pass_20261219_182725
finished with waypoint stills, a PTZ video and no record at all of the mission that took them, and
manifest.json carried no `robot` key either. Nothing failed, because nothing asked.

That is the gap this covers: not whether the record is well formed (tests/unit/portal_core/robot/
test_trigger.py already does that against the validator), but whether the live mission actually calls the
writer, with arguments the validator accepts.

sim/liveview/mission_phase.py needs Isaac Sim, so the call is checked as structure and the arguments are
then exercised for real against the pure writer, with a MissionState the mission module itself builds.
"""
from __future__ import annotations

import ast
import json
import tempfile
import unittest
from pathlib import Path

from portal_core.robot.mission import MissionPlan, MissionState, Phase, PhaseKind
from portal_core.robot.trigger import MISSION_DIR, MISSION_FILE, mission_record, write_mission
from tests.fixtures.repository import ROOT

MISSION_PHASE = ROOT / 'sim' / 'liveview' / 'mission_phase.py'


def _method(name):
    tree = ast.parse(MISSION_PHASE.read_text(encoding='utf-8'))
    cls = next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == 'MissionPhase')
    return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)


def _source(name):
    return ast.get_source_segment(MISSION_PHASE.read_text(encoding='utf-8'), _method(name))


class TheCallExists(unittest.TestCase):
    """The regression itself: a writer nothing calls."""

    def test_the_mission_phase_writes_the_record(self):
        src = _source('_write_mission_record')
        self.assertIn('write_mission', src)
        self.assertIn('mission_record', src)

    def test_close_calls_it(self):
        """It has to run on the way out, while the driver still holds the state it reports."""
        self.assertIn('self._write_mission_record()', _source('close'))

    def test_it_runs_before_the_driver_is_released(self):
        src = _source('close')
        self.assertLess(src.index('self._write_mission_record()'), src.index('self.driver = None'),
                        'the record is built from self.driver.state; released first, there is nothing to write')

    def test_an_unsaved_dispatch_writes_nothing(self):
        """A dispatch that saves nothing has no directory to write into."""
        self.assertIn('if not self.save or self.driver is None:', _source('_write_mission_record'))

    def test_it_cannot_break_teardown(self):
        """close() strips the room colliders and holds the robot again; a failed record must not stop that,
        or every later pass in the process runs with the robot released."""
        src = _source('_write_mission_record')
        self.assertIn('except Exception:', src)
        self.assertIn('return None', src)

    def test_it_claims_no_alert(self):
        """A live dispatch arrives as the `mission` command, which carries no alert: the gateway holds the
        alert that pressed the button. Claiming one here would invent evidence the simulator never saw."""
        self.assertIn('alert=None', _source('_write_mission_record'))

    def test_the_record_is_reported_in_the_summary(self):
        self.assertIn("summary['mission_record']", _source('close'))


class TheManifestNamesTheDispatch(unittest.TestCase):
    """[USER 2026-12-20] The manifest of a pass that carried a whole dispatch said nothing about the robot.

    The full account is robot/mission.json; the manifest carries the summary and a pointer to it, so a
    reader of the manifest alone can tell the robot went out.
    """

    def setUp(self):
        self.session = (ROOT / 'sim' / 'liveview' / 'session.py').read_text(encoding='utf-8')
        # The dispatch sequence moved to the coordinator in the 2.3b extraction; the pass is still
        # written from session.py, so the two halves of this requirement now live in two files.
        self.coordinator = (ROOT / 'sim' / 'liveview' / 'mission_coordinator.py').read_text(encoding='utf-8')

    def test_the_summary_is_kept_for_the_manifest(self):
        """The pass is written after the mission object is gone, so the summary has to outlive it."""
        self.assertIn('last_mission_summary = summary', self.session + self.coordinator)

    def test_the_manifest_gets_a_robot_key(self):
        self.assertIn("manifest['robot'] = live_manifest.robot_block(", self.session)

    def test_it_points_at_the_record(self):
        """The block names robot/mission.json when it exists, and says None when it does not.

        Built in sim/liveview/manifest.py since the 2.3b extraction, which is pure Python -- so these
        three cases drive the real function instead of reading the source for its spelling.
        """
        from sim.liveview import manifest as live_manifest

        self.assertEqual(live_manifest.robot_block(dict(outcomes={}), record_exists=True)['record'],
                         'robot/mission.json')
        self.assertIsNone(live_manifest.robot_block(dict(outcomes={}), record_exists=False)['record'])

    def test_a_bad_summary_cannot_cost_the_pass_its_manifest(self):
        """The manifest is written with no fallback encoder: one unserialisable value would raise inside
        writer.finish and lose the whole pass. A reporting field must not be able to do that."""
        import json

        from sim.liveview import manifest as live_manifest

        summary = dict(outcomes={'wp_1': 'captured'}, oops=object())      # not JSON-serialisable
        with self.assertLogs('sim.liveview.manifest', 'ERROR'):
            block = live_manifest.robot_block(summary, record_exists=True)
        json.dumps(block)                                  # the whole point: this must not raise
        self.assertEqual(block['record'], 'robot/mission.json')
        self.assertIn('wp_1', block['outcomes'], 'the reduced form still reports what the robot did')
        self.assertIn('mission.json', block['note'])
        # A good summary is passed through untouched, keys and all.
        good = dict(outcomes={'wp_1': 'captured'}, steps=288)
        self.assertEqual(live_manifest.robot_block(good, record_exists=False),
                         dict(good, record=None))


class TheArgumentsAreAccepted(unittest.TestCase):
    """What the mission phase passes, the validator takes -- exercised for real, no Isaac needed."""

    def _state(self):
        plan = MissionPlan(
            phases=(Phase(kind=PhaseKind.TRANSIT, waypoint_id=None, target_xyz_m=(1.0, 0.0, 0.0),
                          target_yaw_deg=0.0, speed_mps=0.4, hold_s=0.0, capture=False),
                    Phase(kind=PhaseKind.CAPTURE, waypoint_id='wp_1', target_xyz_m=(2.0, 0.0, 0.0),
                          target_yaw_deg=90.0, speed_mps=0.0, hold_s=1.0, capture=True)),
            arrive_tolerance_m=0.15, arrive_yaw_tolerance_deg=10.0, arrive_timeout_s=60.0,
            mission_timeout_s=600.0, refine_within_m=0.5, trigger='on_alert')
        return MissionState(plan=plan)

    def test_a_record_built_the_way_the_mission_phase_builds_it_validates_and_writes(self):
        state = self._state()
        # `physics` is folded in alongside the state, as _write_mission_record does.
        mission = dict(state.as_dict(), physics=dict(substeps_configured=4, physics_steps=0, updates=0,
                                                     steps_per_update=None))
        record = mission_record(mission, pass_id='pass_20261220_000000', alert=None,
                                trigger=str(state.plan.trigger), dispatched=True,
                                reason='dispatched by the mission command')
        with tempfile.TemporaryDirectory() as tmp:
            path = write_mission(Path(tmp), record)       # validates, then writes
            self.assertEqual((path.parent.name, path.name), (MISSION_DIR, MISSION_FILE))
            written = json.loads(path.read_text(encoding='utf-8'))
        self.assertEqual(written['pass_id'], 'pass_20261220_000000')
        self.assertTrue(written['trigger']['dispatched'])
        self.assertIsNone(written['trigger']['alert'])
        self.assertEqual(written['trigger']['configured'], 'on_alert')
        self.assertEqual(written['mission']['physics']['substeps_configured'], 4,
                         'the physics counters are the evidence the rate reached PhysX; they must survive')

    def test_the_extra_physics_key_does_not_upset_the_validator(self):
        """mission_record's docstring allows it ("possibly with the driver's physics counters"), but the
        validator checks the mission section by name, so the permission is worth holding to."""
        state = self._state()
        record = mission_record(dict(state.as_dict(), physics={}), pass_id='p', alert=None,
                                trigger='manual', dispatched=True, reason='r')
        with tempfile.TemporaryDirectory() as tmp:
            write_mission(Path(tmp), record)              # raises if the validator refuses


if __name__ == '__main__':
    unittest.main()
