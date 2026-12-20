"""sim/liveview/mission_phase.py: what a dispatch reports, and what its rollback takes back off.

Both halves of the 2026-12-20 L2 failure live here.

`_start()` ends in a dict literal built from names that only resolve on a path needing PhysX and a real
articulation, so nothing in L0 ever evaluated it. Commit c6e006d moved `collider_faces` onto
PhysicsLifecycle, updated the log line beside it and missed the return twelve lines down:

    NameError: name 'collider_faces' is not defined

Every dispatch of the acceptance run died there and the robot never left the dock. The field is asserted
here, and tests/architecture/test_undefined_names.py now catches the general case for every package.

`close()` then did not remove the payload cameras, so the failed dispatch left
/World/RobotPayload/ptz_rgb carrying payload.aim()'s translate/rotateZ/rotateY. The next add_camera reused
the first of them for a matrix and every retry failed on a type mismatch instead -- an error naming a prim
rather than the fault that started it.
"""
from __future__ import annotations

import ast
import unittest
from pathlib import Path
from unittest.mock import patch

from sim.liveview.mission_phase import MissionPhase
from tests.fixtures.repository import ROOT


class _Stage:
    def __init__(self, prims=()):
        self.prims = set(prims)
        self.removed = []

    def GetPrimAtPath(self, path):                        # noqa: N802 - the USD spelling
        return path if path in self.prims else None

    def RemovePrim(self, path):                           # noqa: N802 - the USD spelling
        self.removed.append(path)
        self.prims.discard(path)


class _Session:
    def __init__(self, stage):
        self.stage = stage

    def ctx_for_robot(self):
        return object()


def _phase(stage, payload_info):
    """A MissionPhase with only the two attributes _remove_payload touches."""
    phase = MissionPhase.__new__(MissionPhase)
    phase.session = _Session(stage)
    phase.payload_info = payload_info
    return phase


ROOT_PATH = '/World/RobotPayload'


def _payload_module():
    """Stand in for sim.scene_builder.robot.payload, which needs pxr to import."""
    return type('payload', (), dict(payload_root=staticmethod(lambda ctx: ROOT_PATH)))


def _with_payload_stub():
    return patch.dict('sys.modules', {'sim.scene_builder.robot.payload': _payload_module()})


class PayloadRollback(unittest.TestCase):
    def test_the_payload_prims_are_removed(self):
        stage = _Stage({ROOT_PATH})
        phase = _phase(stage, dict(ptz_rgb=dict(camera=f'{ROOT_PATH}/ptz_rgb')))
        with _with_payload_stub():
            phase._remove_payload()
        self.assertEqual(stage.removed, [ROOT_PATH])
        self.assertEqual(phase.payload_info, {}, 'the phase must not keep info for prims it removed')

    def test_a_dispatch_without_a_payload_removes_nothing(self):
        """ptz.enabled false: add_payload returned {} and there is nothing on the stage."""
        stage = _Stage({ROOT_PATH})
        phase = _phase(stage, {})
        with _with_payload_stub():
            phase._remove_payload()
        self.assertEqual(stage.removed, [])

    def test_a_missing_prim_is_not_removed_twice(self):
        stage = _Stage(set())
        phase = _phase(stage, dict(ptz_rgb=dict(camera=f'{ROOT_PATH}/ptz_rgb')))
        with _with_payload_stub():
            phase._remove_payload()
        self.assertEqual(stage.removed, [])
        self.assertEqual(phase.payload_info, {})

    def test_a_failure_while_removing_does_not_end_the_session(self):
        """Teardown runs after a dispatch already failed; raising here would lose the session too."""
        class _Angry(_Stage):
            def RemovePrim(self, path):                   # noqa: N802
                raise RuntimeError('stage is gone')

        phase = _phase(_Angry({ROOT_PATH}), dict(ptz_rgb={}))
        with _with_payload_stub():
            phase._remove_payload()                       # must not raise
        self.assertEqual(phase.payload_info, {})

    def test_close_removes_the_payload(self):
        """The rollback path: close() is what start() calls when _start() raises."""
        source = (ROOT / 'sim/liveview/mission_phase.py').read_text(encoding='utf-8')
        tree = ast.parse(source)
        close = next(n for n in ast.walk(tree)
                     if isinstance(n, ast.FunctionDef) and n.name == 'close')
        calls = [n.func.attr for n in ast.walk(close)
                 if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)]
        self.assertIn('_remove_payload', calls,
                      'close() must take the payload cameras back off the stage')


class StartReturnsWhatTheAckNeeds(unittest.TestCase):
    """_start()'s return is a dict literal no L0 test can execute; check it as source instead.

    Reading it statically is the point: the names in it are only bound on an Isaac path, which is exactly
    why a stale one survived for a whole phase.
    """

    def start_return(self) -> ast.Return:
        source = (ROOT / 'sim/liveview/mission_phase.py').read_text(encoding='utf-8')
        fn = next(n for n in ast.walk(ast.parse(source))
                  if isinstance(n, ast.FunctionDef) and n.name == '_start')
        returns = [n for n in ast.walk(fn) if isinstance(n, ast.Return) and n.value is not None]
        self.assertTrue(returns, '_start() must return the ack payload')
        return returns[-1]

    def test_it_reports_every_field_the_ack_documents(self):
        keys = {kw.arg for kw in self.start_return().value.keywords}
        self.assertEqual(keys, {'phases', 'route_corners', 'save', 'waypoints',
                                'physics_hz', 'room_collider_faces'})

    def test_the_collider_face_count_comes_from_the_physics_scope(self):
        """The regression, pinned: it must read the attribute, never a local of its own."""
        ret = self.start_return()
        faces = next(kw.value for kw in ret.value.keywords if kw.arg == 'room_collider_faces')
        self.assertEqual(ast.unparse(faces), 'sum(self.physics.collider_faces.values())')


if __name__ == '__main__':
    unittest.main()
