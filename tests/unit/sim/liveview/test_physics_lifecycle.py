"""sim/liveview/physics_lifecycle.py: a dispatch changes colliders and the robot's hold, and re-parses -- nothing else.

The session's one PhysicsScene is authored before the first play() and never touched again: a scene added or
re-timed mid-play broke the physics clock (wip/explore/FINDINGS_refclock_16x.md). What a dispatch does is
observable from outside -- the stage edits made through room_unified and the docked-robot hold, and the calls
SimulationManager receives -- so both are stubbed here and recorded in order. No Isaac needed.
"""
from __future__ import annotations

import types
import unittest
from unittest.mock import patch

from sim.liveview.physics_lifecycle import MissionPhysicsScope

REPARSE = ['invalidate_physics', 'initialize_physics']


class _Hold:
    def __init__(self, log):
        self.log = log

    def hold(self):
        self.log.append('hold')

    def release(self):
        self.log.append('release')


class _Session:
    def __init__(self, log):
        self.stage = object()
        self.docked_robot = _Hold(log)

    def ctx_for_robot(self):
        return object()


class _Stubs:
    """room_unified and SimulationManager stand-ins that record, in order, what reaches them."""

    def __init__(self, log, *, strip_raises=False):
        room = types.ModuleType('room_unified')

        def remove(*_):
            log.append('strip colliders')
            if strip_raises:
                raise RuntimeError('USD refused')
            return 1
        room.add_collision_apis = lambda *_: log.append('add colliders') or {'/room': 12}
        room.remove_collision_apis = remove
        manager = type('SimulationManager', (), {
            name: staticmethod(lambda *_, n=name, **__: log.append(n))
            for name in ('invalidate_physics', 'initialize_physics', 'setup_simulation', 'set_physics_dt')})
        sm = types.ModuleType('isaacsim.core.simulation_manager')
        sm.SimulationManager = manager
        self.modules = {'isaacsim': types.ModuleType('isaacsim'), 'isaacsim.core': types.ModuleType('isaacsim.core'),
                        'isaacsim.core.simulation_manager': sm,
                        'sim.scene_builder.environment.room_unified': room}
        self.room = room

    def __enter__(self):
        self._patches = [patch.dict('sys.modules', self.modules),
                         patch('sim.scene_builder.environment.room_unified', self.room, create=True)]
        for p in self._patches:
            p.__enter__()
        return self

    def __exit__(self, *exc):
        for p in reversed(self._patches):
            p.__exit__(*exc)


class Dispatch(unittest.TestCase):
    def test_a_dispatch_adds_colliders_releases_the_robot_then_reparses(self):
        """Released only once its floor exists, and before the re-parse that hands it to PhysX."""
        log: list = []
        scope = MissionPhysicsScope(_Session(log))
        with _Stubs(log):
            scope.enter()
        self.assertEqual(log, ['add colliders', 'release', *REPARSE])
        self.assertEqual(scope.collider_faces, {'/room': 12})

    def test_a_dispatch_never_retimes_the_scene(self):
        """setup_simulation / set_physics_dt mid-play left PhysX's step-rate cache stale (30 steps/s for 480)."""
        log: list = []
        scope = MissionPhysicsScope(_Session(log))
        with _Stubs(log):
            scope.enter()
            scope.exit()
        self.assertNotIn('setup_simulation', log)
        self.assertNotIn('set_physics_dt', log)


class ComingHome(unittest.TestCase):
    def entered(self, log):
        scope = MissionPhysicsScope(_Session(log))
        with _Stubs(log):
            scope.enter()
        log.clear()
        return scope

    def test_strips_colliders_holds_the_robot_then_reparses(self):
        """Without the re-parse a re-hold is ignored: the robot fell 5.86 m in 60 updates (2026-12-21)."""
        log: list = []
        scope = self.entered(log)
        with _Stubs(log):
            scope.exit()
        self.assertEqual(log, ['strip colliders', 'hold', *REPARSE])
        self.assertEqual((scope.room_colliders_built, scope.released), (False, False))

    def test_nothing_done_undoes_nothing(self):
        """A dispatch that failed before touching the physics must not re-parse it."""
        log: list = []
        with _Stubs(log):
            MissionPhysicsScope(_Session(log)).exit()
        self.assertEqual(log, [])

    def test_a_failed_strip_is_logged_and_the_robot_is_still_held(self):
        """Teardown must not end the session, and a robot left released would fall at the next pass."""
        log: list = []
        scope = self.entered(log)
        with _Stubs(log, strip_raises=True):
            with self.assertLogs('sim.liveview.physics_lifecycle', 'ERROR'):
                scope.exit()                      # must not raise
        self.assertEqual(log, ['strip colliders', 'hold', *REPARSE])

    def test_exit_is_idempotent(self):
        log: list = []
        scope = self.entered(log)
        with _Stubs(log):
            scope.exit()
            scope.exit()
        self.assertEqual(log, ['strip colliders', 'hold', *REPARSE], 'close() may run twice; one undo')


if __name__ == '__main__':
    unittest.main()
