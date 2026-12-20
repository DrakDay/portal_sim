"""sim/liveview/physics_lifecycle.py: what a dispatch adds to the stage comes back off.

`enter` needs Isaac. `exit` does not, once the two stage helpers are stubbed -- and `exit` is the half
that matters here: a PhysicsScene left behind fails the render-latency probe of every later pass in the
process (measured 2026-12-18), and it runs during teardown, where a raise would end the session.
"""
from __future__ import annotations

import unittest
from unittest.mock import patch

from sim.liveview.physics_lifecycle import MissionPhysicsScope


class _Session:
    stage = object()

    def ctx_for_robot(self):
        return object()


def _scope(*, physics=True, colliders=True):
    scope = MissionPhysicsScope(_Session())
    scope.physics_built, scope.room_colliders_built = physics, colliders
    return scope


class Teardown(unittest.TestCase):
    def test_nothing_built_removes_nothing(self):
        """A dispatch that failed before the physics existed must not try to strip it."""
        scope = _scope(physics=False, colliders=False)
        summary: dict = {}
        scope.exit(summary)
        self.assertEqual(summary, {}, 'nothing was built, so nothing is reported')

    def test_both_are_removed_colliders_first(self):
        order = []
        room = type('R', (), dict(remove_collision_apis=staticmethod(
            lambda *a: order.append('colliders') or 3)))
        phys = type('P', (), dict(remove_physics_scene=staticmethod(
            lambda *a: order.append('physics') or True)))
        scope = _scope()
        summary: dict = {}
        with patch.dict('sys.modules', {'sim.scene_builder.environment.room_unified': room,
                                        'sim.scene_builder.robot.physics_stage': phys}):
            with patch('sim.scene_builder.environment.room_unified', room, create=True), \
                 patch('sim.scene_builder.robot.physics_stage', phys, create=True):
                scope.exit(summary)
        self.assertEqual(order, ['colliders', 'physics'],
                         'the colliders come off before the scene they hang on')
        self.assertTrue(summary['physics_scene_removed'])
        self.assertEqual((scope.physics_built, scope.room_colliders_built), (False, False))

    def test_a_failure_is_logged_and_recorded_not_raised(self):
        """Teardown must not end the session -- and the manifest has to say the scene is still there."""
        room = type('R', (), dict(remove_collision_apis=staticmethod(lambda *a: 0)))
        phys = type('P', (), dict(remove_physics_scene=staticmethod(
            lambda *a: (_ for _ in ()).throw(RuntimeError('PhysX refused')))))
        scope = _scope()
        summary: dict = {}
        with patch.dict('sys.modules', {'sim.scene_builder.environment.room_unified': room,
                                        'sim.scene_builder.robot.physics_stage': phys}):
            with patch('sim.scene_builder.environment.room_unified', room, create=True), \
                 patch('sim.scene_builder.robot.physics_stage', phys, create=True):
                with self.assertLogs('sim.liveview.physics_lifecycle', 'ERROR'):
                    scope.exit(summary)          # must not raise
        self.assertFalse(summary['physics_scene_removed'],
                         'a scene that could not be removed must not be reported as removed')
        self.assertFalse(scope.physics_built, 'not retried: the next exit would log the same failure again')

    def test_exit_is_idempotent(self):
        room = type('R', (), dict(remove_collision_apis=staticmethod(lambda *a: 1)))
        calls = []
        phys = type('P', (), dict(remove_physics_scene=staticmethod(
            lambda *a: calls.append(1) or True)))
        scope = _scope()
        with patch.dict('sys.modules', {'sim.scene_builder.environment.room_unified': room,
                                        'sim.scene_builder.robot.physics_stage': phys}):
            with patch('sim.scene_builder.environment.room_unified', room, create=True), \
                 patch('sim.scene_builder.robot.physics_stage', phys, create=True):
                scope.exit({})
                scope.exit({})
        self.assertEqual(len(calls), 1, 'close() may run twice; the stage is only edited once')


if __name__ == '__main__':
    unittest.main()
