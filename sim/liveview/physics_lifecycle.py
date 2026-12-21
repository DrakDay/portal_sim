"""What a robot dispatch changes in the session's physics, and taking it back off.

The session authors its one PhysicsScene before the first play() and never touches it again
(`physics_stage.build_physics_scene`). A dispatch therefore changes no global physics: it adds the room
colliders the robot walks on and releases the docked robot; coming home strips the colliders and holds
the robot again. Neither the scene nor its rate is authored, removed or reset here, and
`SimulationManager.setup_simulation` is never called: changing the scene mid-play is what broke the
physics clock (16x, wip/explore/FINDINGS_refclock_16x.md).

**The re-parse.** PhysX reads robot and collider state from USD when it parses the stage. After that, a
release or a hold authored in USD takes effect only once the same scene is re-parsed --
`SimulationManager.invalidate_physics()` then `initialize_physics()`, which reload physics from USD and
recreate the simulation views. Measured 2026-12-21: without it a dispatch failed with "Pattern
'/World/Robot/body' did not match" (the articulation was disabled when play() parsed the stage, so it
had no tensor views), and a re-hold let the robot fall 5.86 m in 60 updates. Each re-parse advances the
physics clock by 2 physics steps (4.2 ms at 480 Hz), the same warm-up play() takes; every event time
is read on that clock (sim/runtime.py sim_now), so nothing is misaligned by it.

This module needs Isaac: its imports are deferred into the methods, as the rest of the mission path does,
but `enter` and `exit` only work inside a live session.
"""
from __future__ import annotations

import logging

logger = logging.getLogger(__name__)


def _reparse() -> None:
    """Re-parse the session's PhysicsScene from USD, so a release or hold authored since takes effect."""
    from isaacsim.core.simulation_manager import SimulationManager
    SimulationManager.invalidate_physics()
    SimulationManager.initialize_physics()


class MissionPhysicsScope:
    """The physics a dispatch owns: room colliders and the robot's release.

    Built by `enter()` and undone by `exit()`, which is safe to call whatever `enter()` reached -- each
    piece is tracked separately, so a dispatch that failed halfway undoes exactly what it did.
    """

    def __init__(self, session):
        self.session = session
        self.room_colliders_built = False
        self.released = False
        self.collider_faces: dict = {}

    def enter(self) -> None:
        """Add the room colliders, release the robot, re-parse the scene."""
        from sim.scene_builder.environment import room_unified

        s = self.session
        self.collider_faces = room_unified.add_collision_apis(s.stage, s.ctx_for_robot())
        self.room_colliders_built = True
        # Released only after its floor exists, and before the re-parse that hands it to PhysX.
        s.docked_robot.release()
        self.released = True
        _reparse()
        logger.info('[live] mission: physics re-parsed with the robot released; room colliders %d meshes / '
                    '%d faces', len(self.collider_faces), sum(self.collider_faces.values()))

    def exit(self) -> None:
        """Strip the colliders, hold the robot, re-parse. Never raises.

        Call it only after the policy runner is closed: the articulation's views go with the re-parse.
        """
        if not (self.room_colliders_built or self.released):
            return
        s = self.session
        if self.room_colliders_built:
            try:
                from sim.scene_builder.environment import room_unified
                stripped = room_unified.remove_collision_apis(s.stage, s.ctx_for_robot())
                logger.info('[live] mission: room colliders stripped from %d meshes', stripped)
            except Exception:  # noqa: BLE001 - teardown must not end the session
                logger.exception('[live] mission: stripping the room colliders failed')
            self.room_colliders_built = False
        try:
            s.docked_robot.hold()
        except Exception:  # noqa: BLE001 - teardown must not end the session
            logger.exception('[live] mission: holding the robot again failed')
        self.released = False
        try:
            _reparse()
        except Exception:  # noqa: BLE001 - teardown must not end the session
            logger.exception('[live] mission: re-parsing the physics after the robot came home failed')
