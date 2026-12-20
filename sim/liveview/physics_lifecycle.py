"""The PhysicsScene a dispatch adds to the stage, and taking it off again.

A live pass runs on a stage with NO PhysicsScene. A dispatch adds one, plus collision APIs on the room,
and both have to come off when the robot comes home -- in the reverse order, with every step guarded,
because this runs during teardown and a teardown that raises ends the session.

**Why the physics is built here and not when the scene was built.** A PhysicsScene on the stage makes
PhysX step 8 substeps inside every `app.update()`, which shifted the render-latency probe off the
integer-update grid and failed every live pass (measured 2026-12-18). The robot's model has been on the
stage all along so the instruments could see it; only the physics waits for a dispatch.

**Why removing it matters as much as adding it.** If the scene stays, the next pass in the same process
fails its render-latency probe for the reason above. `physics_scene_removed` in the mission summary is
how a run says whether that happened.

**What `enter` does to the simulation views**, measured 2026-12-18 and the crux of the whole dispatch:

* `SimulationManager.set_physics_dt` is refused outright, because PhysX counts a PAUSED timeline as
  running/playing ("The physics dt cannot be set while the simulation is running/playing"), and a
  dispatch happens after or during a pass, never from a stopped timeline. `setup_simulation(dt=...)`
  sets the dt on each physics scene OBJECT instead, which the running timeline does not refuse.
* Playing the timeline is NOT what creates the physics tensor views: `initialize_physics` is, and the
  timeline only calls it while `_warmup_needed` is set. The session played at the pass's start, when no
  PhysicsScene existed, so the warm-up was spent on nothing and the articulation came up with
  "Instance's physics tensor entity is not valid" however many passes had run. `invalidate_physics()`
  re-arms the warm-up and `initialize_physics()` then loads physics from USD and creates the views --
  the manual initialisation both methods' own documentation describes.

This module needs Isaac: its imports are deferred into the methods, as the rest of the mission path
does, but `enter` and `exit` only work inside a live session.
"""
from __future__ import annotations

import logging

logger = logging.getLogger(__name__)


class MissionPhysicsScope:
    """The physics a dispatch owns: a PhysicsScene, room colliders, and the views PhysX needs.

    Built by `enter()` and undone by `exit()`, which is safe to call whatever `enter()` reached -- each
    piece is tracked separately, so a dispatch that failed halfway removes exactly what it added.
    """

    def __init__(self, session):
        self.session = session
        self.physics_built = False
        self.room_colliders_built = False
        self.physics_dt: float | None = None
        self.collider_faces: dict = {}

    def enter(self, *, substeps: int) -> float:
        """Add the PhysicsScene and the room colliders, and create the simulation views. Returns the physics dt."""
        from isaacsim.core.simulation_manager import SimulationManager

        from sim.scene_builder.environment import room_unified
        from sim.scene_builder.robot import physics_stage

        s = self.session
        ctx = s.ctx_for_robot()
        self.physics_dt = physics_dt = physics_stage.build_physics_scene(s.stage, ctx)
        self.physics_built = True
        self.collider_faces = room_unified.add_collision_apis(s.stage, ctx)
        self.room_colliders_built = True
        # Re-enable the original articulated asset only after its floor exists, before PhysX parses it.
        s.docked_robot.release()
        SimulationManager.setup_simulation(dt=physics_dt, device=s.config.runtime.gpu_device)
        SimulationManager.invalidate_physics()     # re-arm the warm-up: the scene below is new
        SimulationManager.initialize_physics()     # load it from USD and create the simulation views
        logger.info('[live] mission: physics initialised, simulation view %s',
                    'created' if SimulationManager.get_physics_simulation_view() is not None else 'MISSING')
        logger.info('[live] mission: physics %.0f Hz (%d substeps per update, from USD '
                    'PhysxSceneAPI.timeStepsPerSecond), room colliders %d meshes / %d faces',
                    1 / physics_dt, substeps, len(self.collider_faces), sum(self.collider_faces.values()))
        return physics_dt

    def exit(self, summary: dict) -> None:
        """Strip the colliders and remove the PhysicsScene, in reverse order. Never raises.

        Call it only after the policy runner is closed: the articulation's views reference the scene.
        Records `physics_scene_removed` in `summary`, because a scene left behind is what makes the next
        pass in this process fail its render-latency probe, and a run has to be able to say so.
        """
        s = self.session
        if self.room_colliders_built:
            try:
                from sim.scene_builder.environment import room_unified
                stripped = room_unified.remove_collision_apis(s.stage, s.ctx_for_robot())
                logger.info('[live] mission: room colliders stripped from %d meshes', stripped)
            except Exception:  # noqa: BLE001 - teardown must not end the session
                logger.exception('[live] mission: stripping the room colliders failed')
            self.room_colliders_built = False
        if self.physics_built:
            try:
                from sim.scene_builder.robot import physics_stage
                removed = physics_stage.remove_physics_scene(s.stage, s.ctx_for_robot())
                logger.info('[live] mission: PhysicsScene removed from the stage (%s)',
                            'was there' if removed else 'was not there')
                summary['physics_scene_removed'] = bool(removed)
            except Exception:  # noqa: BLE001 - teardown must not end the session
                logger.exception('[live] mission: removing the PhysicsScene failed; '
                                 'later passes in this process will fail their render-latency probe')
                summary['physics_scene_removed'] = False
            self.physics_built = False
