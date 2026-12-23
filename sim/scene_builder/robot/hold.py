"""Suspending the docked robot's physics while a pass runs. Needs pxr (PhysxSchema); no Kit.

Separate from `physics_stage.py` because this is the one piece of robot physics every pass touches: every
pass holds the docked robot, and only a dispatch releases it and drives the articulation.
"""
from __future__ import annotations

from pxr import Sdf, Usd, UsdPhysics


class DockedRobotHold:
    """Hold the docked robot still until a dispatch releases it, and again once it is home.

    The session's PhysicsScene steps from the first play() to the end of the process (`physics_stage.build_physics_scene`),
    so the hold must keep a robot still under a running scene. A removable session sublayer carries it, so every asset
    opinion survives for dispatch (including originally disabled bodies/joints), and geometry, materials and collision
    schemas stay visible to sensors. Three switches, all on that sublayer:

    * `physxArticulation:articulationEnabled = False` suspends the articulation as a whole. PhysX refuses to switch its links
      off one by one ("Setting rigidBodyEnabled to false is not supported if the rigid body is part of an articulation",
      measured 2026-12-19). The per-body switch is kept for a robot asset without an articulation root. Core UsdPhysics has
      no articulation-enable attribute, hence PhysxSchema.
    * `kinematicEnabled = True` on every rigid body. With the articulation switch alone the robot fell 25.12 m over one pass
      (measured 2026-12-21, wip/explore/RUN_physics_clock.md P1). Kinematic links held it at 0.000 m
      (wip/explore/hold_candidates.py variant A).
    * Joints off.

    A hold or release after PhysX has parsed the stage takes effect only once the scene is re-parsed. The first hold, before
    play(), needs none; `sim/liveview/physics_lifecycle.py` re-parses after every later one.
    """

    def __init__(self, stage, root: str):
        self.stage, self.root = stage, root
        self.layer = Sdf.Layer.CreateAnonymous('docked_robot.usda')

    def hold(self) -> None:
        root = self.stage.GetPrimAtPath(self.root)
        if not root:
            return
        session = self.stage.GetSessionLayer()
        if self.layer.identifier not in session.subLayerPaths:
            session.subLayerPaths.insert(0, self.layer.identifier)
        from pxr import PhysxSchema              # as in configure_physics_scene: not at module scope
        prims = list(Usd.PrimRange(root))
        articulations = [p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        with Usd.EditContext(self.stage, self.layer):
            for prim in articulations:
                PhysxSchema.PhysxArticulationAPI.Apply(prim).CreateArticulationEnabledAttr(False)
            for prim in prims:
                if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    body = UsdPhysics.RigidBodyAPI(prim)
                    body.CreateKinematicEnabledAttr(True)
                    # Links of an articulation are governed by the switch above; disabling them
                    # individually is rejected by PhysX and leaves the hold ineffective.
                    if not articulations:
                        body.CreateRigidBodyEnabledAttr(False)
                if prim.IsA(UsdPhysics.Joint):
                    UsdPhysics.Joint(prim).CreateJointEnabledAttr(False)

    def release(self) -> None:
        session = self.stage.GetSessionLayer()
        if self.layer.identifier in session.subLayerPaths:
            session.subLayerPaths.remove(self.layer.identifier)
