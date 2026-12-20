"""Suspending the docked robot's physics while a pass runs. Needs pxr (PhysxSchema); no Kit.

Separate from `physics_stage.py` because this is the one piece of robot physics a CAPTURE pass touches:
every pass holds the docked articulation, and only a dispatch builds a PhysicsScene or an articulation
driver. Keeping it apart means `sim/acquisition/session.py` imports the hold without pulling in the
scene-authoring code it never calls.
"""
from __future__ import annotations

from pxr import Sdf, Usd, UsdPhysics


class DockedRobotHold:
    """Suspend the docked articulation until mission colliders and its policy are ready.

    Absence of a PhysicsScene does not disable PhysX: playing the timeline still makes the
    asset's rigid bodies fall. A removable session sublayer carries the suspension, so every
    asset opinion survives for dispatch (including originally disabled bodies/joints), and
    geometry, materials and collision schemas stay intact and visible to sensors.

    An articulation is suspended as a whole, through PhysX's own
    `physxArticulation:articulationEnabled`. Its links must NOT be switched off one by one:
    PhysX refuses that outright -- "Setting rigidBodyEnabled to false is not supported if the
    rigid body is part of an articulation" for all 16 Spot links, measured 2026-12-19 in
    live_20261219_013113 when teardown re-held a robot PhysX had already parsed. The
    per-body switch is still what suspends a robot asset that carries no articulation root,
    and is kept for that case. Core UsdPhysics has no articulation-enable attribute at all
    (`ArticulationRootAPI.GetSchemaAttributeNames()` is empty), hence the PhysxSchema import.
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
                # Links of an articulation are governed by the switch above; disabling them
                # individually is rejected by PhysX and leaves the hold ineffective.
                if prim.HasAPI(UsdPhysics.RigidBodyAPI) and not articulations:
                    UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr(False)
                if prim.IsA(UsdPhysics.Joint):
                    UsdPhysics.Joint(prim).CreateJointEnabledAttr(False)

    def release(self) -> None:
        session = self.stage.GetSessionLayer()
        if self.layer.identifier in session.subLayerPaths:
            session.subLayerPaths.remove(self.layer.identifier)
