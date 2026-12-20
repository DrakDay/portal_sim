"""PhysX setup for the inspection robot: the physics scene and the robot articulation. Needs pxr; no Kit.

This is the project's only physics. The cart is kinematic (its pose is set per update, see
`sim/acquisition/plan.py`), the nine instruments observe, and nothing else is dynamically simulated. The robot is
the exception the user required (2026-12-17): the gait must be simulated so that path feasibility and the pose an
image was taken from are real results rather than assumptions.

Rates. The bundled policy was trained at 500 Hz (`assets/platforms/spot/policies/physx_env.yaml` `dt: 0.002`) with
decimation 10, so the network is queried at 50 Hz. 500 Hz does not divide the 60 Hz project timeline, so the user
chose 8 substeps per update = 480 Hz: the timeline, the LiDAR cadence and every recording stay unchanged, and the
physics step is 4 % longer than the policy was trained with. That deviation is bounded by configuration
validation and must be checked against an actual gait, not assumed to be harmless.

Colliders. The room is one committed mesh (`environment/room_unified.py`), which applies the collision APIs
at build time so the saved scene carries them and a run does not have to re-author the stage. What the ROBOT
asset carries, and why it has to be read out of the layer rather than enumerated, is in
`sim/scene_builder/robot/robot_assets.py`; suspending the docked articulation is in
`sim/scene_builder/robot/hold.py`. Both are re-exported here, because this module was their only home until
2026-12-20 and the names read naturally from either place.
"""
from __future__ import annotations

from pxr import Gf, Usd, UsdGeom, UsdPhysics

from sim.scene_builder.authoring.usd_prims import quat_rpy_deg
from sim.scene_builder.robot.hold import DockedRobotHold
from sim.scene_builder.robot.robot_assets import (GEOMETRY_TYPES, robot_collider_paths, robot_colliders,
                                                  robot_geometry_paths, robot_visual_paths)

__all__ = ['DockedRobotHold', 'GEOMETRY_TYPES', 'add_robot', 'build_physics_scene', 'remove_physics_scene',
           'robot_collider_paths', 'robot_colliders', 'robot_geometry_paths', 'robot_visual_paths']


def build_physics_scene(stage, ctx):
    """The single PhysicsScene, with the substep rate the robot policy needs.

    Returns the physics dt, which is the timeline step divided by the configured substeps; it divides the
    timeline step exactly, so physics never lands between two timeline updates.
    """
    r = ctx.robot
    updates_hz = ctx.cfg['capture']['timeline']['updates_hz']
    substeps = r['physics']['substeps_per_update']
    physics_dt = 1.0 / (updates_hz * substeps)
    scene = UsdPhysics.Scene.Define(stage, ctx.paths.physics_scene)
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(r['physics']['gravity_m_s2'])
    # PhysX-specific settings live in their own schema, which ships in omni.usd.schema.physx rather than in the
    # core USD libraries; import it here so this module can be read and tested without it.
    from pxr import PhysxSchema
    physx = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    # Time stepping: PhysX is told the rate, and the runtime steps it `substeps` times per timeline update.
    physx.CreateTimeStepsPerSecondAttr().Set(float(updates_hz * substeps))
    physx.CreateEnableCCDAttr().Set(r['physics']['enable_ccd'])
    physx.CreateSolverTypeAttr().Set(r['physics']['solver'])
    scene.GetPrim().SetCustomDataByKey(
        'portal_sim:note',
        f'{updates_hz} Hz timeline x {substeps} substeps = {updates_hz * substeps} Hz physics; the bundled policy '
        f'was trained at 500 Hz (see sim/scene_builder/robot/physics_stage.py)')
    return physics_dt


def add_robot(stage, ctx) -> dict:
    """Reference the robot asset at its dock and record what it brought.

    The articulation, its joints and its colliders all come from the asset; nothing is authored here beyond the
    reference and the spawn pose. The collider count is recorded so a build fails loudly if a replacement asset
    carries none, instead of a robot that walks through the floor.
    """
    r = ctx.robot
    dock = r['dock']
    # Spawn the body above the floor with the legs hanging; it settles onto the floor when physics starts. The
    # policy's own env config does the same (`init_state.pos.z = 0.5`). Placing the body at floor level puts the
    # legs underneath the floor and the robot never stands up (measured 2026-12-17: it sat at the dock for 20 s
    # without walking, then walked as soon as it was spawned `spawn_height_m` higher).
    x, y, z = dock['position_xyz_m']
    spawn = (x, y, z + dock['spawn_height_m'])
    xform = UsdGeom.Xform.Define(stage, ctx.paths.robot)
    xform.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*spawn))
    xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat_rpy_deg(0.0, 0.0, dock['yaw_deg']))
    body_path = ctx.paths.robot_body()
    body = stage.DefinePrim(body_path, 'Xform')
    body.GetReferences().AddReference(ctx.rel(ctx.root / r['asset']))
    asset = ctx.root / r['asset']
    expected = robot_collider_paths(asset)
    colliders = robot_colliders(stage, body_path, asset)
    joints = [p for p in Usd.PrimRange(body, Usd.PrimAllPrimsPredicate) if 'Joint' in p.GetTypeName()]
    articulations = [p for p in Usd.PrimRange(body, Usd.PrimAllPrimsPredicate)
                     if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if not articulations:
        raise ValueError(f'{r["asset"]} carries no articulation root: it cannot be driven by a policy')
    if len(colliders) != len(expected):
        missing = set(expected) - {p.GetPath().pathString[len(body_path):] for p in colliders}
        raise ValueError(f'{r["asset"]}: {len(colliders)} of {len(expected)} colliders composed under {body_path}; '
                         f'missing {sorted(missing)[:3]}. Without them the robot falls through the floor.')
    body.SetCustomDataByKey('portal_sim:note',
                            'Inspection robot asset; articulation, joints and colliders come from the asset '
                            '(sim/scene_builder/robot/physics_stage.py)')
    return dict(articulation=[p.GetPath().pathString for p in articulations],
                joints=len(joints), colliders=len(colliders),
                collider_types=sorted({p.GetTypeName() for p in colliders}),
                spawn_xyz_m=[round(v, 6) for v in spawn], dock_yaw_deg=dock['yaw_deg'])


def remove_physics_scene(stage, ctx) -> bool:
    """Take the PhysicsScene back off the stage. Returns whether one was there.

    A dispatch that fails after the scene exists must leave none behind. With a PhysicsScene on the stage
    PhysX steps substeps inside every app.update(), which shifts the render-latency probe off the
    integer-update grid and fails EVERY subsequent pass of that process -- measured 2026-12-18, process
    live_20261218_181054: one failed dispatch, then four probe failures and zero scans kept.
    """
    path = ctx.paths.physics_scene
    if not stage.GetPrimAtPath(path):
        return False
    return bool(stage.RemovePrim(path))
