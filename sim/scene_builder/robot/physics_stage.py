"""PhysX setup for the inspection robot: the physics scene, the room colliders and the robot articulation.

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
at build time so the saved scene carries them and a run does not have to re-author the stage.

Spot brings its own 13 colliders (a box on the body, capsules on the legs, spheres on the feet), and finding them
needs care -- measured 2026-12-17, after three wrong readings. Each `collisions` scope carries an *internal*
reference to a root-level `/Flattened_Prototype_N` prim, and those prototypes are `over` specs, so the geometry
they contribute has no defining opinion. The consequence:

  * a path lookup composes it: `/World/Robot/body/fl_foot/collisions/mesh_0` is a valid Sphere with
    `CollisionAPI`, under a plain reference as much as in the opened asset (13/13, verified both ways);
  * child *enumeration* skips it: `GetChildren`, `GetAllChildren` and even
    `Usd.PrimRange(root, Usd.PrimAllPrimsPredicate)` all return nothing, because USD does not enumerate
    undefined children.

PhysX resolves by path, which is why the bundled example walks. Any check of the robot's collision geometry must
therefore look the prims up by path -- `robot_collider_paths()` below reads them from the asset's layer. Counting
colliders by traversal reports zero and says nothing about whether the robot can stand up.
"""
from __future__ import annotations

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from sim.scene_builder.authoring.usd_prims import quat_rpy_deg

# Prim types that carry geometry a camera or a LiDAR can see; anything else a prototype holds
# (materials under `Looks`, scopes) is not geometry.
GEOMETRY_TYPES = ('Mesh', 'Cube', 'Sphere', 'Capsule', 'Cylinder', 'Cone')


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


def robot_geometry_paths(asset_path, scope: str) -> list[str]:
    """Geometry paths under every `scope` of a robot asset, relative to its default prim, read from the layer.

    Follows each scope's internal reference into its prototype and takes the children the prototype defines.
    These are exactly the prims a path lookup composes but enumeration skips (see the module docstring).

    `scope` is 'collisions' for what PhysX collides with, or 'visuals' for what a camera or a LiDAR sees.
    Measured 2026-12-18: Spot carries 13 of each, and both are built the same way -- a scope referencing a
    `/Flattened_Prototype_N` `over` whose `mesh_0` child is a defined Mesh.
    """
    layer = Sdf.Layer.FindOrOpen(str(asset_path))
    if layer is None:
        raise ValueError(f'cannot open robot asset layer: {asset_path}')
    default = layer.defaultPrim
    if not default:
        raise ValueError(f'{asset_path} declares no defaultPrim')
    out: list[str] = []

    def walk(spec, path: str) -> None:
        for child in spec.nameChildren:
            here = f'{path}/{child.name}'
            if child.name == scope and child.HasInfo('references'):
                for item in child.GetInfo('references').addedItems:
                    proto = layer.GetPrimAtPath(item.primPath)
                    if proto is None:
                        continue
                    # A prototype carries its geometry beside a `Looks` scope of materials; only the
                    # geometry is wanted. Measured 2026-12-18: taking every child gave 26 'visual' paths
                    # for 13 meshes, half of them shading.
                    out.extend(f'{here}/{g.name}' for g in proto.nameChildren
                               if g.typeName in GEOMETRY_TYPES)
            walk(child, here)

    walk(layer.GetPrimAtPath(f'/{default}'), '')
    return out


def robot_collider_paths(asset_path) -> list[str]:
    """Collider paths of a robot asset, relative to its default prim."""
    return robot_geometry_paths(asset_path, 'collisions')


def robot_visual_paths(asset_path) -> list[str]:
    """Visual mesh paths of a robot asset, relative to its default prim.

    What the LiDAR re-cast needs. `raycast.collect` walks with `Usd.PrimRange`, which finds nothing under
    the robot (measured 2026-12-18: 0 triangles from `/World/Robot`), so listing the robot among the
    re-cast roots does nothing on its own -- the paths have to come from the layer, as the colliders' do.
    """
    return robot_geometry_paths(asset_path, 'visuals')


def robot_colliders(stage, root: str, asset_path) -> list:
    """The robot's collider prims on `stage`, looked up by path under `root`.

    Returns only prims that exist and carry `CollisionAPI`, so a caller can compare the count with
    `robot_collider_paths()` to see whether any failed to compose.
    """
    prims = [stage.GetPrimAtPath(root + sub) for sub in robot_collider_paths(asset_path)]
    return [p for p in prims if p and p.HasAPI(UsdPhysics.CollisionAPI)]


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
