"""PhysX setup for the inspection robot: the physics scene, the room colliders and the robot articulation.

This is the project's only physics. The cart is kinematic (its pose is set per update, see
`sim/acquisition/plan.py`), the nine instruments observe, and nothing else is dynamically simulated. The robot is
the exception the user required (2026-12-17): the gait must be simulated so that path feasibility and the pose an
image was taken from are real results rather than assumptions.

Rates. The bundled policy was trained at 500 Hz (`assets/robot/spot_policies/physx_env.yaml` `dt: 0.002`) with
decimation 10, so the network is queried at 50 Hz. 500 Hz does not divide the 60 Hz project timeline, so the user
chose 8 substeps per update = 480 Hz: the timeline, the LiDAR cadence and every recording stay unchanged, and the
physics step is 4 % longer than the policy was trained with. That deviation is bounded by configuration
validation and must be checked against an actual gait, not assumed to be harmless.

Colliders. The room colliders come from `environment/collision_mesh.py` as plain geometry; the collision APIs are
applied here, at build time, so the saved scene carries them and a run does not have to re-author the stage.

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


def robot_collider_paths(asset_path) -> list[str]:
    """Collider paths of a robot asset, relative to its default prim, read from the layer.

    Follows each `collisions` scope's internal reference into its prototype and takes the children the prototype
    defines. These are exactly the prims a path lookup composes but enumeration skips (see the module docstring).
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
            if child.name == 'collisions' and child.HasInfo('references'):
                for item in child.GetInfo('references').addedItems:
                    proto = layer.GetPrimAtPath(item.primPath)
                    if proto is not None:
                        out.extend(f'{here}/{g.name}' for g in proto.nameChildren)
            walk(child, here)

    walk(layer.GetPrimAtPath(f'/{default}'), '')
    return out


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


def add_collision_apis(stage, ctx) -> dict:
    """Make the room collision mesh collidable: static colliders, no rigid body (the room does not move).

    `approximation = none` keeps the triangles as authored. The mesh is already cropped and decimated for the
    contact budget (`environment/collision_mesh.py`), and a convex decomposition of a room shell would close the
    doorways and gaps the feasibility question is about.
    """
    root = stage.GetPrimAtPath(ctx.paths.collision_room())
    if not root:
        raise ValueError(f'{ctx.paths.collision_room()} is not on the stage: build the collision mesh first')
    counts = {}
    for prim in Usd.PrimRange(root, Usd.PrimAllPrimsPredicate):
        mesh = UsdGeom.Mesh(prim)
        if not mesh:
            continue
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set(UsdPhysics.Tokens.none)
        counts[prim.GetName()] = len(mesh.GetFaceVertexCountsAttr().Get() or [])
    if not counts:
        raise ValueError(f'no meshes under {ctx.paths.collision_room()}')
    return counts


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
