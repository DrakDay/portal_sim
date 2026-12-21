"""The one room mesh on the stage: LiDAR reflector, robot collider and clearance geometry. Needs pxr.

Until 2026-12-18 the room reached the stage as two generated meshes -- `lidar_proxy.py` rebuilt an
iso-surface from the cleaned 3DGS for ray intersection, and `collision_mesh.py` rebuilt a coarser one with
a flattened floor for contact. Both are gone. The room is now one asset authored in Blender from the same
scan and committed to `assets/environments/projectroom/`, so this module only places it: there is nothing to reconstruct, and
no sidecar, because the asset is an input rather than a derived file.

What the one mesh has to satisfy, now that it answers for both roles (measured 2026-12-18 before the
migration, see config/scene/lab_room.yaml room_unified):

  - contact: the floor under the robot's lane is a single plane, so a foot lands at the same height every
    step and the flat-ground RL gait has nothing to trip on. That was the reason a separate, flattened
    collision mesh existed; the asset already satisfies it.
  - ray intersection: walls, pillars and the scanned structure are kept at full detail. The asset has no
    ceiling (the user removed it deliberately), so rays above about +16 degrees elevation escape and
    return nothing. The old proxy closed that off with a six-plane backstop shell; this one does not.

The rails and the portal members are meshes of this subtree rather than subtrees of their own, so the
things that used to tell them apart by prim path -- hit classes and thermal part rules -- now select them
by mesh name through `lab_room.room_unified.groups`.

Hidden from the cameras (the picture comes from the 3DGS) via scene.camera_hidden_paths, and excluded from
the lights' shadowLink, because a closed room shell otherwise blocks the dome and sun light.
"""
from __future__ import annotations

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics


def add_room_unified(stage, ctx):
    """Reference the unified room asset under scene.paths.room_unified, in the portal frame.

    The asset is authored in room coordinates, the same frame as the 3DGS, so the root Xform carries the
    same registration as build_environment(): p_portal = Rz(-yaw) (p_room - origin).
    """
    cfg, reg = ctx.lab['room_unified'], ctx.lab['registration']
    root = UsdGeom.Xform.Define(stage, ctx.paths.room_unified)
    root.AddRotateZOp().Set(-float(reg['yaw_deg']))
    root.AddTranslateOp().Set(Gf.Vec3d(*(-np.array(reg['origin_in_room'], float)).tolist()))
    prim = stage.DefinePrim(ctx.paths.room_unified_room(), 'Xform')
    prim.GetReferences().AddReference(ctx.rel(ctx.root / cfg['source']), cfg['root_prim'])
    prim.SetCustomDataByKey('portal_sim:note',
                            'Unified room mesh (lab_room.room_unified): LiDAR reflector, robot collider and '
                            'clearance geometry in one. Hidden from cameras; the picture comes from the 3DGS.')
    deactivate_asset_lights(stage, ctx)
    return prim


def deactivate_asset_lights(stage, ctx) -> list[str]:
    """Switch off the lights the Blender export left inside the room asset. Returns the paths deactivated.

    The asset ships two of its own (measured 2026-12-18, assets/environments/projectroom/room_unified.usdc):

      - `room/Light/Light`, a SphereLight at room (4.07, 2.55, 5.59), intensity 318. A point light high in
        one corner, so it casts hard directional shadows across the stage.
      - `room/env_light`, a DomeLight textured with `./textures/color_0C0C0C.exr` -- a near-black (#0C0C0C)
        environment that darkens every face the sun does not reach.

    Neither belongs to this project's lighting. scene.yaml's dome 600 / sun 300 were calibrated against the
    3DGS on 2026-12-11 (17 comparison views), and these two were not in that calibration: left on, they
    visibly darken the side of the scene away from the sun and add a shadow nobody configured.

    `shadow_excluded_paths` does not cover this. That mechanism excludes the room *from* the project's
    lights' shadowLink; these are lights of their own, inside the subtree it excludes.

    Deactivated rather than deleted: the asset is an input, so the stage states the override instead of the
    build editing what the scan shipped. The source `scene.usda` deactivates env_light the same way.
    """
    off = []
    for path in asset_light_paths(stage, ctx):
        stage.GetPrimAtPath(path).SetActive(False)
        off.append(path)
    return off


def asset_light_paths(stage, ctx) -> list[str]:
    """Paths of the lights inside the room asset, active or not (see `deactivate_asset_lights`)."""
    root = stage.GetPrimAtPath(ctx.paths.room_unified_room())
    if not root:
        raise ValueError(f'{ctx.paths.room_unified_room()} is not on the stage: add the room asset first')
    return [str(p.GetPath()) for p in Usd.PrimRange(root, Usd.PrimAllPrimsPredicate)
            if p.HasAPI(UsdLux.LightAPI)]


def group_paths(stage, ctx, group: str) -> list[str]:
    """Mesh prim paths forming one named group (lab_room.room_unified.groups).

    The asset wraps each member in an Xform of the same name ('.../Cube_016/Cube_016'), so only the meshes
    are returned -- the Xform carries no geometry and would be counted twice.

    Raises when a configured name is not on the stage: a silently empty group would drop the rails or the
    portal frame out of the clearance table without anything failing.
    """
    names = ctx.lab['room_unified']['groups'].get(group, ())
    root = stage.GetPrimAtPath(ctx.paths.room_unified_room())
    if not root:
        raise ValueError(f'{ctx.paths.room_unified_room()} is not on the stage: add the room asset first')
    found: dict[str, list[str]] = {name: [] for name in names}
    for prim in Usd.PrimRange(root, Usd.PrimAllPrimsPredicate):
        if prim.IsA(UsdGeom.Mesh) and _group_name_of(prim, found) is not None:
            found[_group_name_of(prim, found)].append(str(prim.GetPath()))
    missing = sorted(name for name, paths in found.items() if not paths)
    if missing:
        raise ValueError(f'lab_room.room_unified.groups.{group} names {missing}, which are no meshes under '
                         f'{ctx.paths.room_unified_room()}')
    return [path for name in names for path in found[name]]


def _group_name_of(prim, names) -> str | None:
    """The configured group member a mesh belongs to: itself or the Xform it is wrapped in."""
    for component in (prim.GetName(), prim.GetParent().GetName()):
        if component in names:
            return component
    return None


def add_collision_apis(stage, ctx) -> dict:
    """Make the room collidable: static colliders, no rigid body (the room does not move).

    `approximation = none` keeps the triangles as authored. A convex decomposition of a room shell would
    close the very gaps the robot has to walk through, which is what the reachability question is about.
    """
    root = stage.GetPrimAtPath(ctx.paths.room_unified_room())
    if not root:
        raise ValueError(f'{ctx.paths.room_unified_room()} is not on the stage: add the room asset first')
    counts = {}
    for prim in Usd.PrimRange(root, Usd.PrimAllPrimsPredicate):
        mesh = UsdGeom.Mesh(prim)
        if not mesh:
            continue
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set(UsdPhysics.Tokens.none)
        counts[str(prim.GetPath())] = len(mesh.GetFaceVertexCountsAttr().Get() or [])
    if not counts:
        raise ValueError(f'no meshes under {ctx.paths.room_unified_room()}')
    return counts


def remove_collision_apis(stage, ctx) -> int:
    """Strip the room's collision APIs again. Returns how many meshes were stripped.

    The counterpart of `add_collision_apis`, for a robot coming home or a dispatch that has to roll back what
    it authored: the room collides only while the robot walks, and leaving the APIs on would make a later
    `add_collision_apis` report a count that is not what it did.
    """
    root = stage.GetPrimAtPath(ctx.paths.room_unified_room())
    if not root:
        return 0
    stripped = 0
    for prim in Usd.PrimRange(root, Usd.PrimAllPrimsPredicate):
        if not UsdGeom.Mesh(prim):
            continue
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            prim.RemoveAPI(UsdPhysics.MeshCollisionAPI)
            prim.RemoveAPI(UsdPhysics.CollisionAPI)
            stripped += 1
    return stripped
