"""What a robot asset carries, read out of its USD layer rather than walked on the stage. Needs pxr; no Kit.

Spot brings its own 13 colliders (a box on the body, capsules on the legs, spheres on the feet) and 13
visual meshes, and finding them needs care -- measured 2026-12-17, after three wrong readings. Each
`collisions` or `visuals` scope carries an *internal* reference to a root-level `/Flattened_Prototype_N`
prim, and those prototypes are `over` specs, so the geometry they contribute has no defining opinion. The
consequence:

  * a path lookup composes it: `/World/Robot/body/fl_foot/collisions/mesh_0` is a valid Sphere with
    `CollisionAPI`, under a plain reference as much as in the opened asset (13/13, verified both ways);
  * child *enumeration* skips it: `GetChildren`, `GetAllChildren` and even
    `Usd.PrimRange(root, Usd.PrimAllPrimsPredicate)` all return nothing, because USD does not enumerate
    undefined children.

PhysX resolves by path, which is why the bundled example walks. Any check of the robot's collision
geometry must therefore look the prims up by path -- the functions here read them from the asset's layer.
Counting colliders by traversal reports zero and says nothing about whether the robot can stand up. The
same holds for the visual meshes the LiDAR re-cast needs: `raycast.collect` walks with `Usd.PrimRange`,
which finds nothing under `/World/Robot` (measured 2026-12-18: 0 triangles), so listing the robot among
the re-cast roots does nothing on its own.
"""
from __future__ import annotations

from pxr import Sdf, UsdPhysics

# Prim types that carry geometry a camera or a LiDAR can see; anything else a prototype holds
# (materials under `Looks`, scopes) is not geometry.
GEOMETRY_TYPES = ('Mesh', 'Cube', 'Sphere', 'Capsule', 'Cylinder', 'Cone')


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

    What the LiDAR re-cast needs; see the module docstring for why they cannot be enumerated.
    """
    return robot_geometry_paths(asset_path, 'visuals')


def robot_colliders(stage, root: str, asset_path) -> list:
    """The robot's collider prims on `stage`, looked up by path under `root`.

    Returns only prims that exist and carry `CollisionAPI`, so a caller can compare the count with
    `robot_collider_paths()` to see whether any failed to compose.
    """
    prims = [stage.GetPrimAtPath(root + sub) for sub in robot_collider_paths(asset_path)]
    return [p for p in prims if p and p.HasAPI(UsdPhysics.CollisionAPI)]
