"""Build the robot's occupancy map from the unified room mesh. Needs pxr; no Kit.

The map is the room seen from above at the robot's own body height: a cell is blocked when any triangle
of the room stands between the floor and the top of the body there. It is what
`portal_core/robot/navigation.py` plans on, and it is derived from the same asset the physics collides
with, so a route that the planner calls clear is clear to PhysX as well.

Triangles are rasterised, not vertices. Measured 2026-12-18: the lab floor is one box of eight vertices
and six quads spanning the whole room, so marking vertices alone marks eight cells and leaves the map
empty; the walls are the same. Each triangle therefore fills its own 2D bounding box, which is exact for
the axis-aligned boxes that make up the room and conservative for the scanned detail -- erring towards
"blocked", which is the safe direction for a robot. The triangulation itself is
`sim/scene_builder/authoring/mesh_extract.py`, shared with the LiDAR re-cast, which needs the same
triangles of the same assets.
"""
from __future__ import annotations

import math

import numpy as np
from pxr import Usd, UsdGeom

from portal_core.robot.navigation import OccupancyGrid
from sim.scene_builder.authoring import mesh_extract


def room_triangles(stage, lab_cfg: dict) -> np.ndarray:
    """(N, 3, 3) triangles of the room asset, in the portal frame.

    The asset is authored in room coordinates, so the same registration the stage applies is applied
    here: p_portal = Rz(-yaw) (p_room - origin).
    """
    reg = lab_cfg['registration']
    origin = np.asarray(reg['origin_in_room'], float)
    yaw = math.radians(float(reg['yaw_deg']))
    c, s = math.cos(-yaw), math.sin(-yaw)
    root = stage.GetPrimAtPath(lab_cfg['room_unified']['root_prim'])
    if not root:
        raise ValueError(f"{lab_cfg['room_unified']['root_prim']} is not in the room asset")
    cache = UsdGeom.XformCache()
    out = []
    for prim in Usd.PrimRange(root, Usd.PrimAllPrimsPredicate):
        # Triangulated by the shared helper, which groups faces by vertex count instead of looping over
        # them in Python (sim/scene_builder/authoring/mesh_extract.py). It returns LOCAL triangles; the
        # per-mesh world transform and the room -> portal registration are applied below, together.
        tris = mesh_extract.mesh_triangles(prim)
        if not len(tris):
            continue
        m = cache.GetLocalToWorldTransform(prim)
        xf = np.array([[m[0][0], m[0][1], m[0][2]],
                       [m[1][0], m[1][1], m[1][2]],
                       [m[2][0], m[2][1], m[2][2]]])
        world = tris.reshape(-1, 3) @ xf + np.array([m[3][0], m[3][1], m[3][2]])
        q = world - origin
        P = np.column_stack([q[:, 0] * c - q[:, 1] * s, q[:, 0] * s + q[:, 1] * c, q[:, 2]])
        out.append(P.reshape(-1, 3, 3))
    if not out:
        raise ValueError('the room asset has no triangles')
    return np.vstack(out)


def build_grid(triangles: np.ndarray, *, ground_z: float, body_height_m: float,
               cell_m: float, foot_clearance_m: float = 0.03) -> OccupancyGrid:
    """Occupancy of the room between the floor and the top of the body.

    `foot_clearance_m` keeps the floor itself out of the map: without it every cell with floor under it
    reads as an obstacle and nothing is walkable.
    """
    low = ground_z + foot_clearance_m
    high = ground_z + body_height_m
    xy = triangles[:, :, :2].reshape(-1, 2)
    x0 = float(math.floor(xy[:, 0].min() / cell_m) * cell_m)
    y0 = float(math.floor(xy[:, 1].min() / cell_m) * cell_m)
    nx = int(math.ceil((xy[:, 0].max() - x0) / cell_m))
    ny = int(math.ceil((xy[:, 1].max() - y0) / cell_m))

    z_lo = triangles[:, :, 2].min(axis=1)
    z_hi = triangles[:, :, 2].max(axis=1)
    in_band = (z_hi >= low) & (z_lo <= high)
    grid = np.zeros((ny, nx), dtype=np.uint8)
    for t in triangles[in_band]:
        i0 = int(np.clip(math.floor((t[:, 0].min() - x0) / cell_m), 0, nx - 1))
        i1 = int(np.clip(math.ceil((t[:, 0].max() - x0) / cell_m), 0, nx))
        j0 = int(np.clip(math.floor((t[:, 1].min() - y0) / cell_m), 0, ny - 1))
        j1 = int(np.clip(math.ceil((t[:, 1].max() - y0) / cell_m), 0, ny))
        grid[j0:max(j1, j0 + 1), i0:max(i1, i0 + 1)] = 1

    blocked = ''.join(''.join(str(v) for v in row) for row in grid.tolist())
    return OccupancyGrid(x0=x0, y0=y0, cell_m=cell_m, nx=nx, ny=ny, blocked=blocked)


def planning_grid(stage, ctx) -> OccupancyGrid:
    """The grid the mission plans on: built from the room asset, inflated for the robot's footprint.

    Inflation is half the body width plus the gait error, so a route the planner finds is one the robot
    can hold to. Measured 2026-12-18 with 0.60 m: 70 % of cells blocked, and all three legs of the
    configured mission still routable.
    """
    robot, lab = ctx.robot, ctx.lab
    nav = robot['mission']
    tris = room_triangles(stage, lab)
    grid = build_grid(tris, ground_z=ctx.portal['ground_z'],
                      body_height_m=robot['body_size_xyz_m'][2],
                      cell_m=nav['route_cell_m'])
    radius = 0.5 * robot['body_size_xyz_m'][1] + nav['arrive_tolerance_m']
    return grid.inflate(radius)
