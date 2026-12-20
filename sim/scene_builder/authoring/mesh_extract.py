"""Triangles out of USD geometry. Needs pxr; no Kit.

Two places need the same thing and used to do it twice: the LiDAR re-cast
(`sim/acquisition/lidar/raycast.py`) intersects rays against the stage's meshes, and the robot's occupancy map
(`sim/scene_builder/robot/occupancy.py`) rasterises the room's. Both had their own fan triangulation of
UsdGeom.Mesh face-vertex arrays, and they disagreed in one respect that matters: the re-cast's grouped
faces by vertex count and triangulated each group with NumPy, while the occupancy map looped face by face
in Python.

Triangles, never vertices. Measured 2026-12-18: the lab floor is one box of eight vertices and six quads
spanning the whole room, so anything that works from vertices alone sees eight points and leaves the map
empty; the walls are the same.
"""
from __future__ import annotations

import numpy as np
from pxr import UsdGeom


def mesh_triangles(prim) -> np.ndarray:
    """(T, 3, 3) triangles of a UsdGeom.Mesh, in the prim's own LOCAL frame; empty when it has none.

    Fan triangulation per polygon, grouped by vertex count so each group is one vectorised index --
    quads, triangles and n-gons all handled, with no Python loop over faces.
    """
    m = UsdGeom.Mesh(prim)
    if not m:
        return np.zeros((0, 3, 3))
    pts = np.asarray(m.GetPointsAttr().Get() or [], float)
    counts = np.asarray(m.GetFaceVertexCountsAttr().Get() or [], int)
    idx = np.asarray(m.GetFaceVertexIndicesAttr().Get() or [], int)
    if not pts.size or not counts.size:
        return np.zeros((0, 3, 3))
    pts = pts.reshape(-1, 3)
    starts = np.r_[0, np.cumsum(counts)[:-1]]
    tri = []
    for k in range(3, int(counts.max()) + 1):            # fan triangulation per polygon size
        sel = counts == k
        if not sel.any():
            continue
        s = starts[sel]
        for j in range(1, k - 1):
            tri.append(np.stack([idx[s], idx[s + j], idx[s + j + 1]], 1))
    if not tri:
        return np.zeros((0, 3, 3))
    return pts[np.vstack(tri)]


def cube_triangles(prim) -> np.ndarray:
    """(12, 3, 3) triangles of a UsdGeom.Cube, in the prim's own local frame.

    The sensor housings are placeholder boxes, and a LiDAR ray has to hit them: a Cube carries a size and
    no points, so its corners are built here.
    """
    h = UsdGeom.Cube(prim).GetSizeAttr().Get() / 2
    c = np.array([[x, y, z] for x in (-h, h) for y in (-h, h) for z in (-h, h)], float)
    faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return np.array([[c[a], c[b], c[d]] for a, b, cc, d in faces]
                    + [[c[b], c[cc], c[d]] for a, b, cc, d in faces])


def gprim_triangles(prim, xform: np.ndarray) -> np.ndarray:
    """World (or given frame) triangles of a Mesh or Cube prim, (T, 3, 3); empty for anything else.

    `xform` is applied in the row-vector convention USD writes: p' = [p, 1] @ xform.
    """
    if prim.IsA(UsdGeom.Mesh):
        tris = mesh_triangles(prim)
    elif prim.IsA(UsdGeom.Cube):
        tris = cube_triangles(prim)
    else:
        return np.zeros((0, 3, 3))
    if not len(tris):
        return np.zeros((0, 3, 3))
    flat = tris.reshape(-1, 3)
    return ((np.c_[flat, np.ones(len(flat))] @ xform)[:, :3]).reshape(-1, 3, 3)
