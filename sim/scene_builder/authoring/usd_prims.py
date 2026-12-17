"""USD geometry authoring helpers shared by the scene build and the cart refinement (audit A2).

Needs pxr, i.e. Isaac Sim's Kit runtime must be started before this module is imported. Importing it has no other
side effects. Pure maths lives in sim/geometry.py.
"""
from __future__ import annotations

import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdSemantics, UsdShade, Vt

from sim.scene_builder.authoring.geometry import ear_clip, quat_rpy_deg_wxyz

SIDES = (("left", 1), ("right", -1))


def quat_rpy_deg(r, p, y) -> Gf.Quatd:
    w, x, yy, z = quat_rpy_deg_wxyz(r, p, y)
    return Gf.Quatd(w, Gf.Vec3d(x, yy, z))


def label(prim, cls):
    UsdSemantics.LabelsAPI.Apply(prim, "class").CreateLabelsAttr().Set([cls])


def xform(stage, path, translate=(0, 0, 0), quat: Gf.Quatd | None = None):
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, translate)))
    if quat is not None:
        x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat)
    return x


def cube(stage, path, center, size, color, cls=None, quat: Gf.Quatd | None = None):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.CreateExtentAttr([Gf.Vec3f(-0.5), Gf.Vec3f(0.5)])
    c.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    if quat is not None:
        c.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat)
    c.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if cls:
        label(c.GetPrim(), cls)
    return c


def box_rng(stage, path, xr, yr, zr, color, cls):
    return cube(stage, path, ((xr[0] + xr[1]) / 2, (yr[0] + yr[1]) / 2, (zr[0] + zr[1]) / 2),
                (xr[1] - xr[0], yr[1] - yr[0], zr[1] - zr[0]), color, cls)


def cylinder_y(stage, path, center, radius, length, color, cls, segments):
    """Explicit mesh cylinder along Y (implicit UsdGeom.Cylinder is tessellated coarsely by RTX)."""
    t = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    ring = [(radius * math.cos(a), radius * math.sin(a)) for a in t]          # (x, z)
    n = segments
    pts = [(x, -length / 2, z) for x, z in ring] + [(x, length / 2, z) for x, z in ring]
    counts = [n, n] + [4] * n
    ids = list(range(n)) + list(range(2 * n - 1, n - 1, -1))
    for k in range(n):
        k2 = (k + 1) % n
        ids += [k, k2, n + k2, n + k]
    m = mesh(stage, path, pts, counts, ids, color, cls)
    m.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    return m


def mesh(stage, path, points, counts, indices, color, cls):
    pts = np.asarray(points, float)
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in pts.tolist()]))
    m.CreateFaceVertexCountsAttr(counts)
    m.CreateFaceVertexIndicesAttr(indices)
    m.CreateExtentAttr([Gf.Vec3f(*pts.min(0).tolist()), Gf.Vec3f(*pts.max(0).tolist())])
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateDoubleSidedAttr(True)
    m.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    label(m.GetPrim(), cls)
    return m


def extrude(stage, path, outline, axis, c0, thickness, color, cls):
    """Prism from a 2-D outline. axis 'y': outline in (x, z); axis 'x': outline in (y, z)."""
    n = len(outline)
    lo, hi = c0 - thickness / 2, c0 + thickness / 2
    if axis == "y":
        pts = [(u, lo, v) for u, v in outline] + [(u, hi, v) for u, v in outline]
    else:
        pts = [(lo, u, v) for u, v in outline] + [(hi, u, v) for u, v in outline]
    counts, ids = [], []
    for a, b, c in ear_clip(outline):
        counts += [3, 3]
        ids += [a, c, b, n + a, n + b, n + c]
    for k in range(n):
        k2 = (k + 1) % n
        counts.append(4)
        ids += [k, k2, n + k2, n + k]
    return mesh(stage, path, pts, counts, ids, color, cls)


def preview_surface(stage, path, inputs: dict):
    """UsdPreviewSurface material; list values become color3f inputs, scalars float inputs."""
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, str(mat.GetPath()) + '/Shader')
    shader.CreateIdAttr('UsdPreviewSurface')
    for key, value in inputs.items():
        shader.CreateInput(key, Sdf.ValueTypeNames.Color3f if isinstance(value, list) else Sdf.ValueTypeNames.Float).Set(
            Gf.Vec3f(*value) if isinstance(value, list) else value)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    return mat
