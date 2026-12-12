"""Pure geometry helpers for the scene build (numpy only; no USD, no Isaac Sim).

Frames follow ROS conventions: body x forward, y left, z up; roll/pitch/yaw are fixed-axis angles in degrees.
"""
from __future__ import annotations

import math

import numpy as np


def rotmat_rpy_deg(r, p, y):
    """ROS-style fixed-axis roll/pitch/yaw (R = Rz(y) Ry(p) Rx(r)), column-vector convention."""
    r, p, y = (math.radians(v) for v in (r, p, y))
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    return rz @ ry @ rx


def quat_rpy_deg_wxyz(r, p, y) -> tuple[float, float, float, float]:
    """Quaternion (w, x, y, z) of rotmat_rpy_deg(r, p, y)."""
    r, p, y = (math.radians(v) / 2 for v in (r, p, y))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def ear_clip(poly):
    """Triangulate a simple polygon [(u, v), ...] of either winding -> list of index triples (CCW)."""
    pts = [np.array(p, float) for p in poly]
    area2 = sum(pts[i - 1][0] * pts[i][1] - pts[i][0] * pts[i - 1][1] for i in range(len(pts)))
    idx = list(range(len(pts))) if area2 > 0 else list(range(len(pts)))[::-1]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    tris = []
    while len(idx) > 3:
        for k in range(len(idx)):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = pts[i0], pts[i1], pts[i2]
            if cross(a, b, c) <= 1e-12:
                continue
            if any(cross(a, b, pts[j]) >= 0 and cross(b, c, pts[j]) >= 0 and cross(c, a, pts[j]) >= 0
                   for j in idx if j not in (i0, i1, i2)):
                continue
            tris.append((i0, i1, i2))
            idx.pop(k)
            break
        else:
            raise ValueError("ear_clip: polygon is not simple")
    tris.append(tuple(idx))
    return tris
