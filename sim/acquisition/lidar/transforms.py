"""Rigid transforms between the world and a moving body's own frame. Pure NumPy: no Isaac, USD or warp.

These are the arithmetic of the posed-body intersection in `sim/acquisition/lidar/raycast.py`: a mesh is
held in its own frame and the RAYS are brought to it, rather than the geometry being rebuilt per scan.
They live apart from that module because `raycast.py` imports warp at module scope and warp only loads
inside Kit, so the arithmetic could not be tested on its own -- the test fixture used to recompile the
head of raycast.py with `exec()` to reach it. A wrong transform gives plausible ranges in the wrong
place, which no smoke test catches, so it has to be checkable against hand-computed answers.
"""
from __future__ import annotations

import numpy as np


def rays_into_body(origins: np.ndarray, dirs: np.ndarray, pose: np.ndarray):
    """Take rays into a body's own frame. `pose` is world-from-body per ray (N, 4, 4), row-vector
    convention as USD writes it: rotation in the upper 3x3, translation in row 3.

    Row-vector means p_world = p_body @ R + t, so the inverse is p_body = (p_world - t) @ R.T -- and
    `einsum('nij,nj->ni', R, v)` computes R @ v, which is the same thing. The matrix therefore goes in
    as it comes from USD, NOT transposed; derived from USD's own output rather than reasoned about,
    after taking it the wrong way round first (2026-12-18).

    A rigid transform preserves distance, so a range measured in the body frame is a range in the world
    and the direction stays unit length -- nothing has to be rescaled on the way back.
    """
    rot = pose[:, :3, :3]
    return (np.einsum('nij,nj->ni', rot, origins - pose[:, 3, :3]),
            np.einsum('nij,nj->ni', rot, dirs))


def normals_into_world(normals: np.ndarray, pose: np.ndarray) -> np.ndarray:
    """Bring surface normals from a body's frame back into the world. Rotation only: a normal has no
    position, and a normal left in the body frame points the wrong way for anything that uses it.

    The forward map is the transpose of the inverse used by `rays_into_body` (see its note on USD's
    row-vector convention)."""
    return np.einsum('nij,nj->ni', np.swapaxes(pose[:, :3, :3], 1, 2), normals)


def world_from_body(x, y, z, yaw_rad) -> np.ndarray:
    """(N, 4, 4) world-from-body transforms for a body standing upright and turning about Z.

    Row-vector convention, as USD writes transforms and as `rays_into_body` expects:
    p_world = p_body @ M, with the translation in row 3. Derived from USD's own output
    (translate(1,2,0) + rotateZ(90) sends body +X to world +Y), so do not transpose it.
    """
    x, y, z, yaw_rad = (np.atleast_1d(np.asarray(v, float)) for v in (x, y, z, yaw_rad))
    out = np.tile(np.eye(4), (len(x), 1, 1))
    c, s = np.cos(yaw_rad), np.sin(yaw_rad)
    out[:, 0, 0], out[:, 0, 1] = c, s
    out[:, 1, 0], out[:, 1, 1] = -s, c
    out[:, 3, 0], out[:, 3, 1], out[:, 3, 2] = x, y, z
    return out
