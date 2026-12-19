"""GPU ray casting against the LiDAR-visible meshes of the stage (warp), used to replace 3DGS returns.

RTX LiDAR returns from the 3DGS particle field jitter by centimetres to decimetres between scans and cannot be
hidden from the LiDAR alone. Capture (sim/acquisition/lidar/returns.py gs_returns step) keeps RTX returns from meshes and re-casts the rays that hit the 3DGS
against: static meshes (room proxy, rails, portal, housings; world frame) and the cart (cart frame, translated by
the planned cart x at each ray's own time). Needs Isaac Sim (pxr, warp).
BodyOccluders (audit A9): per LiDAR, the housings and os0 meshes of the other LiDARs, which RTX cannot show to one
LiDAR while hiding them from another; the lidar_bodies return step casts every ray against them.
"""
from __future__ import annotations

import numpy as np
import warp as wp
from pxr import Usd, UsdGeom


def _triangles(prim, xform: np.ndarray) -> np.ndarray:
    """World (or given frame) triangles of a Mesh or Cube prim, shape (T, 3, 3)."""
    if prim.IsA(UsdGeom.Mesh):
        m = UsdGeom.Mesh(prim)
        pts = np.asarray(m.GetPointsAttr().Get(), float)
        counts = np.asarray(m.GetFaceVertexCountsAttr().Get(), int)
        idx = np.asarray(m.GetFaceVertexIndicesAttr().Get(), int)
        starts = np.r_[0, np.cumsum(counts)[:-1]]
        tri = []
        for k in range(3, counts.max() + 1 if len(counts) else 3):        # fan triangulation per polygon size
            sel = counts == k
            if not sel.any():
                continue
            s = starts[sel]
            for j in range(1, k - 1):
                tri.append(np.stack([idx[s], idx[s + j], idx[s + j + 1]], 1))
        if not tri:
            return np.zeros((0, 3, 3))
        tris = pts[np.vstack(tri)]
    elif prim.IsA(UsdGeom.Cube):
        h = UsdGeom.Cube(prim).GetSizeAttr().Get() / 2
        c = np.array([[x, y, z] for x in (-h, h) for y in (-h, h) for z in (-h, h)], float)
        faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        tris = np.array([[c[a], c[b], c[d]] for a, b, cc, d in faces] + [[c[b], c[cc], c[d]] for a, b, cc, d in faces])
    else:
        return np.zeros((0, 3, 3))
    flat = tris.reshape(-1, 3)
    return ((np.c_[flat, np.ones(len(flat))] @ xform)[:, :3]).reshape(-1, 3, 3)


def collect(stage, roots: list[str], to_frame: np.ndarray | None = None, *,
            include_invisible: bool = False,
            explicit_paths: list[str] | None = None) -> tuple[np.ndarray, list[str], np.ndarray]:
    """Visible (or, with include_invisible, all) Mesh/Cube Gprims under roots -> triangles (T,3,3), prim path table,
    per-triangle path index."""
    tris, paths, owner = [], [], []

    def take(prim) -> None:
        """Add one Gprim's world triangles, if it has any and is visible."""
        if not prim.IsA(UsdGeom.Gprim):
            return
        if not include_invisible and UsdGeom.Imageable(prim).ComputeVisibility() == UsdGeom.Tokens.invisible:
            return
        m = np.asarray(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()), float)
        if to_frame is not None:
            m = m @ to_frame
        t = _triangles(prim, m)
        if len(t):
            tris.append(t)
            owner.append(np.full(len(t), len(paths)))
            paths.append(str(prim.GetPath()))

    # Geometry named outright, for assets USD composes by path but does not enumerate. Spot is one: every
    # `visuals` scope references a `/Flattened_Prototype_N` `over`, so Usd.PrimRange finds nothing under
    # /World/Robot (measured 2026-12-18: 0 triangles) and the robot would be invisible to the LiDAR while
    # the cameras see it perfectly well. sim/scene_builder/robot/physics_stage.robot_visual_paths() reads
    # the paths out of the asset layer, the same way the colliders are found (R3, 2026-12-17).
    for path in explicit_paths or ():
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            take(prim)

    for root in roots:
        r = stage.GetPrimAtPath(root)
        if not r.IsValid():
            continue
        for prim in Usd.PrimRange(r):
            take(prim)
    if not tris:
        return np.zeros((0, 3, 3)), paths, np.zeros(0, int)
    return np.vstack(tris), paths, np.concatenate(owner)


@wp.kernel
def _cast(mesh: wp.uint64, origins: wp.array(dtype=wp.vec3), dirs: wp.array(dtype=wp.vec3), max_t: float,
          out_t: wp.array(dtype=float), out_face: wp.array(dtype=int), out_n: wp.array(dtype=wp.vec3)):
    i = wp.tid()
    q = wp.mesh_query_ray(mesh, origins[i], dirs[i], max_t)
    if q.result:
        out_t[i] = q.t
        out_face[i] = q.face
        out_n[i] = q.normal
    else:
        out_t[i] = -1.0
        out_face[i] = -1


class _Mesh:
    def __init__(self, tris: np.ndarray, device: str):
        self.n = len(tris)
        if self.n:
            self.pts = wp.array(tris.reshape(-1, 3).astype(np.float32), dtype=wp.vec3, device=device)
            self.idx = wp.array(np.arange(3 * self.n, dtype=np.int32), dtype=int, device=device)
            self.mesh = wp.Mesh(points=self.pts, indices=self.idx)

    def cast(self, o: np.ndarray, d: np.ndarray, max_t: float, device: str):
        n = len(o)
        t, f = np.full(n, -1.0), np.full(n, -1)
        nrm = np.zeros((n, 3))
        if not self.n or not n:
            return t, f, nrm
        wo = wp.array(o.astype(np.float32), dtype=wp.vec3, device=device)
        wd = wp.array(d.astype(np.float32), dtype=wp.vec3, device=device)
        ot, of, on = (wp.zeros(n, dtype=float, device=device), wp.zeros(n, dtype=int, device=device),
                      wp.zeros(n, dtype=wp.vec3, device=device))
        wp.launch(_cast, dim=n, inputs=[self.mesh.id, wo, wd, float(max_t), ot, of, on], device=device)
        return ot.numpy().astype(float), of.numpy(), on.numpy().astype(float)


class SceneRaycaster:
    """Static meshes in the portal frame plus the cart in its own frame (translation along X only)."""

    def __init__(self, stage, static_roots: list[str], cart_root: str | None, cart_x_now: float, device: str,
                 static_paths_extra: list[str] | None = None):
        """`static_paths_extra`: geometry named outright, for prims USD composes by path but does not
        enumerate -- the inspection robot standing at its dock during a pass (2026-12-18)."""
        self.device = device
        tris, self.static_paths, self.static_owner = collect(stage, static_roots,
                                                             explicit_paths=static_paths_extra)
        self.static = _Mesh(tris, device)
        self.cart_paths, self.cart_owner = [], np.zeros(0, int)
        self.cart = _Mesh(np.zeros((0, 3, 3)), device)
        if cart_root:
            shift = np.eye(4); shift[3, 0] = -cart_x_now                     # row-vector convention: world -> cart
            ctris, self.cart_paths, self.cart_owner = collect(stage, [cart_root], to_frame=shift)
            self.cart = _Mesh(ctris, device)

    def cast(self, origin: np.ndarray, dirs: np.ndarray, cart_x: np.ndarray | None, max_t: float):
        """Closest hit per ray. Returns range, unit normal, prim path per ray ('' = no hit)."""
        o = np.broadcast_to(origin, dirs.shape)
        ts, fs, ns = self.static.cast(o, dirs, max_t, self.device)
        rng, nrm = ts.copy(), ns.copy()
        path = np.full(len(rng), '', dtype=object)
        hit = fs >= 0
        path[hit] = np.array(self.static_paths, dtype=object)[self.static_owner[fs[hit]]]
        if cart_x is not None and self.cart.n:
            oc = o.copy(); oc[:, 0] -= cart_x
            tc, fc, nc = self.cart.cast(oc, dirs, max_t, self.device)
            better = (tc >= 0) & ((rng < 0) | (tc < rng))
            rng[better], nrm[better] = tc[better], nc[better]
            cp = np.array(self.cart_paths, dtype=object)
            path[better] = cp[self.cart_owner[fc[better]]]
        return rng, nrm, path


class BodyOccluders:
    """Per LiDAR side: sensor bodies (housing + os0 mesh) hidden from RTX that this LiDAR must still see (portal frame)."""

    def __init__(self, stage, roots_by_side: dict[str, list[str]], device: str):
        self.device = device
        self.meshes, self.paths, self.owner, self.roots = {}, {}, {}, dict(roots_by_side)
        for side, roots in roots_by_side.items():
            tris, self.paths[side], self.owner[side] = collect(stage, roots, include_invisible=True)
            self.meshes[side] = _Mesh(tris, device)

    def summary(self) -> dict:
        return {side: dict(roots=self.roots[side], prims=self.paths[side], triangles=self.meshes[side].n) for side in self.meshes}

    def cast(self, side: str, origin: np.ndarray, dirs: np.ndarray, max_t: float):
        """Closest body hit per ray for that LiDAR. Returns range (-1 = no hit), unit normal, prim path ('' = no hit)."""
        o = np.broadcast_to(origin, dirs.shape)
        t, f, nrm = self.meshes[side].cast(o, dirs, max_t, self.device)
        path = np.full(len(t), '', dtype=object)
        hit = f >= 0
        path[hit] = np.array(self.paths[side], dtype=object)[self.owner[side][f[hit]]]
        return t, nrm, path
