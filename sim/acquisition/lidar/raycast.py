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

from portal_core import profiling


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
        # Device buffers, grown to the largest cast and then reused. A pass casts this mesh hundreds of
        # times at a near-constant ray count (measured 2026-12-19: 422 casts, up to 128 256 rays), and
        # allocating five fresh Warp arrays each time cost more than the kernel itself.
        self._cap = 0
        self._buf: dict[str, wp.array] = {}
        # Pinned staging on the host: the kernel writes float32/int32, so a float64 landing area would
        # force a converting copy on every download. These hold the exact device dtypes.
        self._host: dict[str, np.ndarray] = {}

    def _reserve(self, n: int, device: str) -> None:
        if n <= self._cap:
            return
        self._cap = n
        self._buf = {'o': wp.zeros(n, dtype=wp.vec3, device=device),
                     'd': wp.zeros(n, dtype=wp.vec3, device=device),
                     't': wp.zeros(n, dtype=float, device=device),
                     'f': wp.zeros(n, dtype=int, device=device),
                     'n': wp.zeros(n, dtype=wp.vec3, device=device)}
        self._host = {'o': np.empty((n, 3), np.float32), 'd': np.empty((n, 3), np.float32)}

    def cast(self, o: np.ndarray, d: np.ndarray, max_t: float, device: str):
        n = len(o)
        if not self.n or not n:
            return np.full(n, -1.0), np.full(n, -1), np.zeros((n, 3))
        prof = profiling.get()
        with prof.span('raycast.upload', cat='sim', rays=n):
            self._reserve(n, device)
            b = self._buf
            # Cast into the staging arrays rather than letting wp.array() allocate: `o` and `d` are
            # float64 views, so this is the one conversion that has to happen.
            ho, hd = self._host['o'][:n], self._host['d'][:n]
            np.copyto(ho, o, casting='unsafe')
            np.copyto(hd, d, casting='unsafe')
            wp.copy(b['o'], wp.array(ho, dtype=wp.vec3, device='cpu', copy=False), count=n)
            wp.copy(b['d'], wp.array(hd, dtype=wp.vec3, device='cpu', copy=False), count=n)
        with prof.span('raycast.launch', cat='sim', rays=n):
            wp.launch(_cast, dim=n, inputs=[self.mesh.id, b['o'], b['d'], float(max_t),
                                            b['t'], b['f'], b['n']], device=device)
        with prof.span('raycast.download', cat='sim', rays=n):
            # Slice on the DEVICE, not after .numpy(): .numpy() copies the whole buffer to the host, so
            # reading a grown buffer whole would make a small cast pay for the largest one. The kernel
            # writes every element it is launched over, so rows past n are never read.
            return (b['t'][:n].numpy().astype(np.float64), b['f'][:n].numpy(),
                    b['n'][:n].numpy().astype(np.float64))


class SceneRaycaster:
    """Three kinds of geometry: static, the cart translated along X, and a body with a full pose.

    All three work the same way -- the mesh is held in its own frame and the RAY is transformed into that
    frame, rather than the geometry being rebuilt per scan. What differs is how much of a transform each
    needs:

      * static: none;
      * the cart: one number, the distance it has travelled along the rails at that ray's time;
      * a posed body: a full rigid transform, because it moves in two dimensions and turns.

    The third kind exists for the inspection robot (2026-12-18). The user requires every sensor to work
    while the robot walks its mission, and a walking robot cannot be treated as static: intersecting it
    where it was parked would put its returns in the wrong place entirely.
    """

    def __init__(self, stage, static_roots: list[str], cart_root: str | None, cart_x_now: float, device: str,
                 static_paths_extra: list[str] | None = None,
                 body_paths: list[str] | None = None, body_to_world_now: np.ndarray | None = None):
        """`static_paths_extra`: geometry named outright, for prims USD composes by path but does not
        enumerate (Spot's meshes hang off `over` prototypes; see physics_stage.robot_visual_paths).

        `body_paths` + `body_to_world_now`: the same geometry collected in the BODY's own frame instead,
        for a body whose pose is given per ray at cast time. Pass one or the other, not both: the robot is
        static geometry while it stands at its dock during a pass, and a posed body once it walks.
        """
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
        self.body_paths, self.body_owner = [], np.zeros(0, int)
        self.body = _Mesh(np.zeros((0, 3, 3)), device)
        if body_paths:
            # Collected once, in the body frame: world_to_body at collection time, so later casts only
            # have to supply where the body is now.
            to_body = np.linalg.inv(np.asarray(body_to_world_now, float)) if body_to_world_now is not None \
                else np.eye(4)
            btris, self.body_paths, self.body_owner = collect(stage, [], to_frame=to_body,
                                                              explicit_paths=body_paths)
            self.body = _Mesh(btris, device)
        # Path lookup tables, built once. cast() runs per scan and used to rebuild these object arrays
        # every time (measured 2026-12-19: the cart's is rebuilt on every scan of a pass).
        self._static_path_table = np.array(self.static_paths, dtype=object)
        self._cart_path_table = np.array(self.cart_paths, dtype=object)
        self._body_path_table = np.array(self.body_paths, dtype=object)

    def cast(self, origin: np.ndarray, dirs: np.ndarray, cart_x: np.ndarray | None, max_t: float,
             body_pose: np.ndarray | None = None):
        """Closest hit per ray. Returns range, unit normal, prim path per ray ('' = no hit).

        `body_pose`: (N, 4, 4) world-from-body transforms, one per ray, for the posed body. A ray is
        taken into the body's frame, intersected there, and its normal brought back -- the same trick the
        cart uses, with a rotation to undo as well as a translation.
        """
        prof = profiling.get()
        o = np.broadcast_to(origin, dirs.shape)
        with prof.span('raycast.static', cat='sim'):
            ts, fs, ns = self.static.cast(o, dirs, max_t, self.device)
        rng, nrm = ts.copy(), ns.copy()
        with prof.span('raycast.paths', cat='sim'):
            path = np.full(len(rng), '', dtype=object)
            hit = fs >= 0
            path[hit] = self._static_path_table[self.static_owner[fs[hit]]]
        if cart_x is not None and self.cart.n:
            with prof.span('raycast.cart', cat='sim'):
                oc = o.copy(); oc[:, 0] -= cart_x
                tc, fc, nc = self.cart.cast(oc, dirs, max_t, self.device)
                better = (tc >= 0) & ((rng < 0) | (tc < rng))
                rng[better], nrm[better] = tc[better], nc[better]
                path[better] = self._cart_path_table[self.cart_owner[fc[better]]]
        if body_pose is not None and self.body.n:
            rng, nrm, path = self._cast_body(o, dirs, body_pose, max_t, rng, nrm, path)
        return rng, nrm, path

    def _cast_body(self, o, dirs, pose, max_t, rng, nrm, path):
        """Intersect the posed body: ray into the body frame, hit there, normal back into the world."""
        ob, db = rays_into_body(o, dirs, pose)
        tb, fb, nb = self.body.cast(ob, db, max_t, self.device)
        better = (tb >= 0) & ((rng < 0) | (tb < rng))
        if better.any():
            rng = rng.copy(); nrm = nrm.copy()
            rng[better] = tb[better]
            nrm[better] = normals_into_world(nb[better], pose[better])
            path[better] = self._body_path_table[self.body_owner[fb[better]]]
        return rng, nrm, path


class BodyOccluders:
    """Per LiDAR side: sensor bodies (housing + os0 mesh) hidden from RTX that this LiDAR must still see (portal frame)."""

    def __init__(self, stage, roots_by_side: dict[str, list[str]], device: str):
        self.device = device
        self.meshes, self.paths, self.owner, self.roots = {}, {}, {}, dict(roots_by_side)
        self._path_table = {}
        for side, roots in roots_by_side.items():
            tris, self.paths[side], self.owner[side] = collect(stage, roots, include_invisible=True)
            self.meshes[side] = _Mesh(tris, device)
            self._path_table[side] = np.array(self.paths[side], dtype=object)   # built once, used per scan

    def summary(self) -> dict:
        return {side: dict(roots=self.roots[side], prims=self.paths[side], triangles=self.meshes[side].n) for side in self.meshes}

    def cast(self, side: str, origin: np.ndarray, dirs: np.ndarray, max_t: float):
        """Closest body hit per ray for that LiDAR. Returns range (-1 = no hit), unit normal, prim path ('' = no hit)."""
        with profiling.get().span('raycast.bodies', cat='sim', side=side):
            o = np.broadcast_to(origin, dirs.shape)
            t, f, nrm = self.meshes[side].cast(o, dirs, max_t, self.device)
            path = np.full(len(t), '', dtype=object)
            hit = f >= 0
            path[hit] = self._path_table[side][self.owner[side][f[hit]]]
            return t, nrm, path
