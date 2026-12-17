"""LiDAR-only room proxy mesh from the cleaned lab 3DGS (config/lab_room.yaml lidar_room_proxy).

Opacity-weighted splat-centre density on a voxel grid -> Gaussian smoothing -> iso-surface by naive surface nets
-> small connected components removed. Output: one UsdGeom.Mesh in the portal frame plus a JSON sidecar with the
source hash and parameters; regenerated only when they change. Needs pxr (run inside Isaac Sim's python).
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter, label
if __package__:
    from sim.scene_builder.environment.signatures import room_proxy_signature, room_proxy_source
    from sim.scene_builder.authoring.prim_paths import is_splat_type
else:
    from asset_signatures import room_proxy_signature, room_proxy_source
    from usd_paths import is_splat_type


def surface_nets(field: np.ndarray, iso: float, origin: np.ndarray, voxel: float):
    """Naive surface nets. Returns (vertices N x 3, quads M x 4). Grid points at origin + index * voxel."""
    inside = field > iso
    nx, ny, nz = field.shape
    cell_shape = (nx - 1, ny - 1, nz - 1)
    acc = np.zeros(cell_shape + (3,), np.float64)
    cnt = np.zeros(cell_shape, np.int32)
    edges = []                                                    # (axis, i, j, k) of sign-changing edges
    for a in range(3):
        sl0 = [slice(None)] * 3; sl1 = [slice(None)] * 3
        sl0[a] = slice(0, -1); sl1[a] = slice(1, None)
        f0, f1 = field[tuple(sl0)], field[tuple(sl1)]
        change = inside[tuple(sl0)] != inside[tuple(sl1)]
        ii = np.argwhere(change)
        t = (iso - f0[change]) / (f1[change] - f0[change])
        p = ii.astype(float)
        p[:, a] += t
        # each edge along axis a touches up to 4 cells: offsets -1/0 in the two other axes
        others = [b for b in range(3) if b != a]
        for d0 in (0, -1):
            for d1 in (0, -1):
                c = ii.copy()
                c[:, others[0]] += d0
                c[:, others[1]] += d1
                ok = np.all((c >= 0) & (c < np.array(cell_shape)), 1)
                np.add.at(acc, tuple(c[ok].T), p[ok])
                np.add.at(cnt, tuple(c[ok].T), 1)
        edges.append((a, ii))
    active = cnt > 0
    vid = -np.ones(cell_shape, np.int64)
    vid[active] = np.arange(int(active.sum()))
    verts = origin + acc[active] / cnt[active][:, None] * voxel
    quads = []
    for a, ii in edges:
        others = [b for b in range(3) if b != a]
        cs = []
        for d0, d1 in ((0, 0), (-1, 0), (-1, -1), (0, -1)):
            c = ii.copy()
            c[:, others[0]] += d0
            c[:, others[1]] += d1
            cs.append(c)
        ok = np.all([np.all((c >= 0) & (c < np.array(cell_shape)), 1) for c in cs], 0)
        q = np.stack([vid[tuple(c[ok].T)] for c in cs], 1)
        quads.append(q[np.all(q >= 0, 1)])
    return verts, np.vstack(quads)


def build(root: Path, lab: dict, *, resources=None, signature_lab: dict | None = None) -> dict:
    """lab: resolved paths for file IO; signature_lab: YAML paths for the cache tag (see gs_edit.ensure_derived)."""
    from pxr import Gf, Sdf, Usd, UsdGeom, Vt
    sig_lab = lab if signature_lab is None else signature_lab
    cfg = lab['lidar_room_proxy']
    src = root / lab['background_cleanup']['output']
    dst = root / cfg['output']
    side = dst.with_suffix('.json')
    if resources is not None:
        resources.writable(dst)
        resources.writable(side)
    boxes = {b['name']: b for b in lab['background_cleanup']['restored_for_display']}
    source = room_proxy_source(root, sig_lab)
    stat = src.stat()
    sig, tag = room_proxy_signature(sig_lab, source, stat.st_size, int(stat.st_mtime))
    if dst.exists() and side.exists() and json.loads(side.read_text(encoding='utf-8')).get('tag') == tag:
        info = json.loads(side.read_text(encoding='utf-8'))
        print(f"  lidar room proxy: up to date ({(dst.relative_to(root) if dst.is_relative_to(root) else dst)}, {info['triangles']} triangles)")
        return info
    stage = Usd.Stage.Open(str(src))
    prim = next(p for p in stage.Traverse() if is_splat_type(p.GetTypeName()))
    pos = np.asarray(prim.GetAttribute('positions').Get(), float)       # room frame
    op = np.asarray(prim.GetAttribute('opacities').Get(), float)
    sc = np.asarray(prim.GetAttribute('scales').Get(), float).max(1)
    keep = (op >= cfg['min_opacity']) & (sc <= cfg['max_scale_m'])
    for n in cfg['exclude_boxes']:
        b = boxes[n]
        keep &= ~np.all((pos >= np.array(b['min'])) & (pos <= np.array(b['max'])), 1)
    p = pos[keep] - np.array(lab['registration']['origin_in_room'], float)  # portal frame (yaw 0, checked below)
    if float(lab['registration']['yaw_deg']) != 0.0:
        raise ValueError(f"lab_room.registration.yaw_deg: room proxy assumes 0, got {lab['registration']['yaw_deg']}")
    v = cfg['voxel_m']
    lo = np.percentile(p, 0.1, axis=0) - 4 * v
    hi = np.percentile(p, 99.9, axis=0) + 4 * v
    shape = np.ceil((hi - lo) / v).astype(int) + 1
    idx = np.floor((p - lo) / v).astype(int)
    ok = np.all((idx >= 0) & (idx < shape), 1)
    grid = np.zeros(shape, np.float32)
    np.add.at(grid, tuple(idx[ok].T), op[keep][ok])
    field = gaussian_filter(grid, cfg['smooth_sigma_voxels'])
    occ = field > cfg['iso_density']
    lab_ids, n = label(occ)
    sizes = np.bincount(lab_ids.ravel())
    small = sizes < cfg['min_component_voxels']
    small[0] = False
    field[small[lab_ids]] = 0.0                                          # drop floaters before meshing
    verts, quads = surface_nets(field, cfg['iso_density'], lo + 0.5 * v, v)
    tris = np.vstack([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]])
    used = np.unique(tris)
    remap = -np.ones(len(verts), np.int64); remap[used] = np.arange(len(used))
    verts, tris = verts[used], remap[tris]
    # Backstop shell: floor, ceiling and four walls at robust extents of all splats (room is a box).
    allp = pos - np.array(lab['registration']['origin_in_room'], float)
    slo, shi = np.percentile(allp, cfg['shell_percentiles'], axis=0)
    c = np.array([[x, y, z] for x in (slo[0], shi[0]) for y in (slo[1], shi[1]) for z in (slo[2], shi[2])])
    faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    shell = np.array([[a, b, cc] for a, b, cc, d in faces] + [[a, cc, d] for a, b, cc, d in faces]) + len(verts)
    verts, tris = np.vstack([verts, c]), np.vstack([tris, shell])
    dst.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.CreateNew(str(dst)) if not dst.exists() else Sdf.Layer.FindOrOpen(str(dst))
    layer.Clear()
    out = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(out, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(out, 1.0)
    root_prim = UsdGeom.Xform.Define(out, '/RoomProxy')
    out.SetDefaultPrim(root_prim.GetPrim())
    mesh = UsdGeom.Mesh.Define(out, '/RoomProxy/mesh')
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(verts.astype(np.float32)))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(tris), 3, np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(tris.astype(np.int32).ravel()))
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateExtentAttr([Gf.Vec3f(*verts.min(0).tolist()), Gf.Vec3f(*verts.max(0).tolist())])
    mesh.CreateDisplayColorAttr([Gf.Vec3f(0.5, 0.5, 0.5)])
    layer.customLayerData = {'portal_sim:generator': 'sim/scene_builder/environment/lidar_proxy.py', 'portal_sim:note': 'LiDAR-only proxy; hidden from cameras'}
    layer.Save()
    info = dict(tag=tag, signature=sig, splats_used=int(keep.sum()), grid=shape.tolist(), components_removed=int(small.sum()),
                shell=[slo.round(3).tolist(), shi.round(3).tolist()],
                vertices=int(len(verts)), triangles=int(len(tris)), bounds=[verts.min(0).round(3).tolist(), verts.max(0).round(3).tolist()])
    side.write_text(json.dumps(info, indent=1), encoding='utf-8')
    print(f"  lidar room proxy: built {(dst.relative_to(root) if dst.is_relative_to(root) else dst)} ({info['triangles']} triangles, {info['components_removed']} floaters removed)")
    return info
