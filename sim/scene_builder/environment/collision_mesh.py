"""Physics collision mesh for the walking robot, from the same cleaned lab 3DGS as the LiDAR proxy.

Same geometry source, different parameters. `lidar_proxy.py` optimises for *ray intersection*: fine surface
detail and a closed backstop shell, so no ray escapes. This module optimises for *contact*:

  - the floor is replaced by one flat plane at `portal.ground_z`. The reconstructed floor has centimetre-scale
    scan ripple; a PhysX foot landing on it gets a different height and a noisy contact normal every step, and
    the RL gait (trained on flat ground) shakes or sinks. Everything below `floor_band_top_z` is discarded and
    the plane is inserted instead.
  - geometry is coarse. Contact generation does convex queries per step, so the triangle budget is far lower
    than the LiDAR proxy's. The density field is built on a larger voxel and small features are smoothed away.
  - reconstruction noise is not an obstacle. Floaters and thin shells become phantom walls that block the robot,
    and then "the path is blocked" is an artefact of the scan rather than a fact about the room. Only components
    at least `min_component_voxels` large survive, and the result is clipped to the measured room box.
  - the posts, the portal beam and the four walls are kept as real obstacles, since the reachability conclusion
    rests on them. They come from the measured portal geometry, not from the scan.

Output: one UsdGeom.Mesh per collider group in the portal frame, plus a JSON sidecar with the source hash and
parameters; regenerated only when they change. Hidden from cameras and from LiDAR (the LiDAR proxy already
answers for this geometry; two meshes would double every echo). Needs pxr (run inside Isaac Sim's python).
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter, label

from sim.scene_builder.authoring.prim_paths import is_splat_type
from sim.scene_builder.environment.lidar_proxy import surface_nets
from sim.scene_builder.environment.signatures import collision_mesh_signature, room_proxy_source


def _box_mesh(lo, hi):
    """Axis-aligned box as (8 vertices, 12 triangles). Outward winding is irrelevant: colliders are double-sided."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    verts = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = np.array([[a, b, c] for a, b, c, d in faces] + [[a, c, d] for a, b, c, d in faces])
    return verts, tris


def _merge(parts):
    """Concatenate (verts, tris) parts, offsetting indices."""
    verts, tris, offset = [], [], 0
    for v, t in parts:
        verts.append(v)
        tris.append(t + offset)
        offset += len(v)
    return np.vstack(verts), np.vstack(tris)


def _room_geometry(cfg, ground_z: float, bounds):
    """Floor plane and the four walls, from the measured room extent. Returns (verts, tris)."""
    (x0, y0, _), (x1, y1, z1) = bounds
    t = cfg['wall_thickness_m']
    ceil = z1 + t
    parts = [_box_mesh([x0 - t, y0 - t, ground_z - cfg['floor_thickness_m']], [x1 + t, y1 + t, ground_z])]
    if cfg['walls']:
        parts += [_box_mesh([x0 - t, y0 - t, ground_z], [x1 + t, y0, ceil]),      # -Y wall (≈2 cm from the track)
                  _box_mesh([x0 - t, y1, ground_z], [x1 + t, y1 + t, ceil]),      # +Y wall
                  _box_mesh([x0 - t, y0 - t, ground_z], [x0, y1 + t, ceil]),      # -X wall
                  _box_mesh([x1, y0 - t, ground_z], [x1 + t, y1 + t, ceil])]      # +X wall
    return _merge(parts)


def _portal_obstacles(measured, reg, ground_z: float):
    """Posts and beam from the measured portal, in the portal frame. These must be real: the robot must not walk
    through the gantry, and whether a route is feasible depends on the 1.716 m inner width."""
    origin = np.array(reg['origin_in_room'], float)
    p = measured['portal']
    px = p['x'] - origin[0]
    inner = p['pillar_inner_y']
    plus_y, minus_y = inner['plus_y'] - origin[1], inner['minus_y'] - origin[1]
    half = 0.5 * 0.17                                    # scanned post box is ~0.17 m deep in x (scanned_portal)
    beam_bottom = p['beam_underside_z'] - origin[2]
    beam_top = p['beam_top_z'] - origin[2]
    post_outer = 0.09                                    # post cross-section outward from the inner face
    parts = []
    for y_inner, sign in ((plus_y, +1.0), (minus_y, -1.0)):
        y_lo, y_hi = sorted((y_inner, y_inner + sign * post_outer))
        parts.append(_box_mesh([px - half, y_lo, ground_z], [px + half, y_hi, beam_bottom]))
    parts.append(_box_mesh([px - half, min(plus_y, minus_y), beam_bottom], [px + half, max(plus_y, minus_y), beam_top]))
    return _merge(parts)


def _scenario_obstacles(obstacles):
    """Configured test obstacles (config/robot.yaml scenario.obstacles): boxes that block the route on purpose."""
    parts = [_box_mesh(np.array(o['position_xyz_m'], float) - 0.5 * np.array(o['size_xyz_m'], float),
                       np.array(o['position_xyz_m'], float) + 0.5 * np.array(o['size_xyz_m'], float))
             for o in obstacles]
    return _merge(parts) if parts else (np.zeros((0, 3)), np.zeros((0, 3), int))


def _scan_obstacles(cfg, lab, ground_z: float):
    """Coarse mesh of everything in the room that is neither floor nor a measured structure: benches, cabinets,
    equipment. Returns (verts, tris, diagnostics)."""
    from pxr import Usd
    src = Path(cfg['_source'])
    stage = Usd.Stage.Open(str(src))
    prim = next(p for p in stage.Traverse() if is_splat_type(p.GetTypeName()))
    pos = np.asarray(prim.GetAttribute('positions').Get(), float)
    op = np.asarray(prim.GetAttribute('opacities').Get(), float)
    sc = np.asarray(prim.GetAttribute('scales').Get(), float).max(1)
    keep = (op >= cfg['min_opacity']) & (sc <= cfg['max_scale_m'])
    boxes = {b['name']: b for b in lab['background_cleanup']['restored_for_display']}
    for n in cfg['exclude_boxes']:                        # rails and the scanned portal: replaced by measured boxes
        b = boxes[n]
        keep &= ~np.all((pos >= np.array(b['min'])) & (pos <= np.array(b['max'])), 1)
    origin = np.array(lab['registration']['origin_in_room'], float)
    p = pos[keep] - origin
    w = op[keep]
    # Drop the floor band: it is replaced by the flat plane. Keep a margin above ground_z so that scan ripple
    # on the floor itself cannot survive as a bump.
    above = p[:, 2] > ground_z + cfg['floor_band_top_z']
    p, w = p[above], w[above]
    if len(p) == 0:
        return np.zeros((0, 3)), np.zeros((0, 3), int), dict(splats_used=0, components_removed=0, clipped=True)
    v = cfg['voxel_m']
    lo = np.percentile(p, 0.1, axis=0) - 4 * v
    hi = np.percentile(p, 99.9, axis=0) + 4 * v
    shape = np.ceil((hi - lo) / v).astype(int) + 1
    idx = np.floor((p - lo) / v).astype(int)
    ok = np.all((idx >= 0) & (idx < shape), 1)
    grid = np.zeros(shape, np.float32)
    np.add.at(grid, tuple(idx[ok].T), w[ok])
    field = gaussian_filter(grid, cfg['smooth_sigma_voxels'])
    occ = field > cfg['iso_density']
    ids, _ = label(occ)
    sizes = np.bincount(ids.ravel())
    small = sizes < cfg['min_component_voxels']
    small[0] = False
    field[small[ids]] = 0.0
    if not np.any(field > cfg['iso_density']):
        return np.zeros((0, 3)), np.zeros((0, 3), int), dict(splats_used=int(len(p)), components_removed=int(small.sum()))
    verts, quads = surface_nets(field, cfg['iso_density'], lo + 0.5 * v, v)
    tris = np.vstack([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]])
    used = np.unique(tris)
    remap = -np.ones(len(verts), np.int64)
    remap[used] = np.arange(len(used))
    verts, tris = verts[used], remap[tris]
    # Never let a collider sit below the flat floor: a foot could catch on it.
    verts[:, 2] = np.maximum(verts[:, 2], ground_z)
    return verts, tris, dict(splats_used=int(len(p)), components_removed=int(small.sum()), grid=shape.tolist())


def _crop(verts, tris, lo_xy, hi_xy, top_z):
    """Keep only triangles the robot could ever touch: inside the mission area and below `top_z`.

    This is where the contact budget is won. A coarser voxel cannot be used instead: the iso-surface bleeds
    outward by about half a voxel, which closes the gap the robot stands in (measured 2026-12-17 -- at 0.12 m
    voxels the clearance at both waypoints drops below what the body needs, so a reachable waypoint would read as
    blocked). Cropping removes geometry that is unreachable instead of degrading geometry that matters.
    """
    if len(tris) == 0:
        return verts, tris
    inside = (np.all((verts[:, :2] >= lo_xy) & (verts[:, :2] <= hi_xy), axis=1)) & (verts[:, 2] < top_z)
    keep = inside[tris].all(axis=1)
    tris = tris[keep]
    if len(tris) == 0:
        return np.zeros((0, 3)), np.zeros((0, 3), int)
    used = np.unique(tris)
    remap = -np.ones(len(verts), np.int64)
    remap[used] = np.arange(len(used))
    return verts[used], remap[tris]


def build(root: Path, lab: dict, robot: dict, portal: dict, *, resources=None, signature_lab: dict | None = None) -> dict:
    """lab/robot/portal: resolved config for file IO; signature_lab: YAML paths for the cache tag."""
    from pxr import Gf, Sdf, Usd, UsdGeom, Vt
    sig_lab = lab if signature_lab is None else signature_lab
    cfg = dict(robot['physics']['collision_mesh'])
    src = root / lab['background_cleanup']['output']
    dst = root / cfg['output']
    side = dst.with_suffix('.json')
    if resources is not None:
        resources.writable(dst)
        resources.writable(side)
    ground_z = float(portal['ground_z'])
    source = room_proxy_source(root, sig_lab)
    stat = src.stat()
    sig, tag = collision_mesh_signature(sig_lab, robot, source, stat.st_size, int(stat.st_mtime), ground_z)
    if dst.exists() and side.exists() and json.loads(side.read_text(encoding='utf-8')).get('tag') == tag:
        info = json.loads(side.read_text(encoding='utf-8'))
        print(f"  collision mesh: up to date ({(dst.relative_to(root) if dst.is_relative_to(root) else dst)}, {info['triangles']} triangles)")
        return info
    cfg['_source'] = str(src)
    scan_v, scan_t, diag = _scan_obstacles(cfg, lab, ground_z)
    # Crop the scan colliders to what the mission can reach: the route plus a margin, and below the robot's
    # reach. Geometry outside that can never be contacted, and costs contact budget for nothing.
    route = np.array([robot['dock']['position_xyz_m']] + [w['position_xyz_m'] for w in robot['waypoints']], float)
    margin = cfg['mission_area_margin_m']
    before = len(scan_t)
    scan_v, scan_t = _crop(scan_v, scan_t, route.min(0)[:2] - margin, route.max(0)[:2] + margin,
                           ground_z + cfg['ceiling_above_floor_m'])
    diag['scan_triangles_before_crop'] = int(before)
    diag['mission_area'] = [(route.min(0)[:2] - margin).round(3).tolist(),
                            (route.max(0)[:2] + margin).round(3).tolist()]
    # Measured room extent in the portal frame, for the floor plane and walls.
    stage = Usd.Stage.Open(str(src))
    prim = next(p for p in stage.Traverse() if is_splat_type(p.GetTypeName()))
    allp = np.asarray(prim.GetAttribute('positions').Get(), float) - np.array(sig_lab['registration']['origin_in_room'], float)
    lo_r, hi_r = np.percentile(allp, cfg['extent_percentiles'], axis=0)
    bounds = (lo_r, hi_r)
    groups = {
        'floor_and_walls': _room_geometry(cfg, ground_z, bounds),
        'portal': _portal_obstacles(lab['measured'], lab['registration'], ground_z),
        'scan': (scan_v, scan_t),
        'scenario': _scenario_obstacles(robot['scenario']['obstacles']),
    }
    dst.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.CreateNew(str(dst)) if not dst.exists() else Sdf.Layer.FindOrOpen(str(dst))
    layer.Clear()
    out = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(out, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(out, 1.0)
    root_prim = UsdGeom.Xform.Define(out, '/CollisionMesh')
    out.SetDefaultPrim(root_prim.GetPrim())
    counts = {}
    for name, (verts, tris) in groups.items():
        counts[name] = int(len(tris))
        if len(tris) == 0:
            continue
        mesh = UsdGeom.Mesh.Define(out, f'/CollisionMesh/{name}')
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(verts.astype(np.float32)))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(tris), 3, np.int32)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(tris.astype(np.int32).ravel()))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateDoubleSidedAttr(True)
        mesh.CreateExtentAttr([Gf.Vec3f(*verts.min(0).tolist()), Gf.Vec3f(*verts.max(0).tolist())])
        mesh.CreateDisplayColorAttr([Gf.Vec3f(0.2, 0.6, 0.3)])
    all_v, all_t = _merge([g for g in groups.values() if len(g[1])])
    layer.customLayerData = {'portal_sim:generator': 'sim/scene_builder/environment/collision_mesh.py',
                             'portal_sim:note': 'Physics colliders for the inspection robot; hidden from cameras and LiDAR'}
    layer.Save()
    info = dict(tag=tag, signature=sig, ground_z=ground_z, triangles_by_group=counts,
                vertices=int(len(all_v)), triangles=int(len(all_t)),
                bounds=[all_v.min(0).round(3).tolist(), all_v.max(0).round(3).tolist()], **diag)
    side.write_text(json.dumps(info, indent=1), encoding='utf-8', newline='\n')
    print(f"  collision mesh: built {(dst.relative_to(root) if dst.is_relative_to(root) else dst)} "
          f"({info['triangles']} triangles, {diag.get('components_removed', 0)} floaters removed, groups {counts})")
    return info
