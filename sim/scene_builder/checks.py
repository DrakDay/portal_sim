"""Build-time checks: clearance against the swept envelope, single-cart composition, dimensions. Needs pxr."""
from __future__ import annotations

import numpy as np
from pxr import Usd, UsdGeom

from sim.scene_builder.authoring.prim_paths import is_splat_type
from sim.scene_builder.environment import room_unified


class SceneCheckError(RuntimeError):
    """The built stage violates a scene invariant."""


def aabb(stage, path, cache):
    r = cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
    return np.array(r.GetMin()), np.array(r.GetMax())


def gap(a, b):
    return float(np.linalg.norm(np.maximum(0, np.maximum(a[0] - b[1], b[0] - a[1]))))


def clearance_report(stage, ctx, sensors):
    P, S, paths = ctx.portal, ctx.sensors, ctx.paths
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=False)
    c, env_cfg = P["cart"], P["envelope"]
    cart_box = aabb(stage, paths.cart_component, cache)
    x_cart = P["cart"]["motion"]["start_x"]
    size = cart_box[1] - cart_box[0]
    half_y = max(c["width_y"] / 2, abs(cart_box[0][1]), abs(cart_box[1][1]))
    top = max(c["height"], cart_box[1][2])
    env = (np.array([-1e3, -half_y - env_cfg["lateral_tolerance"], cart_box[0][2]]),
           np.array([1e3, half_y + env_cfg["lateral_tolerance"], top + env_cfg["vertical_tolerance"]]))
    print(f"\n[geometry] test-cart mesh bbox {size[0]:.3f} x {size[1]:.3f} m, z {cart_box[0][2]:+.3f}..{cart_box[1][2]:.3f}"
          f" (config width {c['width_y']:.3f}, height {c['height']:.3f}); cart x = {x_cart:+.3f}")
    print(f"[geometry] swept envelope |y| <= {env[1][1]:.3f}, z <= {env[1][2]:.3f} "
          f"(uses the larger of config and mesh + tolerances {env_cfg['lateral_tolerance']}/{env_cfg['vertical_tolerance']})")
    parts = {p.GetName(): aabb(stage, str(p.GetPath()), cache)
             for p in stage.GetPrimAtPath(paths.cart_component).GetChildren()}
    items = {n: aabb(stage, paths.sensor_body(n), cache) for n in sensors}
    # The portal posts and beam: meshes of the unified room asset since 2026-12-18, not a subtree of their
    # own, so they are named by lab_room.room_unified.groups rather than found by walking a prim. The asset
    # wraps each member in an Xform of the same name ('.../Cube_021/Mesh'), so report the member's name.
    for path in room_unified.group_paths(stage, ctx, 'portal_frame'):
        parts_of = path.split('/')
        items[parts_of[-2] if parts_of[-1] == 'Mesh' else parts_of[-1]] = aabb(stage, path, cache)
    rows, intrusions = [], []
    print(f"{'item':<16}{'frame origin':<28}{'gap_env':>9}{'housing->cart':>15}{'origin->cart':>14}  nearest cart part")
    for n, box in items.items():
        o = np.array(sensors[n]["origin"]) if n in sensors else (box[0] + box[1]) / 2
        near = min(parts, key=lambda k: gap((o, o), parts[k]))
        r = dict(item=n, gap_envelope=gap(box, env), housing_to_cart=gap(box, cart_box),
                 origin_to_cart=gap((o, o), cart_box), nearest_part=near, origin_to_nearest=gap((o, o), parts[near]))
        rows.append(r)
        if r["gap_envelope"] == 0.0:
            intrusions.append(n)
        print(f"{n:<16}{str(np.round(o, 3)):<28}{r['gap_envelope']:>9.3f}{r['housing_to_cart']:>15.3f}"
              f"{r['origin_to_cart']:>14.3f}  {near} {r['origin_to_nearest']:.3f}")
    overlaps = [(a, b) for a in sensors for b in sensors if a < b and gap(items[a], items[b]) == 0.0]
    lidar_min = S["lidar"]["min_range_m"]
    lidar_ids = {n for n, s in sensors.items() if s["kind"] == "lidar"}
    near_lidar = [r for r in rows if r["item"] in lidar_ids and r["origin_to_cart"] < lidar_min]
    print(f"[check] envelope intrusions: {intrusions or 'none'}")
    print(f"[check] sensor housing overlaps: {overlaps or 'none'}")
    print(f"[check] LiDAR origin closer than min range {lidar_min} m to cart bbox: "
          f"{[r['item'] for r in near_lidar] or 'none'}")
    return dict(cart_bbox=[b.round(4).tolist() for b in cart_box], envelope=[e.round(4).tolist() for e in env],
                rows=[{k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()} for r in rows],
                intrusions=intrusions, overlaps=overlaps)


def check_single_mesh_cart(stage, paths):
    """The cart Xform holds exactly the component reference, and nothing under it is a Gaussian splat."""
    children = [p.GetName() for p in stage.GetPrimAtPath(paths.cart).GetChildren()]
    if children != [paths.cart_component_name]:
        raise SceneCheckError(f"{paths.cart}: expected only child {paths.cart_component_name!r}, found {children}")
    splats = [str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(paths.cart)) if is_splat_type(p.GetTypeName())]
    if splats:
        raise SceneCheckError(f"{paths.cart}: Gaussian splat prims under the mesh cart: {splats[:5]}")


def dimension_errors(report, portal) -> dict:
    bbox = np.asarray(report['cart_bbox'])
    return {'width': float(bbox[1, 1] - bbox[0, 1] - portal['cart']['width_y']),
            'top_above_rail': float(bbox[1, 2] - portal['cart']['height']),
            'overall_vs_requested': float(bbox[1, 0] - bbox[0, 0] - portal['requested_measurements']['overall_length'])}
