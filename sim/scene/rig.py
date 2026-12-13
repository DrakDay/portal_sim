"""Static rig: lights, optional ground, rails, portal frame, lab environment splat and LiDAR room proxy. Needs pxr."""
from __future__ import annotations

import math

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade

from sim import usd_paths
from sim.usd_geom import SIDES, cube, extrude, preview_surface, quat_rpy_deg, xform


def build_lights(stage, ctx):
    sc, paths = ctx.scene, ctx.paths
    UsdGeom.Scope.Define(stage, paths.lights)
    UsdLux.DomeLight.Define(stage, usd_paths.child(paths.lights, usd_paths.LIGHT_DOME)).CreateIntensityAttr(sc["dome_light_intensity"])
    sun = UsdLux.DistantLight.Define(stage, usd_paths.child(paths.lights, usd_paths.LIGHT_SUN))
    sun.CreateIntensityAttr(sc["sun_light_intensity"])
    sun.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat_rpy_deg(*sc["sun_light_rpy_deg"]))


def build_ground_and_rails(stage, ctx):
    P, sc, paths, col = ctx.portal, ctx.scene, ctx.paths, ctx.colors
    gz, r = P["ground_z"], P["rail"]
    # typed parents: visibility authored on an untyped prim is ignored, so the render_pass variants could not hide them
    xform(stage, paths.rails)
    if sc["ground"]:
        xform(stage, paths.ground)
        t = sc["ground_thickness"]
        sx, sy = sc["ground_size_xy"]
        cube(stage, usd_paths.child(paths.ground, usd_paths.GROUND_FLOOR), (0, 0, gz - t / 2), (sx, sy, t), col["floor"])
    x0, x1 = r["x_range"]
    profile = r['profile']
    head = r['head_width'] / 2; foot = profile['foot_width'] / 2; web = profile['web_width'] / 2
    h = r['height']; ht = profile['head_thickness']; ft = profile['foot_thickness']
    outline = [(-head, 0), (head, 0), (head, -ht), (web, -ht), (web, -h + ft), (foot, -h + ft),
               (foot, -h), (-foot, -h), (-foot, -h + ft), (-web, -h + ft), (-web, -ht), (-head, -ht)]
    for side, sgn in SIDES:
        yc = sgn * r['gauge'] / 2
        rail = extrude(stage, usd_paths.child(paths.rails, f'rail_{side}'), [(y + yc, z) for y, z in outline],
                       'x', (x0 + x1) / 2, x1 - x0, col["rail"], 'rail')
        mat = preview_surface(stage, usd_paths.child(paths.rails, f'steel_{side}'), profile['material'])
        UsdShade.MaterialBindingAPI.Apply(rail.GetPrim()).Bind(mat)


def build_portal_frame(stage, ctx):
    P, paths, frame_col = ctx.portal, ctx.paths, ctx.colors["frame"]
    pt, gz = P["portal"], P["ground_z"]
    yi = pt["post_inner_y"]
    beam_bot = pt["beam_underside_z"]
    beam_top = beam_bot + pt["beam_size_z"]
    xform(stage, paths.portal)
    xform(stage, paths.portal_frame)
    for side, sgn in SIDES:
        yc = yi[side] + sgn * pt["post_size_y"] / 2
        cube(stage, usd_paths.child(paths.portal_frame, f"post_{side}"), (0, yc, (gz + beam_top) / 2),
             (pt["post_size_x"], pt["post_size_y"], beam_top - gz), frame_col, "portal")
    y_out = (yi["left"] + pt["post_size_y"], yi["right"] - pt["post_size_y"])
    cube(stage, usd_paths.child(paths.portal_frame, "top_beam"), (0, sum(y_out) / 2, beam_bot + pt["beam_size_z"] / 2),
         (pt["beam_size_x"], y_out[0] - y_out[1], pt["beam_size_z"]), frame_col, "portal")
    # arch corner plates: region between post inner face, beam underside and the circular arc
    a = pt["arch"]
    y_mid = (yi["left"] + yi["right"]) / 2
    info = {}
    for side, sgn in SIDES:
        cy, cz, R = y_mid + sgn * a["center_offset_y"], a["center_z"], a["radius"]
        y_face = yi[side]
        z_meet = cz + math.sqrt(R ** 2 - (y_face - cy) ** 2)
        y_meet = cy + sgn * math.sqrt(R ** 2 - (beam_bot - cz) ** 2)
        th0, th1 = math.atan2(z_meet - cz, y_face - cy), math.atan2(beam_bot - cz, y_meet - cy)
        arc = [(cy + R * math.cos(t), cz + R * math.sin(t)) for t in np.linspace(th0, th1, a["segments"] + 1)]
        extrude(stage, usd_paths.child(paths.portal_frame, f"arch_{side}"), [(y_face, beam_bot)] + arc, "x", 0.0,
                a["thickness_x"], frame_col, "portal")
        info[side] = dict(meets_post_z=round(z_meet, 4), meets_beam_y=round(y_meet, 4))
    return info


def build_environment(stage, ctx):
    lab, paths = ctx.lab, ctx.paths
    reg = lab["registration"]
    env = UsdGeom.Xform.Define(stage, paths.environment)
    # p_portal = Rz(-yaw) (p_room - origin)
    env.AddRotateZOp().Set(-float(reg["yaw_deg"]))
    env.AddTranslateOp().Set(Gf.Vec3d(*(-np.array(reg["origin_in_room"], float)).tolist()))
    room = stage.DefinePrim(paths.environment_room(), "Xform")
    room.GetReferences().AddReference(ctx.rel(ctx.root / lab["background_cleanup"]["output"]))
    src = ctx.root / lab["source"]["dir"]
    cams = stage.DefinePrim(paths.environment_cameras(), "Scope")
    cams.GetReferences().AddReference(ctx.rel(src / lab["source"]["cameras"]))


def add_lidar_proxy(stage, ctx):
    """LiDAR-only room surfaces (portal frame); hidden from cameras via scene.camera_hidden_paths."""
    prim = stage.DefinePrim(ctx.paths.lidar_proxy_room(), "Xform")
    prim.GetReferences().AddReference(ctx.rel(ctx.root / ctx.lab["lidar_room_proxy"]["output"]))
    prim.SetCustomDataByKey("portal_sim:note", "LiDAR-only room proxy from the cleaned 3DGS (sim/room_proxy.py)")


def hide_for_camera(stage, roots):
    """Invisible to primary (camera) rays, still present for RTX LiDAR and clearance checks.

    Shadow blocking from infinite scene lights is handled separately by exclude_from_light_shadows() via
    collection:shadowLink (primvars:doNotCastShadows removes meshes from RTX LiDAR in Isaac Sim 6.2).
    """
    count = 0
    for root in roots:
        for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
            if prim.IsA(UsdGeom.Gprim):
                UsdGeom.PrimvarsAPI(prim).CreatePrimvar("hideForCamera", Sdf.ValueTypeNames.Bool).Set(True)
                count += 1
    return count


def exclude_from_light_shadows(stage, lights_root: str, excluded_paths) -> int:
    """Author scene lights' shadowLink exclusion targets explicitly without altering RTX LiDAR visibility.

    Uses SetTargets() (including for an empty list) so stronger layers such as live_session.py's session layer
    replace or clear baked root-layer exclusions when scene.shadow_excluded_paths is overridden.
    """
    root = stage.GetPrimAtPath(lights_root)
    if not root.IsValid():
        return 0
    targets = [Sdf.Path(p) for p in excluded_paths]
    count = 0
    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdLux.LightAPI):
            coll = UsdLux.LightAPI(prim).GetShadowLinkCollectionAPI()
            coll.CreateIncludeRootAttr(True)
            coll.CreateExcludesRel().SetTargets(targets)
            count += 1
    return count
