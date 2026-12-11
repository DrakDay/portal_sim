"""Build the lab rail-cart inspection portal scene -> assets/portal_scene.usd (+ .json sidecar).

World frame = portal frame (CLAUDE.md): origin = portal section x track centreline, z = 0 rail top, +X travel, +Y left.

Contents (everything from config/*.yaml):
  /World/Lights                      dome + sun
  /World/Ground/floor                lab floor (z = portal.ground_z)
  /World/Rails/rail_{left,right}     semantic "rail"
  /World/Portal/frame/...            posts, top beam, arch corner plates (semantic "portal")
  /World/Portal/sensors/<name>       sensor frame Xforms (portal_sim:frame_id = portal/<name>)
        body                         placeholder housing (occluder / clearance checks)
        camera                       USD Camera for rgb_top / thermal_* (looks along body +X)
  /World/Cart                        cart Xform (kinematic; translate x = cart position)
        test/...                     mesh cart from config/cart_model.yaml (wheel/axle/bearing/body)
        display                      splat cart (config/lab_room.yaml cart_display), semantic "display_cart"
  /World/Environment                 lab-room splat with the cart hollowed out, moved into the portal frame
        room, ReferenceCameras       (the colleague's capture cameras, for validation renders)
  /World/Presentation/camera         audience camera for the live dashboard (config/presentation.yaml), not a sensor
  variant set /World{render_pass = display | test | overlay}  - see config/portal.yaml scene

Run:  & E:\\App\\isaacsim\\python.bat scripts\\scene.py [--rebuild-gs] [--no-preview]
The preview renders rgb_top in both passes and the thermal cameras in the test pass to preview/scene/,
and prints per-camera frame counts / sim time / anomalies (black frames, missing semantic classes).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--rebuild-gs", action="store_true", help="force regeneration of the derived splat files")
ap.add_argument("--no-preview", action="store_true", help="skip the smoke-test renders")
ap.add_argument("--preview-scale", type=float, default=0.5, help="preview resolution = sensor resolution x this")
ap.add_argument("--rt-subframes", type=int, default=16)
ap.add_argument("--warmup-updates", type=int, default=60, help="app updates after opening the stage")
ap.add_argument("--max-render-attempts", type=int, default=8, help="re-render until expected classes appear")
ap.add_argument("--splat-max-renders", type=int, default=200,
                help="display pass: cheap renders allowed for the splat to stream in before giving up (observed ~30-40)")
args, _unknown = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import yaml  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdSemantics, Vt  # noqa: E402

sys.path.insert(0, str(ROOT / "scripts"))
import gs_edit  # noqa: E402
import presentation  # noqa: E402

CFG_FILES = {k: ROOT / "config" / f"{k}.yaml" for k in ("portal", "sensors", "cart_model", "lab_room", "presentation")}
CFG = {k: yaml.safe_load(p.read_text(encoding="utf-8")) for k, p in CFG_FILES.items()}
P, S, CM, LAB = CFG["portal"], CFG["sensors"], CFG["cart_model"], CFG["lab_room"]
OUT = ROOT / P["scene"]["output"]
SIDES = (("left", 1), ("right", -1))

# cosmetic display colours only (no physical meaning)
WHITE, RED, STEEL, GREEN = (0.85, 0.85, 0.82), (0.70, 0.08, 0.08), (0.35, 0.35, 0.37), (0.15, 0.60, 0.20)
FRAME_COL, RAIL_COL, FLOOR_COL = (0.12, 0.12, 0.13), (0.45, 0.45, 0.50), (0.50, 0.50, 0.50)
SENSOR_COL = {"rgb": (1.0, 0.85, 0.1), "thermal": (0.95, 0.25, 0.15), "lidar": (0.1, 0.55, 1.0), "acoustic": (0.2, 0.8, 0.3)}


# ============================================================ math helpers
def rotmat_rpy_deg(r, p, y):
    """ROS-style fixed-axis roll/pitch/yaw (R = Rz(y) Ry(p) Rx(r)), column-vector convention."""
    r, p, y = (math.radians(v) for v in (r, p, y))
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    return rz @ ry @ rx


def quat_rpy_deg(r, p, y) -> Gf.Quatd:
    r, p, y = (math.radians(v) / 2 for v in (r, p, y))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return Gf.Quatd(cr * cp * cy + sr * sp * sy,
                    Gf.Vec3d(sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy))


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


# ============================================================ USD authoring helpers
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


def rel(target: Path) -> str:
    return "./" + os.path.relpath(target, OUT.parent).replace("\\", "/")


# ============================================================ scene parts
def build_lights(stage):
    sc = P["scene"]
    UsdGeom.Scope.Define(stage, "/World/Lights")
    UsdLux.DomeLight.Define(stage, "/World/Lights/dome").CreateIntensityAttr(sc["dome_light_intensity"])
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/sun")
    sun.CreateIntensityAttr(sc["sun_light_intensity"])
    sun.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat_rpy_deg(*sc["sun_light_rpy_deg"]))


def build_ground_and_rails(stage):
    gz, r, sc = P["ground_z"], P["rail"], P["scene"]
    # typed parents: visibility authored on an untyped prim is ignored, so the render_pass variants could not hide them
    xform(stage, "/World/Rails")
    if sc["ground"]:
        xform(stage, "/World/Ground")
    room = sc.get("room_box")
    if sc["ground"]:
        t = sc["ground_thickness"]
        if room:                                   # floor covers the room footprint
            (x0r, x1r), (y0r, y1r) = room["x"], room["y"]
            cube(stage, "/World/Ground/floor", ((x0r + x1r) / 2, (y0r + y1r) / 2, gz - t / 2), (x1r - x0r, y1r - y0r, t), FLOOR_COL)
        else:
            sx, sy = sc["ground_size_xy"]
            cube(stage, "/World/Ground/floor", (0, 0, gz - t / 2), (sx, sy, t), FLOOR_COL)
    if room:                                       # simplified lab walls + ceiling for the test pass (LiDAR / thermal)
        xform(stage, "/World/Room")
        (x0r, x1r), (y0r, y1r), zc, w = room["x"], room["y"], room["ceiling_z"], room["wall_thickness"]
        h, cx, cy = zc - gz, (x0r + x1r) / 2, (y0r + y1r) / 2
        wall_col = (0.78, 0.78, 0.76)
        for name, c, size in (("wall_x_min", (x0r - w / 2, cy, gz + h / 2), (w, y1r - y0r, h)),
                              ("wall_x_max", (x1r + w / 2, cy, gz + h / 2), (w, y1r - y0r, h)),
                              ("wall_y_min", (cx, y0r - w / 2, gz + h / 2), (x1r - x0r, w, h)),
                              ("wall_y_max", (cx, y1r + w / 2, gz + h / 2), (x1r - x0r, w, h)),
                              ("ceiling", (cx, cy, zc + w / 2), (x1r - x0r, y1r - y0r, w))):
            cube(stage, f"/World/Room/{name}", c, size, wall_col, "room")
        lt = room.get("light")
        if lt:                                     # the closed room blocks the dome / sun: ceiling light inside
            sl = UsdLux.SphereLight.Define(stage, "/World/Room/ceiling_light")
            sl.CreateRadiusAttr(float(lt["radius"]))
            sl.CreateIntensityAttr(float(lt["intensity"]))
            sl.AddTranslateOp().Set(Gf.Vec3d(*map(float, lt["position"])))
    x0, x1 = r["x_range"]
    for side, sgn in SIDES:
        cube(stage, f"/World/Rails/rail_{side}", ((x0 + x1) / 2, sgn * r["gauge"] / 2, -r["height"] / 2),
             (x1 - x0, r["head_width"], r["height"]), RAIL_COL, "rail")


def build_portal_frame(stage):
    pt, gz = P["portal"], P["ground_z"]
    yi = pt["post_inner_y"]
    beam_bot = pt["beam_underside_z"]
    beam_top = beam_bot + pt["beam_size_z"]
    xform(stage, "/World/Portal")
    xform(stage, "/World/Portal/frame")
    for side, sgn in SIDES:
        yc = yi[side] + sgn * pt["post_size_y"] / 2
        cube(stage, f"/World/Portal/frame/post_{side}", (0, yc, (gz + beam_top) / 2),
             (pt["post_size_x"], pt["post_size_y"], beam_top - gz), FRAME_COL, "portal")
    y_out = (yi["left"] + pt["post_size_y"], yi["right"] - pt["post_size_y"])
    cube(stage, "/World/Portal/frame/top_beam", (0, sum(y_out) / 2, beam_bot + pt["beam_size_z"] / 2),
         (pt["beam_size_x"], y_out[0] - y_out[1], pt["beam_size_z"]), FRAME_COL, "portal")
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
        extrude(stage, f"/World/Portal/frame/arch_{side}", [(y_face, beam_bot)] + arc, "x", 0.0,
                a["thickness_x"], FRAME_COL, "portal")
        info[side] = dict(meets_post_z=round(z_meet, 4), meets_beam_y=round(y_meet, 4))
    return info


def build_test_cart(stage, root="/World/Cart/test"):
    """Mesh cart in cart-local coordinates (origin = mid-axle x track centreline, z = 0 rail top)."""
    sem = CM["semantic"]
    W, A, B, F = CM["wheel"], CM["axle"], CM["bearing"], CM["side_frame"]
    BO, EB = CM["bolster"], CM["electronics_box"]
    xform(stage, root)
    zc = W["tread_radius"]
    for n, xa in enumerate(A["x"], start=1):
        cylinder_y(stage, f"{root}/axle_{n}", (xa, 0, zc), A["radius"], 2 * A["half_length"], STEEL, sem["axle"],
                   A["segments"])
        for side, sgn in SIDES:
            cylinder_y(stage, f"{root}/wheel_{n}_{side}", (xa, sgn * W["center_y"], zc), W["tread_radius"],
                       W["width"], RED, sem["wheel"], W["segments"])
            yf = sgn * (W["center_y"] - W["width"] / 2 - W["flange_thickness"] / 2)   # flange on the inner side
            cylinder_y(stage, f"{root}/wheel_{n}_{side}_flange", (xa, yf, zc), W["flange_radius"],
                       W["flange_thickness"], STEEL, sem["wheel"], W["segments"])
            b0, b1 = B["y_range"]
            cylinder_y(stage, f"{root}/bearing_{n}_{side}", (xa, sgn * (b0 + b1) / 2, zc), B["radius"], b1 - b0,
                       WHITE, sem["bearing"], B["segments"])
    # bow-shaped side frames: rear arm, front arm, and the top / bottom bars around the centre window
    top, bot = F["top_profile"], F["bottom_profile"]
    wx0, wx1 = F["window_x"]

    def zi(prof, x):
        return float(np.interp(x, [p[0] for p in prof], [p[1] for p in prof]))

    for side, sgn in SIDES:
        yc, t = sgn * F["center_y"], F["thickness"]
        arm_rear = ([p for p in top if p[0] <= wx0] + [[wx0, zi(top, wx0)], [wx0, zi(bot, wx0)]]
                    + [p for p in bot if p[0] <= wx0][::-1])
        arm_front = ([[wx1, zi(top, wx1)]] + [p for p in top if p[0] >= wx1] + [p for p in bot if p[0] >= wx1][::-1]
                     + [[wx1, zi(bot, wx1)]])
        for name, ol in (("arm_rear", arm_rear), ("arm_front", arm_front)):
            ol = [tuple(p) for i, p in enumerate(ol) if i == 0 or tuple(p) != tuple(ol[i - 1])]
            extrude(stage, f"{root}/side_frame_{side}_{name}", ol, "y", yc, t, WHITE, sem["frame"])
        z_top = min(zi(top, wx0), zi(top, wx1))
        z_bot = max(zi(bot, wx0), zi(bot, wx1))
        box_rng(stage, f"{root}/side_frame_{side}_top_bar", (wx0, wx1), (yc - t / 2, yc + t / 2),
                (F["window_z"][1], z_top), WHITE, sem["frame"])
        box_rng(stage, f"{root}/side_frame_{side}_bottom_bar", (wx0, wx1), (yc - t / 2, yc + t / 2),
                (z_bot, F["window_z"][0]), WHITE, sem["frame"])
    hs = BO["half_span_y"]
    box_rng(stage, f"{root}/bolster_top", BO["top_plate"]["x"], (-hs, hs), BO["top_plate"]["z"], WHITE, sem["bolster"])
    for k, wxp in enumerate(BO["web_x"]):
        box_rng(stage, f"{root}/bolster_web_{k}", (wxp - BO["web_thickness"] / 2, wxp + BO["web_thickness"] / 2),
                (-hs, hs), BO["web_z"], WHITE, sem["bolster"])
    box_rng(stage, f"{root}/electronics_box", EB["x"], EB["y"], EB["z"], GREEN, sem["electronics_box"])


def build_cart(stage):
    c = P["cart"]
    cart = xform(stage, "/World/Cart", (c["motion"]["start_x"], 0, 0))
    cart.GetPrim().SetCustomDataByKey("portal_sim:note", "kinematic cart; move by setting xformOp:translate x")
    build_test_cart(stage)
    disp = stage.DefinePrim("/World/Cart/display", "Xform")
    disp.GetReferences().AddReference(rel(ROOT / LAB["cart_display"]["output"]))
    label(disp, "display_cart")


def build_environment(stage):
    reg = LAB["registration"]
    env = UsdGeom.Xform.Define(stage, "/World/Environment")
    # p_portal = Rz(-yaw) (p_room - origin)
    env.AddRotateZOp().Set(-float(reg["yaw_deg"]))
    env.AddTranslateOp().Set(Gf.Vec3d(*(-np.array(reg["origin_in_room"], float)).tolist()))
    room = stage.DefinePrim("/World/Environment/room", "Xform")
    room.GetReferences().AddReference(rel(ROOT / LAB["hollow_cart"]["output"]))
    src = ROOT / LAB["source"]["dir"]
    cams = stage.DefinePrim("/World/Environment/ReferenceCameras", "Scope")
    cams.GetReferences().AddReference(rel(src / LAB["source"]["cameras"]))


def camera_frame_matrix() -> Gf.Matrix4d:
    """USD camera looks -Z with +Y up; put it in a body frame (x forward, y left, z up). Rows = images of cam axes."""
    return Gf.Matrix4d(0, -1, 0, 0,   # cam +X (image right) = body -Y
                       0, 0, 1, 0,    # cam +Y (image up)    = body +Z
                       -1, 0, 0, 0,   # cam +Z (backwards)   = body -X
                       0, 0, 0, 1)


def add_camera(stage, frame_path, width, height, hfov_deg):
    cd = S["camera_defaults"]
    cam = UsdGeom.Camera.Define(stage, f"{frame_path}/camera")
    cam.AddTransformOp().Set(camera_frame_matrix())
    ha = cd["horizontal_aperture_mm"]
    cam.CreateHorizontalApertureAttr(ha)
    cam.CreateVerticalApertureAttr(ha * height / width)
    cam.CreateFocalLengthAttr(ha / 2 / math.tan(math.radians(hfov_deg) / 2))
    cam.CreateClippingRangeAttr(Gf.Vec2f(*cd["clipping_range_m"]))
    cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    return cam


def build_sensors(stage):
    """Sensor frames + housings + cameras. Returns {name: dict(kind, side, frame_xyz, rpy, ...)}."""
    pt = P["portal"]
    yi = pt["post_inner_y"]
    xform(stage, "/World/Portal/sensors")
    out = {}

    def place(name, kind, side, center, size_xyz, rpy, frame_origin, frame_id):
        R = rotmat_rpy_deg(*rpy)
        center = np.asarray(center, float)
        size_xyz = np.asarray(size_xyz, float)
        body_off = np.array([size_xyz[0] / 2, 0, 0]) if frame_origin == "front_face" else np.zeros(3)
        origin = center + R @ body_off
        fpath = f"/World/Portal/sensors/{name}"
        fr = xform(stage, fpath, origin, quat_rpy_deg(*rpy))
        fr.GetPrim().CreateAttribute("portal_sim:frame_id", Sdf.ValueTypeNames.String).Set(frame_id)
        fr.GetPrim().CreateAttribute("portal_sim:kind", Sdf.ValueTypeNames.String).Set(kind)
        cube(stage, f"{fpath}/body", -body_off, size_xyz, SENSOR_COL[kind])
        out[name] = dict(kind=kind, side=side, path=fpath, frame_id=frame_id, origin=origin.round(4).tolist(),
                         rpy_deg=list(map(float, rpy)), body_center=center.round(4).tolist())
        return fpath

    rgb = S["rgb_top"]
    lens_z = pt["beam_underside_z"] - rgb["body_length"]
    size = [rgb["body_length"]] + list(rgb["size_xyz"][1:])
    f = place("rgb_top", "rgb", None, (0, rgb["mount_y"], lens_z + rgb["body_length"] / 2), size, rgb["rpy_deg"],
              rgb["frame_origin"], rgb["frame"])
    w, h = rgb["resolution"]
    add_camera(stage, f, w, h, rgb["hfov_deg"])
    out["rgb_top"].update(camera=f"{f}/camera", resolution=[w, h])

    standoff = S["side_mount"]["standoff"]
    for kind in ("lidar", "thermal", "acoustic"):
        cfg = S[kind]
        for side, sgn in SIDES:
            rr, pp, yy = cfg["rpy_deg"]
            rpy = (rr, pp, yy) if side == "left" else (rr, pp, -yy)
            mz = cfg["mount_z"][side] if isinstance(cfg["mount_z"], dict) else cfg["mount_z"]
            center = np.array([0.0, yi[side] - sgn * (standoff + cfg["size_xyz"][0] / 2), mz])
            off = np.array(cfg.get("bracket_offset_xyz", [0, 0, 0]), float)
            if side == "right":
                off[1] = -off[1]          # mirror the bracket so both sides move the same way in world X
            center = center + rotmat_rpy_deg(*rpy) @ off
            name = f"{kind}_{side}"
            f = place(name, kind, side, center, cfg["size_xyz"], rpy, cfg["frame_origin"],
                      cfg["frame_fmt"].format(side=side))
            if kind == "thermal":
                w, h = cfg["resolution"]
                add_camera(stage, f, w, h, cfg["fov_deg"][0])
                out[name].update(camera=f"{f}/camera", resolution=[w, h])
    return out


def build_variants(stage, sensors):
    sensor_bodies = [f"{s['path']}/body" for s in sensors.values()]
    has_env = bool(stage.GetPrimAtPath("/World/Environment"))
    has_ground = bool(stage.GetPrimAtPath("/World/Ground"))
    has_room = bool(stage.GetPrimAtPath("/World/Room"))
    hide = {
        "display": ["/World/Rails", "/World/Portal/frame", "/World/Cart/test"] + sensor_bodies
                   + (["/World/Ground"] if has_ground else []) + (["/World/Room"] if has_room else []),
        "test": ["/World/Cart/display"] + (["/World/Environment"] if has_env else []),
        "overlay": (["/World/Ground"] if (has_ground and has_env) else []) + (["/World/Room"] if (has_room and has_env) else []),
    }
    vs = stage.GetPrimAtPath("/World").GetVariantSets().AddVariantSet("render_pass")
    for name, paths in hide.items():
        vs.AddVariant(name)
        vs.SetVariantSelection(name)
        with vs.GetVariantEditContext():
            for p in paths:
                UsdGeom.Imageable(stage.OverridePrim(p)).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
    vs.SetVariantSelection(P["scene"]["default_pass"])
    return hide


# ============================================================ checks
def aabb(stage, path, cache):
    r = cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedRange()
    return np.array(r.GetMin()), np.array(r.GetMax())


def gap(a, b):
    return float(np.linalg.norm(np.maximum(0, np.maximum(a[0] - b[1], b[0] - a[1]))))


def clearance_report(stage, sensors):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_], useExtentsHint=False)
    c, env_cfg = P["cart"], P["envelope"]
    cart_box = aabb(stage, "/World/Cart/test", cache)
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
             for p in stage.GetPrimAtPath("/World/Cart/test").GetChildren()}
    items = {n: aabb(stage, f"{s['path']}/body", cache) for n, s in sensors.items()}
    for p in stage.GetPrimAtPath("/World/Portal/frame").GetChildren():
        items[p.GetName()] = aabb(stage, str(p.GetPath()), cache)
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
    near_lidar = [r for r in rows if r["item"].startswith("lidar") and r["origin_to_cart"] < lidar_min]
    print(f"[check] envelope intrusions: {intrusions or 'none'}")
    print(f"[check] sensor housing overlaps: {overlaps or 'none'}")
    print(f"[check] LiDAR origin closer than min range {lidar_min} m to cart bbox: "
          f"{[r['item'] for r in near_lidar] or 'none'}")
    return dict(cart_bbox=[b.round(4).tolist() for b in cart_box], envelope=[e.round(4).tolist() for e in env],
                rows=[{k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()} for r in rows],
                intrusions=intrusions, overlaps=overlaps)


# ============================================================ build
def build():
    print("[gs] derived splat files")
    gs_summary = gs_edit.ensure_derived(ROOT, LAB, force=args.rebuild_gs) if P["scene"]["room_splat"] else {}
    for k in ("hollow_cart", "cart_display"):
        if not (ROOT / LAB[k]["output"]).exists():
            raise FileNotFoundError(ROOT / LAB[k]["output"])

    OUT.parent.mkdir(parents=True, exist_ok=True)
    layer = Sdf.Layer.Find(str(OUT))
    if layer is None:
        if OUT.exists():
            OUT.unlink()
        layer = Sdf.Layer.CreateNew(str(OUT))
    else:
        layer.Clear()
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    # a real time range: with start == end the timeline loops over one frame and RTX lidar never outputs a scan
    tcps = float(P["scene"]["time_codes_per_second"])
    stage.SetTimeCodesPerSecond(tcps)
    stage.SetStartTimeCode(0.0)
    stage.SetEndTimeCode(tcps * float(P["scene"]["max_duration_s"]))
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    build_lights(stage)
    build_ground_and_rails(stage)
    arch = build_portal_frame(stage)
    sensors = build_sensors(stage)
    build_cart(stage)
    if P["scene"]["room_splat"]:
        build_environment(stage)
    # audience camera for the live dashboard; not a sensor, visible in every render pass
    presentation.define_camera(stage, CFG["presentation"])
    hide = build_variants(stage, sensors)
    print(f"[portal] arch meets posts/beam: {arch}")
    report = clearance_report(stage, sensors)

    layer.customLayerData = {"portal_sim:generator": "scripts/scene.py",
                             "portal_sim:config_sha256": {k: hashlib.sha256(p.read_bytes()).hexdigest()[:16]
                                                          for k, p in CFG_FILES.items()}}
    layer.Save()
    print(f"\n[scene] saved {OUT.relative_to(ROOT)}  (default render_pass = {P['scene']['default_pass']})")
    return stage, dict(sensors=sensors, render_pass_hidden=hide, clearance=report, gs=gs_summary, arch=arch)


# ============================================================ preview / smoke test
def preview(sensors):
    import omni.replicator.core as rep
    import isaacsim.core.experimental.utils.stage as stage_utils
    from PIL import Image

    out_dir = ROOT / "preview" / "scene"
    out_dir.mkdir(parents=True, exist_ok=True)
    ok, stage = stage_utils.open_stage(str(OUT))
    if not ok:
        raise RuntimeError(f"cannot open {OUT}")
    for _ in range(args.warmup_updates):
        simulation_app.update()
    while stage_utils.is_stage_loading():
        simulation_app.update()
    world = stage.GetPrimAtPath("/World")
    jobs = [("display", "rgb_top"), ("test", "rgb_top"), ("test", "thermal_left"), ("test", "thermal_right")]
    # display_cart in the display pass doubles as a "splat has finished streaming in" check.
    # (The display pass is for RGB only; its semantic AOV also counts the hidden mesh rails - ignore those.)
    expect = {("display", "rgb_top"): {"display_cart"}, ("test", "rgb_top"): {"body", "wheel"},
              ("test", "thermal_left"): {"wheel", "body"}, ("test", "thermal_right"): {"wheel", "body"}}
    results = []
    for pass_name, cam in jobs:
        world.GetVariantSet("render_pass").SetVariantSelection(pass_name)
        w, h = sensors[cam]["resolution"]
        res = (max(64, int(w * args.preview_scale)), max(64, int(h * args.preview_scale)))
        rp = rep.create.render_product(sensors[cam]["camera"], res)
        a_rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        a_sem = rep.AnnotatorRegistry.get_annotator("semantic_segmentation", init_params={"colorize": False})
        a_rgb.attach(rp)
        a_sem.attach(rp)
        for _ in range(10):
            simulation_app.update()

        def grab(subframes):
            rep.orchestrator.step(rt_subframes=subframes)
            img = np.asarray(a_rgb.get_data())[..., :3].astype(np.uint8)
            sem = a_sem.get_data()
            ids, lab = np.asarray(sem["data"]), sem["info"]["idToLabels"]
            frac = {}
            for k, v in lab.items():
                name = v.get("class", str(v)) if isinstance(v, dict) else str(v)
                frac[name] = round(float((ids == int(k)).mean()), 4)
            return img, frac

        # splats stream in asynchronously after a pass switch: cheap renders until the expected classes appear,
        # then one full-quality render for the saved preview
        budget = args.splat_max_renders if pass_name == "display" else args.max_render_attempts
        for attempt in range(1, budget + 1):
            img, frac = grab(1 if pass_name == "display" else args.rt_subframes)
            if all(frac.get(c, 0) > 0 for c in expect[(pass_name, cam)]):
                break
        if pass_name == "display":
            img, frac = grab(args.rt_subframes)
        fn = out_dir / f"{pass_name}_{cam}.png"
        Image.fromarray(img).save(fn)
        anomalies = []
        if img.mean() < 3:
            anomalies.append("black frame")
        if img.std() < 1:
            anomalies.append("uniform frame")
        missing = sorted(c for c in expect[(pass_name, cam)] if frac.get(c, 0) == 0)
        if missing:
            anomalies.append(f"missing classes {missing}")
        results.append(dict(pass_=pass_name, camera=cam, frames=1, render_attempts=attempt, sim_time=[0.0, 0.0], resolution=list(res),
                            mean=round(float(img.mean()), 1), classes=frac, anomalies=anomalies, png=str(fn.relative_to(ROOT))))
        a_rgb.detach()
        a_sem.detach()
        rp.destroy()
    # presentation camera presets (display pass, cart at the portal) -> preview/scene/presentation_<preset>.png
    pc = CFG["presentation"]
    world.GetVariantSet("render_pass").SetVariantSelection("display")
    cam = UsdGeom.Camera(stage.GetPrimAtPath(pc["camera_path"]))
    pw, ph = pc["resolution"]
    rp = rep.create.render_product(pc["camera_path"], (pw // 2, ph // 2))
    a_rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    a_sem = rep.AnnotatorRegistry.get_annotator("semantic_segmentation", init_params={"colorize": False})
    a_rgb.attach(rp)
    a_sem.attach(rp)
    # warm-up: after the pass switch the splat streams in over several renders; wait for it with a preset that sees the cart
    warm = min(pc["presets"], key=lambda n: np.linalg.norm(np.subtract(pc["presets"][n]["eye"], pc["presets"][n]["target"])))
    presentation.set_pose(cam, pc, warm, P["cart"]["motion"]["start_x"])
    for warm_n in range(1, args.splat_max_renders + 1):
        rep.orchestrator.step(rt_subframes=1)
        sem = a_sem.get_data()
        lab = {int(k): (v.get("class") if isinstance(v, dict) else str(v)) for k, v in sem["info"]["idToLabels"].items()}
        if np.isin(np.asarray(sem["data"]), [k for k, v in lab.items() if v == "display_cart"]).any():
            break
    print(f"[preview] presentation warm-up: splat visible after {warm_n} renders")
    for name in pc["presets"]:
        presentation.set_pose(cam, pc, name, P["cart"]["motion"]["start_x"])
        for _ in range(5):
            simulation_app.update()
        def grab_p(subframes):
            rep.orchestrator.step(rt_subframes=subframes)
            img = np.asarray(a_rgb.get_data())[..., :3].astype(np.uint8)
            sem = a_sem.get_data()
            lab = {int(k): (v.get("class") if isinstance(v, dict) else str(v)) for k, v in sem["info"]["idToLabels"].items()}
            return img, float(np.isin(np.asarray(sem["data"]), [k for k, v in lab.items() if v == "display_cart"]).mean())

        for attempt in range(1, args.splat_max_renders + 1):     # the splat re-streams after a camera move
            img, frac = grab_p(1)
            if frac > 0:                                           # loaded; the < 1 % check below is a framing check
                break
        img, frac = grab_p(args.rt_subframes)
        fn = out_dir / f"presentation_{name}.png"
        Image.fromarray(img).save(fn)
        anomalies = ([] if frac > 0.01 else ["cart (display_cart) < 1 % of the frame"]) + (["black frame"] if img.mean() < 3 else [])
        results.append(dict(pass_="display", camera=f"presentation:{name}", frames=1, sim_time=[0.0, 0.0], resolution=[pw // 2, ph // 2],
                            mean=round(float(img.mean()), 1), classes={"display_cart": round(frac, 4)}, anomalies=anomalies,
                            render_attempts=attempt, png=str(fn.relative_to(ROOT))))
    presentation.set_pose(cam, pc, pc["default_preset"], P["cart"]["motion"]["start_x"])
    a_rgb.detach()
    a_sem.detach()
    rp.destroy()
    world.GetVariantSet("render_pass").SetVariantSelection(P["scene"]["default_pass"])
    print("\n[preview] static scene, sim time 0.0 s for every frame")
    print(f"{'pass':<9}{'camera':<15}{'frames':>7}{'sim time':>14}{'mean':>7}  classes / anomalies")
    for r in results:
        cls = ", ".join(f"{k} {v:.1%}" for k, v in sorted(r["classes"].items(), key=lambda kv: -kv[1]) if v > 0)
        print(f"{r['pass_']:<9}{r['camera']:<15}{r['frames']:>7}{str(r['sim_time']):>14}{r['mean']:>7}  {cls}")
        print(f"{'':<31}anomalies: {r['anomalies'] or 'none'}   render attempts {r['render_attempts']}   -> {r['png']}")
    return results


def main():
    stage, info = build()
    try:
        from isaacsim.core.version import get_version
        info["isaac_sim_version"] = [str(v) for v in get_version()]
    except Exception as e:  # noqa: BLE001
        info["isaac_sim_version"] = f"unavailable: {e}"
    info["config_files"] = {k: str(p.relative_to(ROOT)).replace("\\", "/") for k, p in CFG_FILES.items()}
    info["config_sha256"] = {k: hashlib.sha256(p.read_bytes()).hexdigest() for k, p in CFG_FILES.items()}
    if not args.no_preview:
        info["preview"] = preview(info["sensors"])
    side = OUT.with_suffix(".json")
    side.write_text(json.dumps(info, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    print(f"[scene] wrote {side.relative_to(ROOT)}")


if __name__ == "__main__":
    import traceback
    status = 0
    try:
        main()
    except Exception:  # noqa: BLE001  - SimulationApp.close() exits the process, so print before closing
        traceback.print_exc()
        sys.stdout.flush()
        status = 1
    simulation_app.close()
    sys.exit(status)
