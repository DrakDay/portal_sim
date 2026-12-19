"""Presentation (audience) camera: presets from config/ui/presentation.yaml, look-at poses for a USD camera.
Used by sim/scene.py (creates the camera); set_pose() is for a future live/capture script that moves it. Needs pxr."""
from __future__ import annotations

import math

import numpy as np
from pxr import Gf, UsdGeom


def look_at_matrix(eye, target, up=(0.0, 0.0, 1.0)) -> Gf.Matrix4d:
    """USD camera looks along -Z with +Y up; row-vector matrix (rows = camera axes in world, last row = eye)."""
    eye, target, up = (np.asarray(v, float) for v in (eye, target, up))
    f = target - eye
    f /= np.linalg.norm(f)
    right = np.cross(f, up)
    if np.linalg.norm(right) < 1e-9:                    # looking straight up/down
        right = np.cross(f, (1.0, 0.0, 0.0))
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, f)
    return Gf.Matrix4d(*right, 0, *cam_up, 0, *(-f), 0, *eye, 1)


def preset_pose(cfg: dict, name: str, cart_x: float = 0.0, robot_xyz=None):
    """Eye, target and focal length of a preset.

    A preset follows the cart (offset along +X by cart_x), follows the robot (offset by its whole
    position, because the robot moves in X and Y), or is stationary. `robot_xyz` None on a
    follow_robot preset leaves it at the configured offsets from the origin, which is what a scene
    without a robot on it can say.
    """
    p = cfg["presets"][name]
    if p.get("follow_robot"):
        off = np.zeros(3) if robot_xyz is None else np.asarray(robot_xyz, float)
    elif p["follow_cart"]:
        off = np.array([cart_x, 0.0, 0.0])
    else:
        off = np.zeros(3)
    return np.asarray(p["eye"], float) + off, np.asarray(p["target"], float) + off, float(p["focal_mm"])


def define_camera(stage, cfg: dict) -> UsdGeom.Camera:
    path = cfg["camera_path"]
    UsdGeom.Xform.Define(stage, path.rsplit("/", 1)[0])
    cam = UsdGeom.Camera.Define(stage, path)
    w, h = cfg["resolution"]
    ha = float(cfg["horizontal_aperture_mm"])
    cam.CreateHorizontalApertureAttr(ha)
    cam.CreateVerticalApertureAttr(ha * h / w)
    cam.CreateClippingRangeAttr(Gf.Vec2f(*cfg["clipping_range_m"]))
    cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    cam.AddTransformOp()
    set_pose(cam, cfg, cfg["default_preset"], 0.0)
    return cam


def set_pose(cam: UsdGeom.Camera, cfg: dict, preset: str, cart_x: float, robot_xyz=None):
    set_look_at(cam, *preset_pose(cfg, preset, cart_x, robot_xyz))


def set_look_at(cam: UsdGeom.Camera, eye, target, focal_mm: float):
    """Any look-at pose (presets and the free view of command 'camera')."""
    ops = UsdGeom.Xformable(cam.GetPrim()).GetOrderedXformOps()
    ops[0].Set(look_at_matrix(eye, target))
    cam.GetFocalLengthAttr().Set(float(focal_mm))


def hfov_deg(cfg: dict, focal_mm: float) -> float:
    return math.degrees(2 * math.atan(cfg["horizontal_aperture_mm"] / 2 / focal_mm))
