"""Presentation (audience) camera: presets from config/ui/presentation.yaml, look-at poses for a USD camera.
Used by sim/scene.py (creates the camera); set_pose() is for a future live/capture script that moves it. Needs pxr."""
from __future__ import annotations

import math

import numpy as np
from pxr import Gf, UsdGeom

from portal_core.calibration.presentation import preset_look_at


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
    """Eye, target and focal length of a preset: the pose the viewer is told (portal_core `preset_look_at`)."""
    eye, target, focal_mm = preset_look_at(cfg, name, cart_x=cart_x, robot_xyz=robot_xyz)
    return np.asarray(eye), np.asarray(target), focal_mm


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
