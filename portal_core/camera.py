"""Pure pinhole camera calibration and world-to-image projection (Isaac-free, no truth access).

Matches USD UsdGeom.Camera conventions used by sim/presentation.py:
  * World frame equals portal frame (+X along track, +Y left, +Z up, metres).
  * Camera looks along local forward (USD -Z), with local right (+X) and local up (+Y).
  * Square pixels: vertical_aperture_mm = horizontal_aperture_mm * height / width,
    fx = fy = width * focal_mm / horizontal_aperture_mm, principal point at image centre.
"""
from __future__ import annotations

import math

import numpy as np


def camera_intrinsics(width: int, height: int, focal_mm: float, horizontal_aperture_mm: float) -> dict:
    """Pinhole intrinsics for a USD perspective camera with square pixels."""
    if width <= 0 or height <= 0:
        raise ValueError(f'camera_intrinsics: expected positive width/height, got {width}x{height}')
    if focal_mm <= 0 or horizontal_aperture_mm <= 0:
        raise ValueError(f'camera_intrinsics: expected positive focal_mm/aperture, got {focal_mm}/{horizontal_aperture_mm}')
    fx = float(width) * float(focal_mm) / float(horizontal_aperture_mm)
    return dict(
        width=int(width),
        height=int(height),
        fx=fx,
        fy=fx,
        cx=float(width) / 2.0,
        cy=float(height) / 2.0,
        focal_mm=float(focal_mm),
        horizontal_aperture_mm=float(horizontal_aperture_mm),
        hfov_deg=math.degrees(2.0 * math.atan(float(horizontal_aperture_mm) / (2.0 * float(focal_mm)))),
    )


def instrument_camera_calibration(profile: dict, defaults: dict, sensor_to_portal, frame_id: str) -> dict:
    """RGB body +X forward, -Y image right, +Z image up; no presentation pose or scene truth."""
    T = np.asarray(sensor_to_portal, dtype=np.float64)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError('instrument camera sensor_to_portal must be a finite 4x4 matrix')
    w, h = profile['resolution']
    ha = defaults['horizontal_aperture_mm']
    focal = ha / (2 * math.tan(math.radians(profile['hfov_deg']) / 2))
    eye, forward = T[:3, 3], T[:3, 0]
    return dict(instrument=True, frame='portal', frame_id=frame_id,
                sensor_to_portal=T.tolist(),
                intrinsics=camera_intrinsics(w, h, focal, ha),
                pose=dict(eye=eye.tolist(), target=(eye + forward).tolist(),
                          forward=forward.tolist(), right=(-T[:3, 1]).tolist(), up=T[:3, 2].tolist()))


def look_at_pose(eye, target, up=(0.0, 0.0, 1.0)) -> dict:
    """Orthonormal camera basis (right, up, forward) in portal coordinates matching sim/presentation.look_at_matrix."""
    e = np.asarray(eye, dtype=np.float64)
    t = np.asarray(target, dtype=np.float64)
    u0 = np.asarray(up, dtype=np.float64)
    f = t - e
    fn = float(np.linalg.norm(f))
    if fn < 1e-12:
        raise ValueError('look_at_pose: eye and target must differ')
    f = f / fn
    right = np.cross(f, u0)
    if float(np.linalg.norm(right)) < 1e-9:
        right = np.cross(f, np.array([1.0, 0.0, 0.0], dtype=np.float64))
    right = right / float(np.linalg.norm(right))
    cam_up = np.cross(right, f)
    return dict(
        eye=[float(v) for v in e],
        target=[float(v) for v in t],
        right=[float(v) for v in right],
        up=[float(v) for v in cam_up],
        forward=[float(v) for v in f],
    )


def presentation_camera_calibration(pres_cfg: dict, preset: str, *, offset_x: float = 0.0) -> dict:
    """Intrinsics and portal-frame pose for one configured presentation preset (from config/presentation.yaml).

    For stationary presets (follow_cart is False), offset_x is ignored. For follow_cart presets, offset_x
    translates eye and target along +X by the camera's configured follow offset.
    """
    presets = pres_cfg['presets']
    if preset not in presets:
        raise KeyError(f'presentation.presets.{preset}: unknown preset')
    p = presets[preset]
    w, h = pres_cfg['resolution']
    follow = bool(p.get('follow_cart', False))
    dx = float(offset_x) if follow else 0.0
    eye = [float(p['eye'][0]) + dx, float(p['eye'][1]), float(p['eye'][2])]
    target = [float(p['target'][0]) + dx, float(p['target'][1]), float(p['target'][2])]
    focal_mm = float(p['focal_mm'])
    return dict(
        preset=preset,
        label=p.get('label', preset),
        frame='portal',
        instrument=False,
        follow_cart=follow,
        intrinsics=camera_intrinsics(int(w), int(h), focal_mm, float(pres_cfg['horizontal_aperture_mm'])),
        pose=look_at_pose(eye, target),
    )


def all_presentation_presets_calibration(pres_cfg: dict) -> dict[str, dict]:
    """Configured base intrinsics and nominal poses for every presentation preset."""
    return {name: presentation_camera_calibration(pres_cfg, name, offset_x=0.0) for name in pres_cfg['presets']}


def rotmat_to_rpy_deg(rot) -> list[float]:
    """Recover ROS fixed-axis roll/pitch/yaw in degrees from a 3x3 rotation matrix R = Rz(y) Ry(p) Rx(r)."""
    R = np.asarray(rot, dtype=np.float64)
    if R.shape[0] < 3 or R.shape[1] < 3:
        raise ValueError(f'rotmat_to_rpy_deg: expected at least 3x3 matrix, got {R.shape}')
    sp = float(np.clip(-R[2, 0], -1.0, 1.0))
    pitch = math.asin(sp)
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        roll = 0.0
        yaw = math.atan2(float(-R[0, 1]), float(R[1, 1]))
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]


def project_point(point_xyz, camera_calib: dict, *, min_depth_m: float = 0.05) -> tuple[float, float, float] | None:
    """Project a 3D portal-frame point to pixel coordinates (u, v, depth_m), or None if behind the camera."""
    intr = camera_calib['intrinsics']
    pose = camera_calib['pose']
    px = float(point_xyz[0]) - pose['eye'][0]
    py = float(point_xyz[1]) - pose['eye'][1]
    pz = float(point_xyz[2]) - pose['eye'][2]
    f = pose['forward']
    depth = px * f[0] + py * f[1] + pz * f[2]
    if depth < min_depth_m:
        return None
    r = pose['right']
    u_axis = pose['up']
    x_cam = px * r[0] + py * r[1] + pz * r[2]
    y_cam = px * u_axis[0] + py * u_axis[1] + pz * u_axis[2]
    u = intr['cx'] + intr['fx'] * (x_cam / depth)
    v = intr['cy'] - intr['fy'] * (y_cam / depth)
    return float(u), float(v), float(depth)


def sensor_parameters(sensors: dict, instance: dict) -> dict:
    """Resolve a configured instrument's shared type settings and side RGB optics/mount."""
    params = dict(sensors[instance['type']])
    if instance['type'] == 'rgb' and instance['mount'] == 'post_inner_face':
        params.update(params['side_mount'])
        params['bracket_offset_xyz'] = [0.0, params['mount_x'][instance['side']], 0.0]
    return params
