"""Pinhole camera model: intrinsics, lens distortion, portal-frame poses and world-to-image projection.

Pure (numpy), no Isaac Sim, no truth access. Matches the USD UsdGeom.Camera conventions used by the scene build:
  * World frame equals portal frame (+X along track, +Y left, +Z up, metres).
  * Camera looks along local forward (USD -Z), with local right (+X) and local up (+Y).
  * Square pixels: vertical_aperture_mm = horizontal_aperture_mm * height / width,
    fx = fy = width * focal_mm / horizontal_aperture_mm, principal point at image centre.
  * Distortion: OpenCV pinhole (Brown-Conrady) coefficients k1, k2, p1, p2, k3; all zero = ideal pinhole.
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


DISTORTION_KEYS = ('k1', 'k2', 'p1', 'p2', 'k3')


def distortion_is_zero(distortion: dict | None) -> bool:
    return distortion is None or all(float(distortion[k]) == 0.0 for k in DISTORTION_KEYS)


def distort_normalized(x: float, y: float, distortion: dict | None) -> tuple[float, float]:
    """OpenCV pinhole (Brown-Conrady) distortion of normalized coordinates (x right, y down). Zero = identity."""
    if distortion_is_zero(distortion):
        return x, y
    k1, k2, p1, p2, k3 = (float(distortion[k]) for k in DISTORTION_KEYS)
    r2 = x * x + y * y
    radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
    xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    return xd, yd


def undistort_normalized(xd: float, yd: float, distortion: dict | None, *, iterations: int = 50,
                         tolerance: float = 1e-14) -> tuple[float, float]:
    """Inverse of distort_normalized by fixed-point iteration (OpenCV undistortPoints scheme)."""
    if distortion_is_zero(distortion):
        return xd, yd
    k1, k2, p1, p2, k3 = (float(distortion[k]) for k in DISTORTION_KEYS)
    x, y = xd, yd
    for _ in range(iterations):
        r2 = x * x + y * y
        radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
        dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
        dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
        nx, ny = (xd - dx) / radial, (yd - dy) / radial
        done = abs(nx - x) < tolerance and abs(ny - y) < tolerance
        x, y = nx, ny
        if done:
            break
    return x, y


def pixel_ray(u: float, v: float, camera_calib: dict) -> np.ndarray:
    """Unit portal-frame ray through pixel (u, v), inverting project_point including lens distortion."""
    intr, pose = camera_calib['intrinsics'], camera_calib['pose']
    x, y = undistort_normalized((u - intr['cx']) / intr['fx'], (v - intr['cy']) / intr['fy'], intr.get('distortion'))
    d = (np.asarray(pose['forward'], np.float64) + x * np.asarray(pose['right'], np.float64)
         - y * np.asarray(pose['up'], np.float64))
    return d / np.linalg.norm(d)


def instrument_camera_calibration(profile: dict, defaults: dict, sensor_to_portal, frame_id: str) -> dict:
    """RGB body +X forward, -Y image right, +Z image up; no presentation pose or scene truth."""
    T = np.asarray(sensor_to_portal, dtype=np.float64)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError('instrument camera sensor_to_portal must be a finite 4x4 matrix')
    w, h = profile['resolution']
    if 'focal_mm' in profile:                  # physical optics: sensor width as aperture, lens focal length
        ha, focal = profile['horizontal_aperture_mm'], profile['focal_mm']
    else:
        ha = defaults['horizontal_aperture_mm']
        focal = ha / (2 * math.tan(math.radians(profile['hfov_deg']) / 2))
    eye, forward = T[:3, 3], T[:3, 0]
    intrinsics = camera_intrinsics(w, h, focal, ha)
    distortion = profile.get('distortion')
    if distortion is not None:
        intrinsics['distortion'] = dict(distortion)
    return dict(instrument=True, frame='portal', frame_id=frame_id,
                sensor_to_portal=T.tolist(),
                intrinsics=intrinsics,
                pose=dict(eye=eye.tolist(), target=(eye + forward).tolist(),
                          forward=forward.tolist(), right=(-T[:3, 1]).tolist(), up=T[:3, 2].tolist()))


def look_at_pose(eye, target, up=(0.0, 0.0, 1.0)) -> dict:
    """Orthonormal camera basis (right, up, forward) in portal coordinates matching sim/scene_builder/presentation_camera.py look_at_matrix."""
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
    distortion = intr.get('distortion')
    if distortion_is_zero(distortion):           # ideal pinhole: exactly the pre-distortion arithmetic
        u = intr['cx'] + intr['fx'] * (x_cam / depth)
        v = intr['cy'] - intr['fy'] * (y_cam / depth)
        return float(u), float(v), float(depth)
    xd, yd = distort_normalized(x_cam / depth, -y_cam / depth, distortion)   # OpenCV: y down
    return float(intr['cx'] + intr['fx'] * xd), float(intr['cy'] + intr['fy'] * yd), float(depth)


def _distort_arrays(x: np.ndarray, y: np.ndarray, distortion: dict | None) -> tuple[np.ndarray, np.ndarray]:
    """Vectorised distort_normalized over normalized coordinate arrays (x right, y down). Zero = identity.

    The one copy of the Brown-Conrady polynomial on the array path. `project_points` and `project_compact`
    both call it, so the compact occluder projection cannot drift from the full one: until 2026-12-20
    fusion/projection.py carried its own transcription of these six lines (`_project_occluders`), and the
    two had to be kept in step by hand for every change to the model.
    """
    if distortion_is_zero(distortion):
        return x, y
    k1, k2, p1, p2, k3 = (float(distortion[k]) for k in DISTORTION_KEYS)
    r2 = x * x + y * y
    radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
    if p1 == 0.0 and p2 == 0.0:                 # radial only: skip the tangential terms entirely
        return x * radial, y * radial
    return (x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
            y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y)


def project_points(points_xyz, camera_calib: dict, *, min_depth_m: float = 0.05) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Vectorised project_point: portal-frame (N, 3) points -> (u, v, depth, valid) arrays.

    Same arithmetic as project_point (ideal pinhole when the distortion is zero, OpenCV Brown-Conrady otherwise);
    valid is False for points closer than min_depth_m along the optical axis (u, v are NaN there).

    Every point gets a row, valid or not. When only the valid rows are wanted and the input is large
    (a cart model projected as occluders), `project_compact` returns those rows alone.
    """
    p = np.asarray(points_xyz, np.float64).reshape(-1, 3)
    intr, pose = camera_calib['intrinsics'], camera_calib['pose']
    rel = p - np.asarray(pose['eye'], np.float64)
    depth = rel @ np.asarray(pose['forward'], np.float64)
    x_cam = rel @ np.asarray(pose['right'], np.float64)
    y_cam = rel @ np.asarray(pose['up'], np.float64)
    valid = depth >= min_depth_m
    safe = np.where(valid, depth, 1.0)
    x, y = x_cam / safe, -y_cam / safe                       # normalized, OpenCV y down
    x, y = _distort_arrays(x, y, intr.get('distortion'))
    u = np.where(valid, intr['cx'] + intr['fx'] * x, np.nan)
    v = np.where(valid, intr['cy'] + intr['fy'] * y, np.nan)
    return u, v, depth, valid


def project_compact(points_xyz, camera_calib: dict, *, min_depth_m: float = 0.05, shift_x: float = 0.0,
                    depths: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """project_points restricted to the points at or beyond min_depth_m: (u, v, depth), no `valid` column.

    For occluders, where only the points in front of the camera matter and there may be hundreds of
    thousands of them. Two savings over calling `project_points` and masking afterwards, both measured
    on the stage-8/9 z-buffer path:

      * `shift_x` translates the points along +X by moving the camera eye instead, so a whole
        cart-model array is never copied just to add a scalar to one column;
      * `depths`, when the caller has already computed `points @ forward - eye @ forward` for its own
        depth pruning, skips that matmul and projects with a (N, 2) right/up product instead of (N, 3).

    The arithmetic is the same as `project_points` to the bit: the same dot products in the same order,
    the same `_distort_arrays`. `depths` must be exactly that product, for exactly these rows.
    """
    pts = np.asarray(points_xyz, np.float64).reshape(-1, 3)
    if not len(pts):
        empty = np.zeros(0, np.float64)
        return empty, empty.copy(), empty.copy()
    intr, pose = camera_calib['intrinsics'], camera_calib['pose']
    eye = np.asarray(pose['eye'], np.float64).copy()
    eye[0] -= float(shift_x)
    right = np.asarray(pose['right'], np.float64)
    up = np.asarray(pose['up'], np.float64)
    if depths is not None:
        depth = np.asarray(depths, np.float64)
        keep = depth >= min_depth_m
        if not keep.all():
            pts, depth = pts[keep], depth[keep]
        if not len(depth):
            empty = np.zeros(0, np.float64)
            return empty, empty.copy(), empty.copy()
        ru = np.column_stack([right, up])
        xy = pts @ ru - (eye @ ru)
        inv_d = 1.0 / depth
        x, y = xy[:, 0] * inv_d, -xy[:, 1] * inv_d
    else:
        basis = np.column_stack([np.asarray(pose['forward'], np.float64), right, up])
        cam = pts @ basis - (eye @ basis)
        depth = cam[:, 0]
        keep = depth >= min_depth_m
        if not keep.all():
            cam = cam[keep]
            depth = cam[:, 0]
        if not len(depth):
            empty = np.zeros(0, np.float64)
            return empty, empty.copy(), empty.copy()
        inv_d = 1.0 / depth
        x, y = cam[:, 1] * inv_d, -cam[:, 2] * inv_d
    x, y = _distort_arrays(x, y, intr.get('distortion'))
    return intr['cx'] + intr['fx'] * x, intr['cy'] + intr['fy'] * y, depth
