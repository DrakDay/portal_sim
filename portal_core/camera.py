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


RGB_PROFILES = ('live', 'dataset')


def rgb_sensor_size_mm(sensor: dict) -> tuple[float, float]:
    """Active area from resolution x pixel size (the intrinsics use this; size_mm is the nominal datasheet value)."""
    w, h = sensor['resolution']
    return w * sensor['pixel_size_um'] * 1e-3, h * sensor['pixel_size_um'] * 1e-3


def rgb_fov_deg(sensor: dict, focal_length_mm: float) -> tuple[float, float]:
    """Ideal-pinhole horizontal / vertical field of view from the sensor size and the lens focal length."""
    sw, sh = rgb_sensor_size_mm(sensor)
    return (math.degrees(2 * math.atan(sw / (2 * focal_length_mm))),
            math.degrees(2 * math.atan(sh / (2 * focal_length_mm))))


def rgb_footprint_m(distance_m: float, sensor: dict, focal_length_mm: float, resolution) -> dict:
    """Object-space coverage (width x height) and pixel footprint at a working distance, for an image resolution."""
    sw, sh = rgb_sensor_size_mm(sensor)
    pitch_mm = sw / resolution[0]                       # effective pixel pitch (binning keeps the full sensor area)
    return dict(width_m=distance_m * sw / focal_length_mm, height_m=distance_m * sh / focal_length_mm,
                pixel_m=distance_m * pitch_mm / focal_length_mm)


def blur_free_exposure_s(distance_m: float, sensor: dict, focal_length_mm: float, resolution, speed_mps: float,
                         blur_px: float = 1.0) -> float:
    """Longest exposure keeping motion blur <= blur_px pixels for an object moving at speed_mps at distance_m."""
    return blur_px * rgb_footprint_m(distance_m, sensor, focal_length_mm, resolution)['pixel_m'] / speed_mps


def check_rgb_resolution(resolution, sensor_resolution) -> None:
    """Raise ValueError unless width/height are positive even integers with the sensor aspect (full field of view,
    e.g. binning) and not above the sensor resolution."""
    w, h = (int(v) for v in resolution)
    sw, sh = (int(v) for v in sensor_resolution)
    if w <= 0 or h <= 0:
        raise ValueError(f'expected positive width/height, got {w}x{h}')
    if w % 2 or h % 2:
        raise ValueError(f'expected even width/height, got {w}x{h}')
    if w * sh != h * sw:
        raise ValueError(f'{w}x{h} does not match the sensor aspect {sw}x{sh} (full field of view)')
    if w > sw or h > sh:
        raise ValueError(f'{w}x{h} exceeds the sensor resolution {sw}x{sh}')


def rgb_acquisition_parameters(sensors: dict, instance: dict, profile_name: str) -> dict:
    """Effective RGB parameters of one camera for one acquisition profile.

    Order: shared rgb block -> side_mount (side cameras) -> profiles.<name> -> camera_overrides.<id>.<name>.
    The result carries the effective resolution / fps under the top-level keys and records where they came from.
    """
    if profile_name not in RGB_PROFILES:
        raise KeyError(f'sensors.rgb.profiles.{profile_name}: unknown profile')
    params = sensor_parameters(sensors, instance)
    profiles = params.pop('profiles')
    overrides = params.pop('camera_overrides') or {}
    params.pop('side_mount', None)
    effective = dict(profiles[profile_name])
    source = dict(resolution=f'profiles.{profile_name}', fps=f'profiles.{profile_name}')
    for key, value in (((overrides.get(instance['id']) or {}).get(profile_name)) or {}).items():
        if value is not None:
            effective[key] = value
            source[key] = f"camera_overrides.{instance['id']}.{profile_name}"
    effective['resolution'] = [int(v) for v in effective['resolution']]
    check_rgb_resolution(effective['resolution'], params['sensor']['resolution'])
    if effective['fps'] > params['sensor']['max_fps']:
        raise ValueError(f"{instance['id']} {profile_name}: fps {effective['fps']} exceeds sensor.max_fps {params['sensor']['max_fps']}")
    effective['binning'] = params['sensor']['resolution'][0] / effective['resolution'][0]
    params.update(effective, name=profile_name, source=source)
    return params


def rgb_device_record(profile: dict, calibration: dict, optics: str) -> dict:
    """manifest devices.<rgb id>: the resolved profile and the effective acquisition values actually used."""
    intr = calibration['intrinsics']
    return dict(kind='rgb', profile=profile, output_pixel_format='rgb8', optics=optics,
                effective=dict(profile=profile['name'], resolution=[intr['width'], intr['height']], fps=profile['fps'],
                               hfov_deg=intr['hfov_deg'], fx=intr['fx'], fy=intr['fy'], cx=intr['cx'], cy=intr['cy'],
                               exposure_s=profile['exposure_s'], distortion=profile['distortion'], source=profile['source'],
                               png_compress_level=profile['png_compress_level'], jpeg_quality=profile['jpeg_quality'],
                               focal_length_mm=intr['focal_mm'], sensor_width_mm=intr['horizontal_aperture_mm'],
                               binning=profile.get('binning'), camera=profile.get('model'), lens=profile.get('lens')))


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


FREE_VIEW = 'free'      # preset name reported for a free (viewer-driven) presentation view


def free_presentation_camera_calibration(pres_cfg: dict, eye, target, focal_mm: float) -> dict:
    """Intrinsics and portal-frame pose of a free presentation view (command 'camera'); same layout as a preset's."""
    w, h = pres_cfg['resolution']
    return dict(preset=FREE_VIEW, label='自由视角', frame='portal', instrument=False, follow_cart=False,
                intrinsics=camera_intrinsics(int(w), int(h), float(focal_mm), float(pres_cfg['horizontal_aperture_mm'])),
                pose=look_at_pose([float(v) for v in eye], [float(v) for v in target]))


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
    distortion = intr.get('distortion')
    if distortion_is_zero(distortion):           # ideal pinhole: exactly the pre-distortion arithmetic
        u = intr['cx'] + intr['fx'] * (x_cam / depth)
        v = intr['cy'] - intr['fy'] * (y_cam / depth)
        return float(u), float(v), float(depth)
    xd, yd = distort_normalized(x_cam / depth, -y_cam / depth, distortion)   # OpenCV: y down
    return float(intr['cx'] + intr['fx'] * xd), float(intr['cy'] + intr['fy'] * yd), float(depth)


def project_points(points_xyz, camera_calib: dict, *, min_depth_m: float = 0.05) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Vectorised project_point: portal-frame (N, 3) points -> (u, v, depth, valid) arrays.

    Same arithmetic as project_point (ideal pinhole when the distortion is zero, OpenCV Brown-Conrady otherwise);
    valid is False for points closer than min_depth_m along the optical axis (u, v are NaN there).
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
    distortion = intr.get('distortion')
    if not distortion_is_zero(distortion):
        k1, k2, p1, p2, k3 = (float(distortion[k]) for k in DISTORTION_KEYS)
        r2 = x * x + y * y
        radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
        x, y = (x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
                y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y)
    u = np.where(valid, intr['cx'] + intr['fx'] * x, np.nan)
    v = np.where(valid, intr['cy'] + intr['fy'] * y, np.nan)
    return u, v, depth, valid


def sensor_parameters(sensors: dict, instance: dict) -> dict:
    """Resolve a configured instrument's shared type settings and side RGB optics/mount.

    RGB: the side lens replaces the top lens; derived optics are added for every consumer (scene, gateway, capture):
    resolution (native sensor), horizontal_aperture_mm (sensor width), focal_mm, hfov_deg / vfov_deg.
    """
    params = dict(sensors[instance['type']])
    if instance['type'] == 'rgb':
        if instance['mount'] == 'post_inner_face':
            params.update(params['side_mount'])
            params['bracket_offset_xyz'] = [0.0, params['mount_x'][instance['side']], 0.0]
        sensor, lens = params['sensor'], params['lens']
        params['resolution'] = list(sensor['resolution'])
        params['horizontal_aperture_mm'] = rgb_sensor_size_mm(sensor)[0]
        params['focal_mm'] = lens['focal_length_mm']
        params['hfov_deg'], params['vfov_deg'] = rgb_fov_deg(sensor, lens['focal_length_mm'])
    return params
