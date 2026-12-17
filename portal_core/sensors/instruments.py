"""Effective parameters of a configured instrument (sensors.instances entry + its type block).

Every consumer (scene build, capture, backend) resolves an instrument through these functions, so mount-specific
optics and per-camera acquisition overrides are applied in one place.
"""
from __future__ import annotations

from portal_core.sensors.rgb import RGB_PROFILES, check_rgb_resolution, rgb_fov_deg, rgb_sensor_size_mm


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
