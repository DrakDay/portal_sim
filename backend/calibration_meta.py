"""Reading a recorded device's calibration and optics out of a pass manifest.

Where the device sits, how it is turned, and what vertical span its rings cover. Used by `GatewayState._device_meta`
(every stream the manifest announces) and `client_config._replay_instrument` (the nine configured instruments).

A pose present in the manifest is passed through untouched; a missing one is derived from `sensor_to_portal`. When the
manifest records neither, the result is None, which the viewer shows as unknown.
"""
from __future__ import annotations

import math

from portal_core.calibration.pinhole import rotmat_to_rpy_deg


def placement(calib: dict | None) -> tuple[list | None, list | None]:
    """(origin, rpy_deg) of one device: the recorded pair if present, else derived from sensor_to_portal."""
    cal = calib or {}
    origin, rpy_deg = cal.get('origin'), cal.get('rpy_deg')
    T = cal.get('sensor_to_portal')
    if T is not None and len(T) >= 3:
        if origin is None:
            origin = [float(T[0][3]), float(T[1][3]), float(T[2][3])]
        if rpy_deg is None:
            rpy_deg = rotmat_to_rpy_deg(T)
    return origin, rpy_deg


def ring_elevations(device: dict | None) -> list[float]:
    """A LiDAR's per-ring elevations as recorded, dropping the nulls a partial readback leaves."""
    dev = device or {}
    raw = dev.get('emitter_elevation_deg_attr') or dev.get('ring_elevation_deg') or []
    return [float(v) for v in raw if v is not None]


def vfov_bounds_deg(device: dict | None) -> list[float] | None:
    """[lowest, highest] ring elevation, or None when fewer than two rings were recorded."""
    elev = ring_elevations(device)
    if len(elev) < 2:
        return None
    return [round(min(elev), 2), round(max(elev), 2)]


def lidar_fov_deg(device: dict | None) -> list[float] | None:
    """[360, vertical span] of a recorded LiDAR, or None without at least two ring elevations."""
    elev = ring_elevations(device)
    if len(elev) < 2:
        return None
    return [360.0, round(max(elev) - min(elev), 1)]


def camera_fov_deg(intrinsics: dict | None) -> list[float] | None:
    """[hfov, vfov] from recorded pinhole intrinsics: the stated pair, else vfov from height and fy."""
    intr = intrinsics or {}
    if intr.get('hfov_deg') is not None and intr.get('vfov_deg') is not None:
        return [float(intr['hfov_deg']), float(intr['vfov_deg'])]
    if intr.get('hfov_deg') is not None and intr.get('fy') and intr.get('height'):
        return [float(intr['hfov_deg']),
                math.degrees(2 * math.atan(float(intr['height']) / (2 * float(intr['fy']))))]
    return None
