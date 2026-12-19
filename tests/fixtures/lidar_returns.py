"""Deterministic stand-ins for the RTX LiDAR output and the scene raycasters (sim/acquisition/lidar)."""
from __future__ import annotations

import numpy as np

from portal_core.config import load_config

ROBOT_PRIM = '/World/Robot/body/visuals_body'


class FakeRaycaster:
    """Deterministic stand-in for sim/acquisition/lidar/raycast.py SceneRaycaster.cast (misses, cart-time dependence, two prims)."""

    def __init__(self):
        self.calls = 0
        self.body_calls = 0

    def cast(self, origin, dirs, cart_x, max_t, body_pose=None):
        self.calls += 1
        rng = 1.0 + 3.0 * np.abs(dirs[:, 0]) + 0.5 * np.abs(dirs[:, 1])
        if cart_x is not None:
            rng = rng + 0.1 * np.asarray(cart_x)
        rng = np.where(dirs[:, 2] > 0.6, -1.0, np.minimum(rng, max_t))
        nrm = dirs * np.array([1.0, -1.0, 1.0])
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True)
        path = np.where(dirs[:, 1] > 0, '/World/Cart/test/frame', '/World/LidarProxy/room').astype(object)
        path[rng < 0] = ''
        if body_pose is not None:
            # A posed body in front of the sensor: rays aimed its way come back shorter, carrying the
            # robot's prim path. Its distance follows the body's x, so a wrong pose per ray shows up.
            self.body_calls += 1
            pose = np.asarray(body_pose, float)
            near = (dirs[:, 0] > 0.9) & (rng >= 0)
            rng = np.where(near, 0.25 + 0.1 * pose[:, 3, 0], rng)
            path = np.where(near, ROBOT_PRIM, path).astype(object)
        return rng, nrm, path


def make_scan(seed: int, ts_ns: int, n: int = 6000, with_obj: bool = True) -> dict:
    g = np.random.default_rng(seed)
    r = g.uniform(0.2, 40.0, n)
    r[g.random(n) < 0.03] = 0.0
    r[g.random(n) < 0.01] = np.nan
    return dict(ts_ns=ts_ns, az=g.uniform(-180, 180, n), el=g.uniform(-45, 45, n), r=r,
                intensity=g.random(n).astype(np.float32), ring=g.integers(0, 128, n).astype(np.uint16),
                off_ns=np.sort(g.integers(0, 100_000_000, n)).astype(np.int64),
                obj=np.array(g.integers(0, 6, n), dtype=object) if with_obj else None)


STABLE_IDS = {1: '/World/Rails/rail_left', 2: '/World/Portal/frame/post', 3: '/World/Cart/test/body',
              4: '/World/Portal/sensors/lidar_left/body'}          # 0 and 5 map to no prim (3DGS)


OTHER_BODY = {'left': '/World/Portal/sensors/lidar_right/body', 'right': '/World/Portal/sensors/lidar_left/body'}
BODY_RANGE = 1.6


class FakeOccluders:
    """Each side sees the other LiDAR's housing as a wall at BODY_RANGE m for rays pointing across the track."""

    def __init__(self):
        self.sides = []

    def cast(self, side, origin, dirs, max_t):
        self.sides.append(side)
        across = dirs[:, 1] * (-1 if side == 'left' else 1) > 0.6
        t = np.where(across, BODY_RANGE, -1.0)
        nrm = np.tile([0.0, 1.0 if side == 'left' else -1.0, 0.0], (len(dirs), 1))
        path = np.where(across, OTHER_BODY[side], '').astype(object)
        return t, nrm, path

    def summary(self):
        return {s: dict(prims=[OTHER_BODY[s]], triangles=12) for s in OTHER_BODY}


def sensor_setup():
    """Shipped capture and LiDAR settings, with the two sensor poses that the fake raycasters expect."""
    cfg = load_config(environ={}).as_dict()
    cap, lidar = cfg['capture'], cfg['sensors']['lidar']
    sides = cap['lidar']['sides']
    rot = {s: np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]) * (1 if k == 0 else -1)
           for k, s in enumerate(sides)}
    pose = {s: (rot[s], np.array([0.0, 0.79 * (1 - 2 * k), 0.34])) for k, s in enumerate(sides)}
    return cfg, cap, lidar, sides, pose
