"""Sensor frame placement from config (audit B1). Pure: numpy only, testable without Isaac Sim.

Each instrument in sensors.instances gets its housing centre, size and orientation from the mount registered for
its `mount`, using the parameter block named by its `type`. The frame origin is the housing front face
(frame_origin: front_face) or the housing centre (center).
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from sim.scene_builder.authoring.geometry import rotmat_rpy_deg
from portal_core.sensors.instruments import sensor_parameters

SIGNS = {'left': 1, 'right': -1}


@dataclass(frozen=True)
class Placement:
    id: str
    type: str
    side: str | None
    frame_id: str
    center: np.ndarray       # housing centre (portal frame)
    size_xyz: np.ndarray     # housing size (body frame)
    rpy_deg: tuple           # body orientation
    body_offset: np.ndarray  # frame origin -> housing centre is -body_offset (body frame)
    origin: np.ndarray       # frame origin (portal frame)


MountFn = Callable[[dict, dict, dict], tuple]
MOUNTS: dict[str, MountFn] = {}


def mount(name: str):
    def register(fn: MountFn) -> MountFn:
        MOUNTS[name] = fn
        return fn
    return register


@mount('beam_underside')
def _beam_underside(portal: dict, sensors: dict, inst: dict):
    """C-mount on the beam underside: the body hangs down from the beam, centred at mount_y."""
    prm = sensors[inst['type']]
    lens_z = portal['portal']['beam_underside_z'] - prm['body_length']
    size = [prm['body_length']] + list(prm['size_xyz'][1:])
    return (0, prm['mount_y'], lens_z + prm['body_length'] / 2), size, prm['rpy_deg']


@mount('post_inner_face')
def _post_inner_face(portal: dict, sensors: dict, inst: dict):
    """On the post inner face (facing the track); right side mirrors yaw and the bracket offset."""
    prm, side = sensor_parameters(sensors, inst), inst['side']
    sgn = SIGNS[side]
    rr, pp, yy = prm['rpy_deg']
    rpy = (rr, pp, yy) if side == 'left' else (rr, pp, -yy)
    mz = prm['mount_z'][side] if isinstance(prm['mount_z'], dict) else prm['mount_z']
    yi = portal['portal']['post_inner_y']
    center = np.array([0.0, yi[side] - sgn * (sensors['side_mount']['standoff'] + prm['size_xyz'][0] / 2), mz])
    off = np.array(prm['bracket_offset_xyz'], float)
    if side == 'right':
        off[1] = -off[1]          # mirror the bracket so both sides move the same way in world X
    center = center + rotmat_rpy_deg(*rpy) @ off
    return center, prm['size_xyz'], rpy


def place(portal: dict, sensors: dict, inst: dict) -> Placement:
    if inst['mount'] not in MOUNTS:
        raise KeyError(f"sensors.instances.{inst['id']}.mount: no placement registered for {inst['mount']!r}; "
                       f"known: {sorted(MOUNTS)}")
    center, size_xyz, rpy = MOUNTS[inst['mount']](portal, sensors, inst)
    R = rotmat_rpy_deg(*rpy)
    center = np.asarray(center, float)
    size_xyz = np.asarray(size_xyz, float)
    front = sensors[inst['type']]['frame_origin'] == 'front_face'
    body_off = np.array([size_xyz[0] / 2, 0, 0]) if front else np.zeros(3)
    return Placement(id=inst['id'], type=inst['type'], side=inst.get('side'), frame_id=inst['frame'], center=center,
                     size_xyz=size_xyz, rpy_deg=tuple(rpy), body_offset=body_off, origin=center + R @ body_off)


def place_all(portal: dict, sensors: dict) -> list[Placement]:
    """All configured instruments, in sensors.instances order."""
    return [place(portal, sensors, inst) for inst in sensors['instances']]


def calibration_record(p: Placement) -> dict:
    """Fields compared with config/scene/scene_calibration.json (rounded as recorded in the scene sidecar)."""
    return dict(frame_id=p.frame_id, origin=p.origin.round(4).tolist(), rpy_deg=list(map(float, p.rpy_deg)))
