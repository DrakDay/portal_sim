"""USD prim path conventions for the scene layer (audit B2/B4/B13). Pure: no USD or Isaac Sim imports.

The roots come from config/scene.yaml `paths`; the child names below are fixed by the scene contract. sim/ and the
Isaac-side tools build every scene prim path through this module instead of writing "/World/..." literals.
"""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

# NuRec 3DGS export: the particle arrays live on this child of the default prim; its type name contains the marker.
SPLAT_CHILD = 'Splats'
SPLAT_TYPE_MARKER = 'Gaussian'

# Fixed child names under the configured roots.
SENSOR_BODY = 'body'
SENSOR_CAMERA = 'camera'
LIGHT_DOME, LIGHT_SUN = 'dome', 'sun'
GROUND_FLOOR = 'floor'
ENVIRONMENT_ROOM, ENVIRONMENT_CAMERAS = 'room', 'ReferenceCameras'
LIDAR_PROXY_ROOM = 'room'
COLLISION_ROOM = 'room'
ROBOT_BODY = 'body'          # the referenced robot asset under the robot root
# tools/validate_cart.py builds its own offline stage under the world root.
VALIDATION_MESH, VALIDATION_REFERENCE, VALIDATION_CAMERA = 'Mesh', 'Reference', 'Camera'


def child(parent: str, *names: str) -> str:
    return '/'.join((parent, *names))


def is_splat_type(type_name: str) -> bool:
    return SPLAT_TYPE_MARKER in type_name


@dataclass(frozen=True)
class ScenePaths:
    world: str
    lights: str
    ground: str
    rails: str
    portal: str
    portal_frame: str
    sensors: str
    cart: str
    cart_component: str
    environment: str
    lidar_proxy: str
    robot: str
    collision: str
    physics_scene: str

    @classmethod
    def from_config(cls, paths: Mapping) -> ScenePaths:
        """paths: the resolved scene.paths mapping (Config.as_dict()['scene']['paths'])."""
        return cls(**{name: paths[name] for name in cls.__dataclass_fields__})

    @property
    def cart_component_name(self) -> str:
        return self.cart_component.rsplit('/', 1)[1]

    def sensor(self, sensor_id: str) -> str:
        return child(self.sensors, sensor_id)

    def sensor_body(self, sensor_id: str) -> str:
        return child(self.sensors, sensor_id, SENSOR_BODY)

    def sensor_camera(self, sensor_id: str) -> str:
        return child(self.sensors, sensor_id, SENSOR_CAMERA)

    def sensor_child(self, sensor_id: str, name: str) -> str:
        return child(self.sensors, sensor_id, name)

    def lidar_proxy_room(self) -> str:
        return child(self.lidar_proxy, LIDAR_PROXY_ROOM)

    def collision_room(self) -> str:
        return child(self.collision, COLLISION_ROOM)

    def robot_body(self) -> str:
        return child(self.robot, ROBOT_BODY)

    def environment_room(self) -> str:
        return child(self.environment, ENVIRONMENT_ROOM)

    def environment_cameras(self) -> str:
        return child(self.environment, ENVIRONMENT_CAMERAS)

    def validation(self, name: str) -> str:
        return child(self.world, name)
