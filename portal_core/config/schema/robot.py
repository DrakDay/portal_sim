"""config/platforms/robot.yaml: the inspection robot (quadruped), its dock, inspection waypoints, PTZ payload and scenarios.

The robot is not one of the nine portal instruments: it is an actuator that reacts to an alert, walks to configured
inspection waypoints, captures a PTZ image pair at each and returns to its dock. Its mission runs as its own
acquisition epoch after a cart pass, never inside one.

Measured reality the defaults respect (do not "fix" these without re-measuring):
  * The usable floor is almost entirely on +Y. The LiDAR room proxy spans y = -0.02 .. 6.35 m in the portal frame,
    so the -Y side is a wall right next to the track and holds no waypoint.
  * The portal is 1.716 m wide inside (posts at y = +0.833 / -0.883). Spot is about 0.5 m wide and its RL gait
    lands within ~0.6 m of a commanded pose (measured on the bundled example, 2026-12-17), so a path through the
    portal is not safe by default; `allow_portal_transit` has to be set deliberately.
  * Floor is z = portal.ground_z = -0.317 m relative to the rail top.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Annotated, Literal

from .field_types import Bounds, Nonnegative, Positive, PositiveInt


Vec3 = tuple[float, float, float]
Resolution = tuple[PositiveInt, PositiveInt]
Interval = Annotated[tuple[float, float], 'increasing']
Yaw = Annotated[float, Bounds(-180.0, 180.0)]

# Physics rate the bundled Spot policy was trained at: assets/robot/spot_policies/physx_env.yaml `dt: 0.002`
# (read 2026-12-17). It does not divide the 60 Hz project timeline, so the configured rate is necessarily
# approximate and validation bounds how far it may stray. Replacing the policy artefact means re-reading this.
POLICY_TRAINED_HZ = 500.0


@dataclass(frozen=True)
class PtzPose:
    """Pan/tilt/zoom of the payload head at an inspection waypoint, relative to the robot body."""

    pan_deg: Annotated[float, Bounds(-180.0, 180.0)] = 0.0
    tilt_deg: Annotated[float, Bounds(-90.0, 90.0)] = 0.0   # negative = down, towards the cart
    zoom: Annotated[float, Bounds(1.0, 30.0)] = 1.0         # optical zoom factor of the RGB head


@dataclass(frozen=True)
class Waypoint:
    """One inspection stop: where to stand, which way to face, where to point the head.

    position_xyz_m is the body centre on the floor in the portal frame. Approximate by nature: the gait cannot hit
    it exactly, so `mission.arrive_tolerance_m` decides when the robot counts as arrived and the pose actually
    reached is what gets recorded with each image.
    """

    id: Annotated[str, 'identifier']
    position_xyz_m: Vec3
    yaw_deg: Yaw = 0.0
    ptz: PtzPose = PtzPose()
    capture: bool = True            # false = a via point the robot only passes through


@dataclass(frozen=True)
class Dock:
    """Charging dock: where the robot waits, and where every mission begins and ends.

    `position_xyz_m` z is the floor, like every waypoint. The robot is *spawned* `spawn_height_m` above it with
    its legs hanging, and settles onto the floor -- the policy's own env config does the same (`init_state.pos.z
    = 0.5`, measured 2026-12-17). Spawning with the body at floor level puts the legs underneath the floor, and
    the robot never stands up: it sat at the dock for 20 s without walking.
    """

    position_xyz_m: Vec3
    yaw_deg: Yaw = 0.0
    spawn_height_m: Positive = 0.5


@dataclass(frozen=True)
class MissionConfig:
    """How the robot executes a mission. Tolerances are sized for an RL gait, not for a rail-guided actuator."""

    speed_mps: Positive = 1.0
    settle_s: Nonnegative = 1.5             # hold still before capturing, to limit body sway in the image
    # Measured gait accuracy was 0.62 m / 27 deg over the bundled example's course (2026-12-17), so a tight
    # tolerance would never be met. Approach ends when the body centre is within this radius.
    arrive_tolerance_m: Positive = 0.35
    arrive_yaw_tolerance_deg: Positive = 20.0
    # Optional slow final approach once inside `refine_within_m`, to trade time for a closer pose.
    refine_enabled: bool = True
    refine_within_m: Positive = 0.8
    refine_speed_mps: Positive = 0.3
    # A waypoint the robot cannot reach in time is abandoned, recorded with the reason, and the mission continues
    # to the next one; it never blocks the simulation.
    arrive_timeout_s: Positive = 30.0
    # Budget in SIMULATED seconds; the mission state machine measures it on the simulation clock.
    mission_timeout_s: Positive = 300.0
    # Wall-clock ceiling for one dispatch, so a live session cannot be held by a robot that is stuck.
    # Separate from mission_timeout_s because the two measure different clocks: a live pass renders nine
    # instruments while the gait runs, so a simulated second costs several wall seconds (measured
    # 2026-12-18: the mission hit a 300 s WALL limit after capturing wp_1, with wp_2 still ahead,
    # because the simulated budget was being applied to wall time).
    mission_wall_timeout_s: Positive = 1800.0
    return_to_dock: bool = True
    trigger: Literal['on_alert', 'manual', 'off'] = 'on_alert'
    # Route planning around the room's obstacles (portal_core/robot/navigation.py, 2026-12-18). Off, the
    # mission walks straight at each commanded position, which is what it did before and what the
    # synthetic tests drive.
    route_planning: bool = True
    route_cell_m: Positive = 0.05
    route_snap_radius_m: Positive = 0.8


@dataclass(frozen=True)
class PhysicsConfig:
    """PhysX settings for the quadruped. The gait is dynamically simulated: results are not bit-reproducible
    between runs (user accepted 2026-12-17), so every image records the pose actually reached."""

    enabled: bool = True
    # The bundled policy's env config asks for physics dt = 0.002 s (500 Hz) with decimation 10, so the policy
    # itself is evaluated at 50 Hz (assets/robot/spot_policies/physx_env.yaml, read 2026-12-17). 500 Hz does not
    # divide the 60 Hz project timeline (8.333 substeps), so the user chose 8 substeps = 480 Hz: the timeline and
    # every instrument stay as they are, and the physics step is 4 % longer than the policy was trained with.
    # Whether the gait tolerates that is a measured question, not an assumption -- see FUSION_STATE.
    substeps_per_update: PositiveInt = 8
    policy: str = 'assets/platforms/spot/policies/physx_policy.onnx'
    # The policy's evaluation period (physics dt x decimation, 50 Hz for the bundled artefact) is read by the
    # runner that queries the network; it arrives with that runner in R5 rather than sitting here unconsumed.
    # Standard gravity. Here rather than in portal.yaml: it is a property of the simulation, not of the measured
    # portal, and nothing else in the project simulates dynamics.
    gravity_m_s2: Positive = 9.81
    # Continuous collision detection: a foot moving fast relative to its own size can tunnel through a thin
    # collider in one step. Cheap insurance rather than a necessity.
    enable_ccd: bool = True
    solver: Literal['TGS', 'PGS'] = 'TGS'
    # 2026-12-18: collision_mesh removed. The contact geometry is no longer generated here; the robot
    # collides with the one unified room mesh (lab_room.room_unified), the same one the LiDAR sees.


@dataclass(frozen=True)
class Obstacle:
    """A box placed in the scene to block a path, for reachability scenarios."""

    id: Annotated[str, 'identifier']
    position_xyz_m: Vec3
    size_xyz_m: Vec3


@dataclass(frozen=True)
class ScenarioConfig:
    """Conditions to vary between runs (user 2026-12-17: the point of the simulation is comparing robot results
    across scenarios). None = inherit the scene / mission value, so a scenario states only what it changes."""

    # Lighting changes both the RGB appearance and, through the rendered scene, what the thermal head sees.
    dome_light_intensity: Nonnegative | None = None
    sun_light_intensity: Nonnegative | None = None
    # Path blocking: reachability under obstruction.
    obstacles: tuple[Obstacle, ...] = ()
    # Gait stress: faster commands make the pose at capture time worse.
    speed_scale: Positive = 1.0


@dataclass(frozen=True)
class TrunkBounds:
    """The robot trunk's measured extent in its own frame (x forward, y left, z up).

    Distinct from `body_size_xyz_m`, which is a conservative clearance approximation. Measured
    2026-12-18 from the asset, because the PTZ mount has to be clear of the shell and the approximation
    is far too large to tell.
    """

    x: Interval
    y: Interval
    z: Interval


@dataclass(frozen=True)
class PtzCamera:
    """One camera of the robot's PTZ payload."""

    resolution: Resolution
    # RGB gives a single horizontal FOV at 1x zoom; thermal gives H x V like the portal's A70 does.
    hfov_deg: Positive | None = None
    fov_deg: tuple[Positive, Positive] | None = None


@dataclass(frozen=True)
class PtzVideo:
    """Continuous MP4 recording of the payload pair during a dispatch (user, 2026-12-18).

    Encoding parameters come from sensors.rgb.video -- one NVENC configuration for the whole project --
    so only the sampling rate lives here. 30 Hz matches the portal's thermal cameras (sensors.thermal.fps)
    and is what the user asked for; measured 2026-12-18 it costs 5.83 ms to downscale a 4K frame on the
    acquisition thread and 5.55 ms to encode it on a worker, which a run at RTF ~0.2 absorbs easily.
    A rate at or above capture.timeline.updates_hz records every update; higher means nothing, because
    the timeline itself advances at updates_hz.
    """

    enabled: bool = True
    rate_hz: Positive = 30.0


@dataclass(frozen=True)
class PtzPayload:
    """The robot's own inspection camera pair (R4, 2026-12-18). Not one of the nine portal instruments.

    The nine are fixed and record continuously through a pass; this pair takes one lossless frame each
    while the robot stands at an inspection point, AND records continuously to MP4 for the whole
    dispatch (the user's request, 2026-12-18) -- the same two-stream rule the portal cameras follow.
    The user asked for 4K RGB and a 512-line thermal on 2026-12-17, which differ from the portal's
    Basler and FLIR A70 on purpose -- a different class of device.

    No gimbal geometry is modelled (the user chose this on 2026-12-18): the cameras hang off the robot
    body and pan/tilt are their rotation relative to it. Enough to verify imaging, and it avoids
    inventing an enclosure nobody has measured. The cost is that the gimbal appears in neither the LiDAR
    returns nor the colliders.
    """

    enabled: bool = True
    mount_xyz_m: Vec3 = (0.25, 0.0, 0.17)
    # [USER 2026-12-20] 1080p, not 4K: a 4K head rendering on the video's 30 Hz tick made a live
    # mission unacceptably slow (measured 2026-12-19). ptz.video.rate_hz is unchanged.
    rgb: PtzCamera = PtzCamera(resolution=(1920, 1080), hfov_deg=69.0)
    thermal: PtzCamera = PtzCamera(resolution=(640, 512), fov_deg=(45.0, 36.0))
    zoom_range: Interval = (1.0, 8.0)
    video: PtzVideo = PtzVideo()


@dataclass(frozen=True)
class RobotConfig:
    """Inspection robot (sim/scene_builder/robot/, portal_core/robot/). Off by default: the nine portal
    instruments and every existing recording are unaffected while `enabled` is false."""

    enabled: bool = False
    # Third-party asset (NVIDIA Isaac asset library, Boston Dynamics Spot). Licence noted by the user.
    asset: str = 'assets/platforms/spot/spot.usd'
    # The prim paths are scene.paths.robot / robot_dock, like every other prim path in the project.
    body_size_xyz_m: Vec3 = (1.10, 0.50, 0.70)   # [DATASHEET approx] footprint used for clearance checks
    trunk_bounds_m: TrunkBounds = TrunkBounds(x=(-0.429, 0.444), y=(-0.122, 0.122), z=(-0.105, 0.095))
    dock: Dock = Dock(position_xyz_m=(1.60, 1.20, -0.317), yaw_deg=180.0)
    waypoints: tuple[Waypoint, ...] = ()
    mission: MissionConfig = MissionConfig()
    ptz: PtzPayload = PtzPayload()
    physics: PhysicsConfig = PhysicsConfig()
    scenario: ScenarioConfig = ScenarioConfig()
    # Walking between the portal posts (1.716 m inside) with a ~0.5 m body and ~0.6 m gait error risks a collision,
    # so a path that crosses the portal plane is rejected unless this is set deliberately.
    allow_portal_transit: bool = False
