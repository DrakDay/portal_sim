"""config/robot.yaml: the inspection robot (quadruped), its dock, inspection waypoints, PTZ payload and scenarios.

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
    mission_timeout_s: Positive = 300.0
    return_to_dock: bool = True
    trigger: Literal['on_alert', 'manual', 'off'] = 'on_alert'


@dataclass(frozen=True)
class CollisionMesh:
    """Contact geometry for the robot, generated from the same cleaned 3DGS as the LiDAR room proxy but with
    contact-oriented parameters (sim/scene_builder/environment/collision_mesh.py).

    Why not reuse the LiDAR proxy mesh directly (user asked 2026-12-17): a 3DGS has no surfaces at all, and the
    proxy reconstructed from it is tuned for ray intersection. Reused as contact geometry it fails three ways --
    the reconstructed floor has centimetre scan ripple, so a foot lands at a different height every step and the
    flat-ground RL gait shakes or sinks; the triangle count is far above what per-step convex queries can carry;
    and reconstruction noise (filled holes, glass, floaters) becomes a phantom obstacle, which would make
    "the path is blocked" an artefact of the scan rather than a fact about the room.
    """

    output: str = 'assets/lab/room_collision.usdc'
    # Coarser than the LiDAR proxy's 0.03 m: contact needs a low triangle budget, not surface detail.
    voxel_m: Positive = 0.08
    min_opacity: Annotated[float, Bounds(0.0, 1.0)] = 0.2
    max_scale_m: Positive = 0.2
    smooth_sigma_voxels: Nonnegative = 1.0
    iso_density: Positive = 0.15
    # Larger than the proxy's 300 voxels: a small blob is scan noise, and as a collider it blocks the robot.
    min_component_voxels: PositiveInt = 800
    # Everything within this height of ground_z is discarded and replaced by one flat plane.
    floor_band_top_z: Positive = 0.12
    floor_thickness_m: Positive = 0.10
    # The four room walls as colliders. The -Y wall sits ~2 cm from the track, which is what keeps the robot on
    # the +Y side in physics as well as in validation (user chose 2026-12-17).
    walls: bool = True
    wall_thickness_m: Positive = 0.10
    # Robust room extent for the floor plane and walls, as percentiles of the splat distribution.
    extent_percentiles: Annotated[tuple[Annotated[float, Bounds(0, 100)], Annotated[float, Bounds(0, 100)]],
                                  'increasing'] = (0.5, 99.5)
    # Scan colliders are kept only within this margin of the mission route and below `ceiling_above_floor_m`.
    # This, not a coarser voxel, is what keeps the triangle count down: coarsening bleeds the iso-surface outward
    # by about half a voxel and closes the gap the robot stands in (measured 2026-12-17), which would make a
    # reachable waypoint read as blocked. Cropping drops geometry that can never be contacted instead.
    mission_area_margin_m: Positive = 2.0
    ceiling_above_floor_m: Positive = 1.2
    # Regions with measured geometry: excluded from the scan mesh and rebuilt from the measurements instead.
    exclude_boxes: tuple[str, ...] = ('rail_left', 'rail_right', 'scanned_portal')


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
    policy: str = 'assets/robot/spot_policies/physx_policy.onnx'
    # The policy's evaluation period (physics dt x decimation, 50 Hz for the bundled artefact) is read by the
    # runner that queries the network; it arrives with that runner in R5 rather than sitting here unconsumed.
    # Standard gravity. Here rather than in portal.yaml: it is a property of the simulation, not of the measured
    # portal, and nothing else in the project simulates dynamics.
    gravity_m_s2: Positive = 9.81
    # Continuous collision detection: a foot moving fast relative to its own size can tunnel through a thin
    # collider in one step. The room floor is a 0.10 m slab, so this is cheap insurance rather than a necessity.
    enable_ccd: bool = True
    solver: Literal['TGS', 'PGS'] = 'TGS'
    collision_mesh: CollisionMesh = CollisionMesh()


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
class RobotConfig:
    """Inspection robot (sim/scene_builder/robot/, portal_core/robot/). Off by default: the nine portal
    instruments and every existing recording are unaffected while `enabled` is false."""

    enabled: bool = False
    # Third-party asset (NVIDIA Isaac asset library, Boston Dynamics Spot). Licence noted by the user.
    asset: str = 'assets/robot/spot/spot.usd'
    # The prim paths are scene.paths.robot / robot_dock, like every other prim path in the project.
    body_size_xyz_m: Vec3 = (1.10, 0.50, 0.70)   # [DATASHEET approx] footprint used for clearance checks
    dock: Dock = Dock(position_xyz_m=(1.60, 1.20, -0.317), yaw_deg=180.0)
    waypoints: tuple[Waypoint, ...] = ()
    mission: MissionConfig = MissionConfig()
    physics: PhysicsConfig = PhysicsConfig()
    scenario: ScenarioConfig = ScenarioConfig()
    # Walking between the portal posts (1.716 m inside) with a ~0.5 m body and ~0.6 m gait error risks a collision,
    # so a path that crosses the portal plane is rejected unless this is set deliberately.
    allow_portal_transit: bool = False
