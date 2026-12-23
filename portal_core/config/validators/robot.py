"""Rules about the inspection robot and its PTZ payload.

The payload moved out of `config/platforms/robot.yaml` into `config/sensors/ptz.yaml` on 2026-12-19, so
`validate_ptz` reads `cfg.sensors.ptz` for the camera and `cfg.robot` for what carries it. Error paths
name `sensors.ptz.*` for a payload value and `robot.*` for a value of the robot itself, which is where
each one has to be edited.
"""
from __future__ import annotations

import math

from portal_core.config.errors import require
from portal_core.config.model import Config
from portal_core.config.schema.robot import POLICY_TRAINED_HZ


def validate_ptz(cfg: Config) -> None:
    """PTZ payload: reachable zoom and tilt at each waypoint, declared optics, mount clear of the shell.

    With a zoom the lens cannot reach, the image would show a different field of view than the waypoint was planned for.
    """
    r, ptz = cfg.robot, cfg.sensors.ptz
    # robot.payload names the file the payload is configured in, and config/sensors/ is discovered by scanning the
    # directory. Without this check a robot declaring a payload that has no file would still carry the PTZ block.
    require(f'sensors.{r.payload}' in cfg.files, 'robot.payload',
            f'names config/sensors/{r.payload}.yaml, which is not among the configured sections '
            f'({sorted(k for k in cfg.files if k.startswith("sensors."))})')
    if not (r.enabled and ptz.enabled):
        return
    lo, hi = ptz.zoom_range
    for w in r.waypoints:
        require(lo <= w.ptz.zoom <= hi, f'robot.waypoints.{w.id}.ptz.zoom',
                f'must lie in sensors.ptz.zoom_range [{lo}, {hi}]')
        require(abs(w.ptz.tilt_deg) <= 90.0, f'robot.waypoints.{w.id}.ptz.tilt_deg',
                'must lie within +/-90 degrees of the body horizontal')
    require(ptz.rgb.hfov_deg is not None, 'sensors.ptz.rgb.hfov_deg',
            'the RGB camera needs a horizontal field of view')
    require(ptz.thermal.fov_deg is not None, 'sensors.ptz.thermal.fov_deg',
            'the thermal camera needs a horizontal x vertical field of view')
    # The camera must be clear of the robot's own shell. A mount inside the trunk renders the inside of it, a flat
    # pale image that looks like a blank wall (seen with a mount 0.19 m behind the trunk's front face). The test uses
    # the measured trunk. body_size_xyz_m is a clearance box (1.10 x 0.50 x 0.70) of more than four times the trunk's
    # volume and would reject valid mounts.
    t = r.trunk_bounds_m
    mx, my, mz = ptz.mount_xyz_m
    inside = (t.x[0] <= mx <= t.x[1]) and (t.y[0] <= my <= t.y[1]) and (t.z[0] <= mz <= t.z[1])
    require(not inside, 'sensors.ptz.mount_xyz_m',
            f'({mx}, {my}, {mz}) lies inside the measured trunk (robot.trunk_bounds_m: '
            f'x {t.x}, y {t.y}, z {t.z}): the camera would render the inside of the robot shell')
    # A payload video takes one frame every whole number of updates. Any other rate would be written into the MP4 as the
    # configured one while the frames came at another, so the video would play too fast or too slow.
    updates_hz = cfg.capture.timeline.updates_hz
    for channel in ('rgb', 'thermal'):
        video = getattr(ptz, channel).video
        if video.enabled and video.rate_hz is not None:
            every = updates_hz / video.rate_hz
            require(every >= 1.0 and abs(every - round(every)) < 1e-9, f'sensors.ptz.{channel}.video.rate_hz',
                    f'{video.rate_hz:g} Hz must divide capture.timeline.updates_hz ({updates_hz:g} Hz) evenly: the video '
                    'takes one frame every whole number of updates')
    require(ptz.thermal.preview.rate_hz <= updates_hz, 'sensors.ptz.thermal.preview.rate_hz',
            f'cannot exceed capture.timeline.updates_hz ({updates_hz:g} Hz)')
    require(ptz.preview.live_rate_hz <= updates_hz, 'sensors.ptz.preview.live_rate_hz',
            f'cannot exceed capture.timeline.updates_hz ({updates_hz:g} Hz)')
    require(ptz.thermal.preview.palette in ptz.thermal.palettes, 'sensors.ptz.thermal.preview.palette',
            'must be a key of sensors.ptz.thermal.palettes')
    for name, stops in ptz.thermal.palettes.items():
        ts = [s[0] for s in stops]
        require(len(ts) >= 2 and ts[0] == 0.0 and ts[-1] == 1.0 and all(a < b for a, b in zip(ts, ts[1:])),
                f'sensors.ptz.thermal.palettes.{name}', 'stops need t from 0 to 1, strictly increasing')
    pw, ph = ptz.thermal.resolution
    gw, gh = ptz.thermal.preview.grid
    require(pw % gw == 0 and ph % gh == 0, 'sensors.ptz.thermal.preview.grid',
            f'must divide the resolution {pw}x{ph}')


def validate_robot(cfg: Config) -> None:
    """Inspection robot: waypoints inside the room, clear of the fusion corridor, and no accidental portal transit.

    The robot walks on a dynamically simulated gait, so every pose is approximate; these rules reject a geometry
    that cannot work at all, not an imprecise one. Bounds come from the measured room, not from assumptions.
    """
    r = cfg.robot
    if not r.enabled:
        return
    p = cfg.portal
    floor_z = p.ground_z
    # The usable floor is the LiDAR room proxy's extent in the portal frame (lab_room.measured, registration).
    # -Y is a wall right next to the track, so a waypoint there is a configuration error, not a tight fit.
    reg = cfg.lab_room.registration.origin_in_room
    rail_x = cfg.lab_room.measured.usable_rail_x
    require(bool(r.waypoints), 'robot.waypoints', 'at least one waypoint is required while robot.enabled')
    ids = [w.id for w in r.waypoints]
    require(len(set(ids)) == len(ids), 'robot.waypoints', f'duplicate waypoint id in {ids}')
    require(any(w.capture for w in r.waypoints), 'robot.waypoints', 'at least one waypoint must have capture: true')

    # A misspelt part would tell the seat that no waypoint sees it.
    parts = [q.name.split('_') for q in cfg.fusion.thermal.nominal_parts]
    known = {f'{kind}@axle_{axle}_{side}' for kind, axle, side in parts}
    for w in r.waypoints:
        for camera in ('rgb', 'thermal'):
            unknown = sorted(set(getattr(w.covers, camera, ())) - known)
            require(not unknown, f'robot.waypoints.{w.id}.covers.{camera}',
                    f'unknown part {unknown}; expected any of {sorted(known)}')

    validate_ptz(cfg)

    half_w = r.body_size_xyz_m[1] / 2
    corridor_y = p.cart.width_y / 2 + p.envelope.lateral_tolerance
    posts = p.portal.post_inner_y
    for name, pos, yaw in [('robot.dock', r.dock.position_xyz_m, r.dock.yaw_deg)] + \
                          [(f'robot.waypoints.{w.id}', w.position_xyz_m, w.yaw_deg) for w in r.waypoints]:
        x, y, z = pos
        require(abs(z - floor_z) < 1e-6, f'{name}.position_xyz_m',
                f'z must be the floor {floor_z} (portal.ground_z), got {z}')
        # A robot may stand inside the fusion corridor: fusion/lidar/tracking.py identifies the cart as an object and
        # clusters the robot separately (measured 2026-12-18: with injected quadruped returns the fused cart is 0.755 m).
        # Only physical reach limits where it stands: this rule and `validate_waypoint_standing_room`.
        # Beside the track the room is only open on +Y, because -Y is a wall about 2 cm out (wip/explore/room_bounds.py,
        # 2026-12-17). Past the ends of the track bed the floor is open on both sides: at x = -2.367 and -1.8 it runs
        # unbroken from y = -1.5 to +2.0 with nothing in the body band (unified mesh, 2026-12-18), so a waypoint there can
        # look along the length of the cart.
        # The bed's own extent decides whether there is floor here. The gait error is about standing room beside the bed
        # and belongs to `validate_waypoint_standing_room`.
        bed_x0, bed_x1 = cfg.lab_room.measured.track_bed_x
        if bed_x0 <= x <= bed_x1:
            require(y > 0, f'{name}.position_xyz_m',
                    f'must be on +Y alongside the track bed (x {bed_x0} .. {bed_x1}, '
                    'lab_room.measured.track_bed_x): the measured room has no floor on -Y there')

    # A body about 0.5 m wide with a gait error of about 0.6 m is a risk between posts 1.716 m apart, so a route
    # through the portal has to be chosen deliberately. The test only applies when the robot walks straight lines.
    # With mission.route_planning the occupancy map decides the path at run time, and
    # `sim/scene_builder/robot/physics_stage.py` reports it in the run log. For the configured points the planner goes
    # around the end of the track bed at x = -1.9 (measured 2026-12-18).
    if not r.mission.route_planning:
        route = [r.dock.position_xyz_m] + [w.position_xyz_m for w in r.waypoints] + \
                ([r.dock.position_xyz_m] if r.mission.return_to_dock else [])
        crosses = any((a[0] > 0) != (b[0] > 0) for a, b in zip(route, route[1:]))
        inner = min(posts.left, -posts.right)
        require(r.allow_portal_transit or not crosses, 'robot.allow_portal_transit',
                f'the straight route crosses the portal plane (inner width {inner * 2:.3f} m, body '
                f'{r.body_size_xyz_m[1]} m, gait error ~0.6 m): set it deliberately, keep every waypoint '
                'on one side of x = 0, or enable robot.mission.route_planning')

    require(r.mission.refine_speed_mps <= r.mission.speed_mps, 'robot.mission.refine_speed_mps',
            'the refining approach must not be faster than the travel speed')
    require(r.mission.refine_within_m > r.mission.arrive_tolerance_m, 'robot.mission.refine_within_m',
            'must exceed arrive_tolerance_m, otherwise refining never starts')
    require(r.mission.mission_timeout_s > r.mission.arrive_timeout_s * len(r.waypoints),
            'robot.mission.mission_timeout_s', 'must exceed arrive_timeout_s times the number of waypoints')
    require(cfg.inspection.agent_timeout_s < cfg.inspection.decision_timeout_s, 'inspection.agent_timeout_s',
            'must be below decision_timeout_s, or the inspection ends before the rule can answer for the agent')
    # The wall ceiling only exists to stop a stuck robot holding the session, so it must be no tighter
    # than the simulated budget: a live pass renders nine instruments and runs well below real time, so
    # a wall budget under the simulated one ends healthy missions mid-route (measured 2026-12-18).
    require(r.mission.mission_wall_timeout_s >= r.mission.mission_timeout_s,
            'robot.mission.mission_wall_timeout_s',
            'must be at least mission_timeout_s: the simulation runs slower than real time, so a '
            'tighter wall budget ends missions that are progressing normally')
    # The bundled policy was trained at 500 Hz (physx_env.yaml dt = 0.002, measured 2026-12-17). 500 is not a multiple of
    # the 60 Hz update rate, so the rate can only be close: keep it within 10 % of the trained one.
    rate, updates_hz = r.physics.rate_hz, cfg.capture.timeline.updates_hz
    require(abs(rate / updates_hz - round(rate / updates_hz)) < 1e-9, 'robot.physics.rate_hz',
            f'must be a whole multiple of capture.timeline.updates_hz: {rate:g} / {updates_hz:g} Hz = '
            f'{rate / updates_hz:.3f} physics steps per update')
    require(not r.physics.enabled or abs(rate - POLICY_TRAINED_HZ) / POLICY_TRAINED_HZ <= 0.10,
            'robot.physics.rate_hz',
            f'{rate:g} Hz deviates more than 10 % from the {POLICY_TRAINED_HZ:.0f} Hz the bundled policy was trained at')
    ob_ids = [o.id for o in r.scenario.obstacles]
    require(len(set(ob_ids)) == len(ob_ids), 'robot.scenario.obstacles', f'duplicate obstacle id in {ob_ids}')
    for obstacle in r.scenario.obstacles:
        require(all(s > 0 for s in obstacle.size_xyz_m), f'robot.scenario.obstacles.{obstacle.id}.size_xyz_m',
                'every side must be positive')
    # Travel beyond the scanned rails has no measured floor under it.
    for w in r.waypoints:
        require(rail_x[0] - 1.5 <= w.position_xyz_m[0] - reg[0] <= rail_x[1] + 1.5,
                f'robot.waypoints.{w.id}.position_xyz_m', 'x lies far outside the scanned room')
    validate_waypoint_standing_room(cfg)


def validate_waypoint_standing_room(cfg: Config) -> None:
    """Standing room beside the track for each inspection waypoint.

    The rule applies alongside the track bed only. The bed does not run the length of the room: on the unified mesh, in
    0.3 m slices through the body band, the centreline carries geometry for x = -1.5 .. +1.5 and is bare floor outside it
    (measured 2026-12-18, lab_room.measured.track_bed_x). Beyond the ends the robot may stand on the centreline and look
    down the length of the cart.
    """
    r = cfg.robot
    if not (r.enabled and r.physics.enabled):
        return
    # Facing the cart, the body's extent toward the track is half its width swept by the yaw tolerance --
    # not half the diagonal, which would assume an arbitrary standing orientation.
    sweep = math.radians(r.mission.arrive_yaw_tolerance_deg)
    half_toward = 0.5 * (r.body_size_xyz_m[1] * math.cos(sweep) + r.body_size_xyz_m[0] * math.sin(sweep))
    clearance = half_toward + r.mission.arrive_tolerance_m
    corridor_y = cfg.portal.cart.width_y / 2 + cfg.portal.envelope.lateral_tolerance
    bed_x0, bed_x1 = cfg.lab_room.measured.track_bed_x
    # The body's own footprint decides whether the bed is beside this stance. The gait error is already in `clearance`
    # below, where it widens the room the stance needs. Measured 2026-12-18: wp_2 at x = -2.367 has the bed 0.87 m
    # away and nothing within its body footprint.
    half_len = 0.5 * r.body_size_xyz_m[0]
    for w in r.waypoints:
        x, y = w.position_xyz_m[0], w.position_xyz_m[1]
        if not (bed_x0 - half_len <= x <= bed_x1 + half_len):
            continue        # past the end of the bed: the centreline is floor, nothing to keep clear of
        require(abs(y) >= corridor_y + clearance, f'robot.waypoints.{w.id}.position_xyz_m',
                f'|y| must be at least {corridor_y + clearance:.3f} m (corridor {corridor_y:.3f} + body half-extent '
                f'{half_toward:.3f} + gait error {r.mission.arrive_tolerance_m}) for a waypoint beside the track '
                f'bed (x {bed_x0} .. {bed_x1}, lab_room.measured.track_bed_x): closer leaves no standing room')
