"""Which policy runner drives the inspection robot, by platform.

One registry, so the only place that knows the robot is a Boston Dynamics Spot is the `'spot'` entry.
`MissionPhase` asks for the platform of the configured robot and gets a runner spawned at its dock; it
never names a vendor or imports a vendor's module.

The platform is derived from `robot.asset`, which is the fact the configuration already carries
(`assets/platforms/spot/spot.usd` -> `spot`); no new configuration key was invented for this
extraction. A second platform would add its directory and its factory here, and the asset it ships
decides which one runs.

The dock pose goes to the runner's CONSTRUCTOR, not to a later `set_world_poses`: Isaac's
`restart_from_default_state()` restores the spawn-time default and discards anything set afterwards
(measured 2026-12-17). The robot spawns `spawn_height_m` above the floor with its legs hanging, as
Isaac's own example configuration does.

Imports are deferred into each factory, because `isaacsim.robot.policy.examples` loads only once Kit's
extensions are up. This module is import-safe without Isaac, which is what lets the registry itself be
tested; `spawn_runner` is not.
"""
from __future__ import annotations

import logging
import math

logger = logging.getLogger(__name__)


def _spot(*, prim_path: str, position, orientation):
    """Boston Dynamics Spot on Isaac's example quadruped policy (assets/platforms/spot/spot.usd)."""
    from isaacsim.robot.policy.examples import RobotPolicyRunner, get_spot_spec

    return RobotPolicyRunner(get_spot_spec(), prim_path=prim_path, position=position, orientation=orientation)


#: Platform name -> factory(prim_path, position, orientation) -> policy runner.
ROBOT_RUNNERS = {
    'spot': _spot,
}


def platform_of(asset: str) -> str:
    """The platform name of a configured `robot.asset` path: its directory under assets/platforms/.

    `assets/platforms/spot/spot.usd` -> `spot`. Read from the path rather than from a separate key, so
    the asset and the policy that drives it cannot be configured to disagree.
    """
    parts = [p for p in str(asset).replace('\\', '/').split('/') if p]
    if 'platforms' in parts:
        after = parts[parts.index('platforms') + 1:]
        if len(after) > 1:                       # a directory, not the file itself
            return after[0]
    raise RuntimeError(f'cannot tell the robot platform from robot.asset {asset!r}: expected '
                       f'assets/platforms/<platform>/<file>.usd (sim/liveview/robot_runners.py)')


def dock_spawn(dock: dict) -> tuple[list[float], list[float]]:
    """Spawn position and orientation quaternion (w, x, y, z) for a dock block.

    Yaw only: the dock is on the floor, and a quadruped spawns upright whatever its heading.
    """
    half_yaw = math.radians(dock['yaw_deg']) / 2.0
    dx, dy, dz = dock['position_xyz_m']
    return ([dx, dy, dz + dock['spawn_height_m']],
            [math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)])


def spawn_runner(asset: str, *, prim_path: str, dock: dict):
    """Build and spawn the policy runner for a configured `robot.asset`, at its dock.

    Needs Isaac's extensions to be up (the factory imports them).
    """
    platform = platform_of(asset)
    factory = ROBOT_RUNNERS.get(platform)
    if factory is None:
        raise RuntimeError(f'robot asset {asset!r} is platform {platform!r}, which has no runner; '
                           f'known platforms: {sorted(ROBOT_RUNNERS)} '
                           f'(sim/liveview/robot_runners.py ROBOT_RUNNERS)')
    position, orientation = dock_spawn(dock)
    runner = factory(prim_path=prim_path, position=position, orientation=orientation)
    runner.spawn()
    logger.info('[live] mission: %s spawned at the dock %s (yaw %.1f deg)', platform,
                [round(v, 3) for v in position], dock['yaw_deg'])
    return runner
