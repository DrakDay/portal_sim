"""Where the walking robot was, at any time a sensor asks. Pure NumPy: no Isaac, USD or warp.

The mission reads the robot's articulation once per timeline update. A LiDAR scan's rays are spread
across a scan period and the robot keeps walking through it, so the LiDAR re-cast needs a pose per RAY,
not per update -- hence the interpolation here. Taken out of `mission_phase.py` (which needs Isaac) so
the convention and the interpolation can be checked against hand-computed answers: a wrong pose gives
plausible ranges in the wrong place, and no smoke test catches that.

Poses are read from the robot's own articulation, as a real one would report from odometry -- never from
truth.
"""
from __future__ import annotations

import numpy as np

from sim.acquisition.lidar.transforms import world_from_body

__all__ = ['PoseTrack', 'world_from_body']


class PoseTrack:
    """The samples a dispatch has taken, and the poses they answer.

    `collection_pose` is where the body stood when the LiDAR collected its triangles in the body frame;
    it is the answer before anything has been sampled. Identity would be a claim that the robot stands at
    the world origin, which it does not.
    """

    def __init__(self, collection_pose: np.ndarray | None = None):
        # (t, x, y, z, yaw_deg) per update, on the acquisition clock.
        self.samples: list[tuple[float, float, float, float, float]] = []
        self.collection_pose = np.eye(4) if collection_pose is None else np.asarray(collection_pose, float)

    def __len__(self) -> int:
        return len(self.samples)

    def __bool__(self) -> bool:
        return bool(self.samples)

    def append(self, t: float, position, yaw_deg: float) -> None:
        """Record one update's pose. `t` is the acquisition clock (timeline minus the epoch origin), NOT
        the mission's own sim_t: the LiDAR's ray times are rebased to that origin and the two zeros
        differ by up to a scan period."""
        self.samples.append((float(t), float(position[0]), float(position[1]), float(position[2]),
                             float(yaw_deg)))

    def set_collection_pose(self, position, yaw_deg: float) -> np.ndarray:
        """Remember where the body stands now as the frame the geometry was collected in, and return it."""
        self.collection_pose = world_from_body(position[0], position[1], position[2],
                                               np.radians(float(yaw_deg)))[0]
        return self.collection_pose

    def pose_at(self, times: np.ndarray) -> np.ndarray:
        """World-from-body transforms at the given ray times, (N, 4, 4), for the LiDAR re-cast.

        Linear in position and angle between the per-update samples: an update is 1/60 s and the gait
        moves centimetres in that time, so interpolating is closer to the truth than holding the last
        sample. Before the first sample, or after the last, the nearest one is held -- the robot was
        standing at its dock, or has stopped.

        Row-vector convention, as USD writes transforms and as `rays_into_body` expects.
        """
        n = len(times)
        if not self.samples:
            return np.tile(self.collection_pose, (n, 1, 1))
        track = np.asarray(self.samples, float)
        ts = track[:, 0]
        # Unwrap the heading before interpolating: 179 deg to -179 deg is a 2 degree turn, not 358.
        return world_from_body(np.interp(times, ts, track[:, 1]), np.interp(times, ts, track[:, 2]),
                               np.interp(times, ts, track[:, 3]),
                               np.interp(times, ts, np.unwrap(np.radians(track[:, 4]))))
