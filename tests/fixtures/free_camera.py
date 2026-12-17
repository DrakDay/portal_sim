"""Free presentation camera: the shipped limits and one valid camera command."""
from __future__ import annotations

from portal_core.live.control import free_camera_limits
from tests.fixtures.repository import CFG


CAMERA_LIMITS = free_camera_limits(CFG.presentation.free_camera)
COMMAND_LIMITS = dict(presets=dict(CFG.presentation.presets), speed_choices=CFG.viewer.speed.choices, allow_unthrottled=True,
         free_camera=CAMERA_LIMITS)
VALID_CAMERA = dict(eye=[2.0, 1.5, 1.2], target=[0.0, 0.0, 0.3], focal_mm=12, settle=False)


def camera_command(**args):
    return dict(id='a', cmd='camera', args=dict(VALID_CAMERA, **args))
