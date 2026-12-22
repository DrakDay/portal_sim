"""The presentation view of a live session: the operator's camera, never an instrument.

Everything about the one camera the browser watches -- which preset or free view is active, where it
stands, its calibration, grabbing a frame for the encoder, and rendering a still while time is not
advancing. Its resolution, presets and JPEG quality are `config/ui/presentation.yaml`; it is not one of
the nine configured instruments and nothing in fusion or evaluation reads it.

Two rules here are measured, not stylistic:

**A still render pauses the timeline, so never during a mission.** PhysX stops stepping with it and the
gait does not recover: measured 2026-12-18, a view dragged during a mission froze the robot mid-transit
for the rest of the run, with the loop still updating and physics_steps never moving again. Callers are
expected to check the state, but a dispatch is too expensive to lose to one that forgets, so
`render_still` refuses on its own as well.

**A frame that follows a timeline update is older than the clock says.** The annotator's `get_data`
returns a frame `presentation.live.frame_lag_updates` updates old, so `frame_time` subtracts that for a
playing frame and leaves a still alone. Display only: no instrument reads this path.

Needs Isaac: it reads an annotator and drives the renderer.
"""
from __future__ import annotations

import logging
import time

import numpy as np
from pxr import Usd

from portal_core import profiling
from portal_core.calibration.presentation import (FREE_VIEW, all_presentation_presets_calibration,
                                                  free_presentation_camera_calibration,
                                                  presentation_camera_calibration)
from sim import runtime as sim_runtime
from sim.scene_builder import presentation_camera

logger = logging.getLogger(__name__)


class PresentationController:
    """The presentation camera of one `LiveSession`.

    The session keeps the state this reads (preset, free_cam, cart_x, mission, pass_); this owns what
    is done with it. One instance per session, built in its constructor.
    """

    def __init__(self, session):
        self.session = session
        self.pc = session.pc

    # ---- which view ---------------------------------------------------------------------------------------------
    def view_name(self) -> str:
        """The preset's name, or FREE_VIEW while the operator is driving the camera."""
        s = self.session
        return FREE_VIEW if s.free_cam is not None else s.preset

    def camera(self) -> dict:
        """Calibration of the view as it stands now: free view, or the preset at the cart's position."""
        s = self.session
        if s.free_cam is not None:
            f = s.free_cam
            return free_presentation_camera_calibration(self.pc, f['eye'], f['target'], f['focal_mm'])
        return presentation_camera_calibration(self.pc, s.preset, offset_x=getattr(s, 'cart_x', 0.0),
                                               robot_xyz=self.robot_xyz())

    def preset_cameras(self) -> dict:
        """Every preset's calibration, for the meta the viewer reads once per epoch."""
        return all_presentation_presets_calibration(self.pc)

    def robot_xyz(self):
        """Where the inspection robot stands, for a follow_robot preset; None if nowhere.

        Read from the mission's driver while it is out (the robot's own articulation, as everything
        else about its pose is), and from the configured dock otherwise -- a docked robot IS at its
        dock, and a preset that follows it should frame the dock rather than the world origin.
        """
        s = self.session
        if not s.config.robot.enabled:
            return None
        mission = s.mission
        if mission is not None and mission.driver is not None:
            try:
                position, _ = mission.driver.pose()
                return (float(position[0]), float(position[1]), float(position[2]))
            except Exception:  # noqa: BLE001 - a camera must never break the loop
                logger.debug('[live] follow_robot: reading the robot pose failed', exc_info=True)
        return tuple(float(v) for v in s.config.robot.dock.position_xyz_m)

    def set_pose(self, x: float) -> None:
        """Place the camera for cart position `x`. A free view stays fixed in the portal frame."""
        s = self.session
        if s.free_cam is not None:
            presentation_camera.set_look_at(s.camera, s.free_cam['eye'], s.free_cam['target'],
                                            s.free_cam['focal_mm'])
        else:
            presentation_camera.set_pose(s.camera, self.pc, s.preset, x, self.robot_xyz())

    def follow_robot(self) -> None:
        """Re-place a camera that follows the robot. During a dispatch nothing else does: the pose is otherwise
        written with the cart's, and the cart is parked."""
        s = self.session
        if s.free_cam is None and self.pc['presets'][s.preset].get('follow_robot'):
            with Usd.EditContext(s.stage, s.session_layer):
                self.set_pose(s.cart_x)

    # ---- frames -------------------------------------------------------------------------------------------------
    def frame_time(self, playing: bool) -> float | None:
        """The sim time to stamp a frame with: the configured frame lag earlier while playing, raw time for a
        still."""
        s = self.session
        t = s._sim_t()
        if t is None or not playing:
            return t
        return t - self.pc['live']['frame_lag_updates'] * s.plan.dt

    def grab_frame(self, playing: bool = False) -> None:
        """Read the annotator and hand one frame to the encoder.

        `playing`: the frame follows a timeline update, so it shows the state `frame_time` stamps it with;
        a still render shows the current state.

        A buffer the renderer has not filled yet is SKIPPED, never substituted: a missing presentation
        frame is honest, an invented one is not.
        """
        s = self.session
        with profiling.get().span('presentation.grab', cat='sim'):
            data = np.asarray(s.rgb.get_data())
            if data.ndim != 3 or not data.size:
                return                                     # renderer not ready yet: missing, never substituted
            s.frame_seq += 1
            s.frames_rendered += 1
            s.encoder.submit(data.copy(), dict(epoch=s.epoch, generation=s.generation, pass_id=s.pass_id,
                                               seq=s.frame_seq, sim_t=self.frame_time(playing),
                                               preset=self.view_name(), state=s.state,
                                               width=int(data.shape[1]), height=int(data.shape[0]),
                                               camera=self.camera(),
                                               rendered_wall=time.time()))

    def render_still(self, updates: int | None = None) -> None:
        """Render the view without advancing time (idle, paused, completed).

        `updates`: renderer updates (default presentation.live.still_updates; fewer while the viewer
        drags the view). Refuses while the robot is out -- see the module docstring.
        """
        s = self.session
        if s.mission is not None:
            return
        if s.timeline.is_playing():
            s.timeline.pause()
        n = updates or self.pc['live']['still_updates']
        with profiling.get().span('still_render', cat='sim', updates=n):
            sim_runtime.update(s.app, n)
            self.grab_frame()               # inside the span: the grab is part of what a still costs
