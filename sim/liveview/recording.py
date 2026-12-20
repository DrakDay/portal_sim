"""Sealing a live recording: what stops, what keeps going, and what that saves. Pure Python; no Isaac.

[USER 2026-12-20] A live recording is SEALED when the cart's pass window ends or the robot is dispatched.
From then on all SEVEN gantry streams write nothing more -- the five portal cameras no video, the two
gantry LiDAR no scans -- because the cart is parked and everything after it is the robot's to record.
Before this, pass_20261219_182725 dragged tens of seconds of still fast-forward onto the end of every
gantry video and wrote 1274 standing scans a side, enough that offline fusion replay concluded no cart
had passed at all (v_est_final -0.002 m/s, defects []).

**The LiDAR keeps publishing.** Its returns are still computed and still pushed to the live channel, so
the browser's 3-D point cloud shows the robot walking through the portal for the whole mission. Only the
disk write stops. That is the user's explicit requirement and the contract this controller must not
break; `_LiveCapture.processes_scan` is the other half of it.

Two switches, both from `capture.seal`, and they are independent:

  * `enabled` (default **true**) -- whether sealing happens at all. False keeps all seven gantry streams
    recording through a dispatch.
  * `pause_camera_rendering` (default **false**) -- with the recording sealed, also stop RENDERING the
    five cameras. Off by default so every instrument keeps running and streaming to the viewer, which is
    what an operator watching a dispatch expects; on for a fast smoke run or a performance A/B. Measured
    2026-12-20 with the five built as the captures build them: 29.21 -> 8.58 ms/update, resume clean, no
    black frames (wip/explore/FINDINGS_render_product_pause.md).

This module holds no stage and no Kit handle: it drives the capture objects it is given, so the whole
seal/unseal contract can be checked without Isaac.
"""
from __future__ import annotations

import logging

logger = logging.getLogger(__name__)


class LiveRecordingController:
    """Seals and unseals one live session's recording.

    Composed into the session rather than inherited, so the seal state and the rules about it sit in one
    place instead of being spread over `_LiveCapture` class attributes and two session methods.
    """

    def __init__(self, cap, *, enabled: bool = True, pause_camera_rendering: bool = False):
        """`cap` is the session's `_LiveCapture`; its `rgb_capture` and `thermal_capture` may be None or
        may appear later (a pass builds them), so they are read at each call rather than captured here.

        `enabled` false means the gantry's seven streams go on recording through a dispatch, and nothing
        here is ever applied. `pause_camera_rendering` is a separate choice ON TOP of sealing: it is
        ignored when `enabled` is false, because there is no seal to hang it on.
        """
        self.cap = cap
        self.enabled = bool(enabled)
        self.pause_camera_rendering = bool(pause_camera_rendering)
        # What the last seal did to rendering, for the status and the manifest: {stream: state}, or None
        # when rendering was not touched (switched off, or the pause failed).
        self.paused_cameras: dict | None = None
        self.seals = 0
        self.why: str | None = None

    # ---- the capture objects that exist right now ------------------------------------------------
    def _captures(self) -> list:
        """The gantry's camera captures, as they are at this moment. Never the payload: during a mission
        its two heads are the only cameras anyone is looking at."""
        return [c for c in (self.cap.rgb_capture, self.cap.thermal_capture) if c is not None]

    @property
    def sealed(self) -> bool:
        return bool(self.cap.sealed)

    # ---- sealing ---------------------------------------------------------------------------------
    def seal(self, why: str) -> bool:
        """Stop the gantry's recording to disk, and optionally its rendering. Idempotent.

        Returns whether this call did the sealing (False when it was already sealed, or when sealing is
        switched off). The two triggers -- the cart leaving its window and a dispatch -- overlap, which
        is why it has to be idempotent.
        """
        if not self.enabled or self.cap.sealed:
            return False
        self.cap.sealed = True
        for capture in self._captures():
            capture.sealed = True
        self.seals += 1
        self.why = why
        self.paused_cameras = self._set_rendering(False) if self.pause_camera_rendering else None
        return True

    def unseal(self) -> None:
        """Let the gantry record again: a new recording is opening. The counterpart of `seal`.

        Rendering is resumed whatever the switch says, and whatever this controller believes it paused:
        a session that was sealed while the switch was on and then had it turned off must not be left
        with five cameras that never render again.
        """
        self.cap.sealed, self.cap.sealed_scans = False, 0
        for capture in self._captures():
            capture.sealed = False
        self._set_rendering(True)
        self.paused_cameras = None
        self.why = None

    def _set_rendering(self, enabled: bool) -> dict | None:
        """Switch the gantry cameras' rendering. Returns {stream: state}, or None if it could not be done.

        Never raises into the simulation loop: a pause that fails costs performance, and a resume that
        fails costs the next pass its frames -- both are reported loudly, and neither is worth ending a
        live session the operator is watching.
        """
        states: dict = {}
        for capture in self._captures():
            try:
                states.update(capture.set_rendering(enabled))
            except Exception:  # noqa: BLE001 - the live loop and the control channel must survive
                logger.exception('[live] %s the gantry cameras failed; the session continues',
                                 'resuming' if enabled else 'pausing')
                return None
        return states

    # ---- reporting -------------------------------------------------------------------------------
    def status(self) -> dict:
        """What the viewer and the manifest are told about the seal."""
        return dict(sealed=self.sealed, why=self.why, scans_not_written=int(self.cap.sealed_scans),
                    camera_rendering_paused=self.paused_cameras is not None,
                    paused_cameras=sorted(self.paused_cameras) if self.paused_cameras else [],
                    seal_configured=self.enabled, pause_configured=self.pause_camera_rendering)
