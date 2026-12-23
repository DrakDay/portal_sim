"""Sealing a live recording: what stops and what keeps going. Pure Python; no Isaac.

[USER 2026-12-20] A live recording is sealed when the cart's pass window ends, and stays sealed while the robot is out,
whether it is dispatched during the pass or after it. From then on the gantry cameras write no video and the gantry LiDARs
no scans, because the cart is parked and what follows is the robot's to record. `capture.seal.keep_recording` names the
instruments that go on (portal_core/config/schema/capture.py `Seal`).

A seal is a set of stream names. The capture objects hold it as `sealed` and ask whether their stream is in it.

The LiDAR keeps publishing. Its returns are still computed and pushed to the live channel, so the browser's 3-D point
cloud shows the robot walking for the whole mission ([USER 2026-12-20]). `_LiveCapture.processes_scan` is the other half
of that rule.

This module holds no stage and no Kit handle. It drives the capture objects it is given, so it can be tested without
Isaac.
"""
from __future__ import annotations

import logging

logger = logging.getLogger(__name__)


class LiveRecordingController:
    """Seals and unseals one live session's recording.

    Composed into the session rather than inherited, so the seal state and the rules about it sit in one
    place instead of being spread over `_LiveCapture` class attributes and two session methods.
    """

    def __init__(self, cap, streams, *, keep_recording=(), pause_camera_rendering: bool = False):
        """`cap` is the session's `_LiveCapture`; its `rgb_capture` and `thermal_capture` may be None or
        may appear later (a pass builds them), so they are read at each call rather than captured here.

        `streams` are the gantry's cameras and LiDARs. A seal stops all of them but `keep_recording`; with every one
        kept there is nothing to seal. `pause_camera_rendering` also stops the cameras rendering while sealed.
        """
        self.cap = cap
        self.keep_recording = tuple(keep_recording)
        self.to_seal = frozenset(streams) - frozenset(keep_recording)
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

        Returns whether this call did the sealing (False when it was already sealed, or when every stream is kept). The cart
        leaving its window and a dispatch can both ask for it.
        """
        if not self.to_seal or self.cap.sealed:
            return False
        self.cap.sealed = self.to_seal
        for capture in self._captures():
            capture.sealed = self.to_seal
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
        self.cap.sealed, self.cap.sealed_scans = frozenset(), 0
        for capture in self._captures():
            capture.sealed = frozenset()
        self._set_rendering(True)
        self.paused_cameras = None
        self.why = None

    def _set_rendering(self, enabled: bool) -> dict | None:
        """Switch the gantry cameras' rendering. Returns {stream: state}, or None if it could not be done.

        Never raises into the simulation loop. A failed pause costs performance and a failed resume costs the next pass its
        frames; both are logged as errors, and the session goes on.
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
                    sealed_streams=sorted(self.cap.sealed), keep_recording=list(self.keep_recording),
                    pause_configured=self.pause_camera_rendering)
