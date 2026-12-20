"""Sending the inspection robot out when fusion's alert says to.

This is the operator's decision taken automatically, and the gateway is where it belongs: the simulator
must not dispatch on its own alert (it would be deciding something that is not its to decide -- the
user's architecture, 2026-12-18), and fusion runs here rather than in the simulator, so this is the
first place that both sees an alert and can send a command.

Split out of backend/app.py on 2026-12-20 (Commit 4.1), which fixed two defects in the process:

  * **No source gate.** The decision read `robot_trigger` alone, so a REPLAY whose recorded result
    carried an alert would dispatch the robot -- replaying a pass that alerted sent a real robot out.
    The gate now lives in `armed()` and is checked on the alert path, not only at composition time.
  * **Armed once, at startup.** backend/__main__.py set the trigger only when the process started live,
    so a gateway started in replay and switched to live with POST /api/source never armed, and one
    started live and switched to replay stayed armed. The trigger is now configured unconditionally and
    `switch_source()` tells the dispatcher, which also clears the dispatched-pass memory: a new source
    is a new pass, and the robot must be dispatchable for it.

Alerts arrive once per LiDAR scan while the cart is still passing, so `dispatch_once` keeps one cart to
one dispatch. Dispatching mid-pass is deliberate: every instrument keeps recording through the mission,
so the whole demonstration lands in one pass rather than two (user's decision, 2026-12-18).
"""
from __future__ import annotations

import logging
import threading
import time

from backend.state import LIVE

logger = logging.getLogger(__name__)

# The source kinds a dispatch may happen under. Only a live simulator has a robot to send; a replay has
# a recording of one, and its recorded alert must not send anything.
LIVE_ONLY = (LIVE,)


class RobotDispatcher:
    """Decides, and issues, the automatic dispatch of the inspection robot.

    `trigger` is robot.mission.trigger: 'on_alert' arms it, 'manual' and 'off' leave every dispatch to
    the operator, and None is the same as 'off'. `control` is the callable that reaches the simulator
    (Gateway hands it `source.control`, late-bound so a source switch is picked up). `publish_ack`
    broadcasts the simulator's answer to the browsers.

    Nothing here raises: a failed dispatch is logged and the pass is released so a later alert can try
    again, because a gateway that dies on a robot command takes the whole demonstration with it.
    """

    AUTO_TRIGGER = 'on_alert'

    def __init__(self, *, trigger: str | None, control, publish_ack, source: str = LIVE):
        self.trigger = trigger
        self._control = control
        self._publish_ack = publish_ack
        self.source = source
        self.lock = threading.Lock()
        self.dispatched_pass: str | None = None       # the pass a dispatch was last issued for
        self.thread: threading.Thread | None = None
        self.dispatches = 0
        self.failures = 0
        self.refused_not_live = 0                     # alerts ignored because the source is not live

    def armed(self) -> bool:
        """Whether an alert may dispatch right now: the trigger says so AND the source is live.

        Both halves, every time. The source is checked here rather than once at composition because a
        browser can switch it at any moment (POST /api/source) and a replay must never dispatch.
        """
        return self.trigger == self.AUTO_TRIGGER and self.source in LIVE_ONLY

    def switch_source(self, source: str) -> None:
        """A new source is a new pass: remember which one, and forget what was dispatched for the old.

        Without the reset a gateway switched from live to replay and back would still hold the previous
        live pass's id, and if the new pass happened to carry that id it would be refused a dispatch.
        """
        with self.lock:
            self.source = source
            self.dispatched_pass = None

    def busy(self) -> bool:
        """Whether a dispatch is still waiting for the simulator (which spends a second or two on it)."""
        thread = self.thread
        return thread is not None and thread.is_alive()

    def on_result(self, result: dict | None) -> bool:
        """Consider one fusion result for dispatch. Returns whether one was started. Never raises.

        Called from the fusion callback, off the state lock: `control` blocks until the simulator acks,
        and the simulator spends a second or two building the physics and planning the route.
        """
        if not isinstance(result, dict):
            return False
        alert = result.get('alert')
        if not alert:
            return False
        if self.trigger != self.AUTO_TRIGGER:
            return False
        if self.source not in LIVE_ONLY:
            # A recorded pass that alerted is being replayed. The alert is real, the robot is not.
            self.refused_not_live += 1
            logger.debug('robot dispatch skipped: source is %s, not live (pass %s)',
                         self.source, alert.get('pass_id'))
            return False
        from portal_core.robot import dispatch_once

        with self.lock:
            go, reason = dispatch_once(alert, self.trigger, already_dispatched_pass=self.dispatched_pass)
            if not go or self.busy():
                return False
            # Claimed before the thread starts, so the next scan's alert does not dispatch again while
            # this one is still waiting for the simulator's ack.
            self.dispatched_pass = alert.get('pass_id')
            thread = threading.Thread(target=self._dispatch, args=(alert, reason), daemon=True,
                                      name='robot-dispatch')
            self.thread = thread
        logger.info('robot dispatch: %s (pass %s)', reason, alert.get('pass_id'))
        thread.start()
        return True

    def _dispatch(self, alert: dict, reason: str) -> None:
        """Issue the mission command and broadcast its ack. Runs on its own thread; never raises."""
        request_id = f'auto-dispatch-{time.time_ns()}'
        try:
            result = self._control('mission', {'save': True}, request_id)
        except Exception as exc:  # noqa: BLE001 - a failed dispatch must not take the gateway down
            self.failures += 1
            logger.warning('robot dispatch failed: %s: %s', type(exc).__name__, exc)
            self._release(alert)
            return
        if not result.get('ok'):
            self.failures += 1
            logger.warning('robot dispatch rejected by the simulator: %s', result.get('error'))
            self._release(alert)
        else:
            self.dispatches += 1
            # The simulator queues a dispatch asked for while the cart is still inside its window and
            # sends the robot when the window closes ([USER 2026-12-20, plan A]; sim/liveview/commands.py).
            # It is still one dispatch and the claim on `dispatched_pass` still holds -- only the moment
            # the robot leaves the dock differs, and saying so beats a log that reads as if it already had.
            queued = bool((result.get('applied') or {}).get('queued'))
            logger.info('robot %s for %s: %s', 'dispatch queued' if queued else 'dispatched',
                        alert.get('pass_id'), reason)
        self._publish_ack(result)

    def _release(self, alert: dict) -> None:
        """Let a later alert of this pass try again: nothing was dispatched."""
        with self.lock:
            if self.dispatched_pass == alert.get('pass_id'):
                self.dispatched_pass = None

    def stats(self) -> dict:
        """What the gateway reports about automatic dispatch, under `robot` in /api/snapshot's `gateway`
        block and in `health` (backend/app.py stats(); diagnostics, not an API contract)."""
        return dict(trigger=self.trigger, source=self.source, armed=self.armed(),
                    dispatched_pass=self.dispatched_pass, dispatches=self.dispatches,
                    failures=self.failures, refused_not_live=self.refused_not_live)
