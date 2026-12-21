"""Operator commands of a live session: one table, one place that decides what each command does.

`CommandDispatcher` owns the sequence every command goes through -- parse, check the transition, apply,
acknowledge, log, publish -- and `HANDLERS` says what "apply" means for each one. The session keeps the
state; this module keeps the control flow, which is why it needs no Isaac and is tested without one.

**The transition is checked before anything changes.** `next_state` raises `CommandRejected` for a
command the current state does not allow, and it is called first, so a rejected command cannot leave
the session half-moved.

**A still render is not for every state.** Rendering a still PAUSES the timeline. That is right when
time is not advancing and fatal while the robot is out: PhysX stops stepping and the gait freezes where
it stood, permanently -- measured 2026-12-18, the robot stopped mid-transit after capturing both
waypoints because the view was being dragged, and physics_steps never moved again. MISSION advances
time exactly as RUNNING does, so both get a moving frame instead. That rule lives in `needs_still`.
"""
from __future__ import annotations

import logging

from portal_core.live.control import (MISSION, PAUSED, RUNNING, STOPPED, CommandRejected, ack, next_state,
                                      parse_command)

logger = logging.getLogger(__name__)

# Commands after which a still is rendered, when the new state is one that may be stilled.
STILL_AFTER = ('reset', 'view', 'pause', 'camera')


def needs_still(state: str, cmd_name: str) -> bool:
    """Whether to render a still after this command. See the module docstring: never while time advances."""
    return state not in (RUNNING, MISSION, STOPPED) and cmd_name in STILL_AFTER


def _start(session, cmd, applied: dict) -> None:
    session._start_pass(save=bool(cmd.args.get('save', False)))


def _pause(session, cmd, applied: dict) -> None:
    session.timeline.pause()
    session.rtf.reset()


def _resume(session, cmd, applied: dict) -> None:
    session.pacer.reanchor()
    session.timeline.play()


def _mission(session, cmd, applied: dict) -> None:
    """Dispatch the robot, or queue the dispatch until the cart has finished its window.

    [USER 2026-12-20, plan A] Dispatching while the cart is still inside its window used to start the
    robot there and then, which sealed the gantry's recording early and -- worse -- built a PhysicsScene
    (8 substeps an update) in the middle of the pass. On pass_20261220_132624 the alert came at t=2.17 s
    of a 1.0->7.4 s window: RGB kept a clean 0.050 s cadence up to t=2.267 and then collapsed to
    0.25-0.30 s for the rest of the pass, 88 of 134 frames gone, and the LiDAR stopped at t=2.067.
    Queuing instead lets the cart finish undisturbed; sim/liveview/session.py dispatches the moment its
    window closes, inside the same pass_id, the same timeline and the same manifest.
    """
    save = bool(cmd.args.get('save', False))
    waypoints = cmd.args.get('waypoints')
    if session.cart_window_open():
        applied.update(session.queue_mission(save=save, waypoints=waypoints))
        return
    applied.update(session._start_mission(save=save, waypoints=waypoints))


def _reset_or_shutdown(session, cmd, applied: dict) -> None:
    """Both end whatever is running; only `reset` then prepares the stage for the next pass."""
    # A dispatch queued against a pass that is being torn down must not be honoured against the next
    # one [USER 2026-12-20, plan A]. Cleared before the pass is written, so the ack reports it.
    if session.pending_mission is not None:
        session.pending_mission = None
        applied['queued_mission_cancelled'] = True
    if session.state in (RUNNING, PAUSED):
        path, error = session._finish_pass(cmd.cmd)
        applied['saved'] = path is not None
        if path is not None:
            applied['written'] = str(path)
        if error:
            applied['error'] = error
    if session.mission is not None:
        applied['mission'] = session.mission.close()
        session.mission = None
        session.continuous_mission = False
        session._restore_view_after_mission()
        session.missions.release_timeline()
    if cmd.cmd == 'reset':
        session.epoch += 1                             # new epoch: clean queues, no pass until start
        session.pass_id, session.pass_ = None, None
        session.lifecycle = None                       # the orchestrator reads this as the inspection's end
        session.rtf.reset()
        session._set_pose(session.plan.cart_x(0.0))
        session._publish_meta()


def _speed(session, cmd, applied: dict) -> None:
    session.pacer.set_rate(cmd.args['rate'])
    applied['rate'] = cmd.args['rate']


def _view(session, cmd, applied: dict) -> None:
    session.preset, session.free_cam = cmd.args['preset'], None
    session._set_pose(session.cart_x)
    applied['preset'] = session.preset


def _camera(session, cmd, applied: dict) -> None:
    session.free_cam = {k: cmd.args[k] for k in ('eye', 'target', 'focal_mm')}
    session._set_pose(session.cart_x)
    applied['camera'] = dict(session.free_cam)


HANDLERS = {
    'start': _start,
    'pause': _pause,
    'resume': _resume,
    'mission': _mission,
    'reset': _reset_or_shutdown,
    'shutdown': _reset_or_shutdown,
    'speed': _speed,
    'view': _view,
    'camera': _camera,
}


class CommandDispatcher:
    """Applies operator commands to one `LiveSession`.

    Holds no state of its own: the session is the single source of truth for state, epoch and pass, and
    every handler reads and writes it there. One instance per session, built in its constructor.
    """

    def __init__(self, session, *, commands, presets, free_limits):
        self.session = session
        self.commands, self.presets, self.free_limits = commands, presets, free_limits

    def apply(self, cmd) -> dict:
        """Apply one parsed command and return what it changed. Raises CommandRejected before any change."""
        session = self.session
        new = next_state(session.state, cmd.cmd)       # raises CommandRejected before anything changes
        applied: dict = {}
        handler = HANDLERS.get(cmd.cmd)
        if handler is not None:
            handler(session, cmd, applied)
        # A queued mission (_mission, plan A) has not started: the session stays RUNNING so the cart
        # finishes its window, and the loop dispatches when it closes. Everything else takes `new`.
        if not applied.get('queued'):
            session.state = new
        if needs_still(new, cmd.cmd):
            drag = cmd.cmd == 'camera' and not cmd.args['settle']
            session._render_still(session.pc['free_camera']['drag_still_updates'] if drag else None)
        return applied

    def handle(self, requests) -> None:
        """Parse, apply and acknowledge each request. One failure never stops the simulation loop."""
        session = self.session
        sp = session.viewer.speed
        for req in requests:
            try:
                cmd = parse_command(req.msg, presets=self.presets, speed_choices=sp.choices,
                                    allow_unthrottled=sp.allow_unthrottled, allowed=self.commands,
                                    free_camera=self.free_limits)
            except CommandRejected as exc:
                rid = req.msg.get('id') if isinstance(req.msg, dict) else None
                req.reply(self._ack(None, ok=False, error=str(exc), request_id=rid))
                continue
            try:
                applied = self.apply(cmd)
                error = applied.get('error')        # state changed, but writing the pass reported a failure
                req.reply(self._ack(cmd, ok=error is None, applied=applied, error=error))
                if cmd.cmd != 'camera' or cmd.args['settle'] or error:   # drags send many; log only where they end
                    print(f'[live] {cmd.cmd} {cmd.args or ""} -> {session.state} '
                          f'(epoch {session.epoch}, {session.pass_id})'
                          f'{"; ERROR " + error if error else ""}', flush=True)
            except CommandRejected as exc:
                req.reply(self._ack(cmd, ok=False, error=str(exc)))
            except Exception as exc:  # noqa: BLE001 - report to the client; the simulator loop keeps running
                logger.exception('[live] command %s failed', cmd.cmd)
                req.reply(self._ack(cmd, ok=False, error=f'{type(exc).__name__}: {exc}'))
            session._publish_status(force=True)

    def _ack(self, cmd, **kwargs):
        session = self.session
        return ack(cmd, state=session.state, epoch=session.epoch, pass_id=session.pass_id, **kwargs)
