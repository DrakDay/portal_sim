"""Live simulation control (V1): command contract, state machine and the loopback control channel. No Isaac imports.

The browser never reaches the simulator: viewer -> gateway (HTTP) -> ControlClient -> ControlServer in the simulator
process (runtime.live.control_port, loopback only, never the Isaac python_server port). The simulator applies a command
between timeline updates and acknowledges it only after the state actually changed (SENSOR_FUSION §7 "Live").

Wire format: one JSON object per line (UTF-8). Request {"id", "cmd", "args"}; reply {"type": "ack", "id", "cmd", "ok",
"state", "epoch", "pass_id", "error", "applied"}.
"""
from __future__ import annotations

import json
import math
import queue
import socket
import threading
import time
from dataclasses import dataclass, field

from portal_core.live import check_loopback

# States of the simulator's live session.
IDLE, RUNNING, PAUSED, COMPLETED, STOPPED = 'idle', 'running', 'paused', 'completed', 'stopped'
# The inspection robot walking its mission on the same timeline (2026-12-18). A distinct state because
# nothing about a cart pass applies: no plan window, no nine instruments, no cart motion -- the timeline
# advances to drive a gait and take two photographs.
MISSION = 'mission'
STATES = (IDLE, RUNNING, PAUSED, COMPLETED, MISSION, STOPPED)
# Commands a client may send. 'shutdown' ends the simulator process (operator / test harness; the gateway does not
# expose it to the browser).
COMMANDS = ('start', 'pause', 'resume', 'reset', 'speed', 'view', 'camera', 'mission', 'shutdown')
# 'camera' = free presentation view (eye, target, focal_mm, settle) inside presentation.free_camera limits; 'view' returns
# to a preset. Both move only the presentation camera, never an instrument, and are allowed in every running state.
# 'seek' (jump to a pass time) exists only for recorded passes (gateway ReplaySource); a live simulation cannot jump
# in time, so it is not a simulator command and the live link rejects it before the simulator sees it.
REPLAY_COMMANDS = ('seek',)
BROWSER_COMMANDS = ('start', 'pause', 'resume', 'reset', 'speed', 'view', 'camera', 'mission') + REPLAY_COMMANDS
# 'mission' dispatches the inspection robot from the interface. Dispatching on an alert is deliberately
# NOT done here: the simulator sends its alerts out to the operator's AI agent, and the agent decides
# whether to send the robot (the user's architecture, 2026-12-18). The simulator closing that loop itself
# would put the decision in the wrong place.
# Internal events, not commands: the planned pass reached its end and the run was written; the robot
# finished its mission (or gave up on it) and is back under the session's ordinary control.
PASS_COMPLETE = 'pass_complete'
MISSION_COMPLETE = 'mission_complete'

_TRANSITIONS = {
    'start': {IDLE: RUNNING, COMPLETED: RUNNING},
    'pause': {RUNNING: PAUSED},
    'resume': {PAUSED: RUNNING},
    'reset': {IDLE: IDLE, RUNNING: IDLE, PAUSED: IDLE, COMPLETED: IDLE, MISSION: IDLE},
    'speed': {s: s for s in (IDLE, RUNNING, PAUSED, COMPLETED, MISSION)},
    'view': {s: s for s in (IDLE, RUNNING, PAUSED, COMPLETED, MISSION)},
    'camera': {s: s for s in (IDLE, RUNNING, PAUSED, COMPLETED, MISSION)},
    # A mission runs after a pass (the cart is parked and there is something to inspect) or DURING one.
    # Dispatching mid-pass is what the demonstration does: fusion raises its alert while the cart is
    # still passing (fusion/online.py emits one per scan), the gateway dispatches on it, and every
    # instrument keeps recording through the mission so the whole demonstration lands in one pass rather
    # than two (user's decision, 2026-12-18). RUNNING is therefore a legal state to dispatch from; the
    # cart keeps moving to the end of its window while the robot walks.
    'mission': {COMPLETED: MISSION, IDLE: MISSION, RUNNING: MISSION},
    MISSION_COMPLETE: {MISSION: COMPLETED},
    'shutdown': {s: STOPPED for s in (IDLE, RUNNING, PAUSED, COMPLETED, MISSION)},
    'seek': {s: PAUSED for s in (IDLE, RUNNING, PAUSED, COMPLETED)},   # replay: re-deliver up to t, then hold
    PASS_COMPLETE: {RUNNING: COMPLETED},
}


class CommandRejected(ValueError):
    """The command is malformed or not allowed in the current state; the state is unchanged."""


def next_state(state: str, cmd: str) -> str:
    if state not in STATES:
        raise CommandRejected(f'unknown state {state!r}')
    table = _TRANSITIONS.get(cmd)
    if table is None:
        raise CommandRejected(f'unknown command {cmd!r}')
    if state not in table:
        raise CommandRejected(f'{cmd!r} not allowed in state {state!r}')
    return table[state]


@dataclass(frozen=True)
class Command:
    id: str
    cmd: str
    args: dict = field(default_factory=dict)


def free_camera_limits(fc) -> dict:
    """presentation.free_camera (typed config or its dict) as the plain limits parse_command checks."""
    get = (lambda k: fc[k]) if isinstance(fc, dict) else (lambda k: getattr(fc, k))
    lim = dict(focal_mm_range=tuple(map(float, get('focal_mm_range'))),
               distance_m_range=tuple(map(float, get('distance_m_range'))),
               bounds_min_m=tuple(map(float, get('bounds_min_m'))), bounds_max_m=tuple(map(float, get('bounds_max_m'))))
    if not (lim['focal_mm_range'][0] < lim['focal_mm_range'][1] and lim['distance_m_range'][0] < lim['distance_m_range'][1]
            and all(a < b for a, b in zip(lim['bounds_min_m'], lim['bounds_max_m']))):
        raise ValueError(f'presentation.free_camera: ranges must be increasing, got {lim}')
    return lim


def _parse_camera(args: dict, limits: dict | None) -> dict:
    if limits is None:
        raise CommandRejected('free camera is not configured (presentation.free_camera)')
    if set(args) != {'eye', 'target', 'focal_mm', 'settle'}:
        raise CommandRejected('camera needs eye [x, y, z], target [x, y, z], focal_mm and settle (bool)')

    def vec(name):
        v = args[name]
        if (not isinstance(v, list) or len(v) != 3
                or any(isinstance(c, bool) or not isinstance(c, (int, float)) or not math.isfinite(c) for c in v)):
            raise CommandRejected(f'camera {name} must be 3 finite numbers')
        v = [float(c) for c in v]
        if any(not lo <= c <= hi for c, lo, hi in zip(v, limits['bounds_min_m'], limits['bounds_max_m'])):
            raise CommandRejected(f"camera {name} {v} outside presentation.free_camera bounds "
                                  f"{list(limits['bounds_min_m'])}..{list(limits['bounds_max_m'])}")
        return v
    eye, target = vec('eye'), vec('target')
    d = math.dist(eye, target)
    lo, hi = limits['distance_m_range']
    if not lo <= d <= hi:
        raise CommandRejected(f'camera eye-target distance {d:.3f} m outside {lo}..{hi} m')
    f = args['focal_mm']
    lo, hi = limits['focal_mm_range']
    if isinstance(f, bool) or not isinstance(f, (int, float)) or not math.isfinite(f) or not lo <= f <= hi:
        raise CommandRejected(f'camera focal_mm must be within {lo}..{hi} mm')
    if not isinstance(args['settle'], bool):
        raise CommandRejected('camera settle must be true or false')
    return dict(eye=eye, target=target, focal_mm=float(f), settle=args['settle'])


def parse_command(msg: dict, *, presets, speed_choices, allow_unthrottled: bool, allowed=COMMANDS,
                  free_camera: dict | None = None) -> Command:
    """Validate a request against the configured presets, speed choices and free-camera limits (free_camera_limits();
    None rejects 'camera'). Raises CommandRejected."""
    if not isinstance(msg, dict):
        raise CommandRejected('expected a JSON object')
    cid, cmd, args = msg.get('id'), msg.get('cmd'), msg.get('args') or {}
    if not isinstance(cid, str) or not cid:
        raise CommandRejected('missing request id')
    if cmd not in allowed:
        raise CommandRejected(f'unknown command {cmd!r}')
    if not isinstance(args, dict):
        raise CommandRejected('args must be an object')
    if cmd == 'view':
        if set(args) != {'preset'} or args['preset'] not in presets:
            raise CommandRejected(f'view needs preset, one of {sorted(presets)}')
    elif cmd == 'camera':
        args = _parse_camera(args, free_camera)
    elif cmd == 'speed':
        rate = args.get('rate', 'missing')
        if set(args) != {'rate'}:
            raise CommandRejected('speed needs rate')
        if rate is None:
            if not allow_unthrottled:
                raise CommandRejected('unthrottled speed is disabled (viewer.speed.allow_unthrottled)')
        elif isinstance(rate, bool) or not isinstance(rate, (int, float)) or float(rate) not in tuple(map(float, speed_choices)):
            raise CommandRejected(f'speed rate must be one of {list(speed_choices)} or null')
        else:
            args = dict(rate=float(rate))
    elif cmd in ('start', 'mission'):
        # Saving is a choice, not the default (the user's decision, 2026-12-18). A live pass writes
        # incrementally -- LiDAR .npy per scan, a PNG per frame -- so whether to keep it has to be
        # settled before it starts, not after. Omitted means do not save: the pass is still fused and
        # shown live, it just leaves nothing on disk.
        save = args.get('save', False)
        if cmd == 'mission':
            # Which waypoints to visit, in order: the decision seat's request (orchestration/). Omitted means
            # every configured waypoint, which is what a dispatch meant before the seat could choose.
            waypoints = args.get('waypoints')
            if set(args) - {'save', 'waypoints'} or not isinstance(save, bool) or not (
                    waypoints is None or (isinstance(waypoints, list) and waypoints
                                          and all(isinstance(w, str) and w for w in waypoints))):
                raise CommandRejected('mission takes an optional boolean save and an optional non-empty list of '
                                      'waypoint ids')
            args = dict(save=save) if waypoints is None else dict(save=save, waypoints=list(waypoints))
        else:
            if set(args) - {'save'} or not isinstance(save, bool):
                raise CommandRejected(f'{cmd} takes an optional boolean save')
            args = dict(save=save)
    elif cmd == 'seek':
        t = args.get('t')
        if set(args) != {'t'} or isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t) or t < 0:
            raise CommandRejected('seek needs t: pass time in seconds (finite, >= 0)')
        args = dict(t=float(t))
    elif args:
        raise CommandRejected(f'{cmd!r} takes no arguments')
    return Command(cid, cmd, dict(args))


def ack(command: Command | None, *, ok: bool, state: str, epoch: int, pass_id: str | None, error: str | None = None,
        applied: dict | None = None, request_id: str | None = None) -> dict:
    return dict(type='ack', id=command.id if command else request_id, cmd=command.cmd if command else None, ok=ok,
                state=state, epoch=epoch, pass_id=pass_id, error=error, applied=applied or {})


# ---- pacing ----------------------------------------------------------------------------------------------------------
class Pacer:
    """Caps the simulation at a requested rate (sim s per wall s). rate None = as fast as possible.

    Only an upper bound: when the simulator is slower than requested, delay() is 0 and the measured rate is lower.
    Re-anchor after pause/resume and rate changes so a stall is not 'caught up' later.
    """

    def __init__(self, rate: float | None = None):
        self.rate, self.anchor = rate, None

    def set_rate(self, rate: float | None) -> None:
        self.rate, self.anchor = rate, None

    def reanchor(self) -> None:
        self.anchor = None

    def delay(self, sim_t: float, wall_t: float) -> float:
        if self.rate is None:
            return 0.0
        if self.anchor is None:
            self.anchor = (sim_t, wall_t)
            return 0.0
        sim0, wall0 = self.anchor
        return max(0.0, wall0 + (sim_t - sim0) / self.rate - wall_t)


def frame_every_updates(updates_hz: float, rate_hz: float) -> int:
    """Presentation frame every k timeline updates (sim-time schedule); actual sim rate = updates_hz / k."""
    if updates_hz <= 0 or rate_hz <= 0:
        raise ValueError('updates_hz and rate_hz must be positive')
    return max(1, round(updates_hz / rate_hz))


# ---- control channel -------------------------------------------------------------------------------------------------
class Request:
    def __init__(self, msg, conn: _Conn):
        self.msg, self._conn = msg, conn

    def reply(self, message: dict) -> None:
        self._conn.send(message)


class _Conn:
    def __init__(self, sock: socket.socket):
        self.sock, self.lock = sock, threading.Lock()

    def send(self, message: dict) -> None:
        data = (json.dumps(message) + '\n').encode()
        with self.lock:
            try:
                self.sock.sendall(data)
            except OSError:
                pass                                       # client went away; the state change stands


class ControlServer:
    """Simulator side. Requests are queued; the simulation loop takes them with poll() / wait() between updates."""

    def __init__(self, host: str, port: int, *, poll_s: float = 0.05):
        check_loopback(host, port, 'control channel')
        family = socket.AF_INET6 if host == '::1' else socket.AF_INET
        self.server = socket.create_server((host, port), family=family)
        self.server.settimeout(poll_s)
        self.requests: queue.Queue[Request] = queue.Queue()
        self.closed = False
        self.conns: list[socket.socket] = []
        self.thread = threading.Thread(target=self._accept, daemon=True)
        self.thread.start()

    @property
    def port(self) -> int:
        return self.server.getsockname()[1]

    def _accept(self):
        while not self.closed:
            try:
                sock, _ = self.server.accept()
            except TimeoutError:
                continue
            except OSError:
                return
            self.conns.append(sock)
            threading.Thread(target=self._read, args=(sock,), daemon=True).start()

    def _read(self, sock: socket.socket):
        conn = _Conn(sock)
        try:
            with sock.makefile('r', encoding='utf-8') as f:
                for line in f:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        msg = json.loads(line)
                    except json.JSONDecodeError:
                        msg = None
                    self.requests.put(Request(msg, conn))
        except OSError:
            pass
        finally:
            sock.close()

    def poll(self) -> list[Request]:
        out = []
        while True:
            try:
                out.append(self.requests.get_nowait())
            except queue.Empty:
                return out

    def wait(self, timeout_s: float) -> list[Request]:
        """Block up to timeout_s for the first request (idle / paused loop), then drain."""
        try:
            first = self.requests.get(timeout=timeout_s)
        except queue.Empty:
            return []
        return [first] + self.poll()

    def close(self) -> None:
        self.closed = True
        self.server.close()
        for s in self.conns:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            s.close()
        self.thread.join(1.0)


class ControlClient:
    """Gateway side. request() returns the simulator's ack, or raises TimeoutError / ConnectionError."""

    def __init__(self, host: str, port: int, *, connect_timeout_s: float):
        check_loopback(host, port, 'control channel')
        self.host, self.port, self.connect_timeout_s = host, port, connect_timeout_s
        self.sock: socket.socket | None = None
        self.lock = threading.Lock()
        self.pending: dict[str, dict] = {}
        self.cv = threading.Condition()
        self._seq = 0

    def _connect(self) -> socket.socket:
        with self.lock:
            if self.sock is None:
                sock = socket.create_connection((self.host, self.port), timeout=self.connect_timeout_s)
                sock.settimeout(None)
                self.sock = sock
                threading.Thread(target=self._read, args=(sock,), daemon=True).start()
            return self.sock

    def _read(self, sock: socket.socket):
        try:
            with sock.makefile('r', encoding='utf-8') as f:
                for line in f:
                    msg = json.loads(line)
                    with self.cv:
                        self.pending[msg.get('id')] = msg
                        self.cv.notify_all()
        except (OSError, ValueError):
            pass
        finally:
            with self.lock:
                if self.sock is sock:
                    self.sock = None
            with self.cv:
                self.cv.notify_all()

    def next_id(self, prefix: str = 'gw') -> str:
        with self.lock:
            self._seq += 1
            return f'{prefix}-{self._seq}-{time.time_ns()}'

    def request(self, cmd: str, args: dict | None = None, *, timeout_s: float, request_id: str | None = None) -> dict:
        rid = request_id or self.next_id()
        try:
            sock = self._connect()
            sock.sendall((json.dumps(dict(id=rid, cmd=cmd, args=args or {})) + '\n').encode())
        except OSError as exc:
            with self.lock:
                self.sock = None
            raise ConnectionError(f'simulator control channel {self.host}:{self.port} unavailable: {exc}') from exc
        deadline = time.monotonic() + timeout_s
        with self.cv:
            while rid not in self.pending:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f'no acknowledgement for {cmd!r} within {timeout_s} s')
                if self.sock is None:
                    raise ConnectionError('simulator control channel closed before acknowledging')
                self.cv.wait(remaining)
            return self.pending.pop(rid)

    def close(self) -> None:
        with self.lock:
            sock, self.sock = self.sock, None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()
