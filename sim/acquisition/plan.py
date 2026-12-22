"""Single Pass timing plan (capture.yaml pass + timeline). Pure: no Isaac Sim or USD imports.

Hold the cart at x_start for warmup_s, move at constant speed to x_end (either direction along X; speed_mps is the
magnitude), keep capturing for tail_s. Scans are kept only
when they lie completely inside [end of warm-up, end of tail].
"""
from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass

import numpy as np

from portal_core import profiling

EXTRA_UPDATES = 3          # updates past the plan so the last scan in the window is delivered
FLUSH_UPDATES = 3          # updates after the loop that flush writers without advancing the plan by much
WINDOW_TOLERANCE_S = 1e-9


@dataclass(frozen=True)
class PassPlan:
    cart_present: bool
    speed_mps: float
    x_start: float
    x_end: float
    warmup_s: float
    tail_s: float
    updates_hz: float
    motion: str = 'constant'           # constant | steps (render-latency regression pass)
    step_m: float = 0.1

    @classmethod
    def from_config(cls, capture: Mapping) -> PassPlan:
        """capture: resolved capture section (Config.as_dict()['capture'])."""
        p = capture['pass']
        return cls(cart_present=p['cart_present'], speed_mps=p['speed_mps'], x_start=p['x_start'], x_end=p['x_end'],
                   warmup_s=p['warmup_s'], tail_s=p['tail_s'], updates_hz=capture['timeline']['updates_hz'],
                   motion=p['motion']['profile'], step_m=p['motion']['step_m'])

    @property
    def direction(self) -> float:
        """+1 when the cart travels along +X (x_end > x_start), -1 along -X; speed_mps is the magnitude."""
        return 1.0 if self.x_end > self.x_start else -1.0

    @property
    def velocity_mps(self) -> float:
        """Signed planned along-track velocity (portal +X positive)."""
        return self.direction * self.speed_mps

    @property
    def duration_move(self) -> float:
        return abs(self.x_end - self.x_start) / self.speed_mps

    @property
    def t_move0(self) -> float:
        return self.warmup_s

    @property
    def t_move1(self) -> float:
        return self.warmup_s + self.duration_move

    @property
    def t_total(self) -> float:
        return self.t_move1 + self.tail_s

    @property
    def dt(self) -> float:
        return 1.0 / self.updates_hz

    @property
    def n_updates(self) -> int:
        return math.ceil(self.t_total / self.dt) + EXTRA_UPDATES

    @property
    def window(self) -> tuple[float, float]:
        return self.t_move0, self.t_total

    def cart_x(self, t: float) -> float:
        """Planned cart centre: hold at x_start, move to x_end (constant speed, or steps of step_m every
        step_m / speed_mps with the same mean speed), then hold."""
        return float(self.cart_x_array(np.asarray([t], dtype=np.float64))[0])

    def cart_x_array(self, t) -> np.ndarray:
        """cart_x for an array of times (per-ray times of the 3DGS re-cast)."""
        moved = self.speed_mps * np.clip(np.asarray(t, dtype=np.float64) - self.t_move0, 0.0, self.duration_move)
        if self.motion == 'steps':
            moved = np.minimum(np.floor(moved / self.step_m + 1e-9) * self.step_m, abs(self.x_end - self.x_start))
        return self.x_start + self.direction * moved

    def in_window(self, ts_ns: int, period_ns: int) -> bool:
        t0, t1 = ts_ns * 1e-9, (ts_ns + period_ns) * 1e-9
        w0, w1 = self.window
        return t0 >= w0 - WINDOW_TOLERANCE_S and t1 <= w1 + WINDOW_TOLERANCE_S


@dataclass(frozen=True)
class PassRun:
    traj: list[tuple[float, float]]        # (simulation time after the update, cart x actually set before it)
    wall_s: float
    updates: int
    live_dropped: int | None


def rgb_acquisition_enabled(capture_cfg: dict, sensors_cfg: dict) -> bool:
    """RGB acquisition runs only when capture.rgb_enabled and at least one rgb instrument is configured."""
    return bool(capture_cfg['rgb_enabled']) and any(i['type'] == 'rgb' for i in sensors_cfg['instances'])


def thermal_acquisition_enabled(capture_cfg: dict, sensors_cfg: dict) -> bool:
    """M3: thermal synthesis runs only when capture.thermal_enabled and at least one thermal instrument is configured."""
    return bool(capture_cfg['thermal_enabled']) and any(i['type'] == 'thermal' for i in sensors_cfg['instances'])


def acoustic_acquisition_enabled(capture_cfg: dict, sensors_cfg: dict) -> bool:
    """Acoustic synthesis runs only when capture.acoustic_enabled and at least one acoustic array is configured."""
    return bool(capture_cfg['acoustic_enabled']) and any(i['type'] == 'acoustic' for i in sensors_cfg['instances'])


def drive_pass(plan: PassPlan, timeline, update: Callable[[], None], set_cart_x: Callable[[float], None], *,
               sim_now: Callable[[], float],
               open_live: Callable[[], object] | None = None, prepare_live: Callable[[object], None] | None = None,
               before_close: Callable[[], None] | None = None,
               wall_clock: Callable[[], float] = time.perf_counter) -> PassRun:
    """Play the timeline through the plan: before every update set the cart to its planned x at the next step.

    timeline: play() / stop() (omni.timeline interface) -- it starts and stops the simulation and is never read
    as a time. sim_now(): now on the simulation clock (sim/runtime.py), the clock the RTX samples are stamped on;
    the cart is set to plan.cart_x(sim_now() + dt) before each update. open_live() creates the live publisher
    (port and thread open from then on); prepare_live(publisher) sends the meta message and waits for a subscriber.
    The publisher is owned here from the moment it exists and the timeline from the moment it plays: both are released
    in finally, also when an update, the wait or the publisher setup raises. before_close() runs after the timeline
    stopped and before the publisher closes (RGB: flush recorded and live frames while the channel is still open).
    """
    publisher, played, wall0, wall1, traj = None, False, None, None, []
    live_dropped = None
    try:
        if open_live is not None:
            publisher = open_live()
            if prepare_live is not None:
                prepare_live(publisher)
        timeline.play()
        played = True
        wall0 = wall_clock()
        prof = profiling.get()
        for _ in range(plan.n_updates):
            with prof.span('step', cat='sim') as step:           # profiler: one span per timeline update
                t_next = sim_now() + plan.dt    # the update renders the state one update step ahead
                x = plan.cart_x(t_next)
                set_cart_x(x)
                update()
                t_after = sim_now()
                step.set(sim_t=t_after)
            traj.append((t_after, x))
        for _ in range(FLUSH_UPDATES):          # flush writers without advancing past the plan by much
            with prof.span('step', cat='sim', flush=True):
                update()
    finally:
        try:
            if played:
                timeline.stop()
                wall1 = wall_clock()            # wall time of the pass itself, before the live channel drains
        finally:
            try:
                if before_close is not None:
                    before_close()
            finally:
                if publisher is not None:
                    live_dropped = publisher.dropped
                    publisher.close()
    return PassRun(traj=traj, wall_s=wall1 - wall0, updates=plan.n_updates, live_dropped=live_dropped)


# ---- live acquisition epochs (V1 live viewer, sim/liveview/session.py) ----------------------------------------------------
# One simulator process runs several passes on one continuous simulation clock. The timeline is never stopped or rewound
# (the RTX LiDAR clock does not follow a timeline reset); each pass is an acquisition epoch whose origin is the next scan
# boundary after the start command. Scan and point times are rebased to that origin, so a live pass has the same
# pass-relative time base as a standalone capture (origin 0).

def epoch_origin_ns(sim_s: float, period_ns: int) -> int:
    """First scan boundary at or after the current simulation time (ns); scans before it belong to no pass."""
    if period_ns <= 0:
        raise ValueError('period_ns must be positive')
    t_ns = round(sim_s * 1e9)
    return -(-t_ns // period_ns) * period_ns


RAW_SCAN_TIME_KEYS = ('ts_ns', 'frame_start_ns', 'frame_end_ns')


def rebase_scan(scan: dict, origin_ns: int) -> dict:
    """In place: device times relative to the epoch origin; raw device clock values kept as raw_<key>."""
    for key in RAW_SCAN_TIME_KEYS:
        scan[f'raw_{key}'] = scan[key]
        scan[key] = scan[key] - origin_ns
    scan['delivered_sim_s'] = scan['delivered_sim_s'] - origin_ns * 1e-9
    return scan


def epoch_updates(plan: PassPlan, sim_s: float, origin_ns: int) -> int:
    """Timeline updates for one live pass started at simulation time sim_s with its origin at origin_ns.

    The origin is rounded up to the next scan boundary, so the first updates of the pass happen before t = 0 (cart held
    at x_start). They are added to the plan's own count, so the pass still runs to the end of its window and delivers
    its last scan, wherever the start command fell (V1 smoke 2026-12-12: without the lead a later pass lost its last
    scan).
    """
    lead_s = origin_ns * 1e-9 - sim_s
    lead = max(0, math.ceil(lead_s / plan.dt - WINDOW_TOLERANCE_S * plan.updates_hz))
    return plan.n_updates + lead
