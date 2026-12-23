"""Isaac Sim bootstrap shared by the scene build, capture, previews and the Isaac-side tools (audit A6).

Importing this module starts nothing; Isaac modules are imported inside the functions, after start_app().
Wait parameters come from config (scene.stage_load, scene.preview, cart_validation); callers pass them in.
"""
from __future__ import annotations

import sys
import time
import traceback
from collections.abc import Callable


# Renderer gates for per-sensor tick rates. `isaacsim.exp.base.kit` sets both. SimulationApp runs on
# `isaacsim.exp.base.python.kit`, which sets neither and does not inherit from it.
#
# Measured 2026-12-19 on the real stage, 2 thermal cameras at 30 Hz, timeline played: without these settings the
# renderer delivered 120 frames in 120 updates (the tick was ignored); with them 60 in 120, 6.1 ms/step cheaper.
#
# Passed through `extra_args`, which SimulationApp appends to the Kit command line
# (isaacsim/simulation_app/simulation_app.py `_start_app`). `launch_config` only accepts the known keys of
# DEFAULT_LAUNCHER_CONFIG, not setting paths.
#
# Every entry point (capture, live, scene, tools) goes through start_app, and Kit reads these at launch.
MULTITICK_ARGS = (
    '--/rtx/hydra/supportMultiTickRate=true',   # honour omni:sensor:tickRate per sensor
    '--/rtx/rendering/perSensorTickTlas=true',  # per-sensor TLAS updates, required with the above
)


def start_app(*, headless: bool = True, kit_log_path=None):
    """Start Kit. Load and validate configuration before calling this, so config errors fail fast.

    `disable_viewport_updates` switches off Kit's default 1280x720 Viewport, which otherwise renders the stage once per
    update and which nothing here reads: the instruments and the presentation camera each own a render product. Measured
    2026-12-19 with 3 RGB cameras at 20 Hz: renders per update 2.000 -> 0.975, step 32.95 -> 24.63 ms. SimulationApp applies
    the key only when headless (simulation_app.py:350), so the GUI keeps its viewport. It is a DEFAULT_LAUNCHER_CONFIG key
    and therefore belongs in launch_config.

    On a full capture pass it does not raise the RTF, which stays at 0.111, because LiDAR return processing limits that pass;
    step p95 goes 213.82 -> 257.94 ms (two passes each, 2026-12-20). [USER 2026-12-20] kept it, because a live session is
    limited by rendering. See wip/explore/FINDINGS_default_viewport.md.

    `kit_log_path` writes Kit's own log there instead of into the user profile (~/.nvidia-omniverse/logs/...), beside what
    the run produced, where `portal_core.diagnostics.kit_log.scan_kit_log` summarises it when the run ends.
    """
    from isaacsim import SimulationApp
    extra_args = list(MULTITICK_ARGS)
    if kit_log_path is not None:
        from portal_core.diagnostics.kit_log import kit_log_args
        extra_args += kit_log_args(kit_log_path)
    return SimulationApp({'headless': headless, 'extra_args': extra_args,
                          'disable_viewport_updates': True})


def update(app, count: int) -> None:
    for _ in range(count):
        app.update()


def set_update_rate(updates_hz: float) -> None:
    """Make every app.update() advance the simulation by 1/updates_hz s (capture.timeline.updates_hz).

    Kit steps 1/60 s unless told otherwise, so both sessions call this before they author the PhysicsScene. The loop
    module is imported from its package: `import omni.kit.loop._loop` raises ModuleNotFoundError. The value is read
    back, because a rate that did not take effect would record a pass whose plan and clock disagree.
    """
    from omni.kit.loop import _loop
    loop = _loop.acquire_loop_interface()
    dt = 1.0 / updates_hz
    loop.set_manual_step_size(dt)
    if not loop.get_manual_mode() or abs(loop.get_manual_step_size() - dt) > 1e-9:
        raise RuntimeError(f'Kit did not take the update step of {dt} s (capture.timeline.updates_hz {updates_hz:g}): '
                           f'manual mode {loop.get_manual_mode()}, step {loop.get_manual_step_size()} s')


def sim_now() -> float:
    """Now on the simulation clock, in seconds: PhysX's own time (`SimulationManager.get_simulation_time`).

    The one clock of the simulator. Every RTX sample is stamped on it (a writer's reference time maps to
    `/ExternalSimulationTime`, which mirrors this value), so every event time reads it as well: the cart pose set before an
    update, an epoch origin, a scan's delivery, a robot pose.

    The timeline's own time is a different clock and is never read as an event time. The first `app.update()` after `play()`
    takes 2 extra physics steps, so physics time leads timeline time by 2 physics steps for the rest of the process
    (measured 2026-12-21 at 60/120/240/480 Hz, wip/explore/FINDINGS_z_phase_origin.md), and each re-parse of the physics
    scene adds 2 more. The timeline plays, pauses and stops the simulation.
    """
    from isaacsim.core.simulation_manager import SimulationManager
    return float(SimulationManager.get_simulation_time())


def wait_until_loaded(app, *, warmup_updates: int, timeout_s: float | None = None) -> None:
    """warmup_updates app updates, then update until the stage reports loaded (TimeoutError after timeout_s)."""
    from isaacsim.core.experimental.utils import stage as su
    update(app, warmup_updates)
    deadline = None if timeout_s is None else time.perf_counter() + timeout_s
    while su.is_stage_loading():
        if deadline is not None and time.perf_counter() > deadline:
            raise TimeoutError(f'stage still loading after {timeout_s} s')
        app.update()


def open_stage(app, path, *, warmup_updates: int = 0, timeout_s: float | None = None, wait: bool = True):
    """Open a USD file as the Kit stage; returns the Usd.Stage. wait=False returns right after opening."""
    from isaacsim.core.experimental.utils import stage as su
    ok, stage = su.open_stage(str(path))
    if not ok:
        raise RuntimeError(f'stage open failed: {path}')
    if wait:
        wait_until_loaded(app, warmup_updates=warmup_updates, timeout_s=timeout_s)
    return stage


def new_stage():
    """Fresh in-memory Kit stage (offline comparison renders)."""
    import omni.usd
    omni.usd.get_context().new_stage()
    return omni.usd.get_context().get_stage()


def run_and_close(app, body: Callable[[], object]) -> int:
    """Run body(), print any traceback, then close Kit with the matching exit code (close() ends the process)."""
    status = 0
    try:
        body()
    except Exception:  # noqa: BLE001 - SimulationApp.close() exits the process, so report before closing
        traceback.print_exc()
        sys.stdout.flush()
        status = 1
    app.close(exit_code=status)
    return status
