"""Isaac Sim bootstrap shared by the scene build, capture, previews and the Isaac-side tools (audit A6).

Importing this module starts nothing; Isaac modules are imported inside the functions, after start_app().
Wait parameters come from config (scene.stage_load, scene.preview, cart_validation); callers pass them in.
"""
from __future__ import annotations

import sys
import time
import traceback
from collections.abc import Callable


# Renderer gates for per-sensor tick rates. `isaacsim.exp.base.kit` sets both; the app SimulationApp
# actually runs on, `isaacsim.exp.base.python.kit`, sets NEITHER and does not inherit from it, so every
# pass of this project ran with multi-tick switched off at the renderer.
#
# Measured 2026-12-19 on the real stage, 2 thermal cameras at the configured 30 Hz, timeline played:
# without these settings the renderer delivered 120 frames in 120 updates (every update, the tick
# ignored); with them, 60 in 120 -- exactly the configured rate, 6.1 ms/step cheaper. The surplus
# frames were rendered, read back and then discarded by DeliveryGate, so this changes no sample a pass
# records: `sensors.thermal.render_mode: rtx_multitick` finally does what it already says.
#
# Passed through `extra_args`, which SimulationApp appends to the Kit command line
# (isaacsim/simulation_app/simulation_app.py `_start_app`). They cannot go in `launch_config` itself:
# that only accepts the known keys of DEFAULT_LAUNCHER_CONFIG, not raw setting paths.
#
# Set here rather than per call site: every entry point (capture, live, scene, tools) goes through
# this function, and Kit reads these at launch.
MULTITICK_ARGS = (
    '--/rtx/hydra/supportMultiTickRate=true',   # honour omni:sensor:tickRate per sensor
    '--/rtx/rendering/perSensorTickTlas=true',  # per-sensor TLAS updates, required with the above
)


def start_app(*, headless: bool = True, kit_log_path=None):
    """Start Kit. Load and validate configuration before calling this, so config errors fail fast.

    `disable_viewport_updates` switches off Kit's default 1280x720 Viewport, which otherwise renders
    the stage once per app update on top of the configured sensors. Nothing in this project reads it:
    the instruments and the presentation camera each own a Replicator render product
    (sim/liveview/session.py creates the presentation one), and no module calls get_active_viewport.
    Measured 2026-12-19 on the real stage, 3 RGB cameras at the configured 20 Hz tick with writers
    attached: renders per update 2.000 -> 0.975, i.e. exactly the configured 3 x 20/60 = 1.0 and no
    more, for -8.3 ms/step (32.95 -> 24.63). SimulationApp applies the key only when headless
    (simulation_app.py:350), so the GUI keeps its viewport; it is a DEFAULT_LAUNCHER_CONFIG key, so
    unlike MULTITICK_ARGS it belongs in launch_config rather than on the command line.

    **On a full capture pass this buys no RTF and costs p95** (two passes each, 2026-12-20):
    render_and_engine 106.26 -> 100.86 ms/update and step p50 162.35 -> 154.76 ms as predicted, but
    RTF stays at 0.111 and step p95 goes 213.82 -> 257.94 ms. That pass is bound by LiDAR return
    processing (lidar.returns ~122 ms p50 against ~145 ms of app_update), not by rendering, so the
    freed GPU time is time the loop cannot use -- and it lets the return work bunch up
    (returns.gs_returns, raycast.static and lidar.returns p95 all rise together). The groups do not
    overlap on any of those rows, so this is the real behaviour and not run-to-run noise (~1.6 %).
    [USER 2026-12-20] kept it anyway: not rendering what nothing reads is correct in itself, the GUI
    cannot be affected, and a live viewer session -- paced by the viewer rather than by LiDAR -- is
    the render-bound case that should benefit. See wip/explore/FINDINGS_default_viewport.md.

    `kit_log_path` writes Kit's own log there instead of into the user profile
    (~/.nvidia-omniverse/logs/...), so it lands beside what the run produced and
    `portal_core.diagnostics.kit_log.scan_kit_log` can summarise it when the run ends. That log is the
    only channel carrying a 3DGS asset that failed to load, a VRAM ceiling, an RTX fallback or PhysX's
    complaints about the stage, and nothing here read it before 2026-12-20.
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


def sim_now() -> float:
    """Now on the simulation clock, in seconds: PhysX's own time (`SimulationManager.get_simulation_time`).

    The one clock of the simulator. Every RTX sample is stamped on it (a writer's reference time maps to
    `/ExternalSimulationTime`, which mirrors this value), so every event time -- the cart pose set before
    an update, an epoch origin, a scan's delivery, a robot pose -- reads it as well.

    The timeline's own time is a different clock and is never read as an event time: the first
    `app.update()` after `play()` takes 2 extra physics steps at every physics rate, so physics time leads
    timeline time by 2 physics steps for the rest of the process (measured 2026-12-21 at 60/120/240/480 Hz,
    wip/explore/FINDINGS_z_phase_origin.md), and each re-parse of the physics scene adds 2 more. The
    timeline is still what plays, pauses and stops the simulation.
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
