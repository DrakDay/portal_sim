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


def start_app(*, headless: bool = True):
    """Start Kit. Load and validate configuration before calling this, so config errors fail fast."""
    from isaacsim import SimulationApp
    return SimulationApp({'headless': headless, 'extra_args': list(MULTITICK_ARGS)})


def update(app, count: int) -> None:
    for _ in range(count):
        app.update()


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
