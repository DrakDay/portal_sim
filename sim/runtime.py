"""Isaac Sim bootstrap shared by the scene build, capture, previews and the Isaac-side tools (audit A6).

Importing this module starts nothing; Isaac modules are imported inside the functions, after start_app().
Wait parameters come from config (scene.stage_load, scene.preview, cart_validation); callers pass them in.
"""
from __future__ import annotations

import sys
import time
import traceback
from collections.abc import Callable


def start_app(*, headless: bool = True):
    """Start Kit. Load and validate configuration before calling this, so config errors fail fast."""
    from isaacsim import SimulationApp
    return SimulationApp({'headless': headless})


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
