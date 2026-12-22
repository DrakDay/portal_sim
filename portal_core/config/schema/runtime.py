"""config/runtime.yaml: machine-level settings (roots, GPU device, seed, live / gateway ports, profiler).

Every field has a default; PORTAL_SIM_* environment variables override them (portal_core/config/loader.py).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import Bounds, Nonnegative, Positive, PositiveInt, Unsigned


Loopback = Literal['127.0.0.1', 'localhost', '::1']
ISAAC_PYTHON_SERVER_PORT = 8226
DEFAULT_RUNS_ROOT = 'runs'


@dataclass(frozen=True)
class LiveConfig:
    """Loopback transport defaults (seconds). The fusion CLI can wait longer for Isaac startup."""

    host: Loopback = '127.0.0.1'
    port: Annotated[int, Bounds(1, 65535)] = 8765
    queue_scans: PositiveInt = 8
    wait_subscriber_s: Nonnegative = 30.0
    subscriber_poll_s: Positive = 0.05
    connect_poll_s: Positive = 0.2
    connect_timeout_s: Positive = 60.0
    fusion_connect_timeout_s: Positive = 300.0
    connect_attempt_timeout_s: Positive = 5.0
    drain_timeout_s: Positive = 5.0
    queue_frames: PositiveInt = 2
    queue_status: PositiveInt = 4
    queue_audio: PositiveInt = 24            # acoustic blocks, both arrays together (about 1.3 MB each)
    control_port: Annotated[int, Bounds(1, 65535)] = 8766


@dataclass(frozen=True)
class GatewayRuntime:
    """Local viewer gateway (backend/): HTTP + server-sent events for the browser, loopback only."""

    host: Loopback = '127.0.0.1'
    port: Annotated[int, Bounds(1, 65535)] = 8780


@dataclass(frozen=True)
class ProfilingConfig:
    """Timeline profiler (portal_core/profiling/recorder.py; output under wip/).

    Each profiled process (sim, gateway) writes Chrome-trace chunks to <output_dir>/<session>/; tools/profile_report.py
    merges them. Overhead and sampling rates are measured at runtime and recorded in the trace, never assumed.

    [CHOICE 2026-12-19 user] Default ON, so every live simulation is recorded without being asked for: the
    viewer's 性能记录 switch defaults from this field (portal_core/simulator_cli.py launch_schema) and the
    backend profiles from start-up. Turn it off per run with `--no-profile` on python -m backend, the viewer's
    性能记录 switch, or PORTAL_SIM_PROFILING_ENABLED=0. `--profile` is kept and now a no-op default.
    Superseded the 2026-12-16 default-off decision."""

    enabled: bool = True
    session: str | None = None                  # None = start time of the process (YYYYmmdd_HHMMSS); gateway passes its own to the simulator it launches
    output_dir: str = 'wip/data/profiles'       # [CHOICE 2026-12-16 user] derived output under wip/, never runs/
    capacity_events: PositiveInt = 200_000      # in-memory ring per process between flushes; oldest dropped and counted when full
    flush_interval_s: Positive = 10.0           # periodic chunk write (a killed process loses at most this much)
    gpu_sample_hz: Nonnegative = 2.0            # nvidia-smi memory/utilisation samples; 0 = off
    gpu_command: str = 'nvidia-smi'
    process_sample_hz: Nonnegative = 2.0        # own CPU % / RSS via psutil when installed; 0 = off


@dataclass(frozen=True)
class RuntimeConfig:
    """Paths are relative to the checkout unless absolute. Seed controls capture noise."""

    gpu_device: Annotated[str, 'warp_device'] = 'cuda:0'
    runs_root: str = DEFAULT_RUNS_ROOT
    output_root: str = DEFAULT_RUNS_ROOT
    # Where environment assets live. One root, because an environment is one directory: the capture in
    # <name>/scan/, the hand-built collision meshes in <name>/collision/, and everything this project
    # derives in <name>/derived/ (2026-12-18). Both names resolve the same tree -- `lab_assets_root` is
    # the writable view and `source_scan_root` the read-only one -- and `writable()` is what actually
    # refuses a write inside a capture, per path rather than per root.
    lab_assets_root: str = 'assets/environments'
    source_scan_root: str = 'assets/environments'
    seed: Unsigned = 42
    live: LiveConfig = LiveConfig()
    gateway: GatewayRuntime = GatewayRuntime()
    profiling: ProfilingConfig = ProfilingConfig()
