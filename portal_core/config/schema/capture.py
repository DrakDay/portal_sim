"""config/sensors/capture.yaml: pass plan, timeline and per-modality acquisition options."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Annotated, Literal

from .field_types import Bounds, Fraction, Nonnegative, Positive, PositiveInt, Resolution, Side, Unsigned


@dataclass(frozen=True)
class Defect:
    """Injected fault of one pass (generation side; manifest plan.defects; config/sensors/temperatures.yaml faults)."""

    type: Literal['hot_bearing', 'hot_wheel']
    axle: Annotated[int, Bounds(1)]
    side: Side
    delta_c: Positive


@dataclass(frozen=True)
class PassMotion:
    """constant: constant speed from x_start to x_end (either direction; speed_mps is the magnitude).
    steps (render-latency regression pass): the cart holds, then jumps
    step_m every step_m / speed_mps (same mean speed and acquisition window)."""

    profile: Literal['constant', 'steps']
    step_m: Positive


@dataclass(frozen=True)
class PassPlan:
    cart_present: bool
    speed_mps: Positive
    x_start: float
    x_end: float
    warmup_s: Nonnegative
    tail_s: Nonnegative
    motion: PassMotion
    defects: tuple[Defect, ...] = ()


@dataclass(frozen=True)
class Timeline:
    updates_hz: Positive


@dataclass(frozen=True)
class LidarCapture:
    sides: tuple[Side, ...]
    prim_name: Annotated[str, 'identifier']
    lidar_bodies: Literal['only_self', 'all_lidar_bodies']
    other_sensor_bodies: tuple[Literal['rgb', 'thermal', 'acoustic'], ...]
    gs_returns: Literal['keep', 'replace']
    replace_static_roots: tuple[str, ...]
    replaced_intensity: Fraction
    validation_scans: Unsigned
    validation_rays: PositiveInt
    # Return processing steps after decoding, in order (sim/acquisition/lidar/returns.py STEPS); each at most once.
    return_processing: tuple[Literal['gs_returns', 'lidar_bodies', 'range_noise'], ...]
    processing_queue: Unsigned       # 0 = process each scan inside its writer callback; N = one worker thread, N queued


@dataclass(frozen=True)
class RgbIo:
    """Off-loop RGB encoding. Recorded PNG: bounded queue that blocks the loop when full, never drops.
    Live JPEG: bounded queue that drops the oldest waiting frame (counted); recorded data are unaffected."""

    png_threads: Unsigned        # 0 = encode and write on the simulation loop (pre-2026-12-14 behaviour, A/B baseline)
    max_pending_png: PositiveInt
    live_jpeg_queue: Unsigned    # 0 = encode on the simulation loop, never dropped
    live_jpeg_close_timeout_s: Positive   # end of pass: time allowed to publish queued live frames; the rest are counted
    max_consecutive_bad_frames: PositiveInt  # consecutive wrong-shape RGB buffers before the pass fails loudly


@dataclass(frozen=True)
class ThermalIo:
    """M3 thermal synthesis off the loop: one worker per camera (frame order); bounded, the loop waits, never drops."""

    max_pending_frames: PositiveInt
    max_consecutive_bad_frames: PositiveInt


@dataclass(frozen=True)
class RenderLatency:
    """RTX render pipeline latency (SENSOR_FUSION time base): RTX samples are stamped with the time of the scene state
    they rendered. `apply` uses the configured latency on every pass; `measure` runs the warm-up probe (a temporary
    probe camera watches a known cart step) and fails the pass when the measurement differs from the configuration."""

    mode: Literal['apply', 'measure']
    writer_updates: Unsigned          # Replicator writer path (RGB, thermal, RTX LiDAR), in timeline updates
    get_data_updates: Unsigned        # annotator get_data path (presentation frames), in timeline updates
    step_m: Positive                  # temporary cart offset during warm-up
    step_update: PositiveInt          # warm-up update at which the offset is applied
    hold_updates: PositiveInt         # updates the offset is held before it is removed (two measured events)
    max_latency_updates: PositiveInt  # no change seen within this many updates -> the run fails (never guessed)
    probe_resolution: Resolution
    min_changed_fraction: Annotated[float, Bounds(0, 1)]   # mask change counted above this share of cart pixels
    probe_cameras: tuple[str, ...]    # preference order: the first configured camera instrument's optics are copied


@dataclass(frozen=True)
class Seal:
    """Sealing the gantry's live recording: the cart left its window, or the robot was dispatched.

    [USER 2026-12-20] Two switches, and they are independent.

    `enabled` (default true) is the recording decision: sealing stops all SEVEN gantry streams writing to
    disk -- the five cameras write no more video and the two LiDAR no more scans -- because what follows
    is the robot's to record. Recording it from the gantry cost a pass its interpretation once:
    pass_20261219_182725 ended with tens of seconds of parked-cart stills on every gantry video and 1274
    standing scans a side, which made offline fusion replay conclude no cart had passed (v_est_final
    -0.002 m/s, defects []). Set false to keep all seven recording through a dispatch.

    `pause_camera_rendering` (default false) is a performance choice on top of it: with the recording
    sealed, also stop RENDERING the five cameras. Off by default because every instrument then keeps
    running and streaming to the viewer, which is what an operator watching a dispatch expects; turn it
    on for a fast smoke run or a performance A/B. Measured 2026-12-20 with the five built as the captures
    build them: 29.21 -> 8.58 ms/update, resume clean with no black frames
    (wip/explore/FINDINGS_render_product_pause.md).

    Whatever these say, the two LiDAR go on being PROCESSED and published, so the browser's 3-D point
    cloud shows the robot walking through the portal. That contract is not switchable.
    """

    enabled: bool = True
    pause_camera_rendering: bool = False


@dataclass(frozen=True)
class CaptureConfig:
    pass_: PassPlan
    timeline: Timeline
    lidar: LidarCapture
    rgb_io: RgbIo
    thermal_io: ThermalIo
    render_latency: RenderLatency
    seal: Seal = field(default_factory=Seal)
    rgb_enabled: bool = True
    thermal_enabled: bool = True
