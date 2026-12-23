"""config/sensors/capture.yaml: pass plan, timeline and per-modality acquisition options."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Annotated, Literal

from .field_types import Bounds, Fraction, Nonnegative, Positive, PositiveInt, Side, Unsigned


@dataclass(frozen=True)
class Defect:
    """Injected fault of one pass (generation side; manifest plan.defects; config/sensors/temperatures.yaml faults)."""

    type: Literal['hot_bearing', 'hot_wheel']
    axle: Annotated[int, Bounds(1)]
    side: Side
    delta_c: Positive


@dataclass(frozen=True)
class SoundDefect:
    """Injected sound of one pass (generation side; manifest plan.sound_defects; config/sensors/sounds.yaml faults).

    Separate from Defect: a hot bearing is not necessarily loud nor a loud one hot, and the units differ."""

    type: Literal['noisy_bearing', 'noisy_wheel']
    axle: Annotated[int, Bounds(1)]
    side: Side
    level_db: Positive               # dB SPL at 1 m while the wheel turns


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
    sound_defects: tuple[SoundDefect, ...] = ()


@dataclass(frozen=True)
class Timeline:
    # Passed to Kit by sim/runtime.set_update_rate: every app.update() advances 1/updates_hz s.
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
class AcousticIo:
    """Acoustic synthesis off the loop: one worker for both arrays; bounded, the loop waits, never drops."""

    max_pending_blocks: PositiveInt


# The instrument types a seal stops. The acoustic arrays have no part in a dispatch: their capture ends with the pass.
SEALED_TYPES = ('lidar', 'rgb', 'thermal')


@dataclass(frozen=True)
class Seal:
    """Sealing the gantry's live recording when the cart leaves its window or the robot is dispatched.

    Sealing stops the gantry's cameras and LiDARs writing to disk. What follows is the robot's to record. Without the
    seal, pass_20261219_182725 ended with tens of seconds of parked-cart video and 1274 standing scans a side, and
    offline replay concluded that no cart had passed (v_est_final -0.002 m/s, defects []).

    `keep_recording` (default none, [USER 2026-12-22]): the instruments that go on recording through a dispatch, by id. A
    LiDAR keeps its scans and a camera its continuous video. The lossless frames of a camera cover the cart's window only,
    whatever is listed here. The acoustic arrays end with the pass and cannot be listed.

    `pause_camera_rendering` (default false): once sealed, also stop rendering the five cameras. The default keeps
    them streaming to the viewer. Turn it on for a fast smoke run or a performance A/B. Measured 2026-12-20:
    29.21 -> 8.58 ms/update, no black frames on resume (wip/explore/FINDINGS_render_product_pause.md).

    The two LiDARs are always processed and published, so the browser's point cloud shows the robot walking.
    """

    keep_recording: tuple[str, ...] = ()
    pause_camera_rendering: bool = False


@dataclass(frozen=True)
class CaptureConfig:
    pass_: PassPlan
    timeline: Timeline
    lidar: LidarCapture
    rgb_io: RgbIo
    thermal_io: ThermalIo
    acoustic_io: AcousticIo
    seal: Seal = field(default_factory=Seal)
    rgb_enabled: bool = True
    thermal_enabled: bool = True
    acoustic_enabled: bool = True
