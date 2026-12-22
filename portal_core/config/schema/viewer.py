"""config/ui/viewer.yaml: gateway and browser settings (rates, queues, display, sim launch, profile panel)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated

from .field_types import Bounds, Fraction, Nonnegative, Positive, PositiveInt, Segments


@dataclass(frozen=True)
class BrowserQueues:
    scan: PositiveInt
    frame: PositiveInt
    fusion: PositiveInt
    status: PositiveInt


@dataclass(frozen=True)
class ViewerBrowser:
    max_points_per_scan: PositiveInt
    min_points_per_scan: PositiveInt
    max_points_per_scan_cap: PositiveInt
    points_per_scan_step: PositiveInt
    queues: BrowserQueues
    keepalive_s: Positive


@dataclass(frozen=True)
class ViewerSpeed:
    choices: Annotated[tuple[Positive, ...], 'nonempty', 'increasing_edges']
    allow_unthrottled: bool


@dataclass(frozen=True)
class ViewerFusion:
    enabled: bool
    background_pass: str | None
    cloud_every_scans: PositiveInt
    cloud_max_points: PositiveInt
    cloud_max_hz: Positive


@dataclass(frozen=True)
class ViewerReplay:
    """Gateway replay (backend/sources/replay.py ReplaySource): recorded items are prepared ahead on worker threads."""

    prepare_threads: PositiveInt     # PNG decode + display JPEG encode workers (PIL releases the GIL while coding)
    lookahead_items: PositiveInt     # recorded items (scans, frames) prepared ahead of delivery


@dataclass(frozen=True)
class ViewerSimLaunch:
    """Starting / stopping sim/live.py from the viewer through the gateway (backend/sim_launcher.py)."""

    enabled: bool
    stop_timeout_s: Positive         # after the shutdown command, end the process tree if it is still running
    log_tail_lines: PositiveInt      # last simulator output lines shown in the viewer


HexColor = Annotated[str, 'hex_color']


@dataclass(frozen=True)
class ViewerDisplayColors:
    """Colour-blind-safe sensor and overlay palette for the web viewer (config/ui/viewer.yaml)."""

    lidar_palette: Annotated[tuple[HexColor, ...], 'nonempty']
    fusion_accum: HexColor
    fusion_bbox: HexColor
    fusion_track: HexColor          # objects that are NOT the cart (fusion/lidar/tracking.py)
    rgb: HexColor
    thermal: HexColor
    acoustic: HexColor
    removed_bg: HexColor
    alerts: HexColor
    presentation: HexColor
    coverage: HexColor
    ref_grid: HexColor


@dataclass(frozen=True)
class ViewerCoverage:
    """Display-only vertical-FOV blind-zone annotation settings (angles/heights come from calibration/portal.yaml)."""

    upper_cone_height_m: Positive
    circle_segments: Segments
    fill_alpha: Fraction


@dataclass(frozen=True)
class ViewerSensorFov:
    """Display frustum sizing and FOV caps for the Sensor FOV overlay (config/ui/viewer.yaml)."""

    rgb_depth_m: Positive
    side_depth_m: Positive
    max_hfov_deg: Positive
    max_vfov_deg: Positive
    default_hfov_deg: Positive
    default_vfov_deg: Positive


@dataclass(frozen=True)
class ViewerRgbFrustum:
    """Display-only RGB camera frustum & textured image-plane parameters in Fusion view (config/ui/viewer.yaml)."""

    top_plane_depth_m: Positive
    side_plane_depth_m: Positive
    default_opacity: Fraction
    grid_subdivisions: Annotated[int, Bounds(1, 16)]


@dataclass(frozen=True)
class ViewerDisplayOverlays:
    """Default on/off visibility of 3D projection wireframe and sensor marker overlays (Sim & Fusion; display only)."""

    lidar_fov: bool
    rgb_frustum_outlines: bool
    coverage: bool
    sensor_markers: bool


@dataclass(frozen=True)
class ViewerOrbitPreset:
    """One 3D Fusion-view camera button (display only; the target is the fused cart box centre)."""

    name: Annotated[str, 'identifier']
    label: str
    yaw_deg: Annotated[float, Bounds(-180.0, 180.0)]
    pitch_deg: Annotated[float, Bounds(-85.0, 85.0)]
    dist_m: Positive


@dataclass(frozen=True)
class ViewerUncolouredStyle:
    """Display-only style for fused voxels with no camera colour observation (dark & semi-transparent)."""

    color: HexColor
    opacity: Fraction
    point_size_px: Annotated[float, Bounds(0.5, 8.0)]


@dataclass(frozen=True)
class ViewerThermalDisplay:
    """Display-only M3 thermal layer defaults and styling (palette/range come from sensors.thermal.preview)."""

    cloud_layer_default: bool
    hotspots_default: bool
    preview_in_sim_default: bool
    frustum_outlines_default: bool
    default_opacity: Fraction
    unobserved_color: HexColor
    unobserved_opacity: Fraction
    unobserved_point_size_px: Annotated[float, Bounds(0.5, 8.0)]
    hotspot_color: HexColor
    placeholder_temperatures: bool


@dataclass(frozen=True)
class ViewerDisplay:
    """Tunable display thresholds and layer defaults for the unified Fusion View."""

    alignment_warn_s: Positive
    max_background_points: PositiveInt
    range_color_m: Annotated[tuple[Nonnegative, Positive], 'increasing']
    intensity_color_range: Annotated[tuple[Nonnegative, Positive], 'increasing']
    acoustic_range_db: Annotated[tuple[Nonnegative, Positive], 'increasing']
    fusion_bbox_fill_alpha: Fraction
    sensor_fov: ViewerSensorFov
    coverage: ViewerCoverage
    rgb_frustum: ViewerRgbFrustum
    overlays: ViewerDisplayOverlays
    orbit_presets: Annotated[tuple[ViewerOrbitPreset, ...], 'nonempty']
    uncoloured: ViewerUncolouredStyle
    thermal: ViewerThermalDisplay
    colors: ViewerDisplayColors


@dataclass(frozen=True)
class ViewerProfilePanel:
    """性能 page (2026-12-16): rolling-window profiler statistics computed by the simulator and the gateway
    (portal_core/profiling/live_stats.py) and only drawn by the viewer. Requires a profiling session (runtime.profiling)."""

    window_s: Positive               # statistics and the per-update chart cover the last window_s of wall time
    publish_hz: Positive             # simulator snapshot refresh (in status) and gateway 'profile' event rate
    stale_after_s: Positive          # no 'profile' event for this long: the page shows the data as stale / not recording
    step_warn_p95_ms: Positive       # step p95 above this is highlighted
    latency_warn_p95_ms: Positive    # an end-to-end delay p95 above this is highlighted
    max_series_points: PositiveInt   # steps sent per snapshot for the chart (newest kept)
    stack_colors: dict[str, HexColor]   # one colour per profiling.live_stats.STACK_KEYS part of an update
    segment_colors: dict[str, HexColor]   # one colour per profiling.live_stats.SEGMENT_KEYS end-to-end delay segment


@dataclass(frozen=True)
class ViewerConfig:
    """Live/replay viewer (backend/, frontend/, sim/liveview/session.py). Rates are wall-clock unless named sim."""

    status_hz: Positive
    rtf_window_s: Positive
    rate_window_s: Positive
    stale_after_s: Positive
    control_ack_timeout_s: Positive
    browser: ViewerBrowser
    speed: ViewerSpeed
    fusion: ViewerFusion
    replay: ViewerReplay
    sim_launch: ViewerSimLaunch
    display: ViewerDisplay
    profile_panel: ViewerProfilePanel
