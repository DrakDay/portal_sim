"""config/fusion/fusion.yaml: online LiDAR fusion, RGB colouring, thermal mapping, decision rules, compute backend."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import (Bounds, Interval, Nonnegative, Percent, Positive, PositiveInt, SmoothingWeight,
                          Unsigned, Vec3)


@dataclass(frozen=True)
class Segmentation:
    """Object segmentation ahead of the cart pipeline (fusion/lidar/clustering.py and tracking.py, 2026-12-18).

    Holds no list of known object types, by design: the cart is identified and everything else is
    reported as an unclassified track, so a new kind of object needs no configuration at all.
    """

    enabled: bool
    ground_z_m: float                 # the rail top, not the floor -- see the comment in config/fusion/fusion.yaml
    ground_tolerance_m: Positive
    cluster_voxel_m: Positive
    cluster_min_points: PositiveInt
    prefilter_abs_y_m: Positive
    prefilter_z_max_m: float
    cart_size_margin_m: Nonnegative
    cart_min_points: PositiveInt
    cart_static_speed_mps: Positive
    track_match_radius_m: Positive
    track_speed_ema_weight: SmoothingWeight   # 1.0 = no smoothing, the raw per-scan difference
    track_forget_s: Positive


@dataclass(frozen=True)
class Online:
    segmentation: Segmentation
    background_voxel_m: Positive
    background_dilate_voxels: Unsigned
    corridor_x_m: Interval
    corridor_z_floor_m: float
    motion_bin_m: Positive
    motion_bin_z_m: Positive
    max_speed_mps: Positive
    velocity_window_scans: PositiveInt
    min_foreground_points: PositiveInt
    accumulate_voxel_m: Positive
    register_search_m: Nonnegative
    register_step_m: Positive
    register_min_hits: PositiveInt
    min_observations: PositiveInt
    min_accumulate_speed_mps: Nonnegative
    max_accumulate_register_delta_m: Positive
    extent_percentiles: Annotated[tuple[Percent, Percent], 'increasing']
    latency_budget_s: Positive


@dataclass(frozen=True)
class Projection:
    """How a camera's pixels are matched to the fused cloud's voxels (fusion/projection.py).

    Shared by every modality that projects an image onto the cloud, because it describes the GEOMETRY of
    that operation -- which voxel a pixel belongs to, and when a voxel is hidden behind another. Nothing
    here is about what the camera measures, so the RGB trio and the thermal heads legitimately use the
    same rules.

    It is a block of its own since 2026-12-19. Before that only `rgb_colour` carried these eight keys and
    `ThermalMapper` was handed that block as a fallback, so the thermal projection silently inherited the
    RGB colouriser's settings and changing one changed the other with no way to tell from the config.
    Each consumer now resolves `fusion.projection` explicitly, and may override any key in its own block.
    """

    selection: Literal['nearest', 'centre', 'weighted']
    min_depth_m: Positive
    image_margin_px: Nonnegative
    occlusion: bool
    zbuffer_width_cells: Annotated[int, Bounds(8, 4096)]
    zbuffer_dilate_voxels: Annotated[float, Bounds(0.0, 8.0)]
    zbuffer_max_dilate_cells: Annotated[int, Bounds(0, 64)]
    occlusion_tolerance_m: Nonnegative


@dataclass(frozen=True)
class ProjectionOverride:
    """Per-modality overrides of fusion.projection; None = use the shared value."""

    selection: Literal['nearest', 'centre', 'weighted'] | None = None
    min_depth_m: Positive | None = None
    image_margin_px: Nonnegative | None = None
    occlusion: bool | None = None
    zbuffer_width_cells: Annotated[int, Bounds(8, 4096)] | None = None
    zbuffer_dilate_voxels: Annotated[float, Bounds(0.0, 8.0)] | None = None
    zbuffer_max_dilate_cells: Annotated[int, Bounds(0, 64)] | None = None
    occlusion_tolerance_m: Nonnegative | None = None


@dataclass(frozen=True)
class RgbColour:
    """Data-level RGB-to-LiDAR colouring of the fused cart cloud (fusion/rgb/colouring.py)."""

    enabled: bool
    max_frame_offset_s: Positive
    frame_buffer_s: Positive
    projection: ProjectionOverride
    sample_width_px: Annotated[int, Bounds(16, 8192)]
    offline_source: Literal['png', 'jpeg']
    lossless_sample_width_px: Annotated[int, Bounds(16, 8192)]
    sampling: Literal['nearest', 'bilinear']
    accumulation: Literal['mean', 'median', 'trimmed_mean']
    accumulation_samples: Annotated[int, Bounds(1, 256)]
    trim_fraction: Annotated[float, Bounds(0.0, 0.45)]
    decode_threads: Annotated[int, Bounds(0, 16)]
    decode_policy: Literal['on_demand', 'on_arrival']
    jpeg_decoder: Literal['pil', 'opencv']
    max_pending_scans: PositiveInt
    pending_poll_s: Positive
    stable_count: Unsigned


@dataclass(frozen=True)
class Compute:
    """Compute backend of fusion kernels (fusion/compute/dispatch.py)."""

    backend: Literal['numpy', 'gpu']
    gpu_min_points: Unsigned
    gpu_max_failures: PositiveInt


@dataclass(frozen=True)
class NominalPart:
    """Nominal part position in the cart frame (decision D8; design values from config/subjects/cart_model.yaml, not truth)."""

    name: Annotated[str, 'identifier']
    xyz_m: Vec3
    radius_m: Positive


@dataclass(frozen=True)
class ThermalHotspot:
    abs_threshold_c: float          # voxel temperature above this is hot
    apparent_rise_c: Positive       # ... or this much above the median of all observed cart voxels (apparent deg C)
    statistic: Literal['median', 'p90']
    min_voxels: PositiveInt
    cluster_gap_voxels: PositiveInt  # voxels within this many voxel steps join one cluster
    max_part_distance_m: Positive   # cluster centroid farther than this from every nominal part -> part null


@dataclass(frozen=True)
class ThermalFusion:
    enabled: bool
    max_frame_offset_s: Positive
    frame_buffer_s: Positive
    pending_poll_s: Positive
    sampling: Literal['nearest', 'bilinear']
    accumulation_samples: PositiveInt
    min_observations: PositiveInt
    projection: ProjectionOverride
    hotspot: ThermalHotspot
    nominal_parts: tuple[NominalPart, ...]


@dataclass(frozen=True)
class AcousticGrid:
    """Portal points one array listens to: along the track around the array, and up from the rail top."""

    half_width_m: Positive
    step_m: Positive
    z_m: Annotated[tuple[float, float], 'increasing']


@dataclass(frozen=True)
class AcousticFusion:
    """Beamforming and the abnormal-sound threshold (fusion/acoustic/)."""

    enabled: bool
    band_hz: Annotated[tuple[Positive, Positive], 'increasing']
    fft_size: Annotated[int, Bounds(64, 65536)]
    speed_of_sound_mps: Positive
    grid: AcousticGrid
    gate_m: Positive
    min_blocks: PositiveInt
    abs_threshold_db: Positive
    rise_db: Positive
    dynamic_range_db: Positive
    floor_db: Nonnegative
    spectrum_max_hz: Positive


@dataclass(frozen=True)
class DecisionRule:
    """One per-defect rule of fusion/decision.py: a candidate on <component>_<axle>_<side> becomes defect `type`."""

    component: Annotated[str, 'identifier']
    type: Annotated[str, 'identifier']
    requires: Literal['thermal', 'lidar', 'rgb', 'acoustic']   # modality that must be among the evidence streams


@dataclass(frozen=True)
class DecisionScore:
    full_excess_c: Positive         # apparent excess over the hotspot threshold at which the score reaches 1
    full_excess_db: Positive        # the same for a sound candidate, in dB over its threshold


@dataclass(frozen=True)
class DecisionConfig:
    """Decision-level fusion (M4 thin slice): hotspots -> Alert JSON (fusion/decision.py)."""

    enabled: bool
    cart_id_format: str             # str.format with {pass_id} and {index} (tracked cart index within the pass)
    min_score: Annotated[float, Bounds(0.0, 1.0)]
    score: DecisionScore
    rules: Annotated[tuple[DecisionRule, ...], 'nonempty']


@dataclass(frozen=True)
class FusionConfig:
    compute: Compute
    lidar_online: Online
    projection: Projection          # the shared geometry; each modality overrides in its own block
    rgb_colour: RgbColour
    thermal: ThermalFusion
    acoustic: AcousticFusion
    decision: DecisionConfig
