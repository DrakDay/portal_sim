"""config/fusion/evaluation.yaml: thresholds and bins of the evaluation reports."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated

from .field_types import Bounds, Interval, Nonnegative, Positive, PositiveInt, Unsigned


@dataclass(frozen=True)
class StaticJitterConfig:
    pair_start_indices: Annotated[tuple[Unsigned, Unsigned], 'increasing']
    threshold_m: Positive


@dataclass(frozen=True)
class NearFieldConfig:
    range_edges_m: Annotated[tuple[Positive, ...], 'nonempty', 'increasing_edges']
    comparison_revision: Annotated[str, 'nonempty']
    comparison_min_range_m: Nonnegative


@dataclass(frozen=True)
class ColourAccuracyConfig:
    surface_max_distance_m: Positive
    gross_rgb_rmse: Annotated[float, Bounds(0, 255)]
    gross_chroma_angle_deg: Annotated[float, Bounds(0, 90)]
    dark_linear_norm: Positive
    query_batch_size: PositiveInt


@dataclass(frozen=True)
class ThermalAccuracyConfig:
    """evaluation/thermal_accuracy.py (M3 T6): fused thermal layer vs generation truth."""

    surface_max_distance_m: Positive     # voxel matched to a reference prim within this distance
    query_batch_size: PositiveInt
    error_percentile: Annotated[float, Bounds(0, 100)]   # reported upper percentile of |error| per part
    localisation_max_m: Positive         # detected hotspot farther than this from the faulted prims counts as mislocated


@dataclass(frozen=True)
class AlertAccuracyConfig:
    """evaluation/alert_accuracy.py (M4): Alert JSON defects vs injected faults, matched on (type, location)."""

    alert_types: dict[str, str]          # injected fault type (capture.pass.defects) -> Alert JSON defect type


@dataclass(frozen=True)
class RenderLatencyCheck:
    """tools/check_render_latency.py: every stream's cart position must match truth at its stamped time."""

    tolerance_s: Positive
    lag_search_s: Interval
    lidar_voxel_m: Positive
    image_change_factor: Positive
    mask_change_fraction: Annotated[float, Bounds(0, 1)]   # thermal truth mask: changed above this share of cart pixels


@dataclass(frozen=True)
class EvaluationConfig:
    static_jitter: StaticJitterConfig
    cart_height_bins_m: Annotated[tuple[Interval, ...], 'nonempty', 'disjoint_intervals']
    near_field: NearFieldConfig
    motion_margin_s: Nonnegative
    colour_accuracy: ColourAccuracyConfig
    thermal_accuracy: ThermalAccuracyConfig
    alert_accuracy: AlertAccuracyConfig
    render_latency_check: RenderLatencyCheck
