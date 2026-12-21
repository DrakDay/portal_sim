"""config/inspection/inspection.yaml: the orchestrator's limits for one inspection (AMIP §8, §14)."""
from __future__ import annotations

from dataclasses import dataclass

from .field_types import Fraction, Positive, PositiveInt, Unsigned


@dataclass(frozen=True)
class InspectionConfig:
    max_missions: Unsigned                 # robot dispatches one inspection may make; 0 forbids dispatch
    max_policy_calls: PositiveInt          # decision rounds before the orchestrator concludes on its own
    perception_catchup_timeout_s: Positive  # wall s: how long to wait for fusion to reach the seal time
    decision_timeout_s: Positive           # wall s: how long to wait for the seat (operator, agent) to answer
    max_thermal_missing_share: Fraction    # per thermal camera: above this share of scans without a frame, a gap
    output_dir: str                        # under runtime.runs_root: one directory per inspection
