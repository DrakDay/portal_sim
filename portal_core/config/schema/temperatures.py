"""config/sensors/temperatures.yaml: part temperatures, emissivity and the fault batch for thermal synthesis."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import Bounds, Positive, PositiveInt, Side, Unsigned


@dataclass(frozen=True)
class PartTemperature:
    name: Annotated[str, 'identifier']
    normal_c: float
    emissivity: Annotated[float, Bounds(0, 1, strict_minimum=True)]


@dataclass(frozen=True)
class CartPartTemperature(PartTemperature):
    match: Annotated[tuple[str, ...], 'nonempty']


@dataclass(frozen=True)
class StaticPartTemperature(PartTemperature):
    scene_path: str
    # Narrows the rule to named meshes inside that subtree (see hit_classes.PrefixedHitClass.suffixes).
    # The rails are bare steel and the portal frame is painted, so they need different emissivities even
    # though both are meshes of the one unified room asset. Rules match in order: a rule with suffixes
    # must precede the plain rule on the same scene_path.
    suffixes: tuple[Annotated[str, 'nonempty'], ...] | None = None


@dataclass(frozen=True)
class BackgroundTemperature:
    normal_c: float
    emissivity: Annotated[float, Bounds(0, 1, strict_minimum=True)]


@dataclass(frozen=True)
class FaultType:
    parts: Annotated[tuple[str, ...], 'nonempty']
    delta_c: Annotated[tuple[Positive, Positive], 'increasing']


@dataclass(frozen=True)
class FaultBatch:
    passes: PositiveInt
    types: Annotated[tuple[Literal['hot_bearing', 'hot_wheel'], ...], 'nonempty']
    sides: Annotated[tuple[Side, ...], 'nonempty']
    axles: Annotated[tuple[Annotated[int, Bounds(1)], ...], 'nonempty']
    healthy_passes: Unsigned


@dataclass(frozen=True)
class TemperaturesConfig:
    """config/sensors/temperatures.yaml: generation-side thermal truth (fusion/ and backend/ never read it)."""

    ambient_c: float
    background: BackgroundTemperature
    cart_parts: Annotated[tuple[CartPartTemperature, ...], 'nonempty']
    static_parts: tuple[StaticPartTemperature, ...]
    faults: dict[Literal['hot_bearing', 'hot_wheel'], FaultType]
    batch: FaultBatch
