"""Field types shared by the schema modules.

All fields are required unless a default is declared here. Optional feature
sections use null to disable the feature. Metadata is recorded in the resolved
configuration for reproducibility, including device specs not yet used by M1.

Bounds and the string tags inside Annotated[...] are checked by portal_core/config/conversion.py.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal


@dataclass(frozen=True)
class Bounds:
    minimum: float = float('-inf')
    maximum: float = float('inf')
    strict_minimum: bool = False


Positive = Annotated[float, Bounds(0, strict_minimum=True)]
Nonnegative = Annotated[float, Bounds(0)]
PositiveInt = Annotated[int, Bounds(1)]
Unsigned = Annotated[int, Bounds(0)]
Segments = Annotated[int, Bounds(3)]
Fraction = Annotated[float, Bounds(0, 1)]
# An exponential-smoothing weight on the NEW observation: (0, 1], where 1.0 keeps no history at all.
# Zero is excluded because it would freeze the estimate at its first value forever, which is never what
# a configuration means by "smooth it more" -- it is a silently dead filter.
SmoothingWeight = Annotated[float, Bounds(0, 1, strict_minimum=True)]
Percent = Annotated[float, Bounds(0, 100)]
Angle = Annotated[float, Bounds(0, 180, strict_minimum=True)]
Vec2 = tuple[float, float]
Vec3 = tuple[float, float, float]
Interval = Annotated[Vec2, 'increasing']
Clip = Annotated[tuple[Positive, Positive], 'increasing']
Resolution = tuple[PositiveInt, PositiveInt]
Size3 = tuple[Positive, Positive, Positive]
Color = tuple[Fraction, Fraction, Fraction]
Side = Literal['left', 'right']


@dataclass(frozen=True)
class Sides:
    left: float
    right: float
