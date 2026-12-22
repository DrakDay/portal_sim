"""config/sensors/sounds.yaml: sound sources of the acoustic synthesis (generation side; fusion and backend never read it)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Literal

from .field_types import Fraction, Positive


@dataclass(frozen=True)
class NoiseSource:
    level_db: Positive
    band_hz: Annotated[tuple[Positive, Positive], 'increasing']


@dataclass(frozen=True)
class SoundFault:
    part: Literal['bearing', 'wheel']
    band_hz: Annotated[tuple[Positive, Positive], 'increasing']
    modulation: Fraction                                        # amplitude swing at one cycle per wheel turn
    level_db: Annotated[tuple[Positive, Positive], 'increasing']  # range a pass may inject, dB SPL at 1 m


@dataclass(frozen=True)
class SoundsConfig:
    speed_of_sound_mps: Positive
    rolling: NoiseSource
    background: NoiseSource
    faults: dict[Literal['noisy_bearing', 'noisy_wheel'], SoundFault]
