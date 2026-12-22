"""Acoustic array contract: microphone positions, block entries and sound levels. Pure numpy, no Isaac, no truth.

Shared by the generation side (synth/, sim/), the recording, the live channel and fusion/acoustic/.

One block is `block_s` seconds of every channel, float32 sound pressure in pascal, shape (channels, samples).
Sample i of a block was taken at entry['t_start'] + i / entry['sample_rate_hz'], in pass-relative seconds.
Channel k is microphone k of `microphones_m`: row by row, bottom row first, along +Y of the sensor frame.
"""
from __future__ import annotations

import numpy as np

KIND = 'acoustic'
UNIT = 'Pa'
P_REF_PA = 20e-6                      # 0 dB SPL
BLOCK_ENTRY_KEYS = ('seq', 't_start', 't_end', 'sample_rate_hz', 'samples', 'channels')
WAVEFORM_FILE, META_FILE = 'waveform.npy', 'meta.json'


def microphones_m(array_geometry: dict) -> np.ndarray:
    """(channels, 3) microphone positions in the sensor frame: a grid in the front face (x = 0), centred on it."""
    rows, cols, pitch = int(array_geometry['rows']), int(array_geometry['cols']), float(array_geometry['pitch_m'])
    y = (np.arange(cols) - (cols - 1) / 2) * pitch
    z = (np.arange(rows) - (rows - 1) / 2) * pitch
    zz, yy = np.meshgrid(z, y, indexing='ij')
    return np.column_stack([np.zeros(rows * cols), yy.ravel(), zz.ravel()])


def to_portal(points: np.ndarray, sensor_to_portal) -> np.ndarray:
    T = np.asarray(sensor_to_portal, np.float64)
    return np.asarray(points, np.float64) @ T[:3, :3].T + T[:3, 3]


def delivered_rate_hz(acoustic: dict) -> int:
    """Sample rate of the blocks the array hands over: the converter rate after its own decimation."""
    return int(acoustic['sample_rate_hz']) // int(acoustic['decimation'])


def block_entry(seq: int, t_start: float, samples: np.ndarray, rate_hz: int) -> dict:
    channels, n = samples.shape
    return dict(seq=int(seq), t_start=float(t_start), t_end=float(t_start) + n / rate_hz, sample_rate_hz=int(rate_hz),
                samples=int(n), channels=int(channels))


def validate_block(entry: dict, samples: np.ndarray) -> None:
    missing = [k for k in BLOCK_ENTRY_KEYS if k not in entry]
    if missing:
        raise ValueError(f'acoustic block entry is missing {missing}')
    if samples.dtype != np.float32 or samples.shape != (entry['channels'], entry['samples']):
        raise ValueError(f"acoustic block: expected float32 {(entry['channels'], entry['samples'])}, "
                         f'got {samples.dtype} {samples.shape}')


def pressure_db(mean_square_pa2) -> np.ndarray:
    """dB SPL of a mean-square pressure; zero and negative powers map to -inf."""
    p = np.asarray(mean_square_pa2, np.float64)
    return np.where(p > 0, 10.0 * np.log10(np.maximum(p, 1e-300) / P_REF_PA ** 2), -np.inf)
