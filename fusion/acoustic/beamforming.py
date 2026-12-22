"""Near-field delay-and-sum beamforming in the frequency domain, over fixed points in the portal frame.

For a point p the array's output is the mean over microphone pairs of h_m conj(h_n) R_mn, with h_m = r_m exp(j k r_m)
undoing the delay and the spherical spreading from p. Diagonal terms (each microphone with itself) are left out, which
removes noise that is not shared between microphones. The value is the mean-square pressure the source would have at
1 m, so its level does not depend on how far the array is from the track.

The points never move, so their steering is computed once and every block costs one FFT and one matrix product. Where
the cart was is applied afterwards (fusion/acoustic/evidence.py), when fusion knows it.
"""
from __future__ import annotations

import numpy as np


def steering(points: np.ndarray, microphones: np.ndarray, frequencies: np.ndarray, c: float) -> np.ndarray:
    """(frequencies, points, microphones) complex64 weights h."""
    r = np.linalg.norm(np.asarray(points)[:, None, :] - np.asarray(microphones)[None, :, :], axis=2)
    return (r[None] * np.exp(2j * np.pi * np.asarray(frequencies)[:, None, None] * r[None] / c)).astype(np.complex64)


def point_response(points: np.ndarray, sources: np.ndarray, microphones: np.ndarray, frequencies: np.ndarray,
                   c: float) -> np.ndarray:
    """(points, sources): beamformer output at each point for a unit source at each source position, band average."""
    m = len(microphones)
    h = steering(points, microphones, frequencies, c)
    r = np.linalg.norm(np.asarray(sources)[:, None, :] - np.asarray(microphones)[None, :, :], axis=2)
    v = np.exp(-2j * np.pi * np.asarray(frequencies)[:, None, None] * r[None] / c) / r[None]
    total = np.abs(np.einsum('fpm,fsm->fps', h, v)) ** 2
    own = np.einsum('fpm,fsm->fps', np.abs(h) ** 2, np.abs(v) ** 2)
    return ((total - own) / (m * (m - 1))).mean(axis=0)


class ShortTimeSpectrum:
    """Hann-windowed, half-overlapped spectra of one block, scaled so |X|^2 is one-sided mean-square pressure per bin."""

    def __init__(self, rate_hz: float, fft_size: int):
        self.rate, self.n = float(rate_hz), int(fft_size)
        self.frequencies = np.fft.rfftfreq(self.n, 1.0 / self.rate)
        taper = np.hanning(self.n)
        self.taper = (taper * np.sqrt(2.0 / ((taper ** 2).sum() * self.n))).astype(np.float32)

    def __call__(self, samples: np.ndarray) -> np.ndarray:
        """(microphones, samples) -> (microphones, frames, bins) complex64."""
        starts = range(0, samples.shape[1] - self.n + 1, self.n // 2)
        if not len(starts):
            raise ValueError(f'block of {samples.shape[1]} samples is shorter than one spectrum ({self.n})')
        frames = np.stack([samples[:, s:s + self.n] for s in starts], axis=1) * self.taper
        return np.fft.rfft(frames, axis=2).astype(np.complex64)

    def band(self, band_hz) -> np.ndarray:
        """Bin indices inside band_hz."""
        bins = np.flatnonzero((self.frequencies >= band_hz[0]) & (self.frequencies <= band_hz[1]))
        if not len(bins):
            raise ValueError(f'no spectrum bin inside {tuple(band_hz)} Hz at {self.rate:g} Hz, size {self.n}')
        return bins


class SteeredPoints:
    """One array's beamformer for a fixed set of portal points and frequencies."""

    def __init__(self, points: np.ndarray, microphones: np.ndarray, frequencies: np.ndarray, c: float):
        self.h = steering(points, microphones, frequencies, c)
        self.h2 = np.abs(self.h) ** 2

    def power(self, band_spectrum: np.ndarray) -> np.ndarray:
        """Band power (mean-square Pa at 1 m) at every point; band_spectrum is (microphones, frames, frequencies)."""
        m, frames, _ = band_spectrum.shape
        x = np.ascontiguousarray(band_spectrum.transpose(2, 0, 1))
        beam = np.abs(self.h @ x) ** 2
        own = self.h2 @ (np.abs(x) ** 2)
        return (beam - own).sum(axis=(0, 2)).astype(np.float64) / (frames * m * (m - 1))
