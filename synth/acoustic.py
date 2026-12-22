"""Acoustic synthesis: moving point sources on the cart -> microphone pressure (PROJECT_SPEC, acoustic arrays).

Pure numpy, no Isaac. Free field and direct path only: spherical spreading 1/r and the propagation delay to every
microphone, from the source's position at the moment the sound left it (so Doppler comes out of the geometry).
NOT modelled: reflections from the room, the rails and the cart, shadowing by the wheels and the frame, source
directivity, microphone tolerances. A real array will separate the sides and the parts less cleanly than this.

Sources (config/sensors/sounds.yaml, placeholder levels): every wheel makes rolling noise while the cart moves, and
each injected sound fault adds a band of noise at its wheel or bearing, amplitude-modulated once per wheel turn.
A wheel that does not turn is silent. Every channel also gets its own background noise.
"""
from __future__ import annotations

import zlib
from dataclasses import dataclass

import numpy as np

from portal_core.sensors.acoustic import P_REF_PA

MODEL = 'free-field moving point sources, direct path only, plus uncorrelated background noise'
MODEL_VERSION = 1
GEOMETRY_STEP_S = 1e-3        # delays and distances are computed this often and interpolated (cart moves < 1 mm)
EDGE_S = 0.02                 # fade when the cart starts and stops


@dataclass(frozen=True)
class SoundSource:
    name: str                 # the cart part it sits on
    kind: str                 # 'rolling' or the fault type
    xyz_m: tuple              # cart frame
    level_db: float           # dB SPL at 1 m while the wheel turns
    band_hz: tuple
    modulation: float         # 0 = steady, 1 = fully modulated at one cycle per wheel turn


def _shape(n: int, rate_hz: float, band_hz) -> np.ndarray:
    """Spectrum gain of a band: fourth-order Butterworth-shaped skirts, no DC."""
    f = np.fft.rfftfreq(n, 1.0 / rate_hz)
    lo, hi = float(band_hz[0]), float(band_hz[1])
    gain = 1.0 / np.sqrt((1.0 + (lo / np.maximum(f, 1e-9)) ** 8) * (1.0 + (f / hi) ** 8))
    gain[0] = 0.0
    return gain


def _rng(seed: int, *names: str) -> np.random.Generator:
    return np.random.default_rng([int(seed), *(zlib.crc32(n.encode('utf-8')) for n in names)])


def band_noise(rng: np.random.Generator, n: int, rate_hz: float, band_hz) -> np.ndarray:
    """Unit-RMS noise in a band."""
    x = np.fft.irfft(np.fft.rfft(rng.standard_normal(n)) * _shape(n, rate_hz, band_hz), n)
    return (x / x.std()).astype(np.float32)


def cart_sources(sounds: dict, cart_model: dict, sound_defects=()) -> list[SoundSource]:
    """Rolling noise of every wheel plus the injected faults, at the design positions of the cart model."""
    z = float(cart_model['wheel']['tread_radius'])
    y = dict(wheel=float(cart_model['wheel']['center_y']),
             bearing=float(np.mean(cart_model['bearing']['y_range'])))

    def place(part, axle, side):
        return float(cart_model['axle']['x'][axle - 1]), y[part] if side == 'left' else -y[part], z

    rolling = sounds['rolling']
    out = [SoundSource(f'wheel_{a}_{s}', 'rolling', place('wheel', a, s), float(rolling['level_db']),
                       tuple(rolling['band_hz']), 0.0)
           for a in range(1, len(cart_model['axle']['x']) + 1) for s in ('left', 'right')]
    for d in sound_defects:
        fault = sounds['faults'][d['type']]
        out.append(SoundSource(f"{fault['part']}_{d['axle']}_{d['side']}", d['type'],
                               place(fault['part'], int(d['axle']), d['side']), float(d['level_db']),
                               tuple(fault['band_hz']), float(fault['modulation'])))
    return out


class SoundField:
    """The sound one pass makes. Built once per pass; every array samples the same source signals from it."""

    def __init__(self, sources: list[SoundSource], *, cart_x, wheel_radius_m: float, window: tuple[float, float],
                 rate_hz: int, speed_of_sound_mps: float, seed: int, max_distance_m: float = 5.0):
        """cart_x(t array) -> cart centre x (portal). window: the pass seconds blocks may be asked for."""
        self.sources, self.cart_x, self.rate, self.c = list(sources), cart_x, float(rate_hz), float(speed_of_sound_mps)
        self.window = (float(window[0]), float(window[1]))
        self.t0 = self.window[0] - max_distance_m / self.c - 2 * GEOMETRY_STEP_S
        n = int(np.ceil((self.window[1] + 2 * GEOMETRY_STEP_S - self.t0) * self.rate)) + 2
        coarse = np.arange(self.t0, self.t0 + n / self.rate + GEOMETRY_STEP_S, GEOMETRY_STEP_S)
        x = np.asarray(cart_x(coarse), np.float64)
        speed = np.abs(np.gradient(x, coarse))
        turning = speed / speed.max() if speed.max() > 1e-6 else np.zeros(len(coarse))
        k = max(1, int(round(EDGE_S / GEOMETRY_STEP_S)))
        turning = np.convolve(np.pad(turning, k, mode='edge'), np.ones(2 * k + 1) / (2 * k + 1), mode='valid')
        angle = np.cumsum(speed) * GEOMETRY_STEP_S / float(wheel_radius_m)
        t = self.t0 + np.arange(n) / self.rate
        envelope, turn = np.interp(t, coarse, turning), np.interp(t, coarse, angle)
        self.signals = []
        for s in self.sources:
            rng = _rng(seed, s.name, s.kind)
            mod = 1.0 + s.modulation * np.cos(turn + rng.uniform(0, 2 * np.pi))
            mod /= np.sqrt(1.0 + s.modulation ** 2 / 2.0)               # the level stays the RMS over whole turns
            amplitude = P_REF_PA * 10.0 ** (s.level_db / 20.0)
            self.signals.append((band_noise(rng, n, self.rate, s.band_hz) * envelope * mod * amplitude)
                                .astype(np.float32))

    def _path(self, source: SoundSource, mics: np.ndarray, t: np.ndarray) -> np.ndarray:
        """(microphones, times) distance from the source, where it was when the sound left, to each microphone."""
        x, dy2 = mics[:, :1], ((np.asarray(source.xyz_m[1:]) - mics[:, 1:]) ** 2).sum(axis=1, keepdims=True)
        r = np.sqrt((self.cart_x(t) + source.xyz_m[0] - x) ** 2 + dy2)
        for _ in range(2):                                             # converges at once: far below Mach 1
            r = np.sqrt((self.cart_x(t - r / self.c) + source.xyz_m[0] - x) ** 2 + dy2)
        return r

    def sample(self, microphones: np.ndarray, t_start: float, n: int, rate_hz: float) -> np.ndarray:
        """(microphones, n) float32 pressure at t_start + i / rate_hz, without background noise."""
        t = t_start + np.arange(n) / float(rate_hz)
        if t[0] < self.window[0] - 1e-9 or t[-1] > self.window[1] + 1e-9:
            raise ValueError(f'block {t[0]:.3f}..{t[-1]:.3f} s outside the sound field window {self.window}')
        knots = np.arange(t[0], t[-1] + 2 * GEOMETRY_STEP_S, GEOMETRY_STEP_S)
        k = np.minimum(((t - knots[0]) / GEOMETRY_STEP_S).astype(np.int64), len(knots) - 2)
        w = (t - knots[k]) / GEOMETRY_STEP_S                           # every channel interpolates on the same knots
        out = np.zeros((len(microphones), n), np.float32)
        for s, signal in zip(self.sources, self.signals):
            for i, r in enumerate(self._path(s, microphones, knots)):
                position = (knots - r / self.c - self.t0) * self.rate
                gain = (1.0 / r).astype(np.float32)
                q = position[k] + np.diff(position)[k] * w
                j = q.astype(np.int64)
                a = signal[j]
                a += (signal[j + 1] - a) * (q - j).astype(np.float32)
                out[i] += a * gain[k]
        return out


class AcousticSynthesizer:
    """One array of one pass: the sound field at its microphones plus background noise, reproducible per block."""

    def __init__(self, field: SoundField, microphones_portal: np.ndarray, *, stream: str, seed: int,
                 background: dict, rate_hz: int):
        self.field, self.mics, self.rate = field, np.asarray(microphones_portal, np.float64), int(rate_hz)
        self.stream, self.seed, self.background = stream, int(seed), background

    def block(self, seq: int, t_start: float, n: int) -> np.ndarray:
        out = self.field.sample(self.mics, t_start, n, self.rate)
        rng = _rng(self.seed, self.stream, 'background', str(int(seq)))
        # White complex bins shaped in place of a forward transform per channel: the same noise, half the work.
        gain = _shape(n, self.rate, self.background['band_hz'])
        used = int(np.flatnonzero(gain > 1e-3)[-1]) + 1
        bins = rng.standard_normal((2, len(out), used), np.float32)
        spectrum = (bins[0] + 1j * bins[1]) * (gain[:used] / np.sqrt(2 * np.sum(gain[:used] ** 2))).astype(np.float32)
        amplitude = P_REF_PA * 10.0 ** (float(self.background['level_db']) / 20.0)
        out += (np.fft.irfft(spectrum, n, axis=1) * (n * amplitude / np.sqrt(2))).astype(np.float32)
        return out
