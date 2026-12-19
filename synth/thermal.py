"""M3 thermal synthesis (T1): instance segmentation -> radiometric thermal frame (SENSOR_FUSION "M3 thermal contract").

Pure (numpy): no Isaac. sim/ feeds it the instance-ID image and the ID -> prim path map of each rendered frame; the
same function can re-synthesise a recorded pass offline from truth/ masks with another config/sensors/temperatures.yaml (D4).

Per frame:
  1. instance ID -> prim path -> part rule + injected faults (synth.thermal_parts) -> true temperature and emissivity
  2. apparent temperature, broadband: T_app^4 = e T^4 + (1 - e) T_ambient^4 (kelvin)
  3. optics: separable Gaussian PSF (sensors.thermal.synthesis.psf_sigma_px)
  4. detector lag: first-order low-pass with time constant bolometer_tau_s (0 = off, decision D5)
  5. NETD noise: Gaussian, sigma = netd_mk, seeded by (runtime seed, stream, frame seq): reproducible in any order
  6. quantisation: raw = round(T_kelvin / kelvin_per_lsb) (portal_core.sensors.thermal.celsius_to_raw)
Outputs: observation (uint16 raw) and generation truth (instance-index mask, index -> prim path, per-prim states).
"""
from __future__ import annotations

import math
import zlib
from dataclasses import dataclass

import numpy as np

from portal_core.sensors.thermal import celsius_to_raw
from synth.thermal_parts import PartState, apparent_temperature_c, reflected_temperature_c, resolve

MODEL = 'instance segmentation + temperatures.yaml + broadband emissivity'
MODEL_VERSION = 1


def gaussian_kernel(sigma_px: float) -> np.ndarray:
    """Normalised 1-D Gaussian taps (radius ceil(3 sigma)); sigma 0 -> [1]."""
    if sigma_px <= 0:
        return np.ones(1)
    r = max(1, int(math.ceil(3.0 * sigma_px)))
    x = np.arange(-r, r + 1, dtype=np.float64)
    k = np.exp(-0.5 * (x / sigma_px) ** 2)
    return k / k.sum()


def blur(image: np.ndarray, sigma_px: float) -> np.ndarray:
    """Separable Gaussian blur with reflected borders (sum of shifted copies: a handful of taps for sigma ~0.5 px)."""
    k = gaussian_kernel(sigma_px)
    if len(k) == 1:
        return np.asarray(image, dtype=np.float64).copy()
    r = len(k) // 2
    out = np.asarray(image, dtype=np.float64)
    for axis in (0, 1):
        pad = [(0, 0), (0, 0)]
        pad[axis] = (r, r)
        p = np.pad(out, pad, mode='reflect')
        n = out.shape[axis]
        acc = np.zeros_like(out)
        for i, w in enumerate(k):
            acc += w * (p[i:i + n, :] if axis == 0 else p[:, i:i + n])
        out = acc
    return out


@dataclass
class ThermalFrame:
    raw: np.ndarray            # (H, W) uint16 observation (kelvin steps)
    observed_c: np.ndarray     # (H, W) float64 deg C after optics, lag and noise (before quantisation)
    apparent_c: np.ndarray     # (H, W) float64 deg C noise-free apparent temperature (truth)
    mask: np.ndarray           # (H, W) uint16 instance index (truth; 0 = no prim)


class ThermalSynthesizer:
    """One thermal stream of one pass. Keeps the stable instance index table and the detector-lag state."""

    def __init__(self, *, temperatures: dict, scene_paths: dict, thermal: dict, seed: int, stream: str,
                 defects=(), fps: float | None = None):
        self.temperatures, self.scene_paths = temperatures, scene_paths
        self.defects = [dict(d) for d in defects]
        self.stream, self.seed = stream, int(seed)
        self.netd_k = float(thermal['netd_mk']) * 1e-3
        self.sigma_px = float(thermal['synthesis']['psf_sigma_px'])
        self.tau_s = float(thermal['synthesis']['bolometer_tau_s'])
        self.kelvin_per_lsb = float(thermal['recording']['kelvin_per_lsb'])
        self.fps = float(fps if fps is not None else thermal['fps'])
        self.reflected_c = reflected_temperature_c(temperatures)
        self.index: dict[str, int] = {'': 0}          # prim path -> truth index (0 = no prim)
        self.states: dict[str, PartState] = {}
        self._lag: np.ndarray | None = None
        self._stream_key = zlib.crc32(stream.encode('utf-8'))

    def state(self, path: str) -> PartState:
        if path not in self.states:
            self.states[path] = resolve(path, self.temperatures, self.scene_paths, self.defects)
        return self.states[path]

    def _tables(self, id_to_path: dict) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        ids = np.array(sorted(int(i) for i in id_to_path), dtype=np.int64)
        paths = [id_to_path[i] if i in id_to_path else id_to_path[str(i)] for i in ids.tolist()] if len(ids) else []
        for p in paths:
            if p not in self.index:
                self.index[p] = len(self.index)
        bg = self.state('')
        app = np.array([apparent_temperature_c(self.state(p).temperature_c, self.state(p).emissivity, self.reflected_c)
                        for p in paths] + [apparent_temperature_c(bg.temperature_c, bg.emissivity, self.reflected_c)])
        idx = np.array([self.index[p] for p in paths] + [0], dtype=np.uint16)
        return ids, app, idx

    def frame(self, instance_ids: np.ndarray, id_to_path: dict, seq: int) -> ThermalFrame:
        """instance_ids: (H, W) integer IDs of the rendered frame; id_to_path: ID -> prim path ('' or missing = no prim)."""
        ids_img = np.asarray(instance_ids)
        if ids_img.ndim != 2:
            raise ValueError(f'instance image must be (H, W), got {ids_img.shape}')
        ids, app_table, idx_table = self._tables(id_to_path)
        pos = np.searchsorted(ids, ids_img.ravel())
        known = (pos < len(ids)) & (ids[np.minimum(pos, max(len(ids) - 1, 0))] == ids_img.ravel()) if len(ids) else \
            np.zeros(ids_img.size, bool)
        pos = np.where(known, pos, len(ids))                # unknown ID -> background entry (last)
        apparent = app_table[pos].reshape(ids_img.shape)
        mask = idx_table[pos].reshape(ids_img.shape)
        optics = blur(apparent, self.sigma_px)
        if self.tau_s > 0:
            a = 1.0 - math.exp(-1.0 / (self.fps * self.tau_s))
            self._lag = optics if self._lag is None else self._lag + a * (optics - self._lag)
            optics = self._lag.copy()
        rng = np.random.default_rng([self.seed, self._stream_key, int(seq)])
        observed = optics + rng.normal(0.0, self.netd_k, optics.shape)
        return ThermalFrame(raw=celsius_to_raw(observed, self.kelvin_per_lsb), observed_c=observed, apparent_c=apparent,
                            mask=mask)

    def instances(self) -> dict[str, str]:
        """truth/thermal_<side>/instances.json: index -> prim path."""
        return {str(i): p for p, i in sorted(self.index.items(), key=lambda kv: kv[1])}

    def events(self) -> dict:
        """Per-prim states seen in this stream (truth/thermal_events.json part), incl. apparent temperatures."""
        parts = {}
        for path, st in sorted(self.states.items()):
            parts[path] = dict(part=st.part, temperature_c=st.temperature_c, emissivity=st.emissivity, fault=st.fault,
                               apparent_c=float(apparent_temperature_c(st.temperature_c, st.emissivity, self.reflected_c)))
        return dict(stream=self.stream, model=MODEL, model_version=MODEL_VERSION, defects=self.defects,
                    reflected_c=self.reflected_c, parts=parts)
