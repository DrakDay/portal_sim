"""Recent radiometric frames of one thermal camera, decoded lazily to degrees Celsius."""
from __future__ import annotations

import logging
import math

import numpy as np

from fusion.frame_store import TimedFrameStore
from fusion.projection import validate_camera_calibration
from portal_core.sensors.thermal import decode_grid, decode_png16, raw_to_celsius


logger = logging.getLogger(__name__)
_FAILED = object()


def _decode_raw_celsius(raw: np.ndarray, kelvin_per_lsb: float) -> np.ndarray:
    """uint16 kelvin-step array -> float32 deg C, mapping 0 (no-data sentinel) to NaN."""
    arr = np.asarray(raw)
    if arr.ndim != 2 or arr.size == 0:
        raise ValueError(f'thermal raw image must be a non-empty 2D array, got shape {arr.shape}')
    if arr.dtype != np.uint16:
        arr = arr.astype(np.uint16)
    step = float(kelvin_per_lsb)
    if not (math.isfinite(step) and step > 0.0):
        raise ValueError(f'thermal kelvin_per_lsb must be finite and positive, got {kelvin_per_lsb!r}')
    c = raw_to_celsius(arr, step)
    c[arr == 0] = np.nan
    return c.astype(np.float32)


class ThermalFrameStore(TimedFrameStore):
    """Recent radiometric frames of one thermal camera (current acquisition only).

    The time buffer and the keep_s eviction are fusion.frame_store.TimedFrameStore, shared with the RGB
    store. Thermal's own are the late frames -- one delivered out of order is inserted by its time, not
    refused, since scans wait for it (fusion/thermal/mapping.py) -- and the radiometry: accepts 16-bit PNG bytes (png16_kelvin), uint16 raw arrays, float deg C arrays, or live
    radiometric preview grids (entry['radiometric']). Never derives temperature from false-colour JPEG
    previews. Decodes lazily on first use (on the calling thread -- there is no decode pool here) and
    permanently marks corrupt frames failed so they are never retried.
    """

    def __init__(self, stream: str, calibration: dict | None, keep_s: float, *,
                 default_kelvin_per_lsb: float | None = None):
        super().__init__(stream, keep_s)
        self.calibration = validate_camera_calibration(calibration, stream, label='thermal', log=logger)
        self.default_kelvin_per_lsb = default_kelvin_per_lsb
        # self.frames items: (sim_t, seq | None, entry, png16 | None, raw | None, temp_c | None)
        self._decoded: dict[float, np.ndarray | object] = {}
        self.decoded = 0
        self.decode_errors = 0

    def set_calibration(self, calib: dict | None) -> bool:
        if calib == self.calibration:
            return self.calibration is not None
        validated = validate_camera_calibration(calib, self.stream, label='thermal', log=logger)
        self.calibration = validated
        return validated is not None

    def _on_evict(self, item) -> None:
        """Forget an aged-out frame's decoded array (or its _FAILED marker)."""
        self._decoded.pop(item[0], None)

    def add(self, entry: dict, *, png16: bytes | None = None, raw: np.ndarray | None = None,
            temp_c: np.ndarray | None = None) -> bool:
        return self.accept(entry, png16=png16, raw=raw, temp_c=temp_c) is not None

    def accept(self, entry: dict, *, png16: bytes | None = None, raw: np.ndarray | None = None,
               temp_c: np.ndarray | None = None) -> tuple | None:
        """The frame's item, buffered in time order, or None for a frame without radiometry or a repeat.

        A frame already older than keep_s behind the newest is returned but not buffered: a scan still
        waiting for it can take it, and no later scan could.
        """
        if png16 is None and raw is None and temp_c is None and entry.get('radiometric') is None:
            return None
        t = float(entry['sim_t'])
        if not math.isfinite(t):          # NaN would match no scan and poison the eviction comparison
            raise ValueError(f'{self.stream} frame sim_t must be finite, got {entry["sim_t"]!r}')
        if any(f[0] == t for f in self.frames):
            return None                   # repeat: keep the first delivery
        seq = int(entry['seq']) if entry.get('seq') is not None else None
        item = (t, seq, entry, png16, raw, temp_c)
        if self.newest_t is None or t > self.newest_t:
            self._append(item)
            return item
        self.received += 1
        if t >= self.newest_t - self.keep_s:
            self.frames.insert(sum(1 for f in self.frames if f[0] < t), item)
        return item

    @property
    def newest_t(self) -> float | None:
        return self.frames[-1][0] if self.frames else None

    def _decode(self, item) -> np.ndarray:
        _, _, entry, png16, raw, temp_c = item
        if temp_c is not None:
            arr = np.asarray(temp_c, np.float32)
            if arr.ndim != 2 or arr.size == 0:
                raise ValueError(f'thermal temp_c must be a non-empty 2D array, got shape {arr.shape}')
            return arr
        step = entry.get('kelvin_per_lsb')
        if step is None:
            step = self.default_kelvin_per_lsb
        if raw is not None:
            return _decode_raw_celsius(raw, step)
        if png16 is not None:
            return _decode_raw_celsius(decode_png16(png16), step)
        if entry.get('radiometric') is not None:
            return decode_grid(entry['radiometric'])
        raise ValueError(f'thermal frame for {self.stream} has no radiometric payload')

    def image(self, item) -> np.ndarray | None:
        """Decoded float32 deg C 2D array of one frame, or None if corrupt (marked failed permanently).

        Cached only while the frame is buffered: a frame a waiting scan held on to is decoded and let go.
        """
        t = item[0]
        keep = any(f is item for f in self.frames)
        cached = self._decoded.get(t)
        if cached is _FAILED:
            return None
        if isinstance(cached, np.ndarray):
            return cached
        try:
            img = self._decode(item)
        except Exception:  # noqa: BLE001 - corrupt thermal frame must never fail online fusion or be retried
            if keep:
                self._decoded[t] = _FAILED
            self.decode_errors += 1
            logger.warning('Thermal decode failed for %s at sim_t=%.6f; marking frame failed',
                           self.stream, t, exc_info=True)
            return None
        if keep:
            self._decoded[t] = img
        self.decoded += 1
        return img
