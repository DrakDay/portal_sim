"""Observation reader of runs/<pass_id>/: an allowlisted manifest and the recorded streams, never truth.

The same reader serves simulated passes and, later, passes written by a hardware recorder (portal_core/runs/writer.py)."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

# Per-point LiDAR record. Coordinates in the sensor frame (x forward, y left, z up), metres.
# t: float64 seconds relative to the pass origin (timeline start). ring: native channel ID of the simulated device.
LIDAR_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('ring', '<u2'), ('t', '<f8')])

# Manifest fields an inference / fusion consumer may read (SENSOR_FUSION §2 generation boundary).
OBSERVATION_MANIFEST_KEYS = ('pass_id', 'schema', 'created_utc', 'time_base', 'streams', 'calibration', 'devices',
                             'scene', 'software', 'capture_diagnostics')

SCHEMA = 'portal_sim.run/1'


def scan_name(t_start: float) -> str:
    return f'{t_start:010.6f}.npy'


class Run:
    """Observation view of one pass. Truth files are deliberately not reachable from here."""

    def __init__(self, path: Path):
        self.dir = Path(path)
        full = json.loads((self.dir / 'manifest.json').read_text(encoding='utf-8'))
        self.manifest = {k: full[k] for k in OBSERVATION_MANIFEST_KEYS if k in full}
        self.pass_id = self.manifest['pass_id']

    @property
    def lidar_streams(self) -> list[str]:
        return sorted(k for k, v in self.manifest.get('streams', {}).items() if v.get('kind') == 'lidar')

    def scans(self, stream: str) -> list[dict]:
        return json.loads((self.dir / stream / 'scans.json').read_text(encoding='utf-8'))

    def load_scan(self, stream: str, entry: dict) -> np.ndarray:
        return np.load(self.dir / stream / entry['file'])

    @property
    def rgb_streams(self) -> list[str]:
        return sorted(k for k, v in self.manifest.get('streams', {}).items() if v.get('kind') == 'rgb')

    @property
    def thermal_streams(self) -> list[str]:
        return sorted(k for k, v in self.manifest.get('streams', {}).items() if v.get('kind') == 'thermal')

    def _rgb_path(self, stream: str, name: str) -> Path:
        if stream not in self.rgb_streams and stream not in self.thermal_streams:
            raise ValueError(f'{stream}: not a recorded RGB or thermal observation stream')
        directory = self.manifest['streams'][stream]['directory']
        if any(Path(v).name != v or v in ('.', '..') for v in (directory, name)):
            raise ValueError('RGB observation paths must be single relative components')
        return self.dir / directory / name

    def frames(self, stream: str) -> list[dict]:
        return json.loads(self._rgb_path(stream, 'frames.json').read_text(encoding='utf-8'))

    def _require_rgb(self, stream: str) -> None:
        if stream not in self.rgb_streams:
            raise ValueError(f'{stream}: not a recorded RGB observation stream')

    def load_rgb(self, stream: str, entry: dict) -> np.ndarray:
        from PIL import Image
        self._require_rgb(stream)
        with Image.open(self._rgb_path(stream, entry['file'])) as image:
            return np.asarray(image.convert('RGB')).copy()

    def load_thermal_c(self, stream: str, entry: dict) -> np.ndarray:
        """Recorded thermal frame in deg C (float64; raw 0 = no data -> NaN), M3 contract (png16_kelvin)."""
        from portal_core.sensors.thermal import ENCODING, decode_png16, raw_to_celsius
        if stream not in self.thermal_streams:
            raise ValueError(f'{stream}: not a recorded thermal observation stream')
        info = self.manifest['streams'][stream]
        if info.get('encoding') != ENCODING:
            raise ValueError(f'{stream}: unsupported thermal encoding {info.get("encoding")!r}')
        raw = decode_png16(self._rgb_path(stream, entry['file']).read_bytes())
        t = raw_to_celsius(raw, float(info['kelvin_per_lsb']))
        t[raw == 0] = np.nan
        return t

    def frame_jpeg(self, stream: str, entry: dict) -> bytes:
        """Display encoding only, using the recorded profile, never current sensor configuration."""
        self._require_rgb(stream)
        import io
        from PIL import Image
        buffer = io.BytesIO()
        Image.fromarray(self.load_rgb(stream, entry)).save(
            buffer, 'JPEG', quality=self.manifest['devices'][stream]['profile']['jpeg_quality'])
        return buffer.getvalue()

    def iter_scans(self, rate: float | None = None):
        """All LiDAR scans in acquisition order (by t_end), same dict layout as portal_core.live.LiveSource.

        rate: None = as fast as possible; 1.0 = pace by simulation time (scan delivered at its t_end); 2.0 = twice that.
        """
        import time
        items = sorted((e['t_end'], s, e) for s in self.lidar_streams for e in self.scans(s))
        wall0, t0 = time.time(), items[0][0] if items else 0.0
        for t_end, stream, entry in items:
            if rate:
                delay = wall0 + (t_end - t0) / rate - time.time()
                if delay > 0:
                    time.sleep(delay)
            now = time.time()
            yield dict(stream=stream, entry=entry, points=self.load_scan(stream, entry), received_wall=now,
                       published_wall=now if not rate else wall0 + (t_end - t0) / rate)

    def sensor_to_portal(self, stream: str) -> np.ndarray:
        """4x4, column-vector convention: p_portal = T @ [p_sensor, 1]."""
        return np.asarray(self.manifest['calibration'][stream]['sensor_to_portal'], float)
