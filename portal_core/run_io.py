"""Read and write runs/<pass_id>/. Observation readers expose an allowlisted manifest and no truth access."""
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
