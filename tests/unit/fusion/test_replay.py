"""fusion/replay.py: running online fusion over a recorded pass in this process.

evaluation/thermal_accuracy.py spawned `tools/run_fusion.py` as a subprocess until 2026-12-20. These tests
exist because that call could not be tested at all: a failure arrived as a CalledProcessError with the real
traceback buried in captured stderr, and no test could assert what the replay produced.
"""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from fusion.replay import replay_pass
from portal_core import LIDAR_DTYPE, Run, RunWriter
from portal_core.config import load_config


def moving_cart_run(tmp: str, periods: int = 8) -> Run:
    """A pass in which a small point body moves along +X past two LiDARs at the portal origin."""
    rng = np.random.default_rng(3)
    body = np.column_stack([rng.uniform(-0.35, 0.35, 400), rng.uniform(-0.45, 0.45, 400),
                            rng.uniform(0.05, 0.26, 400)])
    w = RunWriter(Path(tmp))
    for k in range(periods):
        t0 = 1.0 + 0.1 * k
        for stream in ('lidar_left', 'lidar_right'):
            pts = np.zeros(len(body), LIDAR_DTYPE)
            pts['x'] = body[:, 0] + 0.25 * (t0 - 1.0)
            pts['y'], pts['z'] = body[:, 1], body[:, 2]
            pts['t'] = t0 + 0.05
            pts['ring'] = np.arange(len(body), dtype=np.uint16) % 64
            pts['intensity'] = 0.4
            w.write_lidar_scan(stream, pts, t0, t0 + 0.1, {})
    elev = list(np.linspace(-44.5, 44.5, 64))
    w.finish(dict(
        streams={s: dict(kind='lidar') for s in ('lidar_left', 'lidar_right')},
        devices={s: dict(kind='lidar', scan_period_ns=100_000_000, emitter_elevation_deg_attr=elev,
                         hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10.0))
                 for s in ('lidar_left', 'lidar_right')},
        calibration={s: dict(frame_id=f'portal/{s}', sensor_to_portal=np.eye(4).tolist())
                     for s in ('lidar_left', 'lidar_right')}))
    return Run(w.dir)


class ReplayPass(unittest.TestCase):
    def replay(self, tmp: str):
        run = moving_cart_run(tmp)
        out_root = Path(tmp) / 'out'
        app = load_config(environ={}, overrides={'runtime': {'output_root': str(out_root)},
                                                 'fusion': {'compute': {'backend': 'numpy'}}})
        return run, replay_pass(run, app_cfg=app, background=None, rate=None)

    def test_it_writes_the_files_the_evaluation_reads(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, out = self.replay(tmp)
            self.assertTrue((out / 'results.json').is_file())
            self.assertTrue((out / 'cart_cloud.npy').is_file())
            results = json.loads((out / 'results.json').read_text(encoding='utf-8'))
            self.assertEqual(results['summary']['pass_id'], run.manifest['pass_id'])
            self.assertIn('resolved_config', results)
            self.assertEqual(len(results['scans']), 16)

    def test_the_output_directory_keeps_the_name_the_subprocess_produced(self):
        """evaluation/thermal_accuracy.py globs for this exact name; after a rename it would replay every pass again."""
        with tempfile.TemporaryDirectory() as tmp:
            _run, out = self.replay(tmp)
            self.assertEqual(out.name, 'fusion_online_replay_x0')

    def test_the_summary_reports_the_budget_and_the_timings(self):
        with tempfile.TemporaryDirectory() as tmp:
            _run, out = self.replay(tmp)
            summary = json.loads((out / 'results.json').read_text(encoding='utf-8'))['summary']
            for key in ('mode', 'scans', 'wall_s', 'proc_ms_p50', 'proc_ms_p95', 'per_period_ms_p95',
                        'budget_ms', 'periods_over_budget', 'latency_ms_p50', 'accumulated_points',
                        'lidar_devices', 'compute'):
                self.assertIn(key, summary)
            self.assertEqual(summary['mode'], 'replay_x0')
            # Both LiDARs' scans of one period are charged to that period, so there are half as many.
            self.assertGreater(summary['per_period_ms_p95'], 0.0)

    def test_it_writes_only_under_the_configured_output_root(self):
        with tempfile.TemporaryDirectory() as tmp:
            _run, out = self.replay(tmp)
            self.assertTrue(out.is_relative_to(Path(tmp) / 'out'),
                            f'{out} escaped the configured output root')

    def test_a_failure_surfaces_as_an_exception_not_a_captured_return_code(self):
        """The reason the subprocess went away: a broken pass must raise here, with its own traceback."""
        with tempfile.TemporaryDirectory() as tmp:
            run = moving_cart_run(tmp)
            app = load_config(environ={}, overrides={'runtime': {'output_root': str(Path(tmp) / 'out')}})
            broken = Run(run.dir)
            broken.manifest['devices'] = {}            # no device parameters: fusion cannot resolve the LiDARs
            with self.assertRaises(Exception):
                replay_pass(broken, app_cfg=app, background=None, rate=None)


if __name__ == '__main__':
    unittest.main()
