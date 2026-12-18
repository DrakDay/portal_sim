"""A synthetic recorded pass through tools/run_fusion.py and evaluation/m1_lidar.py."""
from __future__ import annotations

import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from evaluation import m1_lidar
from portal_core import LIDAR_DTYPE, RunWriter
from portal_core.config import load_config
from tools import pointcloud_view, run_fusion


class OfflineReplay(unittest.TestCase):
    """tools/run_fusion.py on a recorded pass writes results next to, never into, the recording."""

    def test_replay_entrypoint_writes_results_and_cache_outside_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            read_root, out = root / 'recorded', root / 'derived'
            stream = 'lidar_left'
            pts = np.zeros(2, LIDAR_DTYPE)
            pts['x'], pts['z'], pts['ring'], pts['t'] = [0.2, 0.8], 0.1, [0, 4], [1.0, 1.05]
            device = dict(kind='lidar', native_channels=128,
                          emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 128).tolist(),
                          hardware=dict(channels=32, min_range_m=0.3, rotation_hz=20, horizontal_resolution=512))
            # Recording ids are timestamps since 2026-12-18, so the fixture records what the writer
            # issued rather than assuming pass_0001 / pass_0002.
            pass_ids = []
            for _ in range(2):
                writer = RunWriter(read_root)
                pass_ids.append(writer.pass_id)
                for i in range(12):
                    t0 = 1 + i * 0.05
                    scan = pts.copy()
                    scan['t'] += t0 - 1
                    writer.write_lidar_scan(stream, scan, t0, t0 + 0.05, {})
                    writer.write_lidar_hits(stream, t0, np.zeros(len(pts), np.uint16))
                writer.write_hit_prims({'0': '/World/Cart/test'})
                writer.finish(dict(
                    streams={stream: dict(kind='lidar')}, devices={stream: dict(device, rings_without_returns=[])},
                    capture_diagnostics=dict(wall_time_s=1, sim_time_s=1, realtime_factor=1, **{
                        stream: dict(scans_dropped_warmup_or_boundary=0, times_monotonic=True, empty_outputs=0)},
                        lidar_bodies=dict(mode='only_self', body_returns={'left': 3}, occluders={}, note='placeholder boxes')),
                    # The hit classes resolve against the convention a run records, so the fixture has to
                    # state one (pre-P2 manifests are refused since 2026-12-18, see portal_core/runs/truth.py).
                    resolved_config={'scene': {'paths': load_config(environ={}).as_dict()['scene']['paths']}},
                    calibration={stream: dict(sensor_to_portal=np.eye(4).tolist())}))
            background_id, cart_id = pass_ids
            inputs = {p: p.read_bytes() for p in read_root.rglob('*') if p.is_file()}
            for override, count in ((False, 1), (True, 2)):
                args = ['run_fusion.py', '--replay', f'runs/{cart_id}', '--background', background_id,
                        '--rate', '0', '--quiet', '--output-root', str(out)]
                if override:
                    args.append('--use-current-lidar-config')
                with (patch.dict('os.environ', {'PORTAL_SIM_RUNS_ROOT': str(read_root)}, clear=True),
                      patch.object(sys, 'argv', args), contextlib.redirect_stdout(io.StringIO())):
                    run_fusion.main()
                result = json.loads((out / cart_id / 'fusion_online_replay_x0' / 'results.json').read_text(encoding='utf-8'))
                self.assertEqual(result['scans'][0]['profile_points'], count)
                self.assertEqual(result['summary']['lidar_config_override'], override)
                config_used = result['resolved_config']
                self.assertEqual(config_used.keys(), {'fusion', 'portal'})
                self.assertEqual(config_used['portal'].keys(), {'cart', 'envelope'})
                # length_x joined the subset on 2026-12-18: object segmentation identifies the cart by
                # its measured envelope, so fusion needs three dimensions rather than two.
                self.assertEqual(config_used['portal']['cart'].keys(), {'width_y', 'height', 'length_x'})
                self.assertEqual(result['summary']['lidar_devices'][stream]['sources']['channels'],
                                 'config_override' if override else 'manifest.hardware')
            env = {'PORTAL_SIM_RUNS_ROOT': str(read_root), 'PORTAL_SIM_OUTPUT_ROOT': str(out)}
            with patch.dict('os.environ', env, clear=True), contextlib.redirect_stdout(io.StringIO()):
                with patch.object(sys, 'argv', ['m1_lidar.py', '--cart', cart_id, '--empty', background_id]):
                    m1_lidar.main()
                with patch.object(sys, 'argv', ['pointcloud_view.py', f'runs/{cart_id}', '--use-current-lidar-config']):
                    pointcloud_view.main()
            report = json.loads((out / cart_id / 'evaluation_m1/report.json').read_text(encoding='utf-8'))
            self.assertEqual(report['rings_and_classes'][stream]['profile_rings'], 32)
            self.assertEqual(report['capture']['body_visibility']['body_returns'], {'left': 3})
            markdown = (out / cart_id / 'evaluation_m1/report.md').read_text(encoding='utf-8')
            self.assertIn('LiDAR bodies: only_self', markdown)
            self.assertIn('placeholder boxes', markdown)
            self.assertIn('OS0 model', markdown)
            html = (out / cart_id / 'viewer_hw/pointcloud.html').read_text(encoding='utf-8')
            self.assertIn('"lidar_config_override": true', html)
            self.assertIn('"channels": "config_override"', html)
            self.assertEqual({p: p.read_bytes() for p in read_root.rglob('*') if p.is_file()}, inputs)
            self.assertEqual(len(list((out / background_id).glob('background_*.npz'))), 2)
            # A new recording must not collide with either of the two already there.
            fresh = RunWriter(out, reserved_root=read_root).pass_id
            self.assertNotIn(fresh, pass_ids)
            self.assertRegex(fresh, r'^pass_\d{8}_\d{6}(_\d+)?$')
