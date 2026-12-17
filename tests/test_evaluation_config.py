"""Typed evaluation settings and their effect on the recorded static-jitter metric."""
from __future__ import annotations

import re
import shutil
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

import numpy as np

from evaluation.m1_lidar import _recording_source, static_jitter
from portal_core import LIDAR_DTYPE, Run
from portal_core.config import ConfigError, ROOT, load_config
from portal_core.sensors.lidar import resolve_lidar_devices


class EvaluationConfigTests(unittest.TestCase):
    def test_mistyped_yaml_key_reports_its_full_path(self):
        evaluation_path = load_config(environ={}).files['evaluation'].relative_to(ROOT)
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            shutil.copytree(ROOT / 'config', root / 'config')
            path = root / evaluation_path
            text = path.read_text(encoding='utf-8').replace('threshold_m:', 'threshhold_m:')
            path.write_text(text, encoding='utf-8')
            with self.assertRaisesRegex(ConfigError, r'^evaluation\.static_jitter\.threshhold_m: unknown key$') as error:
                load_config(root, environ={})
            self.assertIn(f'Base configuration: {path}', error.exception.__notes__)

    def test_rejects_invalid_windows_thresholds_and_bins(self):
        for settings, path in (
            ({'static_jitter': {'pair_start_indices': [3, 2]}}, 'static_jitter.pair_start_indices'),
            ({'static_jitter': {'threshold_m': -1}}, 'static_jitter.threshold_m'),
            ({'cart_height_bins_m': [[-0.02, 0.1], [0.09, 0.2]]}, 'cart_height_bins_m'),
            ({'near_field': {'range_edges_m': [0.5, 0.3]}}, 'near_field.range_edges_m'),
            ({'motion_margin_s': -1}, 'motion_margin_s'),
        ):
            with self.subTest(path=path), self.assertRaisesRegex(ConfigError, '^' + re.escape(f'evaluation.{path}:')):
                load_config(environ={}, overrides={'evaluation': settings})

    def test_jitter_uses_configured_pair_indices_and_recorded_columns(self):
        cfg = load_config(environ={}, overrides={'evaluation': {'static_jitter': {
            'pair_start_indices': [1, 2], 'threshold_m': 0.45,
        }}})
        stream = 'lidar_left'
        run = Mock(spec=Run)
        run.lidar_streams = [stream]
        run.scans.return_value = [{'index': i} for i in range(3)]
        scans = []
        for azimuth, distance in ((5, 1.9), (5, 1.0), (15, 1.4)):
            points = np.zeros(1, dtype=LIDAR_DTYPE)
            angle = np.radians(azimuth)
            points['x'], points['y'] = distance * np.cos(angle), distance * np.sin(angle)
            scans.append(points)
        run.load_scan.side_effect = lambda _, entry: scans[entry['index']]
        manifest = {'devices': {stream: {'kind': 'lidar', 'hardware': {'horizontal_resolution': 4}}}}
        devices = resolve_lidar_devices(manifest, cfg.as_dict()['sensors']['lidar'])
        metrics = static_jitter(run, devices, cfg.evaluation.static_jitter)
        self.assertEqual(metrics[stream], dict(columns=4, cells=1, abs_dr_median_mm=400.0,
                                               abs_dr_p90_mm=400.0, share_over_threshold=0.0))


class EvaluationReportTests(unittest.TestCase):
    def test_recording_source_uses_manifest_version_and_generator(self):
        manifest = {'software': {'isaac_sim': ['6.2.0', 'rc.14'], 'generator': 'sim/capture.py'}}
        self.assertEqual(_recording_source(manifest), 'Simulation (Isaac Sim 6.2.0, sim/capture.py)')

    def test_recording_source_is_unknown_without_a_simulation_version(self):
        for manifest in ({}, {'software': {'generator': 'recorder.py'}}):
            with self.subTest(manifest=manifest):
                self.assertEqual(_recording_source(manifest), 'Unknown acquisition source')
