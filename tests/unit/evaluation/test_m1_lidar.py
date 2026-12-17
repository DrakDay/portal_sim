"""evaluation/m1_lidar.py: report sections and the static-jitter metric."""
from __future__ import annotations

import unittest
from unittest.mock import Mock

import numpy as np

from evaluation.m1_lidar import _recording_source, static_jitter
from portal_core import LIDAR_DTYPE, Run
from portal_core.config import load_config
from portal_core.sensors.lidar import resolve_lidar_devices


class EvaluationReportTests(unittest.TestCase):
    def test_recording_source_uses_manifest_version_and_generator(self):
        manifest = {'software': {'isaac_sim': ['6.2.0', 'rc.14'], 'generator': 'sim/capture.py'}}
        self.assertEqual(_recording_source(manifest), 'Simulation (Isaac Sim 6.2.0, sim/capture.py)')

    def test_recording_source_is_unknown_without_a_simulation_version(self):
        for manifest in ({}, {'software': {'generator': 'recorder.py'}}):
            with self.subTest(manifest=manifest):
                self.assertEqual(_recording_source(manifest), 'Unknown acquisition source')


class StaticJitter(unittest.TestCase):
    """The static-jitter metric uses the configured ring pairs and recorded columns."""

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


class BodyVisibilityWording(unittest.TestCase):
    """The report states which LiDAR bodies a LiDAR could see."""

    def test_m1_body_visibility_wording_follows_mode(self):
        from evaluation.m1_lidar import body_visibility_line
        own = body_visibility_line(dict(mode='only_self', body_returns={'left': 3}))
        self.assertIn('never its own', own); self.assertIn('placeholder boxes', own); self.assertIn('OS0 model', own)
        legacy = body_visibility_line(dict(mode='all_lidar_bodies', body_returns={}))
        self.assertIn('no LiDAR housing or OS0 model is visible', legacy)
        self.assertNotIn('sees the other', legacy)
