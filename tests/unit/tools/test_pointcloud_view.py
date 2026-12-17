"""tools/pointcloud_view.py: merged scans keep their source, ring and hit class."""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import numpy as np

from portal_core import LIDAR_DTYPE, Run, RunWriter
from portal_core.config import load_config
from portal_core.runs.truth import HitClasses, sensor_ids_from_instances
from portal_core.sensors.lidar import resolve_lidar_devices
from tools.pointcloud_view import load_frames


class ScanMergeTests(unittest.TestCase):
    def test_viewer_preserves_source_ring_and_hit_alignment_across_scans(self):
        streams = ('lidar_left', 'lidar_right')
        points = np.zeros(2, dtype=LIDAR_DTYPE)
        points['x'], points['ring'], points['t'] = [0.25, 0.5], [0, 1], [1.0, 1.05]
        device = dict(kind='lidar', native_channels=2, emitter_elevation_deg_attr=[10.0, -10.0],
                      hardware=dict(channels=1))
        with tempfile.TemporaryDirectory() as temp:
            writer = RunWriter(Path(temp))
            calibration = {}
            for i, stream in enumerate(streams):
                transform = np.eye(4)
                transform[1, 3] = i
                calibration[stream] = dict(sensor_to_portal=transform.tolist())
                writer.write_lidar_scan(stream, points, 1.0, 1.1, {})
                writer.write_lidar_hits(stream, 1.0, np.array([i, 1 - i], dtype=np.uint16))
            writer.write_hit_prims({'0': '<GS>', '1': '/World/Cart/test'})
            writer.finish(dict(streams={s: dict(kind='lidar') for s in streams},
                               devices=dict.fromkeys(streams, device), calibration=calibration))
            run = Run(Path(temp) / writer.pass_id)
            config = load_config(environ={})
            cfg = config.as_dict()
            devices = resolve_lidar_devices(run.manifest, cfg['sensors']['lidar'])
            crop = dict(min=[-2, -2, -2], max=[2, 2, 2])
            classes = HitClasses(config.hit_classes, cfg['scene']['paths'], sensor_ids=sensor_ids_from_instances(cfg['sensors']['instances']))
            names, (frame,) = load_frames(run, False, crop, 0, 1, devices=devices, hit_classes=classes)
        self.assertEqual(names, list(streams))
        np.testing.assert_array_equal(frame['xyz'], [[250, 0, 0], [250, 1000, 0]])
        np.testing.assert_array_equal(frame['src'], [0, 1])
        np.testing.assert_array_equal(frame['ring'], [0, 0])
        np.testing.assert_array_equal(frame['cls'], [0, 1])
        self.assertEqual(frame['counts'], dict.fromkeys(streams, 1))
