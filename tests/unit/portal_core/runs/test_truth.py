"""portal_core/runs/truth.py: hit classes of recorded LiDAR returns, for evaluation and diagnostics only."""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import numpy as np

from portal_core import RunWriter
from portal_core.config import load_config
from portal_core.runs.truth import (HitClasses, hit_prim_table, hits_name, load_hits, recorded_scene_paths,
                                    recorded_sensor_ids, sensor_ids_from_instances)


GS_LABEL = '<unmapped: 3DGS or non-prim>'


REFERENCE_VIEWER_CLASSES = [('3DGS / non-prim', (150, 150, 150)), ('cart', (230, 60, 50)), ('rail proxy', (60, 120, 255)),
                            ('portal proxy', (40, 200, 120)), ('sensor housing', (240, 190, 40)), ('other prim', (200, 80, 220))]


REFERENCE_M1_CLASSES = (('cart', '/World/Cart'), ('room proxy (3DGS re-cast)', '/World/LidarProxy'), ('rails', '/World/Rails'),
                        ('portal frame', '/World/Portal/frame'), ('sensor housings', '/World/Portal/sensors'))


def reference_class_of(path: str) -> str:            # evaluation/m1_lidar.py
    if path.startswith('<'):
        return '3DGS (not replaced)'
    for name, prefix in REFERENCE_M1_CLASSES:
        if path.startswith(prefix):
            return name
    return 'other'


def reference_hit_class(path: str) -> int:           # tools/pointcloud_view.py
    if path.startswith('<'):
        return 0
    for k, prefix in ((1, '/World/Cart'), (2, '/World/Rails'), (3, '/World/Portal/frame'), (4, '/World/Portal/sensors')):
        if path.startswith(prefix):
            return k
    return 5


class HitClassification(unittest.TestCase):
    PATHS = ['<unmapped: 3DGS or non-prim>', '<GS>', '/World/Cart', '/World/Cart/test/wheel', '/World/CartX/a',
             '/World/LidarProxy/room [raycast]', '/World/Cart/test/frame [raycast]', '/World/Rails/rail_left',
             '/World/Rails/rail_right [raycast]', '/World/Portal/frame/post_left', '/World/Portal/sensors/lidar_left/body',
             '/World/Portal/sensors/rgb_top/body', '/World/Portal/other', '/World/Environment/room', '', 'Cart']

    def setUp(self):
        config = load_config(environ={})
        self.ids = sensor_ids_from_instances(config.as_dict()['sensors']['instances'])
        self.classes = HitClasses(config.hit_classes, config.as_dict()['scene']['paths'], sensor_ids=self.ids)

    def test_hit_classes_reproduce_both_pre_p3_tables(self):
        # A9 splits the LiDAR housings out of 'sensor housings'; pre-A9 recordings never contain LiDAR body hits.
        lidar_housing = ('/World/Portal/sensors/lidar_left/', '/World/Portal/sensors/lidar_right/')
        self.assertEqual([self.classes.label(p) for p in self.PATHS],
                         ['LiDAR housings (placeholder boxes)' if p.startswith(lidar_housing) else reference_class_of(p)
                          for p in self.PATHS])
        # Placeholder housing box vs the OS0 asset model mesh.
        for label, want in (('/World/Portal/sensors/lidar_right/body [raycast]', 'LiDAR housings (placeholder boxes)'),
                            ('/World/Portal/sensors/lidar_right/body', 'LiDAR housings (placeholder boxes)'),
                            ('/World/Portal/sensors/lidar_right/os0/os0_mesh [raycast]', 'LiDAR OS0 model meshes'),
                            ('/World/Portal/sensors/lidar_right/bodyX', 'LiDAR OS0 model meshes'),
                            ('/World/Portal/sensors/thermal_right/body', 'sensor housings')):
            self.assertEqual(self.classes.label(label), want, label)
        self.assertEqual(self.classes.viewer_indices(self.PATHS).tolist(), [reference_hit_class(p) for p in self.PATHS])
        self.assertEqual(self.classes.palette, REFERENCE_VIEWER_CLASSES)
        self.assertEqual(self.classes.viewer_index_of_scene_path('cart'), 1)
        self.assertEqual(self.classes.class_label_of_scene_path('cart'), 'cart')

    def test_prefixes_follow_scene_paths(self):
        config = load_config(environ={}, overrides={'scene': {'paths': {'cart': '/World/Wagon', 'cart_component': '/World/Wagon/test'}}})
        classes = HitClasses(config.hit_classes, config.as_dict()['scene']['paths'], sensor_ids=self.ids)
        self.assertEqual(classes.label('/World/Wagon/test/body'), 'cart')
        self.assertEqual(classes.label('/World/Cart/test/body'), 'other')

    def write_run(self, root: Path, manifest_extra: dict, hit: str) -> Path:
        writer = RunWriter(root)
        writer.write_hit_prims({'0': hit})
        writer.finish(dict(streams={}, **manifest_extra))
        return writer.dir

    def test_recordings_are_classified_with_their_own_path_convention(self):
        """Renaming the cart in the working tree must not reclassify old recordings."""
        renamed = load_config(environ={}, overrides={'scene': {'paths': {'cart': '/World/Wagon', 'cart_component': '/World/Wagon/test'}}})
        recorded = dict(load_config(environ={}).as_dict()['scene']['paths'])
        with tempfile.TemporaryDirectory() as tmp:
            legacy = self.write_run(Path(tmp), {}, '/World/Cart/test/body')                      # pre-P2 manifest
            current = self.write_run(Path(tmp), {'resolved_config': {'scene': {'paths': recorded}}}, '/World/Cart/test/body')
            wagon = self.write_run(Path(tmp), {'resolved_config': renamed.as_dict()}, '/World/Wagon/test/body')
            no_paths = self.write_run(Path(tmp), {'resolved_config': {'portal': {}}}, '/World/Cart/test/body')
            for run_dir in (legacy, current, wagon, no_paths):
                classes = HitClasses.for_run(renamed.hit_classes, run_dir)
                self.assertEqual(classes.labels(hit_prim_table(run_dir)).tolist(), ['cart'], classes.source)
            self.assertIn('legacy', recorded_scene_paths(legacy, renamed.hit_classes.legacy_scene_paths)[1])
            self.assertIn('manifest', recorded_scene_paths(wagon, renamed.hit_classes.legacy_scene_paths)[1])
            # The working tree's convention would have lost the cart in the legacy recording.
            self.assertEqual(HitClasses(renamed.hit_classes, renamed.as_dict()['scene']['paths'], sensor_ids=self.ids)
                             .label('/World/Cart/test/body'), 'other')
            with self.assertRaisesRegex(KeyError, r"\['cart'\] not defined by"):
                HitClasses(renamed.hit_classes, {k: v for k, v in recorded.items() if k != 'cart'}, sensor_ids=self.ids)

    def test_lidar_housing_class_uses_the_recorded_lidar_ids(self):
        config = load_config(environ={})
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            writer.write_hit_prims({'0': '/World/Portal/sensors/lidar_b/body [raycast]', '1': '/World/Portal/sensors/lidar_left/body',
                                    '2': '/World/Portal/sensors/lidar_b2/body', '3': '/World/Portal/sensors/thermal_left/body'})
            writer.finish(dict(streams={'lidar_a': dict(kind='lidar'), 'lidar_b': dict(kind='lidar')},
                               calibration={'lidar_a': dict(frame_id='portal/lidar_a'), 'lidar_b': dict(frame_id='portal/lidar_b')}))
            self.assertEqual(recorded_sensor_ids(writer.dir), {'lidar': ['lidar_a', 'lidar_b']})
            classes = HitClasses.for_run(config.hit_classes, writer.dir)
            self.assertEqual(classes.labels(hit_prim_table(writer.dir)).tolist(),
                             ['LiDAR housings (placeholder boxes)', 'sensor housings', 'sensor housings', 'sensor housings'])
            self.assertEqual(classes.viewer_indices(hit_prim_table(writer.dir)).tolist(), [4, 4, 4, 4])
        with self.assertRaisesRegex(KeyError, 'need sensor instance ids'):
            HitClasses(config.hit_classes, config.as_dict()['scene']['paths'])

    def test_recordings_without_frame_ids_use_generic_classes(self):
        """Older manifests without calibration frame_id evaluate without errors."""
        config = load_config(environ={})
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            writer.write_hit_prims({'0': '/World/Portal/sensors/lidar_right/body', '1': '/World/Cart/test/x'})
            writer.finish(dict(streams={'lidar_left': dict(kind='lidar')}, calibration={'lidar_left': dict(sensor_to_portal=np.eye(4).tolist())}))
            self.assertEqual(recorded_sensor_ids(writer.dir), {})
            classes = HitClasses.for_run(config.hit_classes, writer.dir)
            self.assertEqual(classes.labels(hit_prim_table(writer.dir)).tolist(), ['sensor housings', 'cart'])
            bare = RunWriter(Path(tmp))
            bare.write_hit_prims({'0': '/World/Cart/test/x'})
            bare.finish(dict())                                   # neither streams nor calibration
            self.assertEqual(HitClasses.for_run(config.hit_classes, bare.dir).label('/World/Cart/test/x'), 'cart')

    def test_hits_file_name_is_shared_by_writer_and_readers(self):
        for t in (0.0, 1.0, 1.1, 7.6000000001, 123.4567894):
            self.assertEqual(hits_name('lidar_left', t), f'lidar_left_hits_{t:010.6f}.npy')
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            idx = np.array([0, 2, 1], np.uint16)
            writer.write_lidar_hits('lidar_right', 1.3, idx)
            writer.write_hit_prims({'0': GS_LABEL, '1': '/World/Rails/rail_left', '2': '/World/Cart/test'})
            writer.write_cart_trajectory('t,cart_x\n')
            np.testing.assert_array_equal(load_hits(writer.dir, 'lidar_right', 1.3), idx)
            self.assertTrue((writer.dir / 'truth' / 'lidar_right_hits_001.300000.npy').is_file())
            self.assertEqual(hit_prim_table(writer.dir), [GS_LABEL, '/World/Rails/rail_left', '/World/Cart/test'])
            self.assertEqual(writer.truth_files(), ['cart_trajectory.csv', 'lidar_hit_prims.json',
                                                    'lidar_right_hits_001.300000.npy'])
