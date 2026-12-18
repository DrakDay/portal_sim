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


class HitClassification(unittest.TestCase):
    # Since the unified-mesh migration (2026-12-18) the room, the rails and the portal frame are all meshes of
    # one subtree; the rails and the portal members are told apart by mesh name, not by a prefix of their own.
    ROOM = '/World/RoomUnified/room'
    PATHS = ['<unmapped: 3DGS or non-prim>', '<GS>', '/World/Cart', '/World/Cart/test/wheel', '/World/CartX/a',
             f'{ROOM}/projectroom_detailed_lidar/Mesh [raycast]', '/World/Cart/test/frame [raycast]',
             f'{ROOM}/Cube_016/Mesh', f'{ROOM}/Cube_017/Mesh [raycast]', f'{ROOM}/Cube_021/Mesh',
             '/World/Portal/sensors/lidar_left/body', '/World/Portal/sensors/rgb_top/body', '/World/Portal/other',
             '/World/Environment/room', '', 'Cart']

    # '/World/CartX/a' reads as cart: the scene-path classes match on a plain string prefix, which predates
    # this migration and is harmless, since no sibling of /World/Cart shares its name as a prefix.
    EXPECTED_LABELS = ['3DGS (not replaced)', '3DGS (not replaced)', 'cart', 'cart', 'cart',
                       'room (unified mesh)', 'cart',
                       'rails', 'rails', 'portal frame',
                       'LiDAR housings (placeholder boxes)', 'sensor housings', 'other',
                       'other', 'other', 'other']

    def setUp(self):
        config = load_config(environ={})
        self.ids = sensor_ids_from_instances(config.as_dict()['sensors']['instances'])
        self.classes = HitClasses(config.hit_classes, config.as_dict()['scene']['paths'], sensor_ids=self.ids)

    def test_hit_classes_label_every_kind_of_hit(self):
        self.assertEqual([self.classes.label(p) for p in self.PATHS], self.EXPECTED_LABELS)
        # Placeholder housing box vs the OS0 asset model mesh.
        for label, want in (('/World/Portal/sensors/lidar_right/body [raycast]', 'LiDAR housings (placeholder boxes)'),
                            ('/World/Portal/sensors/lidar_right/body', 'LiDAR housings (placeholder boxes)'),
                            ('/World/Portal/sensors/lidar_right/os0/os0_mesh [raycast]', 'LiDAR OS0 model meshes'),
                            ('/World/Portal/sensors/lidar_right/bodyX', 'LiDAR OS0 model meshes'),
                            ('/World/Portal/sensors/thermal_right/body', 'sensor housings')):
            self.assertEqual(self.classes.label(label), want, label)
        self.assertEqual(self.classes.palette, REFERENCE_VIEWER_CLASSES)
        self.assertEqual(self.classes.viewer_index_of_scene_path('cart'), 1)
        self.assertEqual(self.classes.class_label_of_scene_path('cart'), 'cart')
        # The catch-all class of the room subtree, not one of the named groups inside it.
        self.assertEqual(self.classes.class_label_of_scene_path('room_unified'), 'room (unified mesh)')

    def test_group_names_match_whole_path_components_only(self):
        """Cube_01 must not claim Cube_016's hits, and a mesh named elsewhere must not be mistaken for a group."""
        self.assertEqual(self.classes.label(f'{self.ROOM}/Cube_01/Mesh'), 'room (unified mesh)')
        self.assertEqual(self.classes.label(f'{self.ROOM}/Cube_0167/Mesh'), 'room (unified mesh)')
        self.assertEqual(self.classes.label('/World/Cart/test/Cube_016'), 'cart')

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
            current = self.write_run(Path(tmp), {'resolved_config': {'scene': {'paths': recorded}}}, '/World/Cart/test/body')
            wagon = self.write_run(Path(tmp), {'resolved_config': renamed.as_dict()}, '/World/Wagon/test/body')
            for run_dir in (current, wagon):
                classes = HitClasses.for_run(renamed.hit_classes, run_dir)
                self.assertEqual(classes.labels(hit_prim_table(run_dir)).tolist(), ['cart'], classes.source)
            self.assertIn('manifest', recorded_scene_paths(wagon)[1])
            # The working tree's convention would have lost the cart in a recording made before the rename.
            self.assertEqual(HitClasses(renamed.hit_classes, renamed.as_dict()['scene']['paths'], sensor_ids=self.ids)
                             .label('/World/Cart/test/body'), 'other')
            with self.assertRaisesRegex(KeyError, r"'cart'.* not defined by"):
                HitClasses(renamed.hit_classes, {k: v for k, v in recorded.items() if k != 'cart'}, sensor_ids=self.ids)

    def test_recordings_without_a_recorded_convention_are_refused(self):
        """Pre-P2 manifests state no scene.paths.

        hit_classes.legacy_scene_paths used to supply them and was removed on 2026-12-18 with the
        unified-mesh migration, so these runs now fail loudly instead of being classified from a guess.
        """
        config = load_config(environ={})
        with tempfile.TemporaryDirectory() as tmp:
            for extra in ({}, {'resolved_config': {'portal': {}}}):
                run_dir = self.write_run(Path(tmp), extra, '/World/Cart/test/body')
                paths, source = recorded_scene_paths(run_dir)
                self.assertEqual(paths, {})
                self.assertIn('pre-P2', source)
                with self.assertRaisesRegex(KeyError, 'not defined by'):
                    HitClasses.for_run(config.hit_classes, run_dir)

    def test_lidar_housing_class_uses_the_recorded_lidar_ids(self):
        config = load_config(environ={})
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            writer.write_hit_prims({'0': '/World/Portal/sensors/lidar_b/body [raycast]', '1': '/World/Portal/sensors/lidar_left/body',
                                    '2': '/World/Portal/sensors/lidar_b2/body', '3': '/World/Portal/sensors/thermal_left/body'})
            writer.finish(dict(streams={'lidar_a': dict(kind='lidar'), 'lidar_b': dict(kind='lidar')},
                               resolved_config={'scene': {'paths': config.as_dict()['scene']['paths']}},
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
            writer.finish(dict(streams={'lidar_left': dict(kind='lidar')},
                               resolved_config={'scene': {'paths': config.as_dict()['scene']['paths']}},
                               calibration={'lidar_left': dict(sensor_to_portal=np.eye(4).tolist())}))
            self.assertEqual(recorded_sensor_ids(writer.dir), {})
            classes = HitClasses.for_run(config.hit_classes, writer.dir)
            self.assertEqual(classes.labels(hit_prim_table(writer.dir)).tolist(), ['sensor housings', 'cart'])
            bare = RunWriter(Path(tmp))
            bare.write_hit_prims({'0': '/World/Cart/test/x'})
            bare.finish(dict(resolved_config={'scene': {'paths': config.as_dict()['scene']['paths']}}))  # no streams, no calibration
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
