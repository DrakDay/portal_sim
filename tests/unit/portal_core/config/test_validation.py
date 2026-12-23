"""portal_core/config: typed validation of each configuration section (schema/ and validation.py)."""
from __future__ import annotations

import copy
import re
import shutil
import tempfile
import unittest
from dataclasses import asdict
from pathlib import Path

from backend.__main__ import decision_seat
from decision import AgentPolicy, RulePolicy
from portal_core.config import ConfigError, load_config
from portal_core.config.schema.runtime import ISAAC_PYTHON_SERVER_PORT
from portal_core.config.video import resolve_video_config
from portal_core.profiling import live_stats as pl
from sim.scene_builder.authoring.prim_paths import ScenePaths
from tests.fixtures.repository import CFG, ROOT


class CaptureConfigValidation(unittest.TestCase):
    def expect(self, overrides, pattern):
        with self.assertRaisesRegex(ConfigError, pattern):
            load_config(environ={}, overrides=overrides)

    def test_pausing_the_gantry_cameras_requires_sealing(self):
        """capture.seal: `pause_camera_rendering` pauses the cameras after a seal, so it needs one.

        With `enabled: false` nothing ever seals and the pause would never fire, so the combination is refused at load.
        """
        self.expect({'capture': {'seal': {'enabled': False, 'pause_camera_rendering': True}}},
                    r'capture\.seal\.pause_camera_rendering: needs capture\.seal\.enabled: true')

    def test_the_three_coherent_seal_combinations_load(self):
        for enabled, pause in ((True, False), (True, True), (False, False)):
            with self.subTest(enabled=enabled, pause_camera_rendering=pause):
                cfg = load_config(environ={}, overrides={'capture': {'seal': dict(
                    enabled=enabled, pause_camera_rendering=pause)}}).as_dict()
                self.assertEqual((cfg['capture']['seal']['enabled'],
                                  cfg['capture']['seal']['pause_camera_rendering']), (enabled, pause))

    def test_the_shipped_default_seals_without_pausing(self):
        """[USER 2026-12-20] Sealing on, rendering untouched: every instrument keeps streaming to the viewer."""
        seal = load_config(environ={}).as_dict()['capture']['seal']
        self.assertEqual((seal['enabled'], seal['pause_camera_rendering']), (True, False))

    def test_rejects_invalid_return_processing_and_hit_classes(self):
        self.expect({'capture': {'lidar': {'return_processing': ['range_noise', 'range_noise']}}},
                    r'capture\.lidar\.return_processing: duplicate step')
        self.expect({'capture': {'lidar': {'return_processing': ['self_exclusion']}}}, r'capture\.lidar\.return_processing')
        self.expect({'capture': {'lidar': {'validation_rays': 0}}}, r'capture\.lidar\.validation_rays')
        self.expect({'hit_classes': {'prefixed': [{'label': 'cart', 'scene_path': 'wagon', 'viewer': 'cart'}]}},
                    r'hit_classes\.prefixed\.0\.scene_path: unknown scene path')
        self.expect({'hit_classes': {'other': {'label': 'other', 'viewer': 'missing'}}}, r'hit_classes\.other\.viewer')
        self.expect({'hit_classes': {'other': {'label': 'cart', 'viewer': 'other prim'}}}, r'hit_classes: duplicate label')
        self.expect({'hit_classes': {'unmapped': {'label': '3DGS (not replaced)', 'viewer': 'cart'}}},
                    r'hit_classes\.viewer_palette: first entry')
        # The gs_returns setting must be applied and recorded.
        self.expect({'capture': {'lidar': {'return_processing': ['range_noise']}}},
                    r'capture\.lidar\.return_processing: must include gs_returns')
        # The body step is always configured, after gs_returns; only non-LiDAR types in other_sensor_bodies.
        self.expect({'capture': {'lidar': {'return_processing': ['gs_returns', 'range_noise']}}},
                    r'capture\.lidar\.return_processing: must include lidar_bodies')
        self.expect({'capture': {'lidar': {'return_processing': ['lidar_bodies', 'gs_returns', 'range_noise']}}},
                    r'lidar_bodies after gs_returns and before range_noise')
        self.expect({'capture': {'lidar': {'return_processing': ['gs_returns', 'range_noise', 'lidar_bodies']}}},
                    r'capture\.lidar\.return_processing: steps must keep the order')
        self.expect({'hit_classes': {'prefixed': [{'label': 'cart', 'scene_path': 'cart', 'viewer': 'cart', 'sensor_child': 'body'}]}},
                    r'hit_classes\.prefixed\.0\.sensor_child: needs sensor_type')
        self.expect({'capture': {'lidar': {'lidar_bodies': 'none'}}}, r'capture\.lidar\.lidar_bodies')
        self.expect({'capture': {'lidar': {'other_sensor_bodies': ['lidar']}}}, r'capture\.lidar\.other_sensor_bodies')
        self.expect({'capture': {'lidar': {'other_sensor_bodies': ['rgb', 'rgb']}}}, r'other_sensor_bodies: duplicate type')
        # Cart metrics need a cart class.
        self.expect({'hit_classes': {'prefixed': [{'label': 'room', 'scene_path': 'room_unified', 'viewer': 'other prim'}]}},
                    r"hit_classes\.prefixed: needs a class with scene_path 'cart'")
        self.expect({'hit_classes': {'prefixed': [{'label': 'cart', 'scene_path': 'cart', 'viewer': 'cart'},
                                                  {'label': 'x', 'scene_path': 'nowhere', 'viewer': 'other prim'}]}},
                    r"hit_classes\.prefixed\.1\.scene_path: unknown scene path 'nowhere'")
        # A class narrowed to named meshes must precede the catch-all on the same subtree, and may only
        # name meshes the asset declares as a group -- both silent faults if unchecked.
        self.expect({'hit_classes': {'prefixed': [
            {'label': 'cart', 'scene_path': 'cart', 'viewer': 'cart'},
            {'label': 'room', 'scene_path': 'room_unified', 'viewer': 'other prim'},
            {'label': 'rails', 'scene_path': 'room_unified', 'suffixes': ['Cube_016'], 'viewer': 'rail proxy'}]}},
            r"hit_classes\.prefixed\.2\.suffixes: must precede the rule without suffixes")
        self.expect({'hit_classes': {'prefixed': [
            {'label': 'cart', 'scene_path': 'cart', 'viewer': 'cart'},
            {'label': 'rails', 'scene_path': 'room_unified', 'suffixes': ['Cube_999'], 'viewer': 'rail proxy'}]}},
            r"hit_classes\.prefixed\.1\.suffixes: 'Cube_999' is not in lab_room\.room_unified\.groups")

    def test_config_rejects_zero_travel(self):
        with self.assertRaisesRegex(Exception, 'capture.pass.x_end'):
            load_config(environ={}, overrides={'capture': {'pass': {'x_start': 0.3, 'x_end': 0.3}}})


class SegmentationTrackingConfig(unittest.TestCase):
    """The two cross-scan tracking knobs that were literals in fusion/lidar/tracking.py until 2026-12-20.

    Commit 3.1 moved them into configuration without changing their values. These tests say what the
    shipped values are, and that the smoothing weight cannot be set to something that means "never
    update again".
    """

    def _seg(self, **overrides):
        cfg = load_config(environ={},
                          overrides={'fusion': {'lidar_online': {'segmentation': overrides}}} if overrides else None)
        return cfg.as_dict()['fusion']['lidar_online']['segmentation']

    def test_the_shipped_values_are_the_ones_the_code_used_to_hardcode(self):
        seg = self._seg()
        self.assertEqual(seg['track_speed_ema_weight'], 0.5)
        self.assertEqual(seg['track_forget_s'], 2.0)

    def test_the_smoothing_weight_is_bounded_to_an_open_zero_and_one(self):
        """1.0 is allowed (no smoothing at all); 0.0 would freeze the estimate at its first value forever."""
        self.assertEqual(self._seg(track_speed_ema_weight=1.0)['track_speed_ema_weight'], 1.0)
        for bad in (0.0, -0.1, 1.5):
            with self.subTest(weight=bad):
                with self.assertRaises(ConfigError) as ctx:
                    self._seg(track_speed_ema_weight=bad)
                self.assertIn('track_speed_ema_weight', str(ctx.exception))

    def test_the_forget_horizon_must_be_positive(self):
        self.assertEqual(self._seg(track_forget_s=0.4)['track_forget_s'], 0.4)
        for bad in (0.0, -1.0):
            with self.subTest(forget_s=bad):
                with self.assertRaises(ConfigError) as ctx:
                    self._seg(track_forget_s=bad)
                self.assertIn('track_forget_s', str(ctx.exception))


class SceneConfigValidationTests(unittest.TestCase):
    def setUp(self):
        self.instances = copy.deepcopy(load_config(environ={}).as_dict()['sensors']['instances'])

    def expect(self, overrides, message):
        with self.assertRaisesRegex(ConfigError, message):
            load_config(environ={}, overrides=overrides)

    def test_instance_rules(self):
        bad_frame = copy.deepcopy(self.instances)
        bad_frame[1]['frame'] = 'portal/lidar_x'
        self.expect({'sensors': {'instances': bad_frame}}, r'sensors\.instances\.1\.frame: expected portal/rgb_left')
        duplicate = self.instances + [dict(self.instances[0])]
        self.expect({'sensors': {'instances': duplicate}}, 'duplicate instrument id')
        no_side = copy.deepcopy(self.instances)
        del no_side[3]['side']
        self.expect({'sensors': {'instances': no_side}}, r'sensors\.instances\.3\.side: required')
        self.expect({'sensors': {'instances': []}}, r'sensors\.instances: expected at least one item')
        unknown = copy.deepcopy(self.instances)
        unknown[0]['type'] = 'radar'
        self.expect({'sensors': {'instances': unknown}}, r'sensors\.instances\.0\.type: expected one of')
        rgb_on_post = copy.deepcopy(self.instances)
        rgb_on_post[0].update(mount='post_inner_face', side='left')
        self.expect({'sensors': {'instances': rgb_on_post}},
                    r"sensors\.instances\.1: same type, mount and side as sensors\.instances\.0")
        thermal_on_beam = copy.deepcopy(self.instances)
        thermal_on_beam[5].update(mount='beam_underside', side=None)
        self.expect({'sensors': {'instances': thermal_on_beam}},
                    r"sensors\.instances\.5\.mount: beam_underside cannot place type 'thermal'")
        same_pose = self.instances + [dict(self.instances[1], id='lidar_spare', frame='portal/lidar_spare')]
        self.expect({'sensors': {'instances': same_pose}}, r'sensors\.instances\.9: same type, mount and side as sensors\.instances\.1')
        no_rgb = [i for i in self.instances if i['type'] != 'rgb']
        self.assertEqual(len(load_config(environ={}, overrides={'sensors': {'instances': no_rgb}}).sensors.instances), 6)
        no_lidar = [i for i in self.instances if i['type'] != 'lidar']
        self.expect({'sensors': {'instances': no_lidar}}, 'capture.lidar.sides: expected unique configured LiDAR sides')

    def test_path_rules(self):
        self.expect({'scene': {'paths': {'cart': '/Elsewhere/Cart'}}}, r'scene\.paths\.cart: must be under /World')
        for component in ('/World/Other/test', '/World/Cart/nested/test'):
            self.expect({'scene': {'paths': {'cart_component': component}}},
                        r'scene\.paths\.cart_component: must be a direct child of scene\.paths\.cart')
        renamed = load_config(environ={}, overrides={'scene': {'paths': {'cart_component': '/World/Cart/mesh'}}})
        self.assertEqual(ScenePaths.from_config(renamed.as_dict()['scene']['paths']).cart_component_name, 'mesh')
        self.expect({'scene': {'paths': {'lights': 'World/Lights'}}}, r'scene\.paths\.lights: invalid USD prim path')
        room = '/World/RoomUnified'          # keep the required entry, so the rule under test is the one that fires
        self.expect({'scene': {'camera_hidden_paths': [room, '/Other/Room']}},
                    r"scene\.camera_hidden_paths: '/Other/Room' must be under")
        self.expect({'scene': {'shadow_excluded_paths': [room, '/Other/Room']}},
                    r"scene\.shadow_excluded_paths: '/Other/Room' must be under")
        self.expect({'scene': {'shadow_excluded_paths': [room, 'World/Room']}},
                    r"scene\.shadow_excluded_paths: invalid USD prim path")
        # The unified room mesh must stay out of the cameras and out of the lights' shadows: it is a proxy
        # for geometry the 3DGS already draws, and a closed room shell otherwise blocks the dome and sun.
        self.expect({'scene': {'camera_hidden_paths': ['/World/Portal/sensors']}},
                    r'scene\.camera_hidden_paths: must include scene\.paths\.room_unified')
        self.expect({'scene': {'shadow_excluded_paths': []}},
                    r'scene\.shadow_excluded_paths: must include scene\.paths\.room_unified')
        with tempfile.TemporaryDirectory() as tmp:          # overrides merge mappings, so remove the key in a copy
            shutil.copytree(ROOT / 'config', Path(tmp) / 'config')
            scene = load_config(tmp, environ={}).files['scene']
            text = scene.read_text(encoding='utf-8')
            scene.write_text('\n'.join(l for l in text.splitlines() if not l.strip().startswith('acoustic:')), encoding='utf-8')
            with self.assertRaisesRegex(ConfigError, r"scene\.display_colors\.sensor: missing colours for \['acoustic'\]"):
                load_config(tmp, environ={})


class LiveConfigTests(unittest.TestCase):
    def test_ports_distinct_and_never_the_python_server(self):
        for key in ('port', 'control_port'):
            with self.assertRaisesRegex(ConfigError, 'reserved'):
                load_config(environ={}, overrides={'runtime': {'live': {key: ISAAC_PYTHON_SERVER_PORT}}})
        with self.assertRaisesRegex(ConfigError, 'reserved'):
            load_config(environ={}, overrides={'runtime': {'gateway': {'port': ISAAC_PYTHON_SERVER_PORT}}})
        with self.assertRaisesRegex(ConfigError, 'must differ'):
            load_config(environ={}, overrides={'runtime': {'gateway': {'port': CFG.runtime.live.port}}})
        with self.assertRaisesRegex(ConfigError, 'expected one of'):
            load_config(environ={}, overrides={'runtime': {'gateway': {'host': '0.0.0.0'}}})

    def test_rates_and_budgets_come_from_config(self):
        self.assertGreater(CFG.presentation.live.rate_hz, 0)
        self.assertEqual(tuple(CFG.presentation.resolution), tuple(CFG.as_dict()['presentation']['resolution']))
        with self.assertRaisesRegex(ConfigError, 'viewer.speed.choices'):
            load_config(environ={}, overrides={'viewer': {'speed': {'choices': [1.0, 0.5]}}})


class SensorConfigValidation(unittest.TestCase):
    """A wrong sensor setting is rejected with the full key path."""

    def test_thermal_validation_names_the_key(self):
        bad = {
            'distortion vs fov': ({'sensors': {'thermal': {'distortion': {'k1': 0.0}}}}, 'sensors.thermal.distortion'),
            'grid': ({'sensors': {'thermal': {'preview': {'grid': [150, 120]}}}}, 'sensors.thermal.preview.grid'),
            'preview rate': ({'sensors': {'thermal': {'preview': {'rate_hz': 40}}}}, 'sensors.thermal.preview.rate_hz'),
            'range': ({'sensors': {'thermal': {'preview': {'range_c': [80.0, 15.0]}}}}, 'sensors.thermal.preview.range_c'),
            'render mode': ({'sensors': {'thermal': {'render_mode': 'sometimes'}}}, 'sensors.thermal.render_mode'),
            'emissivity': ({'temperatures': {'background': {'emissivity': 1.5}}}, 'temperatures.background.emissivity'),
            'catch-all': ({'temperatures': {'cart_parts': [{'name': 'bearing', 'match': ['bearing_*'], 'normal_c': 35.0,
                                                            'emissivity': 0.9}]}}, 'temperatures.cart_parts.0.match'),
            'scene path': ({'temperatures': {'static_parts': [{'name': 'x', 'scene_path': 'nope', 'normal_c': 20.0,
                                                               'emissivity': 0.9}]}}, 'temperatures.static_parts.0.scene_path'),
            'defect type': ({'capture': {'pass': {'defects': [{'type': 'hot_axle', 'axle': 1, 'side': 'left', 'delta_c': 30.0}]}}},
                            'capture.pass.defects.0.type'),
            'defect delta': ({'capture': {'pass': {'defects': [{'type': 'hot_bearing', 'axle': 1, 'side': 'left', 'delta_c': 90.0}]}}},
                             'capture.pass.defects.0.delta_c'),
            'defect axle': ({'capture': {'pass': {'defects': [{'type': 'hot_wheel', 'axle': 3, 'side': 'right', 'delta_c': 20.0}]}}},
                            'capture.pass.defects.0.axle'),
            'batch axle': ({'temperatures': {'batch': {'axles': [1, 5]}}}, 'temperatures.batch.axles.1'),
            'part names': ({'fusion': {'thermal': {'nominal_parts': [{'name': 'a', 'xyz_m': [0, 0, 0], 'radius_m': 0.1},
                                                                     {'name': 'a', 'xyz_m': [1, 0, 0], 'radius_m': 0.1}]}}},
                           'fusion.thermal.nominal_parts'),
        }
        for name, (o, key) in bad.items():
            with self.subTest(name), self.assertRaises(ConfigError) as ctx:
                load_config(environ={}, overrides=o)
            self.assertIn(key, str(ctx.exception))
        ok = load_config(environ={}, overrides={'capture': {'pass': {'defects': [
            {'type': 'hot_bearing', 'axle': 2, 'side': 'right', 'delta_c': 40.0}]}}})
        self.assertEqual(asdict(ok.capture.pass_.defects[0]), dict(type='hot_bearing', axle=2, side='right', delta_c=40.0))

    def test_rgb_resolution_and_rate_validation_names_the_key(self):
        bad = {
            'odd': ({'profiles': {'live': {'resolution': [1225, 1025]}}}, 'sensors.rgb.profiles.live.resolution'),
            'aspect': ({'profiles': {'dataset': {'resolution': [1920, 1080]}}}, 'sensors.rgb.profiles.dataset.resolution'),
            'above sensor': ({'profiles': {'dataset': {'resolution': [4896, 4096]}}}, 'sensors.rgb.profiles.dataset.resolution'),
            'zero': ({'profiles': {'dataset': {'resolution': [0, 0]}}}, 'sensors.rgb.profiles.dataset.resolution'),
            'camera': ({'camera_overrides': {'rgb_top': {'live': {'resolution': [1224, 1022]}}}},
                       'sensors.rgb.camera_overrides.rgb_top.live.resolution'),
            'unknown camera': ({'camera_overrides': {'lidar_left': {'live': {'fps': 10}}}},
                               'sensors.rgb.camera_overrides.lidar_left'),
            'fps above sensor': ({'camera_overrides': {'rgb_right': {'dataset': {'fps': 30}}}},
                                 'sensors.rgb.camera_overrides.rgb_right.dataset.fps'),
            'profile fps': ({'profiles': {'live': {'fps': 24}}}, 'sensors.rgb.profiles.live.fps'),
            'sensor size': ({'sensor': {'size_mm': [7.2, 5.61]}}, 'sensors.rgb.sensor.size_mm.0'),
            'image circle': ({'side_mount': {'lens': {'min_image_circle_mm': 8.0}}},
                             'sensors.rgb.side_mount.lens.min_image_circle_mm'),
        }
        for name, (rgb, key) in bad.items():
            with self.subTest(name), self.assertRaises(ConfigError) as ctx:
                load_config(environ={}, overrides={'sensors': {'rgb': rgb}})
            self.assertIn(key, str(ctx.exception))
        ok = load_config(environ={}, overrides={'sensors': {'rgb': {'profiles': {'live': {'resolution': [612, 512]}}}}})
        self.assertEqual(ok.sensors.rgb.profiles.live.resolution, (612, 512))

    def test_rgb_multitick_fps_need_not_divide_the_update_rate(self):
        """Between two updates the renderer interpolates the scene to the frame's stamp (measured 2026-12-22, 23 Hz at 60
        updates and 20 Hz at 30), so any fps up to the sensor maximum is a valid tick."""
        cfg = load_config(environ={})
        self.assertEqual((cfg.sensors.rgb.render_mode, cfg.sensors.rgb.profiles.live.fps,
                          cfg.sensors.rgb.profiles.dataset.fps), ('rtx_multitick', 20.0, 20.0))
        ok = load_config(environ={}, overrides={'sensors': {'rgb': {'profiles': {'live': {'fps': 23}}}}})
        self.assertEqual(ok.sensors.rgb.profiles.live.fps, 23.0)

    def test_update_rate_choices(self):
        """capture.timeline.updates_hz on its own: 30, 60 and 120 load with every other setting unchanged."""
        def at(hz):
            return load_config(environ={}, overrides={'capture': {'timeline': {'updates_hz': hz}}})
        for hz in (30, 60, 120):
            with self.subTest(hz):
                self.assertEqual(at(hz).capture.timeline.updates_hz, float(hz))
        for hz, key in ((25, 'sensors.thermal.fps'), (90, 'robot.physics.rate_hz'), (40, 'sensors.ptz.rgb.video.rate_hz')):
            with self.subTest(hz), self.assertRaisesRegex(ConfigError, re.escape(key)):
                at(hz)

    def test_physics_cannot_follow_an_update_rate_below_30(self):
        """PhysX advances at most 1/30 s per update (measured 2026-12-22), so a slower rate is refused even when every
        camera would allow it."""
        slow = {'capture': {'timeline': {'updates_hz': 24}},
                'sensors': {'thermal': {'fps': 12, 'preview': {'rate_hz': 12}},
                            'ptz': {ch: {'video': {'rate_hz': 12}} for ch in ('rgb', 'thermal')}}}
        with self.assertRaisesRegex(ConfigError, 'capture.timeline.updates_hz: must be at least 30 Hz'):
            load_config(environ={}, overrides=slow)

    def test_rgb_profiles_and_exposure_validation(self):
        cfg = load_config(environ={})
        self.assertEqual(cfg.sensors.rgb.profiles.live.resolution, (1224, 1024))      # 2x2 binning
        self.assertEqual(cfg.sensors.rgb.profiles.dataset.resolution, (2448, 2048))   # full sensor (user 2026-12-14)
        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'sensors': {'rgb': {'exposure_s': 1}}})
        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'sensors': {'rgb': {'jpeg_quality': 101}}})


class EvaluationConfigValidation(unittest.TestCase):
    """config/fusion/evaluation.yaml is typed like the other sections."""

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

    def test_colour_threshold_validation(self):
        for setting in ({'surface_max_distance_m':0}, {'gross_rgb_rmse':256},
                        {'gross_chroma_angle_deg':91}, {'query_batch_size':0}, {'typo':1}):
            with self.assertRaises(ConfigError):
                load_config(environ={}, overrides={'evaluation': {'colour_accuracy':setting}})


PANEL = CFG.viewer.profile_panel


class ViewerConfigValidation(unittest.TestCase):
    """config/ui/viewer.yaml settings that are checked against other sections or code."""

    def test_stack_colours_must_name_every_part(self):
        self.assertEqual(set(PANEL.stack_colors), set(pl.STACK_KEYS))
        with self.assertRaisesRegex(ConfigError, 'viewer.profile_panel.stack_colors'):
            load_config(environ={}, overrides={'viewer': {'profile_panel': {'stack_colors': {'gpu_wait': '#000000'}}}})

    def test_cloud_max_hz_config_default_and_validation(self):
        self.assertEqual(CFG.viewer.fusion.cloud_max_hz, 1.0)
        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'viewer': {'fusion': {'cloud_max_hz': 0}}})
        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'viewer': {'fusion': {'cloud_max_hz': -2.0}}})


class PayloadVideoValidation(unittest.TestCase):
    """sensors.ptz.*.video: the robot's own cameras recorded continuously (user, 2026-12-18).

    The payload moved from robot.yaml to config/sensors/ptz.yaml on 2026-12-19, and each channel carries
    its own video block there: the RGB head and the thermal head are two cameras with two resolutions.
    """

    def test_the_rate_matches_the_fastest_portal_camera(self):
        """30 Hz is what the user asked for and what the FLIR A70 pair records at. The Basler RGB trio
        is capped at 23 fps by the sensor itself, so 30 is the highest camera rate in the project."""
        self.assertEqual(CFG.sensors.ptz.rgb.video.rate_hz, 30.0)
        self.assertEqual(CFG.sensors.ptz.thermal.video.rate_hz, 30.0)
        self.assertEqual(CFG.sensors.thermal.fps, 30.0)
        self.assertTrue(CFG.sensors.ptz.rgb.video.enabled)
        self.assertTrue(CFG.sensors.ptz.thermal.video.enabled)

    def test_a_rate_that_does_not_divide_the_update_rate_is_refused(self):
        """The video takes one frame every whole number of updates, so 25 Hz at 60 updates would be written as 25 Hz and
        sampled at 30: the video would play too slow."""
        for channel in ('rgb', 'thermal'):
            with self.subTest(channel=channel), \
                 self.assertRaisesRegex(ConfigError, f'sensors.ptz.{channel}.video.rate_hz'):
                load_config(environ={}, overrides={'sensors': {'ptz': {channel: {'video': {'rate_hz': 25.0}}}}})

    def test_a_rate_above_the_timeline_is_refused(self):
        """It could only ever deliver updates_hz, so accepting it would make the manifest lie."""
        for channel in ('rgb', 'thermal'):
            with self.subTest(channel=channel), \
                 self.assertRaisesRegex(ConfigError, f'sensors.ptz.{channel}.video.rate_hz'):
                load_config(environ={}, overrides={'sensors': {'ptz': {channel: {'video': {'rate_hz': 61.0}}}}})

        with self.subTest('live view'), self.assertRaisesRegex(ConfigError, 'sensors.ptz.preview.live_rate_hz'):
            load_config(environ={}, overrides={'sensors': {'ptz': {'preview': {'live_rate_hz': 61.0}}}})

    def test_recording_every_update_is_allowed(self):
        cfg = load_config(environ={}, overrides={'sensors': {'ptz': {'rgb': {'video': {'rate_hz': 60.0}}}}})
        self.assertEqual(cfg.sensors.ptz.rgb.video.rate_hz, 60.0)

    def test_every_camera_shares_the_one_encoder_preset(self):
        """How to encode is configured once, in sensors.video_encoding, so a change cannot apply to some streams and
        not others."""
        # No camera's own block overrides it, so every stream resolves to the same encoder.
        for key, stream in (('sensors.rgb', CFG.sensors.rgb.video), ('sensors.thermal', CFG.sensors.thermal.video),
                            ('sensors.ptz.rgb', CFG.sensors.ptz.rgb.video),
                            ('sensors.ptz.thermal', CFG.sensors.ptz.thermal.video)):
            with self.subTest(stream=key):
                self.assertIsNone(stream.hardware)
                self.assertIsNone(stream.quality)

    def test_each_camera_records_at_its_own_size_never_anothers(self):
        """The bug this split fixed: every camera read sensors.rgb.video, so the Basler trio's 2x2
        binned 1224x1024 was applied to the 640x480 thermal heads and to the 1920x1080 PTZ head, and
        switching the portal RGB video off switched all of them off (measured 2026-12-19)."""
        s = CFG.sensors
        defaults = s.video_encoding
        cases = (
            ('sensors.rgb', s.rgb.video, s.rgb.profiles.live.resolution, s.rgb.profiles.live.fps, (1224, 1024)),
            ('sensors.thermal', s.thermal.video, s.thermal.resolution, s.thermal.fps, (640, 480)),
            ('sensors.ptz.rgb', s.ptz.rgb.video, s.ptz.rgb.resolution, 30.0, (1920, 1080)),
            ('sensors.ptz.thermal', s.ptz.thermal.video, s.ptz.thermal.resolution, 30.0, (640, 512)),
        )
        for key, stream, native, rate, expected in cases:
            with self.subTest(stream=key):
                r = resolve_video_config(stream, defaults, native_resolution=tuple(native), native_rate_hz=rate)
                self.assertEqual(r.resolution, expected)
                self.assertEqual(r.quality, defaults.quality)

    def test_resolving_takes_no_default_native_size(self):
        """There is no fallback to fall back to: a caller that does not say which camera it is holding
        cannot be served, which is what stops one device's size reaching another's recorder."""
        with self.assertRaises(TypeError):
            resolve_video_config(CFG.sensors.ptz.rgb.video, CFG.sensors.video_encoding)

    def test_turning_one_cameras_video_off_leaves_the_others_recording(self):
        cfg = load_config(environ={}, overrides={'sensors': {'rgb': {'video': {'enabled': False}}}})
        self.assertFalse(cfg.sensors.rgb.video.enabled)
        self.assertTrue(cfg.sensors.thermal.video.enabled)
        self.assertTrue(cfg.sensors.ptz.rgb.video.enabled)
        self.assertTrue(cfg.sensors.ptz.thermal.video.enabled)


class AgentSeat(unittest.TestCase):
    def test_the_rule_decides_unless_the_configuration_says_agent(self):
        self.assertEqual(CFG.robot.mission.trigger, 'on_alert')
        self.assertIsInstance(decision_seat(CFG), RulePolicy)
        cfg = load_config(environ={}, overrides={'robot': {'mission': {'trigger': 'agent'}}})
        self.assertIsInstance(decision_seat(cfg), AgentPolicy)

    def test_the_rule_must_have_time_to_answer_for_the_agent(self):
        with self.assertRaisesRegex(ConfigError, r'inspection\.agent_timeout_s'):
            load_config(environ={}, overrides={'inspection': {'agent_timeout_s': 300.0}})


class WaypointCoverage(unittest.TestCase):
    def test_a_part_the_gantry_cannot_report_is_refused(self):
        """A misspelt part would read to the seat as "no waypoint sees it"."""
        waypoint = dict(id='wp_1', position_xyz_m=[-0.65, 2.70, -0.317], yaw_deg=-90.0,
                        covers=dict(rgb=['bearing@axle_1_left'], thermal=['bearing@axle_9_left']))
        with self.assertRaisesRegex(ConfigError, r'robot\.waypoints\.wp_1\.covers\.thermal: unknown part'):
            load_config(environ={}, overrides={'robot': {'waypoints': [waypoint]}})
