"""backend/client_config.py: the configuration the browser receives."""
from __future__ import annotations

import json
import unittest

import numpy as np

from portal_core.config import ConfigError, load_config
from tests.fixtures.free_camera import CAMERA_LIMITS
from tests.fixtures.repository import CFG


class DisplayConfig(unittest.TestCase):
    """Display settings sent to the browser, and their validation."""

    def test_client_config_and_display_schema_validation(self):
        from backend.client_config import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass='pass_0004', replay_pass=None)
        self.assertEqual(len(cc['instruments']), len(CFG.sensors.instances))
        self.assertIn('display', cc)
        self.assertEqual(cc['display']['alignment_warn_s'], CFG.viewer.display.alignment_warn_s)
        self.assertEqual(cc['display']['intensity_color_range'], list(CFG.viewer.display.intensity_color_range))
        self.assertEqual(cc['display']['fusion_bbox_fill_alpha'], CFG.viewer.display.fusion_bbox_fill_alpha)
        self.assertEqual(cc['display']['sensor_fov']['rgb_depth_m'], CFG.viewer.display.sensor_fov.rgb_depth_m)
        self.assertEqual(cc['display']['sensor_fov']['max_hfov_deg'], CFG.viewer.display.sensor_fov.max_hfov_deg)
        self.assertEqual(cc['display']['rgb_frustum']['top_plane_depth_m'], CFG.viewer.display.rgb_frustum.top_plane_depth_m)
        self.assertEqual(cc['display']['rgb_frustum']['side_plane_depth_m'], CFG.viewer.display.rgb_frustum.side_plane_depth_m)
        self.assertEqual(cc['display']['rgb_frustum']['default_opacity'], CFG.viewer.display.rgb_frustum.default_opacity)
        self.assertEqual(cc['display']['rgb_frustum']['grid_subdivisions'], CFG.viewer.display.rgb_frustum.grid_subdivisions)
        self.assertEqual(cc['display']['overlays'], dict(
            lidar_fov=False, rgb_frustum_outlines=False, coverage=False, sensor_markers=True))
        unc = cc['display']['uncoloured']
        self.assertEqual(unc['color'], CFG.viewer.display.uncoloured.color)
        self.assertEqual(unc['opacity'], CFG.viewer.display.uncoloured.opacity)
        self.assertEqual(unc['point_size_px'], CFG.viewer.display.uncoloured.point_size_px)
        # Default uncoloured style must be a muted dark/slate neutral, semi-transparent, and smaller than coloured points.
        rgb_u = [int(unc['color'][i:i + 2], 16) for i in (1, 3, 5)]
        self.assertLess(max(rgb_u), 160)
        self.assertLess(unc['opacity'], 0.85)
        self.assertGreater(unc['opacity'], 0.0)
        self.assertLess(unc['point_size_px'], 2.6)
        rgb_insts = [i for i in cc['instruments'] if i['type'] == 'rgb']
        self.assertGreater(len(rgb_insts), 0)
        for ri in rgb_insts:
            self.assertIsNotNone(ri['intrinsics'])
        self.assertIn('preset_cameras', cc['presentation'])
        self.assertIn('portal', cc)

        with self.assertRaisesRegex(ConfigError, 'hex colour'):
            load_config(environ={}, overrides={'viewer': {'display': {'colors': {'fusion_bbox': 'yellow'}}}})
        with self.assertRaisesRegex(ConfigError, 'increasing'):
            load_config(environ={}, overrides={'viewer': {'display': {'range_color_m': [3.0, 1.0]}}})
        with self.assertRaisesRegex(ConfigError, 'increasing'):
            load_config(environ={}, overrides={'viewer': {'display': {'intensity_color_range': [0.5, 0.1]}}})
        with self.assertRaisesRegex(ConfigError, 'fusion_bbox_fill_alpha'):
            load_config(environ={}, overrides={'viewer': {'display': {'fusion_bbox_fill_alpha': 1.5}}})
        with self.assertRaisesRegex(ConfigError, 'rgb_depth_m'):
            load_config(environ={}, overrides={'viewer': {'display': {'sensor_fov': {'rgb_depth_m': -0.5}}}})
        with self.assertRaisesRegex(ConfigError, 'top_plane_depth_m'):
            load_config(environ={}, overrides={'viewer': {'display': {'rgb_frustum': {'top_plane_depth_m': 0.0}}}})
        with self.assertRaisesRegex(ConfigError, 'default_opacity'):
            load_config(environ={}, overrides={'viewer': {'display': {'rgb_frustum': {'default_opacity': 1.5}}}})
        with self.assertRaisesRegex(ConfigError, 'grid_subdivisions'):
            load_config(environ={}, overrides={'viewer': {'display': {'rgb_frustum': {'grid_subdivisions': 0}}}})
        with self.assertRaisesRegex(ConfigError, 'lidar_fov'):
            load_config(environ={}, overrides={'viewer': {'display': {'overlays': {'lidar_fov': 'yes'}}}})
        with self.assertRaisesRegex(ConfigError, 'unknown key'):
            load_config(environ={}, overrides={'viewer': {'display': {'overlays': {'unknown_toggle': True}}}})
        with self.assertRaisesRegex(ConfigError, 'hex colour'):
            load_config(environ={}, overrides={'viewer': {'display': {'uncoloured': {'color': 'slate'}}}})
        with self.assertRaisesRegex(ConfigError, 'opacity'):
            load_config(environ={}, overrides={'viewer': {'display': {'uncoloured': {'opacity': 1.5}}}})
        with self.assertRaisesRegex(ConfigError, 'point_size_px'):
            load_config(environ={}, overrides={'viewer': {'display': {'uncoloured': {'point_size_px': 0.0}}}})
        with self.assertRaisesRegex(ConfigError, 'unknown key'):
            load_config(environ={}, overrides={'viewer': {'display': {'uncoloured': {'glow': True}}}})
        ov_cfg = load_config(environ={}, overrides={'viewer': {'display': {'overlays': {
            'lidar_fov': True, 'rgb_frustum_outlines': True, 'coverage': True, 'sensor_markers': False,
        }}}})
        cc_ov = build_client_config(ov_cfg, source_kind='live', bg_pass=None, replay_pass=None)
        self.assertEqual(cc_ov['display']['overlays'], dict(
            lidar_fov=True, rgb_frustum_outlines=True, coverage=True, sensor_markers=False))

    def test_viewer_thermal_display_config_defaults_and_validation(self):
        from backend.client_config import build_client_config

        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        td = cc['display']['thermal']
        self.assertEqual(td['palette'], CFG.sensors.thermal.preview.palette)
        self.assertEqual(td['range_c'], list(CFG.sensors.thermal.preview.range_c))
        self.assertEqual(td['preview_rate_hz'], CFG.sensors.thermal.preview.rate_hz)
        self.assertEqual(td['preview_grid'], list(CFG.sensors.thermal.preview.grid))
        self.assertFalse(td['cloud_layer_default'])
        self.assertTrue(td['hotspots_default'])
        self.assertTrue(td['preview_in_sim_default'])
        self.assertFalse(td['frustum_outlines_default'])
        self.assertTrue(td['placeholder_temperatures'])

        # Live thermal instruments carry distorted intrinsics from portal_core.sensors.thermal.thermal_intrinsics
        th_insts = [i for i in cc['instruments'] if i['type'] == 'thermal']
        self.assertEqual(len(th_insts), 2)
        for ti in th_insts:
            self.assertIsNotNone(ti['intrinsics'])
            self.assertAlmostEqual(ti['intrinsics']['fx'], 341.515, places=2)
            self.assertAlmostEqual(ti['intrinsics']['distortion']['k1'], -0.118725, places=6)

        # Validation rejects invalid overrides with full dotted key paths
        bad = [
            ({'viewer': {'display': {'thermal': {'unobserved_color': 'grey'}}}}, 'hex colour'),
            ({'viewer': {'display': {'thermal': {'hotspot_color': '#123'}}}}, 'hex colour'),
            ({'viewer': {'display': {'thermal': {'default_opacity': 1.5}}}}, 'default_opacity'),
            ({'viewer': {'display': {'thermal': {'unobserved_opacity': -0.1}}}}, 'unobserved_opacity'),
            ({'viewer': {'display': {'thermal': {'unobserved_point_size_px': 0.0}}}}, 'unobserved_point_size_px'),
            ({'viewer': {'display': {'thermal': {'hotspots_default': 'yes'}}}}, 'hotspots_default'),
            ({'viewer': {'display': {'thermal': {'bogus_flag': True}}}}, 'unknown key'),
        ]
        for ov, pat in bad:
            with self.subTest(ov=ov), self.assertRaisesRegex(ConfigError, pat):
                load_config(environ={}, overrides=ov)

        # Config overrides propagate cleanly into client config
        custom = load_config(environ={}, overrides={'viewer': {'display': {'thermal': {
            'cloud_layer_default': True, 'hotspots_default': False,
            'preview_in_sim_default': False, 'frustum_outlines_default': True,
            'placeholder_temperatures': False,
        }}}})
        cc_custom = build_client_config(custom, source_kind='live', bg_pass=None, replay_pass=None)
        self.assertTrue(cc_custom['display']['thermal']['cloud_layer_default'])
        self.assertFalse(cc_custom['display']['thermal']['hotspots_default'])
        self.assertFalse(cc_custom['display']['thermal']['preview_in_sim_default'])
        self.assertTrue(cc_custom['display']['thermal']['frustum_outlines_default'])
        self.assertFalse(cc_custom['display']['thermal']['placeholder_temperatures'])


class ReplayConfig(unittest.TestCase):
    """In replay the browser configuration comes from the recording, not from the working tree."""

    def test_replay_calibration_uses_manifest_not_working_tree(self):
        from backend.client_config import build_client_config
        from backend.state import GatewayState
        from sim.scene_builder.authoring.geometry import rotmat_rpy_deg

        # Deliberately different pose from config/scene/scene_calibration.json
        alt_origin = [0.25, 1.15, 0.45]
        alt_rpy = [12.0, -18.0, 35.0]
        T = np.eye(4)
        T[:3, :3] = rotmat_rpy_deg(*alt_rpy)
        T[:3, 3] = alt_origin
        manifest = {
            'pass_id': 'pass_test_cal',
            'devices': {
                'lidar_left': {
                    'kind': 'lidar',
                    'scan_period_ns': 100_000_000,
                    'hardware': {'channels': 16, 'rotation_hz': 10.0, 'min_range_m': 0.2},
                },
            },
            'calibration': {
                'lidar_left': {
                    'frame_id': 'portal/lidar_left',
                    'sensor_to_portal': T.tolist(),
                },
            },
            'streams': {},
        }
        cc = build_client_config(CFG, source_kind='replay', bg_pass=None, replay_pass='pass_test_cal',
                                 replay_manifest=manifest)
        by_id = {i['id']: i for i in cc['instruments']}
        np.testing.assert_allclose(by_id['lidar_left']['origin'], alt_origin, atol=1e-9)
        np.testing.assert_allclose(by_id['lidar_left']['rpy_deg'], alt_rpy, atol=1e-9)
        self.assertEqual(by_id['lidar_left']['calibration_source'], 'manifest')
        self.assertIsNone(by_id['lidar_left']['fov_deg'])
        self.assertIsNone(by_id['rgb_top']['origin'])
        self.assertIsNone(by_id['rgb_top']['rpy_deg'])
        self.assertEqual(by_id['rgb_top']['calibration_source'], 'not_recorded')

        # Replay LiDAR vertical FOV strictly from manifest elevation table (never working-tree vertical_fov_deg)
        manifest_elev = json.loads(json.dumps(manifest))
        manifest_elev['devices']['lidar_left']['emitter_elevation_deg_attr'] = [-20.0, 0.0, 20.0]
        cc_elev = build_client_config(CFG, source_kind='replay', bg_pass=None, replay_pass='pass_test_cal',
                                      replay_manifest=manifest_elev)
        by_id_elev = {i['id']: i for i in cc_elev['instruments']}
        self.assertEqual(by_id_elev['lidar_left']['fov_deg'], [360.0, 40.0])

        st = GatewayState('replay', cc['instruments'], viewer_cfg=CFG.viewer)
        evts = st.on_meta(manifest, dict(generation='replay', epoch=1))
        meta_evt = evts[0][1]
        np.testing.assert_allclose(meta_evt['devices']['lidar_left']['origin'], alt_origin, atol=1e-9)
        np.testing.assert_allclose(meta_evt['devices']['lidar_left']['rpy_deg'], alt_rpy, atol=1e-9)

    def test_replay_client_config_reads_thermal_manifest_fields(self):
        from backend.client_config import build_client_config

        manifest = {
            'pass_id': 'pass_th_replay',
            'devices': {
                'thermal_left': {
                    'kind': 'thermal',
                    'model': 'FLIR A70 95 deg',
                    'effective': {'resolution': [640, 480], 'fps': 30.0, 'hfov_deg': 95.0, 'vfov_deg': 74.0},
                    'synthesis': {'model': 'instance seg', 'note': 'synthetic, placeholder'},
                },
            },
            'calibration': {
                'thermal_left': {
                    'frame_id': 'portal/thermal_left',
                    'origin': [0.0, 0.713, 0.173],
                    'rpy_deg': [0.0, 0.0, -90.0],
                    'intrinsics': {'width': 640, 'height': 480, 'fx': 341.5, 'fy': 341.5, 'cx': 320.0, 'cy': 240.0},
                },
            },
            'streams': {},
        }
        cc = build_client_config(CFG, source_kind='replay', bg_pass=None, replay_pass='pass_th_replay',
                                 replay_manifest=manifest)
        by_id = {i['id']: i for i in cc['instruments']}
        tl = by_id['thermal_left']
        self.assertEqual(tl['calibration_source'], 'manifest')
        self.assertEqual(tl['resolution'], [640, 480])
        self.assertEqual(tl['nominal_hz'], 30.0)
        self.assertEqual(tl['fov_deg'], [95.0, 74.0])
        self.assertEqual(tl['synthesis']['note'], 'synthetic, placeholder')
        self.assertEqual(by_id['thermal_right']['calibration_source'], 'not_recorded')


class FreeCameraConfig(unittest.TestCase):
    """The free-camera limits reach the browser."""

    def test_client_config_carries_the_limits(self):
        from backend.client_config import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        self.assertEqual(cc['presentation']['free_camera']['distance_m_range'], list(CAMERA_LIMITS['distance_m_range']))
