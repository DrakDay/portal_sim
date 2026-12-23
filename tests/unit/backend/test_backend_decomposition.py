"""Commit 4.1 (2026-12-20): what the decomposition must keep true.

Four separate claims, each a class here:
  * the gateway registers the payload heads configuration declares, not a literal pair;
  * /api/config ships `robot.ptz.streams` for the robot page, and keeps every key it shipped before;
  * /api/profiles/* answers from the declarative route table, with the same statuses it used to;
  * the replay source's per-modality table reaches the same handler the if/elif chain did.
"""
from __future__ import annotations

import unittest

from backend.api.server import ViewerHandler
from backend.client_config import build_client_config
from backend.state import LIVE, REPLAY, GatewayState
from portal_core.config import load_config
from portal_core.sensors.payload_streams import live_payload_streams, payload_streams
from tests.fixtures.live_session import instruments
from tests.fixtures.repository import CFG

META = dict(pass_id='p1', devices={'lidar_left': dict(kind='lidar', scan_period_ns=1e8)},
            streams={'lidar_left': dict(kind='lidar')})


class PayloadDeviceRegistration(unittest.TestCase):
    """GatewayState registers a health device per configured payload head."""

    def state(self, **kw):
        st = GatewayState(LIVE, instruments(), viewer_cfg=CFG.viewer, now=lambda: 1000.0, **kw)
        st.on_meta(META, dict(generation='g', epoch=1))
        return st

    def test_the_configured_heads_each_get_a_device(self):
        st = self.state(robot_streams=['ptz_rgb', 'ptz_thermal', 'ptz_swir'])
        for stream in ('ptz_rgb', 'ptz_thermal', 'ptz_swir'):
            dev = st.devices[stream]
            self.assertEqual((dev.kind, dev.instrument, dev.nominal_period_s), ('robot', False, None),
                             'a payload head is not an instrument and has no nominal rate')

    def test_a_disabled_payload_registers_no_device_at_all(self):
        """Not 'a device reporting no data': no device. Nothing can publish on a head that is not there."""
        st = self.state(robot_streams=[])
        self.assertEqual([s for s in st.devices if s.startswith('ptz_')], [])
        self.assertEqual([s for s in st.health()['devices'] if s.startswith('ptz_')], [])

    def test_the_default_is_what_the_gateway_used_to_hard_code(self):
        """A fixture or a replayed manifest with no sensors.ptz behaves exactly as before."""
        self.assertEqual(sorted(s for s in self.state().devices if s.startswith('ptz_')),
                         ['ptz_rgb', 'ptz_thermal'])

    def test_the_heads_survive_a_new_epoch(self):
        st = self.state(robot_streams=['ptz_rgb'])
        st.on_meta(META, dict(generation='g', epoch=2))
        self.assertIn('ptz_rgb', st.devices)

    def test_a_head_the_meta_also_announces_keeps_the_metas_kind(self):
        """setdefault, not assignment: if a pass ever records a head, its recorded kind wins."""
        st = GatewayState(LIVE, instruments(), viewer_cfg=CFG.viewer, now=lambda: 1000.0,
                          robot_streams=['ptz_rgb'])
        st.on_meta(dict(META, devices=dict(META['devices'], ptz_rgb=dict(kind='rgb', profile=dict(fps=30)))),
                   dict(generation='g', epoch=1))
        self.assertEqual(st.devices['ptz_rgb'].kind, 'rgb')

    def test_the_gateway_passes_its_configured_heads_to_a_switched_source(self):
        from backend.app import Gateway
        from tests.fixtures.live_session import PRESETS
        g = Gateway(LIVE, viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments(),
                    robot_streams=['ptz_rgb'])
        self.assertEqual(g.state.robot_streams, ['ptz_rgb'])
        g.state = GatewayState(REPLAY, instruments(), viewer_cfg=CFG.viewer, robot_streams=g.robot_streams)
        self.assertEqual(g.state.robot_streams, ['ptz_rgb'])


class ClientConfigPayloadStreams(unittest.TestCase):
    """/api/config: robot.ptz gains `streams` and loses nothing."""

    def config(self):
        cfg = load_config(environ={})
        return cfg, build_client_config(cfg, source_kind=LIVE, bg_pass=None, replay_pass=None)

    def test_every_configured_head_is_described(self):
        cfg, cc = self.config()
        streams = cc['robot']['ptz']['streams']
        self.assertEqual([s['stream'] for s in streams], payload_streams(cfg.sensors.ptz))
        for entry in streams:
            self.assertEqual(sorted(entry), ['channel', 'kind', 'live_stream', 'resolution', 'stream'])
            self.assertEqual(len(entry['resolution']), 2)

    def test_each_heads_live_stream_is_one_the_gateway_has_a_device_for(self):
        """A frame on a stream without a device is dropped silently (backend/state.py on_frame)."""
        cfg, cc = self.config()
        streams = cc['robot']['ptz']['streams']
        self.assertEqual([s['live_stream'] for s in streams], live_payload_streams(cfg.sensors.ptz))
        self.assertFalse({s['live_stream'] for s in streams} & {s['stream'] for s in streams},
                         'on one stream the walk would replace the photographs')

    def test_the_live_pictures_can_be_turned_off(self):
        cfg = load_config(environ={}, overrides={'sensors': {'ptz': {'preview': {'live_rate_hz': 0}}}})
        cc = build_client_config(cfg, source_kind=LIVE, bg_pass=None, replay_pass=None)
        self.assertEqual({s['live_stream'] for s in cc['robot']['ptz']['streams']}, {None})
        self.assertEqual(live_payload_streams(cfg.sensors.ptz), [])

    def test_the_resolutions_are_the_configured_ones(self):
        cfg, cc = self.config()
        by_channel = {s['channel']: s for s in cc['robot']['ptz']['streams']}
        self.assertEqual(by_channel['rgb']['resolution'], list(cfg.sensors.ptz.rgb.resolution))
        self.assertEqual(by_channel['thermal']['resolution'], list(cfg.sensors.ptz.thermal.resolution))

    def test_the_published_ptz_keys_are_unchanged(self):
        """The viewer reads robot.ptz.rgb.resolution today; /api/config is a published interface."""
        _, cc = self.config()
        ptz = cc['robot']['ptz']
        for key in ('enabled', 'mount_xyz_m', 'zoom_range', 'rgb', 'thermal'):
            self.assertIn(key, ptz)
        self.assertIn('resolution', ptz['rgb'])
        self.assertIn('hfov_deg', ptz['rgb'])

    def test_a_payload_head_is_never_listed_as_an_instrument(self):
        """The nine are fixed to the gantry; the payload is an actuator's camera."""
        _, cc = self.config()
        self.assertEqual([i['id'] for i in cc['instruments'] if i['id'].startswith('ptz_')], [])


class ProfileRouteTable(unittest.TestCase):
    """/api/profiles/* is in GET_ROUTES like every other route, and its statuses are unchanged."""

    def test_all_four_profile_routes_are_in_the_table(self):
        for route in ('/api/profiles', '/api/profiles/detail', '/api/profiles/compare', '/api/profiles/trace'):
            self.assertIn(route, ViewerHandler.GET_ROUTES, route)
            self.assertTrue(hasattr(ViewerHandler, ViewerHandler.GET_ROUTES[route]), route)

    def test_a_missing_saved_session_is_404_and_a_bad_query_is_400(self):
        status = ViewerHandler.error_status
        self.assertEqual(status(ViewerHandler, FileNotFoundError('no such session')), 404)
        self.assertEqual(status(ViewerHandler, KeyError('session')), 400)
        self.assertEqual(status(ViewerHandler, ValueError('bad pass')), 400)

    def test_a_real_fault_is_not_dressed_up_as_a_bad_request(self):
        """It must stay a 500 and a traceback: a browser cannot fix a gateway bug by changing its query."""
        for exc in (RuntimeError('broken'), TypeError('broken'), AttributeError('broken'), ZeroDivisionError()):
            self.assertIsNone(ViewerHandler.error_status(ViewerHandler, exc), exc)

    def test_an_unknown_profiles_path_is_still_not_found(self):
        self.assertNotIn('/api/profiles/nonsense', ViewerHandler.GET_ROUTES)

    def test_the_mapping_applies_to_the_routes_that_read_disk_and_nothing_else(self):
        """A KeyError out of /api/snapshot is a gateway bug and must stay a 500, and /api/events has already
        sent its headers."""
        self.assertEqual(sorted(ViewerHandler.QUERY_ROUTES),
                         ['/api/inspections', '/api/inspections/detail', '/api/inspections/gantry',
                          '/api/inspections/photo', '/api/profiles', '/api/profiles/compare',
                          '/api/profiles/detail', '/api/profiles/trace'])
        for route in ('/api/snapshot', '/api/config', '/api/runs', '/api/sim', '/api/events'):
            self.assertNotIn(route, ViewerHandler.QUERY_ROUTES, route)

    def test_every_mapped_route_is_a_route(self):
        self.assertTrue(ViewerHandler.QUERY_ROUTES <= set(ViewerHandler.GET_ROUTES))


class ReplayModalityTable(unittest.TestCase):
    """ReplaySource dispatches by modality through one table instead of two parallel if/elif chains."""

    def source(self, thermal=(), rgb=(), acoustic=(), view=()):
        from backend.sources.replay import ReplaySource
        src = ReplaySource.__new__(ReplaySource)
        src.thermal_preview = {s: ({}, []) for s in thermal}
        src.view_streams = set(view)
        src.run = type('R', (), dict(rgb_streams=list(rgb), acoustic_streams=list(acoustic)))()
        return src

    def test_each_modality_resolves_to_its_own_pair_of_methods(self):
        src = self.source(thermal=['thermal_left'], rgb=['rgb_top'], acoustic=['acoustic_left'])
        self.assertEqual(src.modality_of('acoustic_left'), 'acoustic')
        self.assertEqual(src.modality_of('thermal_left'), 'thermal')
        self.assertEqual(src.modality_of('rgb_top'), 'rgb')
        self.assertEqual(src.modality_of('lidar_left'), 'lidar')

    def test_a_thermal_stream_is_thermal_even_though_it_is_a_camera(self):
        """The old chain tested `is_thermal` first for this reason; the table must keep that order."""
        src = self.source(thermal=['thermal_left'], rgb=['thermal_left', 'rgb_top'])
        self.assertEqual(src.modality_of('thermal_left'), 'thermal')

    def test_every_table_entry_names_methods_that_exist(self):
        from backend.sources.replay import ReplaySource
        for modality, (prepare, deliver) in ReplaySource.MODALITIES.items():
            self.assertTrue(callable(getattr(ReplaySource, prepare, None)), f'{modality}: {prepare}')
            self.assertTrue(callable(getattr(ReplaySource, deliver, None)), f'{modality}: {deliver}')

    def test_every_modality_a_stream_can_resolve_to_has_an_entry(self):
        from backend.sources.replay import MISSION_ITEM, ReplaySource
        src = self.source(thermal=['t'], rgb=['r'], acoustic=['a'], view=['presentation'])
        for stream in ('t', 'r', 'a', 'presentation', MISSION_ITEM, 'lidar_left'):
            self.assertIn(src.modality_of(stream), ReplaySource.MODALITIES, stream)


if __name__ == '__main__':
    unittest.main()
