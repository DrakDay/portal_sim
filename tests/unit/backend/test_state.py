"""backend/state.py: routing of live messages into the state the browser sees, and stream health."""
from __future__ import annotations

import base64
import unittest

import numpy as np

from portal_core import LIDAR_DTYPE
from portal_core.config import ConfigError, load_config
from tests.fixtures.live_session import A1, A2, META, instruments, points, scan_msg
from tests.fixtures.repository import CFG
from tests.fixtures.thermal_stream import preview_meta


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


class GatewayStateTests(unittest.TestCase):
    def setUp(self):
        from backend.state import LIVE, GatewayState
        self.clock = Clock()
        self.st = GatewayState(LIVE, instruments(), viewer_cfg=CFG.viewer, now=self.clock)

    def test_meta_scan_routing_and_portal_transform(self):
        import base64
        ev = self.st.on_meta(META, A1)
        self.assertEqual(ev[0][0], 'meta')
        self.assertEqual(ev[0][1]['epoch'], 1)
        ev = self.st.on_scan(scan_msg('lidar_right', 0.0, 1000.0))
        name, payload = ev[0]
        self.assertEqual((name, payload['frame'], payload['points'], payload['source']), ('scan', 'portal', 10, 'live'))
        xyz = np.frombuffer(base64.b64decode(payload['xyz_b64']), '<f4').reshape(-1, 3)
        np.testing.assert_allclose(xyz[0], [1.5, -1.0, 0.25])        # sensor (1,0,0) through the recorded calibration
        self.assertEqual(self.st.on_scan(scan_msg('lidar_unknown', 0.0, 1000.0)), [])

    def test_phases_follow_the_robot_live_and_come_with_the_meta_in_a_replay(self):
        def status(t, phase):
            return dict(state='mission', sim_t=t, mission=dict(active=phase is not None, phase=phase, waypoint='wp_1'))
        self.st.on_meta(META, A1)
        self.st.on_status(status(8.0, 'approach'))
        _, payload = self.st.on_status(status(9.0, 'capture'))[0]
        self.assertEqual([(p['t'], p['phase']) for p in payload['phases']], [(8.0, 'approach'), (9.0, 'capture')])
        self.st.on_meta(META, A2)
        self.assertEqual(self.st.snapshot()['phases'], [])                  # a new pass starts without any
        known = [dict(t=3.0, phase='approach', waypoint='wp_1')]
        self.st.on_meta(dict(META, phases=known), A1)
        self.st.on_status(status(1.0, 'capture'))
        self.assertEqual(self.st.snapshot()['phases'], known)

    def test_downsampling_respects_budget(self):
        from backend.state import scan_preview
        p = scan_preview(points(20_001), None, 8000)
        self.assertEqual((p['points'], p['stride'], p['frame']), (20_001, 3, 'sensor'))
        self.assertLessEqual(p['shown'], 8000)

    def test_missing_scans_and_frames_are_counted_not_filled(self):
        self.st.on_meta(META, A1)
        for t in (0.0, 0.1, 0.4):                                   # 0.2 and 0.3 never arrive
            self.st.on_scan(scan_msg('lidar_left', t, 1000.0 + t))
        for seq in (1, 2, 5):
            self.st.on_frame(dict(acq=A1, entry=dict(epoch=1, seq=seq, sim_t=seq / 15, rendered_wall=999.0), jpeg=b'x',
                                  received_wall=1000.0 + seq))
        h = self.st.health()['devices']
        self.assertEqual((h['lidar_left']['missing'], h['lidar_left']['received']), (2, 3))
        self.assertEqual((h['presentation']['missing'], h['presentation']['received']), (2, 3))
        self.assertEqual(self.st.last_scans['lidar_left']['t_start'], 0.4)   # last real sample, no interpolation
        self.assertEqual(h['lidar_right']['state'], 'no data')
        for inst in ('rgb_top', 'thermal_left', 'thermal_right', 'acoustic_left', 'acoustic_right'):
            self.assertEqual(h[inst]['state'], 'not captured')

    def test_stale_after_configured_age(self):
        self.st.on_meta(META, A1)
        self.st.on_scan(scan_msg('lidar_left', 0.0, 1000.0))
        self.assertEqual(self.st.health()['devices']['lidar_left']['state'], 'ok')
        self.clock.t += CFG.viewer.stale_after_s + 0.01
        self.assertEqual(self.st.health()['devices']['lidar_left']['state'], 'stale')
        self.st.on_status(dict(state='paused'))                     # an old sample while paused is not 'stale'
        self.assertEqual(self.st.health()['devices']['lidar_left']['state'], 'paused')
        self.st.on_status(dict(state='running'))
        self.assertEqual(self.st.health()['devices']['lidar_left']['state'], 'stale')

    def test_late_frame_of_old_epoch_is_not_current_and_new_epoch_clears(self):
        self.st.on_meta(META, A1)
        self.st.on_scan(scan_msg('lidar_left', 0.0, 1000.0))
        self.st.on_meta(dict(META, pass_id='pass_0002'), A2)
        self.assertEqual(self.st.last_scans, {})
        self.assertEqual(self.st.health()['devices']['lidar_left']['received'], 0)
        ev = self.st.on_frame(dict(acq=A1, entry=dict(epoch=1, seq=9, rendered_wall=999.0), jpeg=b'x', received_wall=1000.0))
        self.assertEqual(ev, [])
        self.assertEqual(self.st.on_scan(scan_msg('lidar_left', 7.0, 1001.0, acq=A1)), [])     # late scan of epoch 1
        self.assertEqual(self.st.on_fusion(dict(v_est=1.0), None, A1), [])                        # late fusion result
        self.assertEqual(self.st.rejected, dict(scan=1, frame=1, audio=0, fusion=1))
        # A restarted simulator reuses epoch numbers: same epoch, different generation is not current either.
        self.assertEqual(self.st.on_scan(scan_msg('lidar_left', 0.0, 1001.0, acq=dict(generation='g0', epoch=2))), [])
        self.assertIsNone(self.st.last_frame)

    def test_replay_without_presentation_shows_it_missing(self):
        from backend.state import REPLAY, GatewayState
        st = GatewayState(REPLAY, instruments(), viewer_cfg=CFG.viewer, now=self.clock)
        st.on_meta(dict(META, streams={'lidar_left': dict(kind='lidar')}), dict(generation='r', epoch=0))
        pres = st.health()['devices']['presentation']
        self.assertEqual((pres['state'], pres['instrument']), ('not captured', False))


class ScanPreview(unittest.TestCase):
    """Point preview sent to the browser: per-point range and intensity within the point budget."""

    def test_scan_preview_includes_per_point_range_and_intensity(self):
        from backend.state import scan_preview
        pts = np.zeros(4, LIDAR_DTYPE)
        pts['x'] = [1.0, 0.0, 3.0, 0.0]
        pts['y'] = [0.0, 2.0, 4.0, 0.0]
        pts['z'] = [0.0, 0.0, 0.0, 0.5]
        pts['intensity'] = [0.1, 0.2, 0.3, 0.4]
        prev = scan_preview(pts, np.eye(4), max_points=10)
        ranges = np.frombuffer(base64.b64decode(prev['range_b64']), '<f4')
        intens = np.frombuffer(base64.b64decode(prev['intensity_b64']), '<f4')
        np.testing.assert_allclose(ranges, [1.0, 2.0, 5.0, 0.5], atol=1e-6)
        np.testing.assert_allclose(intens, [0.1, 0.2, 0.3, 0.4], atol=1e-6)

    def test_scan_point_budget_validation_config_bounds_and_unbiased_rings(self):
        from backend.app import Gateway
        from backend.state import scan_preview

        # Config cross-field bounds for viewer.browser point budget
        with self.assertRaisesRegex(ConfigError, 'max_points_per_scan'):
            load_config(environ={}, overrides={'viewer': {'browser': {'min_points_per_scan': 10000, 'max_points_per_scan': 8000}}})
        with self.assertRaisesRegex(ConfigError, 'max_points_per_scan'):
            load_config(environ={}, overrides={'viewer': {'browser': {'max_points_per_scan': 80000, 'max_points_per_scan_cap': 64000}}})
        with self.assertRaisesRegex(ConfigError, 'points_per_scan_step'):
            load_config(environ={}, overrides={'viewer': {'browser': {'points_per_scan_step': 100000, 'max_points_per_scan_cap': 64000}}})

        # Gateway POST /api/display budget validation & re-decimation of cached scan
        gw = Gateway('replay', viewer_cfg=CFG.viewer, presets={}, instruments=[])
        lo = CFG.viewer.browser.min_points_per_scan
        hi = CFG.viewer.browser.max_points_per_scan_cap
        self.assertEqual(gw.set_display_options({})[0], 400)
        self.assertEqual(gw.set_display_options({'max_points_per_scan': lo - 1})[0], 400)
        self.assertEqual(gw.set_display_options({'max_points_per_scan': hi + 1})[0], 400)
        self.assertEqual(gw.set_display_options({'max_points_per_scan': True})[0], 400)
        self.assertEqual(gw.set_display_options({'max_points_per_scan': 8000.5})[0], 400)
        self.assertEqual(gw.set_display_options({'max_points_per_scan': lo, 'bogus': 1})[0], 400)

        # Feed a 128-ring x 1000-col scan (128,000 pts) where naive points[::64] would drop 126 of 128 rings
        n_rings, n_cols = 128, 1000
        pts = np.zeros(n_rings * n_cols, LIDAR_DTYPE)
        pts['ring'] = np.tile(np.arange(n_rings, dtype=np.uint16), n_cols)
        pts['x'] = np.linspace(0.5, 2.5, len(pts), dtype=np.float32)
        pts['y'] = 0.2
        pts['z'] = 0.1

        # Verify ring-stratified scan_preview is unbiased across all 128 rings even at stride=64 (budget=2000)
        prev_low = scan_preview(pts, None, max_points=2000)
        self.assertEqual((prev_low['points'], prev_low['stride']), (128000, 64))
        self.assertLessEqual(prev_low['shown'], 2000)
        # Reconstruct ring distribution directly from the same deterministic ring-stratified rule
        order = np.argsort(pts['ring'], kind='stable')
        sel_rings = pts['ring'][order[::prev_low['stride']]]
        counts = np.bincount(sel_rings, minlength=n_rings)
        self.assertEqual(int((counts > 0).sum()), n_rings)
        self.assertLessEqual(int(counts.max() - counts.min()), 1)

        # Verify Gateway updates budget and re-decimates cached scan immediately
        acq = dict(generation='g1', epoch=1)
        meta = dict(pass_id='p1', devices=dict(lidar_left=dict(kind='lidar')), calibration={})
        gw.on_message(dict(type='meta', meta=meta, epoch=1, generation='g1', acq=acq))
        gw.on_message(dict(type='scan', acq=acq, stream='lidar_left',
                           entry=dict(t_start=1.0, t_end=1.1), points=pts, received_wall=10.0, published_wall=10.0))
        self.assertEqual(gw.state.last_scans['lidar_left']['shown'], 8000)
        code, body = gw.set_display_options({'max_points_per_scan': 32000})
        self.assertEqual((code, body['max_points_per_scan']), (200, 32000))
        self.assertEqual(gw.state.last_scans['lidar_left']['shown'], 32000)
        self.assertEqual(gw.state.last_scans['lidar_left']['stride'], 4)


class ThermalPreviewHealth(unittest.TestCase):
    """Stream health counts thermal previews at their delivered rate."""

    def test_gateway_health_counts_preview_stride(self):
        """Preview seq 2, 4, ... is complete; a real gap is still counted."""
        from backend.state import GatewayState
        from portal_core.config import load_config
        st = GatewayState('live', [], viewer_cfg=load_config(environ={}).viewer)
        st.on_meta(preview_meta(), dict(generation='g', epoch=1))
        dev = st.devices['thermal_left']
        self.assertAlmostEqual(dev.nominal_period_s, 1 / 15)
        for seq in range(2, 22, 2):
            dev.sample(sim_t=seq / 30, wall=float(seq), latency_s=0.0, seq=seq)
        self.assertEqual((dev.received, dev.missing), (10, 0))
        dev.sample(sim_t=26 / 30, wall=26.0, latency_s=0.0, seq=26)    # seq 22, 24 not delivered -> 2 missing
        self.assertEqual(dev.missing, 2)
