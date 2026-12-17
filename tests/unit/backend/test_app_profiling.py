"""backend/app.py with the profiler: profile events for the performance page and the spans of the gateway path."""
from __future__ import annotations

import tempfile
import threading
import time
import unittest

from portal_core import profiling
from portal_core.config import load_config
from portal_core.profiling import live_stats as pl
from tests.fixtures.live_session import A1, META, PRESETS, instruments, scan_msg, wait_until
from tests.fixtures.repository import CFG, ROOT


PANEL = CFG.viewer.profile_panel


class GatewayProfileEvents(unittest.TestCase):
    def gateway(self):
        from backend.app import Gateway
        return Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())

    def test_status_profile_block_is_relayed_not_forwarded(self):
        g = self.gateway()
        client = g.hub.connect()
        block = dict(window_s=5.0, steps=None, spans={}, latency={}, counters={}, process='sim', session='s1')
        g.on_message(dict(type='status', status=dict(state='running', profile=block), received_wall=time.time(),
                          published_wall=time.time()))
        status = next(p for e, p in iter(lambda: client.get(0), None) if e == 'status')
        self.assertNotIn('profile', status)
        payload = g.profile_payload()
        self.assertFalse(payload['recording'])                # this gateway does not profile; the simulator does
        self.assertIsNone(payload['gateway'])
        self.assertEqual(payload['sim']['session'], 's1')
        self.assertIn('received_age_s', payload['sim'])
        self.assertTrue(g.maybe_publish_profile(now=100.0))
        self.assertFalse(g.maybe_publish_profile(now=100.2))  # publish_hz
        events = [e for e, _ in iter(lambda: client.get(0), None)]
        self.assertEqual(events.count('profile'), 1)

    def test_nothing_published_without_profiling(self):
        g = self.gateway()
        self.assertIsNone(g.profile_payload())
        self.assertFalse(g.maybe_publish_profile())

    def test_stale_simulator_snapshot_is_dropped(self):
        g = self.gateway()
        g.sim_profile = (dict(process='sim'), 0.0)
        self.assertIsNone(g.profile_payload(now=PANEL.window_s + PANEL.stale_after_s + 1.0))

    def test_gateway_session_statistics(self):
        with tempfile.TemporaryDirectory() as tmp:
            env = dict(PORTAL_SIM_PROFILING_ENABLED='1', PORTAL_SIM_PROFILING_SESSION='gw',
                       PORTAL_SIM_PROFILING_GPU_SAMPLE_HZ='0', PORTAL_SIM_PROFILING_PROCESS_SAMPLE_HZ='0',
                       PORTAL_SIM_PROFILING_OUTPUT_DIR=tmp)
            s = profiling.start_from_config('gateway', load_config(environ=env))
            try:
                g = self.gateway()
                pl.attach(s, PANEL)                           # backend/__main__.py attaches when the session starts
                profiling.get().latency('scan.publish_to_gateway', 3.0)
                payload = g.profile_payload()
                self.assertTrue(payload['recording'])
                self.assertEqual(payload['session'], 'gw')
                self.assertEqual(payload['gateway']['latency']['scan.publish_to_gateway']['count'], 1)
                self.assertEqual(payload['gateway']['segments'], [])          # no complete path in the window yet
                self.assertEqual(g.sim_status(), dict(enabled=False))      # no launcher in this gateway
            finally:
                s.close()


class GatewayProfiling(unittest.TestCase):
    """Profiler on: gateway spans, queue waits, latency names and the SSE writer; off: payloads unchanged."""

    def make_gateway(self):
        from unittest.mock import patch

        import backend.fusion_worker as fw
        from backend.app import Gateway

        class FakeFusion:
            _source_index = {'lidar_left': 0}

            def __init__(self, *a, **k):
                pass

            def process(self, scan):
                return dict(stream=scan['stream'], t_start=scan['entry']['t_start'], t_end=scan['entry']['t_end'],
                            points=10, foreground=3, v_scan=-0.25, v_est=-0.25, accumulated=3, proc_s=0.001,
                            latency_s=0.001)

            def cart_cloud(self):
                import numpy as np
                return np.zeros((0, 4))

        cfg = CFG.as_dict()
        portal = dict(cart=dict(width_y=1.0, height=0.3), envelope=cfg['portal']['envelope'])
        patcher = patch.object(fw, 'OnlineLidarFusion', FakeFusion)
        patcher.start()
        self.addCleanup(patcher.stop)
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments(),
                    fusion_factory=lambda cb: fw.FusionWorker(cfg['sensors']['lidar'], cfg['fusion'], portal, None,
                                                              cloud_every_scans=1, cloud_max_points=10, on_result=cb))
        self.addCleanup(g.fusion.close)
        return g

    def feed(self, g, wall):
        g.on_message(dict(type='meta', meta=META, epoch=1, acq=A1))
        g.on_message(scan_msg('lidar_left', 1.0, wall))        # published 2 ms before received
        g.on_message(dict(type='frame', acq=A1, entry=dict(stream='presentation', epoch=1, generation='g1', seq=1,
                                                           sim_t=1.0, rendered_wall=wall - 0.050), jpeg=b'\xff\xd8',
                          received_wall=wall, published_wall=wall - 0.010))

    def test_disabled_leaves_payloads_and_headers_unchanged(self):
        import time as _t

        g = self.make_gateway()
        client = g.hub.connect()
        self.feed(g, _t.time())
        self.assertTrue(wait_until(lambda: g.snapshot().get('fusion') is not None))
        fusion = g.snapshot()['fusion']
        self.assertNotIn('_origin_wall', fusion)
        while (item := client.get_entry(0)) is not None:
            self.assertEqual(set(item[2]) - {'_key'}, {'type', 'event'})

    def test_enabled_records_gateway_path(self):
        import time as _t

        p = profiling.Profiler('gateway', capacity=10_000)
        prev = profiling.install(p)
        self.addCleanup(profiling.install, prev)
        g = self.make_gateway()
        client = g.hub.connect()
        wall = _t.time()
        self.feed(g, wall)
        self.assertTrue(wait_until(lambda: g.snapshot().get('fusion') is not None))
        self.assertNotIn('_origin_wall', g.snapshot()['fusion'])          # popped before reaching browsers
        headers = {}
        while (item := client.get_entry(0)) is not None:
            headers.setdefault(item[0], item[2])
        self.assertEqual(headers['scan']['origin']['name'], 'scan.publish_to_sse')
        fo = headers['frame']['origin']
        self.assertEqual((fo['name'], fo['path'], fo['start'], fo['published'], fo['received']),
                         ('frame.presentation.render_to_sse', 'presentation', wall - 0.050, wall - 0.010, wall))
        self.assertGreaterEqual(fo['queued'], wall - 1.0)
        self.assertEqual((headers['fusion']['origin']['name'], headers['fusion']['origin']['path']),
                         ('fusion.scan_publish_to_sse', 'fusion'))
        self.assertEqual(headers['fusion']['origin']['received'], wall)          # the scan's gateway arrival
        self.assertIn('t_push_ns', headers['scan'])
        ev = p.drain()
        spans = {e[1] for e in ev if e[0] == 'X'}
        self.assertTrue({'gw.message.scan', 'gw.message.frame', 'gw.lock_wait', 'fusion.queue_wait.scan',
                         'fusion.queue_wait.meta', 'fusion.process'} <= spans, spans)
        lat = {e[1]: e[6]['ms'] for e in ev if e[0] == 'C' and e[2] == profiling.LATENCY}
        self.assertAlmostEqual(lat['scan.publish_to_gateway'], 2.0, places=3)
        self.assertAlmostEqual(lat['frame.presentation.render_to_gateway'], 50.0, places=3)
        self.assertAlmostEqual(lat['frame.presentation.publish_to_gateway'], 10.0, places=3)
        self.assertIn('scan.publish_to_fusion_result', lat)

    def test_sse_writer_records_write_queue_and_latency(self):
        import http.client
        import socket

        from backend.api.server import make_server
        p = profiling.Profiler('gateway', capacity=10_000)
        prev = profiling.install(p)
        self.addCleanup(profiling.install, prev)
        g = self.make_gateway()
        with socket.socket() as s:
            s.bind(('127.0.0.1', 0))
            port = s.getsockname()[1]
        server = make_server(g, '127.0.0.1', port, ROOT / 'frontend', {}, keepalive_s=0.05)
        t = threading.Thread(target=server.serve_forever, kwargs=dict(poll_interval=0.05), daemon=True)
        t.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('GET', '/api/events')
        resp = conn.getresponse()
        resp.readline()                                        # event: snapshot
        self.assertTrue(wait_until(lambda: len(g.hub.clients) == 1))
        import time as _t
        t0 = _t.time()
        with g.lock:
            g._publish([('status', dict(state='idle'))],
                       dict(tag='status.publish', start=t0 - 0.020, published=t0 - 0.020, received=t0 - 0.015,
                            paths={'status': 'status'}))
        seen = b''
        deadline = _t.monotonic() + 5
        while b'event: status' not in seen and _t.monotonic() < deadline:
            seen += resp.readline()
        conn.close()
        self.assertIn(b'event: status', seen)
        self.assertTrue(wait_until(lambda: any(e[1] == 'status.publish_to_sse' for e in list(p.events))))
        ev = list(p.events)
        self.assertTrue(any(e[0] == 'X' and e[1] == 'sse.write.status' and e[6]['bytes'] > 0 for e in ev))
        self.assertTrue(any(e[0] == 'X' and e[1] == 'sse.queue.status' for e in ev))
        ms = next(e[6]['ms'] for e in ev if e[1] == 'status.publish_to_sse')
        self.assertGreaterEqual(ms, 19.9)                       # lower bound only: the stamp is 20 ms old when pushed
        self.assertTrue(wait_until(lambda: any(e[1] == 'seg.status.total' for e in list(p.events))))
        seg = {e[1]: e[6]['ms'] for e in list(p.events) if e[1].startswith('seg.status.')}
        self.assertEqual(set(seg), {'seg.status.transport', 'seg.status.gateway', 'seg.status.push', 'seg.status.total'})
        self.assertAlmostEqual(seg['seg.status.transport'], 5.0, places=3)        # received - published
        self.assertAlmostEqual(seg['seg.status.transport'] + seg['seg.status.gateway'] + seg['seg.status.push'],
                               seg['seg.status.total'], places=6)                 # the segments add up to the total
        self.assertIsNotNone(CFG)
