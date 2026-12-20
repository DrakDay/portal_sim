"""backend/api/server.py: the HTTP and SSE server on a loopback port."""
from __future__ import annotations

import threading
import unittest

from tests.fixtures.live_session import A1, A2, META, PRESETS, SSEReader, free_port, instruments, scan_msg, wait_until
from tests.fixtures.repository import CFG, ROOT


class AtomicSubscribeTests(unittest.TestCase):
    """A reconnecting browser gets a snapshot plus exactly the later events (none replayed, none missed)."""

    def test_events_racing_a_reconnect_are_not_replayed_over_the_snapshot(self):
        from backend.app import Gateway
        from backend.api.server import make_server
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        g.on_message(dict(type='meta', meta=META, epoch=1, acq=A1))
        g.on_message(scan_msg('lidar_right', 0.0, 1000.0))
        g.on_message(scan_msg('lidar_left', 0.0, 1000.0))
        port = free_port()
        server = make_server(g, '127.0.0.1', port, ROOT / 'frontend', dict(source='live'), keepalive_s=0.2)
        threading.Thread(target=server.serve_forever, kwargs=dict(poll_interval=0.05), daemon=True).start()
        self.addCleanup(lambda: (server.shutdown(), server.server_close()))
        started = threading.Event()
        n_left = CFG.viewer.browser.queues.scan + 1           # more than the browser scan queue holds

        def new_epoch_traffic():                           # a reset and new samples racing the reconnect
            started.set()
            g.on_message(dict(type='meta', meta=dict(META, pass_id='pass_0002'), epoch=2, acq=A2))
            g.on_message(scan_msg('lidar_right', 0.0, 1001.0, acq=A2))
            for k in range(n_left):
                g.on_message(scan_msg('lidar_left', 0.1 * k, 1001.0 + k, acq=A2))

        connect = g.hub.connect
        racer = threading.Thread(target=new_epoch_traffic)

        def connect_while_racing():                        # traffic right after the browser queue is registered
            client = connect()
            racer.start()
            self.assertTrue(started.wait(5))
            racer.join(0.3)                                # finishes unless the snapshot boundary holds it back
            return client

        g.hub.connect = connect_while_racing
        browser = SSEReader(f'http://127.0.0.1:{port}/api/events')
        self.addCleanup(browser.close)
        racer.join(5)
        self.assertTrue(wait_until(lambda: browser.kinds('snapshot') and any(
            e == 'scan' and p['stream'] == 'lidar_left' and p['t_start'] == round(0.1 * (n_left - 1), 10)
            for e, p in browser.events)))
        snap = browser.kinds('snapshot')[0]
        after = browser.events[[e for e, _ in browser.events].index('snapshot') + 1:]
        # Apply the stream the way the viewer does (a meta starts a new acquisition) and compare with the gateway.
        state = dict(epoch=snap['epoch'], scans=set(snap['scans']))
        for e, p in after:
            if e == 'meta':
                state = dict(epoch=p['epoch'], scans=set())
            elif e == 'scan' and p['epoch'] == state['epoch']:
                state['scans'].add(p['stream'])
        current = g.snapshot()
        self.assertEqual(state['epoch'], current['epoch'])
        self.assertEqual(sorted(state['scans']), sorted(current['scans']), 'a cached sample was lost on reconnect')
        self.assertEqual([p['epoch'] for e, p in after if e == 'meta'], [2] if snap['epoch'] == 1 else [],
                         'an event already in the snapshot was replayed')


class ProfileRouteTests(unittest.TestCase):
    """/api/profiles/* over real HTTP: the statuses and payloads are the ones the chain produced.

    The routes were folded into GET_ROUTES in Commit 4.1 (2026-12-20) and their domain errors are now
    mapped in one place; these drive the server so the mapping is tested where it runs, not in isolation.
    """

    def serve(self, gateway):
        from backend.api.server import make_server
        port = free_port()
        server = make_server(gateway, '127.0.0.1', port, ROOT / 'frontend', dict(source='live'), keepalive_s=0.2)
        threading.Thread(target=server.serve_forever, kwargs=dict(poll_interval=0.05), daemon=True).start()
        self.addCleanup(lambda: (server.shutdown(), server.server_close()))
        return port

    def gateway(self, history=None):
        from backend.app import Gateway
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        g.profile_history = history
        return g

    def get(self, port, path):
        import json
        import urllib.error
        import urllib.request
        try:
            with urllib.request.urlopen(f'http://127.0.0.1:{port}{path}', timeout=5) as r:
                return r.status, json.loads(r.read()), dict(r.headers)
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read()), dict(exc.headers)

    def test_each_route_reaches_its_own_reader_method(self):
        class History:
            def list(self):
                return dict(sessions=['s1'])

            def detail(self, session, pass_name):
                return dict(detail=session, pass_name=pass_name)

            def compare(self, a, a_pass, b, b_pass):
                return dict(a=a, a_pass=a_pass, b=b, b_pass=b_pass)

            def trace(self, session, pass_name):
                return dict(trace=session)

        port = self.serve(self.gateway(History()))
        self.assertEqual(self.get(port, '/api/profiles')[:2], (200, dict(sessions=['s1'])))
        self.assertEqual(self.get(port, '/api/profiles/detail?session=s1')[:2],
                         (200, dict(detail='s1', pass_name=None)))
        self.assertEqual(self.get(port, '/api/profiles/detail?session=s1&pass=p2')[:2],
                         (200, dict(detail='s1', pass_name='p2')))
        self.assertEqual(self.get(port, '/api/profiles/compare?a=x&b=y&b_pass=p')[:2],
                         (200, dict(a='x', a_pass=None, b='y', b_pass='p')))

    def test_a_trace_download_keeps_its_filename_header(self):
        class History:
            def trace(self, session, pass_name):
                return dict(trace=session)

        port = self.serve(self.gateway(History()))
        code, body, headers = self.get(port, '/api/profiles/trace?session=s1&pass=p2')
        self.assertEqual((code, body), (200, dict(trace='s1')))
        self.assertEqual(headers['Content-Disposition'], 'attachment; filename="s1_p2.trace.json"')

    def test_a_missing_session_is_404_and_a_missing_parameter_is_400(self):
        class History:
            def list(self):
                raise FileNotFoundError('the profile directory is gone')

            def detail(self, session, pass_name):
                raise FileNotFoundError(f'no saved session {session}')

            def compare(self, a, a_pass, b, b_pass):
                raise ValueError('a and b name the same session')

        port = self.serve(self.gateway(History()))
        code, body, _ = self.get(port, '/api/profiles/detail?session=nope')
        self.assertEqual((code, body), (404, dict(error='no saved session nope')))
        code, body, _ = self.get(port, '/api/profiles/detail')         # KeyError: no session in the query
        self.assertEqual(code, 400)
        self.assertIn('KeyError', body['error'])
        code, body, _ = self.get(port, '/api/profiles/compare?a=x&b=x')
        self.assertEqual(code, 400)
        self.assertIn('a and b name the same session', body['error'])
        self.assertEqual(self.get(port, '/api/profiles')[0], 404)

    def test_a_gateway_without_a_history_reader_says_so_on_every_route(self):
        port = self.serve(self.gateway(None))
        for path in ('/api/profiles', '/api/profiles/detail?session=s', '/api/profiles/compare?a=x&b=y',
                     '/api/profiles/trace?session=s'):
            code, body, _ = self.get(port, path)
            self.assertEqual(code, 404, path)
            self.assertEqual(body, dict(error='profile history is not available in this gateway'), path)

    def test_an_unknown_profiles_path_is_not_found(self):
        port = self.serve(self.gateway(None))
        self.assertEqual(self.get(port, '/api/profiles/nonsense')[:2], (404, dict(error='not found')))
