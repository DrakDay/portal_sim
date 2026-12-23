"""backend/profile_history.py: saved profiler sessions for the performance page."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from portal_core import profiling
from portal_core.profiling import analysis
from tests.fixtures.live_session import PRESETS, instruments
from tests.fixtures.profile_sessions import synthetic_session
from tests.fixtures.repository import CFG, ROOT


class History(unittest.TestCase):
    def setUp(self):
        from backend.profile_history import ProfileHistory
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        synthetic_session(self.root)                                         # -> <root>/sess
        (self.root / 'empty_dir').mkdir()
        self.h = ProfileHistory(self.root, current_session=lambda: 'sess')

    def test_list_detail_compare_trace(self):
        L = self.h.list()
        self.assertEqual([s['session'] for s in L['sessions']], ['sess'])     # directories without chunks are skipped
        s = L['sessions'][0]
        self.assertTrue(s['recording'])
        self.assertEqual(s['processes'], ['gateway', 'sim'])
        self.assertEqual(s['passes'], [dict(pass_id='pass_0001', start_us=0.0, duration_s=0.42, complete=True)])
        d = self.h.detail('sess', 'pass_0001')
        self.assertEqual((d['session'], d['pass_id'], len(d['series']['ms'])), ('sess', 'pass_0001', 4))
        c = self.h.compare('sess', 'pass_0001', 'sess', None)
        self.assertEqual(c['a']['pass_id'], 'pass_0001')
        self.assertEqual(self.h.trace('sess', None)['otherData']['session'], 'sess')

    def test_names_are_validated_and_confined(self):
        for bad in ('../sess', 'a/b', '', 'x y', None):
            with self.assertRaises(ValueError):
                self.h.detail(bad, None)
        with self.assertRaises(FileNotFoundError):
            self.h.detail('nosuch', None)
        with self.assertRaises(FileNotFoundError):
            self.h.detail('empty_dir', None)

    def test_cache_reloads_a_growing_session(self):
        first = self.h.load('sess')
        self.assertIs(self.h.load('sess'), first)
        extra = dict(traceEvents=[dict(ph='i', name='pass_start', cat='sim', ts=2e6, pid=1, tid=10, s='t',
                                       args=dict(pass_id='pass_0002'))], otherData=dict(process='sim', pid=1))
        (self.root / 'sess' / f'sim-1-0002{profiling.TRACE_SUFFIX}').write_text(json.dumps(extra), encoding='utf-8')
        self.assertIsNot(self.h.load('sess'), first)
        self.assertIn('pass_0002', [p['pass_id'] for p in self.h.list()['sessions'][0]['passes']])

    def test_the_list_reads_a_session_once_and_keeps_the_open_one_loaded(self):
        opened = self.h.load('sess')
        with mock.patch.object(analysis, 'load_session', wraps=analysis.load_session) as read:
            first = self.h.list()
            self.assertEqual(self.h.list(), first)
            self.assertEqual(read.call_count, 1)
        self.assertIs(self.h.load('sess'), opened)

    def test_http_routes(self):
        import http.client
        import socket
        import threading

        from backend.app import Gateway
        from backend.api.server import make_server
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        g.profile_history = self.h
        with socket.socket() as sk:
            sk.bind(('127.0.0.1', 0))
            port = sk.getsockname()[1]
        server = make_server(g, '127.0.0.1', port, ROOT / 'frontend', {}, keepalive_s=0.05)
        threading.Thread(target=server.serve_forever, kwargs=dict(poll_interval=0.05), daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)

        def get(path):
            conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
            conn.request('GET', path)
            r = conn.getresponse()
            body, headers = r.read(), dict(r.getheaders())
            conn.close()
            return r.status, json.loads(body), headers
        st, body, _ = get('/api/profiles')
        self.assertEqual((st, body['sessions'][0]['session']), (200, 'sess'))
        st, body, _ = get('/api/profiles/detail?session=sess&pass=pass_0001')
        self.assertEqual((st, len(body['series']['ms'])), (200, 4))
        st, body, headers = get('/api/profiles/trace?session=sess&pass=pass_0001')
        self.assertEqual(st, 200)
        self.assertIn('sess_pass_0001.trace.json', headers['Content-Disposition'])
        self.assertEqual(get('/api/profiles/detail?session=nosuch')[0], 404)
        self.assertEqual(get('/api/profiles/detail?session=..%2Fx')[0], 400)
        self.assertEqual(get('/api/profiles/detail?session=sess&pass=pass_9999')[0], 400)
        self.assertEqual(get('/api/profiles/detail')[0], 400)                 # session missing
        st, body, _ = get('/api/profiles/compare?a=sess&a_pass=pass_0001&b=sess&b_pass=')
        self.assertEqual((st, body['b']['pass_id']), (200, None))
