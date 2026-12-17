"""Live channel to browser without Isaac Sim: publisher and control server, the backend, HTTP and SSE."""
from __future__ import annotations

import json
import threading
import time
import unittest
import urllib.error
import urllib.request

from backend.api.hub import BrowserClient
from backend.state import GatewayState
from portal_core import LivePublisher, LiveSource
from portal_core.config import load_config
from portal_core.live.control import ControlServer, IDLE, RUNNING, ack, next_state, parse_command
from tests.fixtures.live_session import (META, PRESETS, SPEED, SSEReader, free_port, instruments, live_settings, points,
                                         wait_until)
from tests.fixtures.repository import CFG, ROOT


class GatewayEndToEndTests(unittest.TestCase):
    def test_browser_disconnect_does_not_lose_scans_and_control_round_trips(self):
        from backend.app import Gateway
        from backend.api.server import make_server
        from backend.sources.live import LiveLink
        live_port, ctl_port, gw_port = free_port(), free_port(), free_port()
        settings = live_settings(port=live_port, control_port=ctl_port)
        pub = LivePublisher('127.0.0.1', live_port, 64, settings=settings)
        self.addCleanup(pub.close)
        pub.set_meta(META, epoch=1)
        ctl = ControlServer('127.0.0.1', ctl_port, poll_s=0.01)
        self.addCleanup(ctl.close)
        fused = []

        class Fusion:                                       # records what fusion receives
            processed, errors, background = 0, 0, None

            def __init__(self, on_result):
                self.on_result = on_result

            def new_epoch(self, meta, acq):
                pass

            def submit(self, scan, acq):
                fused.append((scan['stream'], scan['entry']['t_start']))
                self.on_result(dict(stream=scan['stream'], t_start=scan['entry']['t_start'], v_est=0.25), None, acq)

            def backlog(self):
                return 0

            def close(self):
                pass

        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments(), fusion_factory=Fusion)
        link = LiveLink(settings, g.on_message, g.on_connection, ack_timeout_s=2)
        server = make_server(g, '127.0.0.1', gw_port, ROOT / 'frontend', dict(source='live'), keepalive_s=0.2)
        threading.Thread(target=server.serve_forever, kwargs=dict(poll_interval=0.05), daemon=True).start()
        self.addCleanup(lambda: (server.shutdown(), server.server_close(), g.close()))
        g.start(link)
        self.assertTrue(pub.wait_for_subscriber(3))
        base = f'http://127.0.0.1:{gw_port}'
        b1 = SSEReader(base + '/api/events')
        self.assertTrue(wait_until(lambda: b1.kinds('snapshot')))
        sent = []
        for k in range(10):
            t = 0.1 * k
            pub.publish_scan('lidar_left', dict(t_start=t, t_end=t + 0.1), points(50, t))
            sent.append(('lidar_left', t))
            if k == 4:
                b1.close()                                    # browser disconnects mid-pass
                self.assertTrue(wait_until(lambda: g.hub.stats()['browsers'] == 0))
        self.assertTrue(wait_until(lambda: len(fused) == len(sent)))
        b2 = SSEReader(base + '/api/events')                  # and reconnects
        self.assertEqual(fused, sent)                         # fusion saw every scan, in order
        self.assertTrue(wait_until(lambda: b2.kinds('snapshot')))
        snap = b2.kinds('snapshot')[0]
        self.assertEqual(snap['pass_id'], 'pass_0001')
        self.assertEqual(snap['scans']['lidar_left']['t_start'], sent[-1][1])     # reconnect starts from current state

        def simulator():                                      # applies one command, then acknowledges
            for req in ctl.wait(3):
                cmd = parse_command(req.msg, presets=PRESETS, speed_choices=SPEED.choices, allow_unthrottled=True)
                req.reply(ack(cmd, ok=True, state=next_state(IDLE, cmd.cmd), epoch=2, pass_id='pass_0002'))
        threading.Thread(target=simulator, daemon=True).start()
        req = urllib.request.Request(base + '/api/control', data=json.dumps(dict(cmd='start')).encode(),
                                     headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=5) as r:
            a = json.loads(r.read())
        self.assertEqual((a['ok'], a['state'], a['pass_id']), (True, RUNNING, 'pass_0002'))
        bad = urllib.request.Request(base + '/api/control', data=json.dumps(dict(cmd='shutdown')).encode(),
                                     headers={'Content-Type': 'application/json'})
        with self.assertRaises(urllib.error.HTTPError) as cm:
            urllib.request.urlopen(bad, timeout=5)
        self.assertEqual(cm.exception.code, 400)
        with urllib.request.urlopen(base + '/', timeout=5) as r:      # the viewer page (2026-12-15 redesign: no
            self.assertIn(b'<script src="/frontend/app.js">', r.read())  # English UI text to look for)
        with urllib.request.urlopen(base + '/frontend/app.js', timeout=5) as r:
            entry = r.read()
        self.assertEqual(entry, (ROOT / 'frontend' / 'app.js').read_bytes())
        with urllib.request.urlopen(base + '/viewer/app.js', timeout=5) as r:   # former static prefix, kept as an alias
            self.assertEqual(r.read(), entry)
        for prefix in ('/frontend', '/viewer'):                       # neither prefix reaches outside the frontend directory
            for path in (f'{prefix}/../portal_core/config/loader.py', f'{prefix}/..%2F..%2Fconfig%2Fruntime.yaml'):
                with self.assertRaises(urllib.error.HTTPError):
                    urllib.request.urlopen(base + path, timeout=5)
        b2.close()


class LateEncodedFrameTests(unittest.TestCase):
    """A frame captured in epoch 1 but published after the epoch-2 meta (asynchronous JPEG encoding)
    keeps its capture identity end to end and is rejected by the gateway before cache or health counters change."""

    def test_late_frame_keeps_capture_identity_and_is_rejected(self):
        from backend.app import Gateway
        settings = live_settings()
        pub = LivePublisher('127.0.0.1', 0, 8, settings=settings)
        self.addCleanup(pub.close)
        pub.set_meta(META, epoch=1, generation='g1')
        src = LiveSource('127.0.0.1', pub.server.getsockname()[1], settings=settings)
        self.addCleanup(src.sock.close)
        self.assertTrue(pub.wait_for_subscriber(2))
        # Forced order: reset meta first, then the epoch-1 frame that was still in the encoder, then a current frame.
        pub.set_meta(dict(META, pass_id=None), epoch=2, generation='g1')
        pub.publish_frame(dict(generation='g1', epoch=1, pass_id='pass_0001', seq=40, sim_t=3.8, rendered_wall=time.time()), b'old')
        pub.publish_frame(dict(generation='g1', epoch=2, pass_id=None, seq=41, sim_t=None, rendered_wall=time.time()), b'new')
        threading.Thread(target=pub.close).start()
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        g.on_message(dict(type='meta', meta=src.manifest, epoch=src.epoch, generation=src.generation,
                          acq=dict(generation=src.generation, epoch=src.epoch)))
        frames = []
        for m in src.iter_messages():
            if m['type'] == 'frame':
                frames.append(m['acq'])
            g.on_message(m)
        self.assertEqual(frames, [dict(generation='g1', epoch=1), dict(generation='g1', epoch=2)])   # capture identity
        snap = g.snapshot()
        self.assertEqual((snap['epoch'], snap['frame']['seq']), (2, 41))       # only the current-epoch frame is cached
        self.assertEqual(snap['health']['devices']['presentation']['received'], 1)
        self.assertEqual(g.state.rejected['frame'], 1)


class RgbFrameRelay(unittest.TestCase):
    """A published RGB frame reaches the browser queue with its capture identity."""

    def test_live_identity_relay_and_per_stream_cache(self):
        cfg = load_config(environ={})
        pub = LivePublisher('127.0.0.1', 0, 8, settings=cfg.runtime.live)
        self.addCleanup(pub.close)
        meta = dict(devices={'rgb_top': dict(kind='rgb', profile=dict(fps=30))},
                    streams={'rgb_top': dict(kind='rgb'), 'presentation': dict(kind='presentation')})
        pub.set_meta(meta, epoch=2, generation='new')
        src = LiveSource('127.0.0.1', pub.server.getsockname()[1], settings=cfg.runtime.live)
        self.addCleanup(src.sock.close)
        src.sock.settimeout(3)
        pub.publish_frame(dict(stream='rgb_top', generation='old', epoch=2, seq=1, sim_t=1, rendered_wall=1), b'old')
        pub.publish_frame(dict(stream='rgb_top', generation='new', epoch=2, seq=2, sim_t=1.1, rendered_wall=1), b'new')
        messages = src.iter_messages()
        old, new = next(messages), next(messages)
        state = GatewayState('live', [], viewer_cfg=cfg.viewer)
        state.on_meta(meta, dict(generation='new', epoch=2))
        self.assertEqual(state.on_frame(old), [])
        self.assertEqual(state.on_frame(new)[0][1]['jpeg_b64'], 'bmV3')
        self.assertIsNone(state.last_frame)
        self.assertIn('rgb_top', state.snapshot()['frames'])
        self.assertEqual(state.health()['devices']['rgb_top']['nominal_hz'], 30)
        client = BrowserClient(dict(frame=3))
        client.push('frame', dict(stream='rgb_top'))
        client.push('frame', dict(stream='presentation'))
        self.assertEqual(len(client.q), 2)
