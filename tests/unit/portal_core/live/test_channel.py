"""portal_core/live/channel.py: publisher, subscriber queue and source over a loopback socket."""
from __future__ import annotations

import socket
import threading
import time
import unittest
from dataclasses import replace

import numpy as np

from portal_core import LIDAR_DTYPE, LivePublisher, LiveSource
from portal_core.config import load_config
from portal_core.config.schema.runtime import ISAAC_PYTHON_SERVER_PORT
from portal_core.live import SubscriberQueue, check_loopback
from portal_core.live.control import ControlClient, ControlServer
from portal_core.sensors.acoustic import block_entry
from tests.fixtures.lidar_recording import lidar_points
from tests.fixtures.live_session import META, live_settings, points


class ProtocolTests(unittest.TestCase):
    def test_frames_never_evict_scans_and_meta_is_never_dropped(self):
        q = SubscriberQueue(dict(scan=2, frame=1, status=1))
        q.push(dict(type='meta'))
        for i in range(3):
            q.push(dict(type='scan', i=i))
        for i in range(4):
            q.push(dict(type='frame', i=i))
        q.push(dict(type='meta', epoch=2))
        kinds = [q.pop()[0] for _ in range(len(q))]
        self.assertEqual([h['type'] for h in kinds], ['meta', 'scan', 'scan', 'frame', 'meta'])
        self.assertEqual([h.get('i') for h in kinds if h['type'] == 'scan'], [1, 2])       # oldest scan dropped
        self.assertEqual([h.get('i') for h in kinds if h['type'] == 'frame'], [3])         # newest frame kept
        self.assertEqual(q.dropped, dict(scan=1, frame=3, status=0))

    def test_latest_wins_key_never_evicts_another_stream(self):
        q = SubscriberQueue(dict(scan=4))
        q.push(dict(type='scan', i='r0'), key='right')
        for i in range(6):
            q.push(dict(type='scan', i=f'l{i}'), key='left')
        got = [q.pop()[0]['i'] for _ in range(len(q))]
        self.assertEqual(got, ['r0', 'l5'])                # the only right sample survives; left keeps its latest
        self.assertEqual(q.dropped['scan'], 5)

    def test_keyed_streams_are_not_bounded_together(self):
        q = SubscriberQueue(dict(frame=2))
        for i in range(3):
            for stream in ('a', 'b', 'c'):
                q.push(dict(type='frame', i=f'{stream}{i}'), key=stream)
        self.assertEqual([q.pop()[0]['i'] for _ in range(len(q))], ['a2', 'b2', 'c2'])

    def test_round_trip_all_message_kinds_and_new_epoch_in_order(self):
        settings = live_settings()
        pub = LivePublisher('127.0.0.1', 0, 8, settings=settings)
        self.addCleanup(pub.close)
        pub.set_meta(META, epoch=1)
        pub.publish_status(dict(state='idle'))
        src = LiveSource('127.0.0.1', pub.server.getsockname()[1], settings=settings)
        self.addCleanup(src.sock.close)
        self.assertEqual((src.manifest['pass_id'], src.epoch), ('pass_0001', 1))
        self.assertTrue(pub.wait_for_subscriber(2))
        pub.publish_scan('lidar_left', dict(t_start=0.0, t_end=0.1), points())
        pub.publish_frame(dict(epoch=1, seq=1, rendered_wall=time.time()), b'\xff\xd8jpeg')
        pub.set_meta(dict(META, pass_id='pass_0002'), epoch=2)
        pub.publish_scan('lidar_left', dict(t_start=0.0, t_end=0.1), points())
        threading.Thread(target=pub.close).start()
        msgs = list(src.iter_messages())
        self.assertEqual([m['type'] for m in msgs], ['status', 'scan', 'frame', 'meta', 'scan'])
        self.assertEqual(msgs[0]['status']['state'], 'idle')                     # latest status replayed on connect
        self.assertEqual(msgs[2]['jpeg'], b'\xff\xd8jpeg')
        self.assertEqual((msgs[3]['meta']['pass_id'], msgs[3]['epoch']), ('pass_0002', 2))
        self.assertEqual(msgs[4]['points'].dtype, LIDAR_DTYPE)

    def test_an_audio_block_arrives_bit_exact_with_its_acquisition(self):
        settings = live_settings()
        pub = LivePublisher('127.0.0.1', 0, 8, settings=settings)
        self.addCleanup(pub.close)
        pub.set_meta(META, epoch=1)
        src = LiveSource('127.0.0.1', pub.server.getsockname()[1], settings=settings)
        self.addCleanup(src.sock.close)
        self.assertTrue(pub.wait_for_subscriber(2))
        samples = np.random.default_rng(0).normal(size=(4, 50)).astype(np.float32)
        entry = dict(block_entry(3, 1.5, samples, 1000), generation='g', epoch=1)
        pub.publish_audio('acoustic_left', entry, samples)
        with self.assertRaises(ValueError):
            pub.publish_audio('acoustic_left', entry, samples[:3])
        threading.Thread(target=pub.close).start()
        (m,) = src.iter_messages()
        self.assertEqual((m['type'], m['stream'], m['entry'], m['acq']['epoch']), ('audio', 'acoustic_left', entry, 1))
        np.testing.assert_array_equal(m['samples'], samples)

    def test_meta_is_allowlisted(self):
        pub = LivePublisher('127.0.0.1', 0, 8, settings=live_settings())
        self.addCleanup(pub.close)
        pub.set_meta(dict(META, plan=dict(defects=[]), resolved_config={}), epoch=1)
        self.assertNotIn('plan', pub.meta)
        self.assertNotIn('resolved_config', pub.meta)

    def test_loopback_and_python_server_port_are_enforced(self):
        for host, port in (('0.0.0.0', 9000), ('192.168.1.2', 9000), ('127.0.0.1', ISAAC_PYTHON_SERVER_PORT)):
            with self.assertRaises(ValueError):
                check_loopback(host, port, 'x')
        with self.assertRaises(ValueError):
            ControlServer('0.0.0.0', 0)
        with self.assertRaises(ValueError):
            ControlClient('127.0.0.1', ISAAC_PYTHON_SERVER_PORT, connect_timeout_s=1)


class ScanRoundTrip(unittest.TestCase):
    def test_roundtrip(self):
        pub = LivePublisher('127.0.0.1', 0, queue_scans=4)
        port = pub.server.getsockname()[1]
        pub.set_meta(dict(pass_id='pass_test', calibration={}, devices={}, plan=dict(secret=1)))
        got = []
        def consume():
            src = LiveSource('127.0.0.1', port, connect_timeout_s=10)
            got.append(src.manifest)
            got.extend(src.iter_scans())
        th = threading.Thread(target=consume)
        th.start()
        self.assertTrue(pub.wait_for_subscriber(10))
        pts = lidar_points(np.random.default_rng(0).normal(size=(100, 3)), np.linspace(0, 0.1, 100))
        pub.publish_scan('lidar_left', dict(t_start=0.0, t_end=0.1), pts)
        pub.close()
        th.join(10)
        self.assertEqual(got[0]['pass_id'], 'pass_test')
        self.assertNotIn('plan', got[0])
        self.assertEqual(len(got), 2)
        np.testing.assert_array_equal(got[1]['points'], pts)

    def test_rejects_non_local_bind(self):
        with self.assertRaises(ValueError):
            LivePublisher('0.0.0.0', 0, 4)


class LiveDrainTests(unittest.TestCase):
    def test_close_drains_queued_scans_before_end(self):
        settings = replace(load_config(environ={}).runtime.live, subscriber_poll_s=0.01, drain_timeout_s=2)
        pub = LivePublisher(settings.host, 0, 8, settings=settings)
        self.addCleanup(pub.close)
        port = pub.server.getsockname()[1]
        pub.set_meta({'pass_id': 'pass_live'})
        src = LiveSource(settings.host, port, settings=settings)
        self.addCleanup(src.sock.close)
        self.assertTrue(pub.wait_for_subscriber(1))
        pts = np.zeros(65_536, dtype=LIDAR_DTYPE)
        for i in range(4):
            pub.publish_scan('lidar_left', {'seq': i}, pts)
        close = threading.Thread(target=pub.close)
        close.start()
        got = [scan['entry']['seq'] for scan in src.iter_scans()]
        close.join(3)
        self.assertFalse(close.is_alive())
        self.assertFalse(pub.listener.is_alive())
        self.assertEqual(got, list(range(4)))

    def test_close_bounds_a_stalled_sender(self):
        settings = replace(load_config(environ={}).runtime.live, subscriber_poll_s=0.01, drain_timeout_s=0.15)
        pub = LivePublisher(settings.host, 0, 4, settings=settings)
        self.addCleanup(pub.close)
        pub.set_meta({'pass_id': 'pass_live'})
        src = LiveSource(settings.host, pub.server.getsockname()[1], settings=settings)
        self.addCleanup(src.sock.close)
        self.assertTrue(pub.wait_for_subscriber(1))
        with pub.lock:
            client = pub.clients[0]
            client['sock'].setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
        pts = np.zeros(262_144, dtype=LIDAR_DTYPE)
        pub.publish_scan('lidar_left', {'seq': 1}, pts)
        began = time.monotonic()
        pub.close()
        # Liveness, not performance: close() must not block on a stalled subscriber (drain_timeout_s 0.15 s). The bound
        # only has to separate "returned" from "hung", so it is generous enough for a loaded machine.
        self.assertLess(time.monotonic() - began, 10.0)
        client['thread'].join(10.0)
        self.assertFalse(client['thread'].is_alive())
