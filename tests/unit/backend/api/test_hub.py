"""backend/api/hub.py: per-browser queues and stream subscriptions."""
from __future__ import annotations

import unittest

import numpy as np

from portal_core import LIDAR_DTYPE
from portal_core.sensors import thermal as th
from tests.fixtures.repository import CFG
from tests.fixtures.thermal_stream import make_synthetic_hotspot, make_synthetic_thermal_frame_entry


class BrowserClientQueues(unittest.TestCase):
    """Queues of one browser: fusion results are keyed globally, scans per stream."""

    def test_browser_client_fusion_queue_keyed_globally_while_scans_stay_per_stream(self):
        from backend.api.hub import BrowserClient

        client = BrowserClient()
        client.push('fusion', dict(stream='lidar_left', processed=10, displacement=1.20))
        client.push('fusion', dict(stream='lidar_right', processed=11, displacement=1.22))
        client.push('fusion', dict(stream='lidar_left', processed=12, displacement=1.25))
        client.push('scan', dict(stream='lidar_left', t_start=6.0))
        client.push('scan', dict(stream='lidar_right', t_start=6.0))
        client.push('scan', dict(stream='lidar_left', t_start=6.1))

        drained = []
        while True:
            item = client.get(0.001)
            if item is None:
                break
            drained.append(item)

        fusion_evts = [p for ev, p in drained if ev == 'fusion']
        scan_evts = [p for ev, p in drained if ev == 'scan']
        self.assertEqual(len(fusion_evts), 1)
        self.assertEqual(fusion_evts[0]['processed'], 12)
        self.assertEqual(len(scan_evts), 2)
        self.assertEqual({p['stream']: p['t_start'] for p in scan_evts}, {'lidar_left': 6.1, 'lidar_right': 6.0})

    def test_the_last_picture_of_every_stream_arrives_when_they_all_come_at_once(self):
        """A replay that stops delivers one last picture per stream back to back. With a bound on the total, the robot's
        camera was pushed out by the streams after it, and its panel stayed empty while paused (2026-12-22)."""
        from backend.api.hub import BrowserClient

        client = BrowserClient()
        streams = ['ptz_rgb_live', 'ptz_thermal_live', 'presentation', 'rgb_top', 'rgb_left', 'rgb_right']
        for t in (1.0, 2.0):
            for stream in streams:
                client.push('frame', dict(stream=stream, sim_t=t))
        got = []
        while (item := client.get(0.001)) is not None:
            got.append((item[1]['stream'], item[1]['sim_t']))
        self.assertEqual(got, [(s, 2.0) for s in streams])
        self.assertEqual(client.dropped, dict(frame=len(streams)))


class ClientSubscriptions(unittest.TestCase):
    """Each browser receives only the streams it subscribed to; fusion is unaffected."""

    def test_gateway_per_client_subscriptions_validation_isolation_and_fusion_invariance(self):
        from backend.app import Gateway

        class RecordingFusion:
            def __init__(self):
                self.scans = []
                self.frames = []
                self.epochs = []
                self.processed = 0
                self.errors = 0
                self.background = None

            def new_epoch(self, meta, acq):
                self.epochs.append((meta['pass_id'], acq))

            def submit(self, scan, acq):
                self.scans.append((scan['stream'], acq))

            def submit_frame(self, frame, acq):
                self.frames.append((frame['entry']['stream'], acq))

            def backlog(self):
                return 0

            def close(self):
                pass

        fusion_stub = RecordingFusion()
        gw = Gateway('live', viewer_cfg=CFG.viewer, presets={}, instruments=[],
                     fusion_factory=lambda _on: fusion_stub)
        acq = dict(generation='g1', epoch=1)
        meta = dict(
            pass_id='p1',
            devices=dict(lidar_left=dict(kind='lidar'), rgb_top=dict(kind='rgb', profile=dict(fps=10.0)),
                         rgb_left=dict(kind='rgb', profile=dict(fps=10.0))),
            streams=dict(presentation=dict(frames_per_sim_s=10.0)),
            calibration={},
        )
        gw.on_message(dict(type='meta', meta=meta, epoch=1, generation='g1', acq=acq))

        snap_a, client_a = gw.subscribe()
        snap_b, client_b = gw.subscribe()
        self.assertIn('client_id', snap_a)
        self.assertNotEqual(snap_a['client_id'], snap_b['client_id'])

        # Validation failures -> HTTP 400
        self.assertEqual(gw.set_display_options({'subscriptions': {'scans': False}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id']})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': 'c-unknown', 'subscriptions': {'scans': False}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'bogus': True}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'presentation': 'no'}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'scans': 1}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'rgb_streams': [123]}})[0], 400)

        # Client A mimics Fusion view with all RGB layers & raw scans OFF; Client B keeps defaults (all ON).
        code, body = gw.set_display_options({
            'client_id': snap_a['client_id'],
            'subscriptions': {'presentation': False, 'scans': False, 'rgb_streams': []},
        })
        self.assertEqual(code, 200)
        # robot: the inspection robot's payload frames. Left on here, because this client turned off the
        # fusion view's own layers only.
        self.assertEqual(body['subscriptions'],
                         dict(presentation=False, scans=False, rgb_streams=[], robot=True))

        pts = np.zeros(8, LIDAR_DTYPE)
        pts['x'] = 1.0
        gw.on_message(dict(type='scan', acq=acq, stream='lidar_left',
                           entry=dict(t_start=1.0, t_end=1.1), points=pts, received_wall=10.0, published_wall=10.0))
        gw.on_message(dict(type='frame', acq=acq, jpeg=b'\xff\xd8top\xff\xd9', received_wall=10.0,
                           entry=dict(stream='rgb_top', instrument=True, seq=1, sim_t=1.0, rendered_wall=10.0, width=8, height=8)))
        gw.on_message(dict(type='frame', acq=acq, jpeg=b'\xff\xd8pres\xff\xd9', received_wall=10.0,
                           entry=dict(stream='presentation', instrument=False, seq=1, sim_t=1.0, rendered_wall=10.0, width=8, height=8)))

        def drain(c):
            out = []
            while True:
                item = c.get(0.0)
                if item is None:
                    break
                out.append(item)
            return out

        ev_a = drain(client_a)
        ev_b = drain(client_b)
        self.assertEqual(ev_a, [])
        self.assertEqual([(e, p.get('stream')) for e, p in ev_b],
                         [('scan', 'lidar_left'), ('frame', 'rgb_top'), ('frame', 'presentation')])

        # Disconnect B so NO connected client subscribes to scans/RGB/presentation -> lazy encoding skips base64/preview,
        # yet DeviceHealth AND FusionWorker STILL receive every scan and RGB frame!
        gw.hub.disconnect(client_b)
        gw.on_message(dict(type='scan', acq=acq, stream='lidar_left',
                           entry=dict(t_start=1.1, t_end=1.2), points=pts, received_wall=10.1, published_wall=10.1))
        gw.on_message(dict(type='frame', acq=acq, jpeg=b'\xff\xd8top2\xff\xd9', received_wall=10.1,
                           entry=dict(stream='rgb_top', instrument=True, seq=2, sim_t=1.1, rendered_wall=10.1, width=8, height=8)))
        self.assertEqual(drain(client_a), [])
        self.assertNotIn('lidar_left', gw.state.last_scans)
        self.assertNotIn('rgb_top', gw.state.last_frames)
        self.assertEqual(gw.state.devices['lidar_left'].received, 2)
        self.assertEqual(gw.state.devices['rgb_top'].received, 2)
        self.assertEqual(len(fusion_stub.scans), 2)
        self.assertEqual(len(fusion_stub.frames), 2)

        # When Client A turns rgb_top and scans ON, gateway backfills latest cached payloads immediately.
        code, _ = gw.set_display_options({
            'client_id': snap_a['client_id'],
            'subscriptions': {'scans': True, 'rgb_streams': ['rgb_top']},
        })
        self.assertEqual(code, 200)
        backfill = drain(client_a)
        self.assertEqual([(e, p.get('stream')) for e, p in backfill], [('scan', 'lidar_left'), ('frame', 'rgb_top')])
        self.assertEqual(backfill[1][1]['seq'], 2)

    def test_gateway_thermal_frames_subscriptions_backfill_and_fusion_layer_relay(self):
        from backend.app import Gateway

        gw = Gateway('live', viewer_cfg=CFG.viewer, presets={}, instruments=[
            dict(id=i.id, type=i.type, frame=i.frame) for i in CFG.sensors.instances
        ])
        acq = dict(generation='g-m3', epoch=1)
        meta = dict(
            pass_id='pass_m3_synth',
            devices=dict(
                lidar_left=dict(kind='lidar', scan_period_ns=100_000_000),
                thermal_left=dict(kind='thermal', model='FLIR A70',
                                  effective=dict(resolution=[640, 480], fps=30.0),
                                  synthesis=dict(note='synthetic, placeholder')),
                thermal_right=dict(kind='thermal', model='FLIR A70',
                                   effective=dict(resolution=[640, 480], fps=30.0)),
            ),
            streams=dict(thermal_left=dict(kind='thermal', preview_hz=15.0)),
            calibration={},
        )
        gw.on_message(dict(type='meta', meta=meta, generation='g-m3', epoch=1, acq=acq))

        snap_a, client_a = gw.subscribe()
        snap_b, client_b = gw.subscribe()

        # Validation rejects malformed thermal_streams
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'thermal_streams': 'left'}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'thermal_streams': [123]}})[0], 400)

        # Client A unsubscribes from thermal_streams (e.g. Fusion view); Client B subscribes only to thermal_left
        code_a, body_a = gw.set_display_options({
            'client_id': snap_a['client_id'],
            'subscriptions': {'presentation': False, 'scans': False, 'rgb_streams': [], 'thermal_streams': []},
        })
        self.assertEqual((code_a, body_a['subscriptions']['thermal_streams']), (200, []))
        code_b, body_b = gw.set_display_options({
            'client_id': snap_b['client_id'],
            'subscriptions': {'presentation': False, 'scans': False, 'rgb_streams': [], 'thermal_streams': ['thermal_left']},
        })
        self.assertEqual((code_b, body_b['subscriptions']['thermal_streams']), (200, ['thermal_left']))

        e_left = make_synthetic_thermal_frame_entry(stream='thermal_left', seq=1, sim_t=1.2)
        e_right = make_synthetic_thermal_frame_entry(stream='thermal_right', seq=1, sim_t=1.2)
        gw.on_message(dict(type='frame', acq=acq, entry=e_left, jpeg=b'\xff\xd8L\xff\xd9', received_wall=100.05))
        gw.on_message(dict(type='frame', acq=acq, entry=e_right, jpeg=b'\xff\xd8R\xff\xd9', received_wall=100.06))

        def drain(c):
            out = []
            while (item := c.get(0.0)) is not None:
                out.append(item)
            return out

        self.assertEqual(drain(client_a), [])
        ev_b = drain(client_b)
        self.assertEqual([(e, p['stream'], p['kind']) for e, p in ev_b], [('frame', 'thermal_left', 'thermal')])
        self.assertEqual(ev_b[0][1]['palette'], 'iron')
        self.assertEqual(ev_b[0][1]['radiometric']['width'], 160)
        self.assertEqual(gw.state.devices['thermal_left'].received, 1)
        self.assertEqual(gw.state.devices['thermal_right'].received, 1)

        # Client A enables thermal_right -> immediate backfill of cached thermal_right frame!
        code_a2, _ = gw.set_display_options({
            'client_id': snap_a['client_id'],
            'subscriptions': {'thermal_streams': ['thermal_right']},
        })
        self.assertEqual(code_a2, 200)
        bf = drain(client_a)
        self.assertEqual([(e, p['stream'], p['seq']) for e, p in bf], [('frame', 'thermal_right', 1)])

        # Relay fusion_cloud with thermal layer + fusion with thermal_hotspots verbatim
        n = 12
        temps = np.linspace(22.0, 76.0, n).astype(np.float32)
        temps[::4] = np.nan
        hs = make_synthetic_hotspot()
        layer = th.encode_thermal_layer(temps, temps + 1.0, np.isfinite(temps), np.full(n, 5, np.uint16),
                                        range_c=(15.0, 80.0), hotspots=[hs], streams=['thermal_left'])
        th.validate_thermal_layer(layer, n)
        cloud = dict(points=n, shown=n, frame='cart', xyz_b64='', source_b64='', sources=['lidar_left'],
                     displacement=0.5, t_end=2.5, thermal=layer)
        res = dict(stream='lidar_left', t_start=2.4, t_end=2.5, points=100, foreground=50,
                   v_scan=0.25, v_est=0.25, displacement=0.5, accumulated=n, alerts=[],
                   thermal_hotspots=[hs], proc_ms=5.0, latency_ms=8.0, budget_ms=100.0, processed=1, backlog=0, background=False)
        gw._on_fusion(res, cloud, acq)

        ev_a_fus = drain(client_a)
        self.assertEqual([e for e, _ in ev_a_fus], ['fusion', 'fusion_cloud'])
        self.assertEqual(ev_a_fus[0][1]['thermal_hotspots'][0]['part'], 'bearing_1_left')
        self.assertEqual(ev_a_fus[1][1]['thermal']['unit'], 'C')
        self.assertEqual(len(ev_a_fus[1][1]['thermal']['hotspots']), 1)

        # Obsolete epoch fusion thermal result is rejected
        gw._on_fusion(res, cloud, dict(generation='g-old', epoch=0))
        self.assertEqual(drain(client_a), [])
        self.assertEqual(gw.state.rejected['fusion'], 1)
