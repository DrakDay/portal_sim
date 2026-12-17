"""V1 live viewer: protocol, control state machine, measured rates, gateway routing, missing data, replay. No Isaac."""
from __future__ import annotations

import json
import socket
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from dataclasses import replace
from pathlib import Path

import numpy as np

from portal_core import LIDAR_DTYPE, LivePublisher, LiveSource, Run, RunWriter
from portal_core.config import ConfigError, load_config
from portal_core.config.schema.runtime import ISAAC_PYTHON_SERVER_PORT
from portal_core.live import SubscriberQueue, check_loopback
from portal_core.live.control import (BROWSER_COMMANDS, COMPLETED, IDLE, PASS_COMPLETE, PAUSED, RUNNING, STOPPED,
                                      CommandRejected, ControlClient, ControlServer, Pacer, ack, frame_every_updates,
                                      next_state, parse_command)
from portal_core.live.metrics import RateMeter, RtfMeter, missing_periods
from sim.acquisition.plan import PassPlan, epoch_origin_ns, epoch_updates, rebase_scan

ROOT = Path(__file__).resolve().parents[1]
CFG = load_config(environ={})
PRESETS = dict(CFG.presentation.presets)
SPEED = CFG.viewer.speed


def free_port() -> int:
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def live_settings(**kw):
    return replace(CFG.runtime.live, subscriber_poll_s=0.01, connect_poll_s=0.05, connect_timeout_s=5,
                   connect_attempt_timeout_s=1, drain_timeout_s=1, **kw)


def wait_until(pred, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.01)
    return False


DEVICE = dict(kind='lidar', native_channels=128, scan_period_ns=100_000_000,
              emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 128).tolist(),
              hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10, horizontal_resolution=1024))
META = dict(pass_id='pass_0001', devices={'lidar_left': DEVICE, 'lidar_right': DEVICE},
            calibration={'lidar_left': dict(frame_id='portal/lidar_left', sensor_to_portal=np.eye(4).tolist()),
                         'lidar_right': dict(frame_id='portal/lidar_right',
                                             sensor_to_portal=[[1, 0, 0, 0.5], [0, 1, 0, -1.0], [0, 0, 1, 0.25], [0, 0, 0, 1]])},
            streams={'lidar_left': dict(kind='lidar'), 'lidar_right': dict(kind='lidar'),
                     'presentation': dict(kind='presentation', instrument=False, frames_per_sim_s=15.0)})


def points(n=10, t0=0.0):
    p = np.zeros(n, LIDAR_DTYPE)
    p['x'], p['y'], p['z'] = 1.0, 0.0, 0.0
    p['ring'] = np.arange(n) % 4
    p['t'] = t0 + np.arange(n) * 1e-3
    return p


# ---- protocol --------------------------------------------------------------------------------------------------------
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


# ---- control state machine -------------------------------------------------------------------------------------------
class ControlStateMachineTests(unittest.TestCase):
    def test_transition_table(self):
        self.assertEqual(next_state(IDLE, 'start'), RUNNING)
        self.assertEqual(next_state(COMPLETED, 'start'), RUNNING)
        self.assertEqual(next_state(RUNNING, 'pause'), PAUSED)
        self.assertEqual(next_state(PAUSED, 'resume'), RUNNING)
        for s in (IDLE, RUNNING, PAUSED, COMPLETED):
            self.assertEqual(next_state(s, 'reset'), IDLE)
            self.assertEqual(next_state(s, 'view'), s)
            self.assertEqual(next_state(s, 'speed'), s)
            self.assertEqual(next_state(s, 'shutdown'), STOPPED)
        self.assertEqual(next_state(RUNNING, PASS_COMPLETE), COMPLETED)
        for state, cmd in ((RUNNING, 'start'), (PAUSED, 'start'), (IDLE, 'pause'), (PAUSED, 'pause'), (RUNNING, 'resume'),
                           (IDLE, 'resume'), (STOPPED, 'start'), (STOPPED, 'view'), (PAUSED, PASS_COMPLETE), (IDLE, 'jump')):
            with self.assertRaises(CommandRejected):
                next_state(state, cmd)

    def test_parse_command_validates_against_config(self):
        p = dict(presets=PRESETS, speed_choices=SPEED.choices, allow_unthrottled=True)
        preset = next(iter(PRESETS))
        self.assertEqual(parse_command(dict(id='a', cmd='view', args=dict(preset=preset)), **p).args, dict(preset=preset))
        self.assertEqual(parse_command(dict(id='a', cmd='speed', args=dict(rate=SPEED.choices[0])), **p).args['rate'],
                         SPEED.choices[0])
        self.assertIsNone(parse_command(dict(id='a', cmd='speed', args=dict(rate=None)), **p).args['rate'])
        bad = [dict(cmd='start'), dict(id='', cmd='start'), dict(id='a', cmd='warp'), dict(id='a', cmd='view', args={}),
               dict(id='a', cmd='view', args=dict(preset='nope')), dict(id='a', cmd='speed', args=dict(rate=123.0)),
               dict(id='a', cmd='speed', args=dict(rate=True)), dict(id='a', cmd='start', args=dict(x=1)), 'start']
        for msg in bad:
            with self.assertRaises(CommandRejected, msg=msg):
                parse_command(msg, **p)
        with self.assertRaises(CommandRejected):
            parse_command(dict(id='a', cmd='speed', args=dict(rate=None)), **dict(p, allow_unthrottled=False))
        with self.assertRaises(CommandRejected):
            parse_command(dict(id='a', cmd='shutdown'), **p, allowed=BROWSER_COMMANDS)

    def test_control_channel_replies_only_after_the_loop_applies_the_command(self):
        server = ControlServer('127.0.0.1', 0, poll_s=0.01)
        self.addCleanup(server.close)
        state = dict(s=IDLE, applied=[])
        stop = threading.Event()

        def sim_loop():                                   # stand-in for the simulator's update loop
            while not stop.is_set():
                for req in server.wait(0.02):
                    cmd = parse_command(req.msg, presets=PRESETS, speed_choices=SPEED.choices, allow_unthrottled=True)
                    try:
                        time.sleep(0.05)                  # the state change takes time
                        state['s'] = next_state(state['s'], cmd.cmd)
                        state['applied'].append(cmd.cmd)
                        req.reply(ack(cmd, ok=True, state=state['s'], epoch=1, pass_id='p'))
                    except CommandRejected as exc:
                        req.reply(ack(cmd, ok=False, state=state['s'], epoch=1, pass_id='p', error=str(exc)))
        t = threading.Thread(target=sim_loop, daemon=True)
        t.start()
        self.addCleanup(lambda: (stop.set(), t.join(1)))
        client = ControlClient('127.0.0.1', server.port, connect_timeout_s=2)
        self.addCleanup(client.close)
        a = client.request('start', timeout_s=2)
        self.assertEqual((a['ok'], a['state'], state['applied']), (True, RUNNING, ['start']))   # applied before ack
        a = client.request('resume', timeout_s=2)
        self.assertEqual((a['ok'], a['state']), (False, RUNNING))
        self.assertIn('not allowed', a['error'])

    def test_control_client_times_out_and_reports_unavailable_simulator(self):
        server = ControlServer('127.0.0.1', 0, poll_s=0.01)          # never answers
        self.addCleanup(server.close)
        client = ControlClient('127.0.0.1', server.port, connect_timeout_s=1)
        self.addCleanup(client.close)
        with self.assertRaises(TimeoutError):
            client.request('start', timeout_s=0.2)
        with self.assertRaises(ConnectionError):
            ControlClient('127.0.0.1', free_port(), connect_timeout_s=0.5).request('start', timeout_s=0.5)

    def test_pacer_caps_the_rate_and_reanchors(self):
        p = Pacer(0.5)
        self.assertEqual(p.delay(10.0, 100.0), 0.0)                  # anchors
        self.assertAlmostEqual(p.delay(10.5, 100.2), 0.8)            # 0.5 sim s at 0.5x -> 1 s wall
        self.assertEqual(p.delay(10.5, 102.0), 0.0)                  # slower than requested: never negative
        p.reanchor()
        self.assertEqual(p.delay(50.0, 500.0), 0.0)
        p.set_rate(None)
        self.assertEqual(p.delay(1e6, 0.0), 0.0)

    def test_frame_schedule(self):
        self.assertEqual(frame_every_updates(60, 15), 4)
        self.assertEqual(frame_every_updates(60, 100), 1)
        self.assertEqual(frame_every_updates(60, 7), 9)
        with self.assertRaises(ValueError):
            frame_every_updates(60, 0)


# ---- measured rates --------------------------------------------------------------------------------------------------
class MeasuredRateTests(unittest.TestCase):
    def test_rtf_is_sim_delta_over_wall_delta(self):
        m = RtfMeter(window_s=10.0)
        self.assertIsNone(m.value())
        for k in range(11):                                         # 0.3 sim s per wall s, nothing hardcoded
            m.add(sim_t=0.03 * k, wall_t=1000.0 + 0.1 * k)
        self.assertAlmostEqual(m.value(), 0.3)
        m.add(0.0, 1002.0)                                          # new origin (reset / new epoch): start over
        self.assertIsNone(m.value())

    def test_rtf_window_follows_speed_changes(self):
        m = RtfMeter(window_s=1.0)
        for k in range(20):
            m.add(0.1 * k, float(k) * 0.1)                          # 1.0x
        for k in range(1, 21):
            m.add(1.9 + 0.025 * k, 1.9 + 0.1 * k)                   # then 0.25x
        self.assertAlmostEqual(m.value(), 0.25, places=6)
        self.assertLessEqual(m.span_s(), 1.0 + 1e-9)
        m.reset()
        self.assertIsNone(m.value())

    def test_rate_meter(self):
        r = RateMeter(window_s=2.0)
        for k in range(21):
            r.tick(100 + k * 0.1)
        self.assertAlmostEqual(r.rate(), 10.0)
        self.assertEqual(r.rate(now=110.0), 0.0)                    # nothing for a whole window

    def test_missing_periods_counts_gaps_and_never_fills(self):
        self.assertEqual(missing_periods(None, 0.0, 0.1), 0)
        self.assertEqual(missing_periods(1.0, 1.1, 0.1), 0)
        self.assertEqual(missing_periods(1.0, 1.4, 0.1), 3)
        self.assertEqual(missing_periods(1.0, 0.9, 0.1), 0)
        self.assertEqual(missing_periods(1.0, 1.0, 0.1), 0)


# ---- epochs (pure helpers of the simulator session) ------------------------------------------------------------------
class EpochTests(unittest.TestCase):
    def test_origin_is_next_scan_boundary(self):
        self.assertEqual(epoch_origin_ns(0.0, 100_000_000), 0)
        self.assertEqual(epoch_origin_ns(7.8, 100_000_000), 7_800_000_000)
        self.assertEqual(epoch_origin_ns(7.8166666, 100_000_000), 7_900_000_000)

    def test_pass_after_a_reset_still_reaches_the_end_of_its_window(self):
        plan = PassPlan.from_config(CFG.as_dict()['capture'])
        period_ns = round(1e9 / CFG.sensors.lidar.rotation_hz)
        self.assertEqual(epoch_updates(plan, 0.0, epoch_origin_ns(0.0, period_ns)), plan.n_updates)   # first pass
        # Smoke 2026-12-12: reset at timeline 3.8167 s -> origin 3.9 s; the pass must cover the window measured from 3.9.
        for timeline_s in (3.8 + plan.dt, 7.75, 1.234):
            origin = epoch_origin_ns(timeline_s, period_ns)
            n = epoch_updates(plan, timeline_s, origin)
            end_rel = timeline_s + n * plan.dt - origin * 1e-9          # pass-relative time after the last update
            self.assertGreaterEqual(end_rel, plan.n_updates * plan.dt - 1e-9, timeline_s)
            self.assertLess(end_rel, plan.n_updates * plan.dt + plan.dt, timeline_s)

    def test_rebase_keeps_raw_device_times(self):
        sc = dict(ts_ns=7_900_000_000, frame_start_ns=7_900_000_000, frame_end_ns=8_000_000_000, delivered_timeline_s=8.05)
        rebase_scan(sc, 7_800_000_000)
        self.assertEqual((sc['ts_ns'], sc['raw_ts_ns'], sc['frame_end_ns']), (100_000_000, 7_900_000_000, 200_000_000))
        self.assertAlmostEqual(sc['delivered_timeline_s'], 0.25)


# ---- gateway routing -------------------------------------------------------------------------------------------------
class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


def instruments():
    return [dict(id=i.id, type=i.type, frame=i.frame) for i in CFG.sensors.instances]


A1, A2 = dict(generation='g1', epoch=1), dict(generation='g1', epoch=2)


def scan_msg(stream, t, wall, n=10, acq=A1):
    return dict(type='scan', acq=acq, stream=stream, entry=dict(t_start=t, t_end=t + 0.1), points=points(n, t), received_wall=wall,
                published_wall=wall - 0.002)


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
        self.assertEqual(self.st.rejected, dict(scan=1, frame=1, fusion=1))
        # A restarted simulator reuses epoch numbers: same epoch, different generation is not current either.
        self.assertEqual(self.st.on_scan(scan_msg('lidar_left', 0.0, 1001.0, acq=dict(generation='g0', epoch=2))), [])
        self.assertIsNone(self.st.last_frame)

    def test_replay_without_presentation_shows_it_missing(self):
        from backend.state import REPLAY, GatewayState
        st = GatewayState(REPLAY, instruments(), viewer_cfg=CFG.viewer, now=self.clock)
        st.on_meta(dict(META, streams={'lidar_left': dict(kind='lidar')}), dict(generation='r', epoch=0))
        pres = st.health()['devices']['presentation']
        self.assertEqual((pres['state'], pres['instrument']), ('not captured', False))


class FakeSource:
    def __init__(self, result=None, exc=None):
        self.calls, self.result, self.exc = [], result, exc

    def control(self, cmd, args, request_id):
        self.calls.append((cmd, args))
        if self.exc:
            raise self.exc
        return dict(self.result, id=request_id, cmd=cmd)

    def start(self):
        pass

    def close(self):
        pass


class GatewayControlTests(unittest.TestCase):
    def gateway(self, source):
        from backend.app import Gateway
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        g.source = source
        return g

    def test_invalid_commands_never_reach_the_simulator(self):
        src = FakeSource(dict(ok=True, state=RUNNING))
        g = self.gateway(src)
        for body in (dict(cmd='shutdown'), dict(cmd='warp'), dict(cmd='view', args=dict(preset='nope')), ['start']):
            code, _ = g.control(body)
            self.assertEqual(code, 400)
        self.assertEqual(src.calls, [])

    def test_ack_is_the_simulators_and_errors_map_to_status_codes(self):
        g = self.gateway(FakeSource(dict(ok=True, state=RUNNING, epoch=1, pass_id='p')))
        code, a = g.control(dict(cmd='start'))
        self.assertEqual((code, a['state']), (200, RUNNING))
        self.assertEqual(self.gateway(FakeSource(dict(ok=False, state=RUNNING, error='no')))
                         .control(dict(cmd='start'))[0], 409)
        self.assertEqual(self.gateway(FakeSource(exc=TimeoutError('t'))).control(dict(cmd='pause'))[0], 504)
        self.assertEqual(self.gateway(FakeSource(exc=ConnectionError('c'))).control(dict(cmd='pause'))[0], 503)


# ---- gateway end to end without Isaac ---------------------------------------------------------------------------------
class SSEReader:
    def __init__(self, url):
        self.resp = urllib.request.urlopen(url, timeout=10)
        self.events: list[tuple[str, dict]] = []
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        event = None
        try:
            for raw in self.resp:
                line = raw.decode().rstrip('\n')
                if line.startswith('event: '):
                    event = line[7:]
                elif line.startswith('data: '):
                    self.events.append((event, json.loads(line[6:])))
        except (OSError, ValueError):
            pass

    def kinds(self, kind):
        return [p for e, p in self.events if e == kind]

    def close(self):
        self.resp.close()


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


class FusionWorkerTests(unittest.TestCase):
    def test_every_scan_is_fused_and_epochs_reset(self):
        from fusion.lidar.accumulation import cloud_dimensions
        from backend.fusion_worker import FusionWorker
        cfg = CFG.as_dict()
        portal = dict(cart=dict(width_y=cfg['portal']['cart']['width_y'], height=cfg['portal']['cart']['height']),
                      envelope=cfg['portal']['envelope'])
        results = []
        w = FusionWorker(cfg['sensors']['lidar'], cfg['fusion'], portal, None, cloud_every_scans=4, cloud_max_points=100,
                         on_result=lambda r, c, a: results.append((r, c)))
        self.addCleanup(w.close)
        w.new_epoch(META, A1)
        for k in range(8):
            w.submit(dict(stream='lidar_left', entry=dict(t_start=0.1 * k, t_end=0.1 * k + 0.1), points=points(50, 0.1 * k),
                          published_wall=time.time()), A1)
        w.submit(dict(stream='lidar_left', entry=dict(t_start=9.0, t_end=9.1), points=points(), published_wall=time.time()), A2)
        self.assertTrue(wait_until(lambda: len(results) == 8 and w.backlog() == 0))
        self.assertEqual(w.errors, 0)
        self.assertEqual([r['t_start'] for r, _ in results], [0.1 * k for k in range(8)])   # stale-epoch scan ignored
        self.assertEqual(sum(c is not None for _, c in results), 2)
        self.assertAlmostEqual(cloud_dimensions(np.array([[0, 0, 0, 0], [1, 2, 3, 1]], float), (0.0, 100.0))['height_m'], 3.0)
        self.assertIsNone(cloud_dimensions(np.zeros((0, 4)), (0.5, 99.5)))


# ---- replay through the same message format ---------------------------------------------------------------------------
class ReplayTests(unittest.TestCase):
    def test_replay_controls_and_message_format(self):
        from backend.sources.replay import ReplaySource
        with tempfile.TemporaryDirectory() as tmp:
            w = RunWriter(Path(tmp))
            for k in range(5):
                for s in ('lidar_left', 'lidar_right'):
                    w.write_lidar_scan(s, points(5, 0.1 * k), 0.1 * k, 0.1 * k + 0.1, {})
            w.finish(dict(streams={s: dict(kind='lidar') for s in ('lidar_left', 'lidar_right')}, devices=META['devices'],
                          calibration=META['calibration'], plan=dict(defects=['hidden'])))
            run = Run(w.dir)
            msgs = []
            src = ReplaySource(run, msgs.append, rate=None, status_hz=50, rtf_window_s=1)
            src.start()
            self.addCleanup(src.close)
            self.assertNotIn('plan', msgs[0]['meta'])                          # observation allowlist only
            self.assertFalse(src.control('view', dict(preset='overview'), 'r0')['ok'])
            self.assertFalse(src.control('pause', {}, 'r1')['ok'])
            a = src.control('start', {}, 'r2')
            self.assertEqual((a['ok'], a['state'], a['epoch']), (True, RUNNING, 1))
            self.assertTrue(wait_until(lambda: src.state == COMPLETED))
            scans = [m for m in msgs if m['type'] == 'scan']
            self.assertEqual(len(scans), 10)
            self.assertEqual([m['entry']['t_end'] for m in scans], sorted(m['entry']['t_end'] for m in scans))
            self.assertEqual(set(scans[0]) >= {'stream', 'entry', 'points', 'received_wall', 'published_wall'}, True)
            a = src.control('reset', {}, 'r3')
            self.assertEqual((a['state'], a['epoch'], src.cursor), (IDLE, 2, 0))
            self.assertEqual([m['epoch'] for m in msgs if m['type'] == 'meta'], [0, 1, 2])


# ---- configuration ------------------------------------------------------------------------------------------------------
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


# ---- review round 1: forced interleavings ------------------------------------------------------------------------------
def synthetic_run(tmp, scans=5):
    w = RunWriter(Path(tmp))
    for k in range(scans):
        for st in ('lidar_left', 'lidar_right'):
            w.write_lidar_scan(st, points(5, 0.1 * k), 0.1 * k, 0.1 * k + 0.1, {})
    w.finish(dict(streams={st: dict(kind='lidar') for st in ('lidar_left', 'lidar_right')}, devices=META['devices'],
                  calibration=META['calibration']))
    return Run(w.dir)


def drain(client):
    out = []
    while (item := client.get(0)) is not None:
        out.append(item)
    return out


class ObsoleteFusionResultTests(unittest.TestCase):
    """Review 1: a fusion result still in flight when a reset arrives must not appear as the new epoch's result."""

    def test_result_finishing_after_reset_is_rejected(self):
        from unittest.mock import patch

        import backend.fusion_worker as fw
        from backend.app import Gateway
        entered, release = threading.Event(), threading.Event()

        class BlockingFusion:                              # stands in for OnlineLidarFusion; blocks inside process()
            _source_index = {'lidar_left': 0}

            def __init__(self, *a, **k):
                pass

            def process(self, scan):
                entered.set()
                release.wait(5)
                return dict(stream=scan['stream'], t_start=scan['entry']['t_start'], t_end=scan['entry']['t_end'],
                            points=1, foreground=1, v_scan=1.0, v_est=1.0, accumulated=1, proc_s=0.001, latency_s=0.001)

            def cart_cloud(self):
                return np.zeros((0, 4))

        cfg = CFG.as_dict()
        portal = dict(cart=dict(width_y=1.0, height=0.3), envelope=cfg['portal']['envelope'])
        with patch.object(fw, 'OnlineLidarFusion', BlockingFusion):
            g = Gateway('live', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments(),
                        fusion_factory=lambda cb: fw.FusionWorker(cfg['sensors']['lidar'], cfg['fusion'], portal, None,
                                                                  cloud_every_scans=1, cloud_max_points=10, on_result=cb))
            self.addCleanup(g.fusion.close)
            g.on_message(dict(type='meta', meta=META, epoch=1, acq=A1))
            g.on_message(scan_msg('lidar_left', 7.0, 1000.0, acq=A1))
            self.assertTrue(entered.wait(5))               # epoch-1 scan is being fused
            client = g.hub.connect()
            g.on_message(dict(type='meta', meta=dict(META, pass_id=None), epoch=2, acq=A2))   # reset acknowledged meanwhile
            release.set()
            self.assertTrue(wait_until(lambda: g.fusion.backlog() == 0))
            time.sleep(0.2)                                # let the (possibly late) result callback finish
        snap = g.snapshot()
        self.assertEqual((snap['epoch'], snap['fusion'], snap['fusion_cloud']), (2, None, None))
        self.assertNotIn('fusion', [e for e, _ in drain(client)])


class ReplayDeliveryOrderTests(unittest.TestCase):
    """Review 2: a scan being delivered when reset / pause is requested is delivered before the acknowledgement."""

    def run_case(self, cmd):
        from backend.sources.replay import ReplaySource
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        run = synthetic_run(tmp.name)
        msgs, entered, release = [], threading.Event(), threading.Event()

        def on_message(m):
            if m['type'] == 'scan' and not entered.is_set():
                entered.set()
                release.wait(5)                            # delivery of the first scan is held here
            msgs.append(m)

        src = ReplaySource(run, on_message, rate=None, status_hz=50, rtf_window_s=1)
        src.start()
        self.addCleanup(src.close)
        src.control('start', {}, 'r1')
        self.assertTrue(entered.wait(5))
        result = {}
        t = threading.Thread(target=lambda: result.update(src.control(cmd, {}, 'r2')))
        t.start()
        t.join(0.3)
        self.assertTrue(t.is_alive(), f'{cmd} acknowledged while a scan was still being delivered')
        release.set()
        t.join(5)
        self.assertTrue(result['ok'])
        return msgs, result

    def test_no_old_scan_after_reset_ack(self):
        msgs, result = self.run_case('reset')
        new_meta = next(i for i, m in enumerate(msgs) if m['type'] == 'meta' and m['epoch'] == result['epoch'])
        late = [m for m in msgs[new_meta:] if m['type'] == 'scan' and m['acq']['epoch'] != result['epoch']]
        self.assertEqual(late, [])
        self.assertTrue(all(m['acq']['epoch'] == 1 for m in msgs[:new_meta] if m['type'] == 'scan'))

    def test_no_scan_after_pause_ack(self):
        msgs, _ = self.run_case('pause')
        count = sum(m['type'] == 'scan' for m in msgs)
        time.sleep(0.3)
        self.assertEqual(sum(m['type'] == 'scan' for m in msgs), count)


class AtomicSubscribeTests(unittest.TestCase):
    """Review 3: a reconnecting browser gets a snapshot plus exactly the later events (none replayed, none missed)."""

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


class ViewerAcquisitionTests(unittest.TestCase):
    """Review 4: the Sensors presentation image is cleared when the acquisition changes (viewer/acquisition.js)."""

    def test_sensors_image_cleared_on_new_acquisition(self):
        import shutil
        import subprocess
        node = shutil.which('node')
        if node is None:
            self.skipTest('node not installed (viewer logic test)')
        script = r"""
const Acq = require(process.argv[1]);
const el = () => ({ src: '', hidden: true, removeAttribute(k) { if (k === 'src') this.src = ''; } });
const els = { frame: el(), devFrame: el(), devWrap: el() };
const S = { acqKey: null };
const out = [];
Acq.begin(S, { generation: 'g1', epoch: 1, pass_id: 'pass_0001' });
S.frame = { generation: 'g1', epoch: 1, jpeg_b64: 'AAAA' };
Acq.syncImages(S, els, true);
out.push([els.devFrame.src, els.devWrap.hidden, els.frame.src]);
Acq.begin(S, { generation: 'g1', epoch: 2, pass_id: null });      // reset: new acquisition, no frame yet
Acq.syncImages(S, els, true);
out.push([els.devFrame.src, els.devWrap.hidden, els.frame.src]);
S.frame = { generation: 'g1', epoch: 1, jpeg_b64: 'BBBB' };        // a late frame of the old acquisition
out.push([Acq.frameSrc(S), Acq.isCurrent(S, S.frame), Acq.isCurrent(S, { generation: 'g0', epoch: 2 })]);
console.log(JSON.stringify(out));
"""
        proc = subprocess.run([node, '-e', script, str(ROOT / 'frontend' / 'logic' / 'acquisition.js')], capture_output=True, text=True,
                              timeout=60)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        first, after_reset, late = json.loads(proc.stdout)
        self.assertEqual(first, ['data:image/jpeg;base64,AAAA', False, 'data:image/jpeg;base64,AAAA'])
        self.assertEqual(after_reset, ['', True, ''])
        self.assertEqual(late, [None, False, False])


class LateEncodedFrameTests(unittest.TestCase):
    """Review 2 (minor): a frame captured in epoch 1 but published after the epoch-2 meta (asynchronous JPEG encoding)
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


if __name__ == '__main__':
    unittest.main()
