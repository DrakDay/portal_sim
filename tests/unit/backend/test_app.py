"""backend/app.py: the Gateway (command validation and relay, switching between live and replay)."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from backend.app import Gateway
from backend.sources.discovery import discover_runs
from backend.sources.replay import ReplaySource
from portal_core.live.control import PAUSED, RUNNING
from tests.fixtures.free_camera import CAMERA_LIMITS, COMMAND_LIMITS, VALID_CAMERA
from tests.fixtures.live_session import FakeSource, PRESETS, instruments, synthetic_run, wait_until
from tests.fixtures.repository import CFG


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

    def test_gateway_forwards_valid_camera_and_rejects_without_limits(self):
        from backend.app import Gateway
        src = FakeSource(dict(ok=True, state=PAUSED, epoch=1, pass_id='p'))
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=COMMAND_LIMITS['presets'], instruments=instruments(), free_camera=CAMERA_LIMITS)
        g.source = src
        code, _ = g.control(dict(cmd='camera', args=VALID_CAMERA))
        self.assertEqual(code, 200)
        self.assertEqual(src.calls[-1][0], 'camera')
        code, _ = g.control(dict(cmd='camera', args=dict(VALID_CAMERA, focal_mm=-1)))
        self.assertEqual(code, 400)
        g2 = Gateway('live', viewer_cfg=CFG.viewer, presets=COMMAND_LIMITS['presets'], instruments=instruments())
        g2.source = FakeSource(dict(ok=True, state=PAUSED))
        self.assertEqual(g2.control(dict(cmd='camera', args=VALID_CAMERA))[0], 400)


class FakeLive:
    def __init__(self, on_message, on_connection):
        self.on_message, self.on_connection, self.closed = on_message, on_connection, False

    def start(self):
        self.on_connection(False, 'simulator live channel unavailable')

    def close(self):
        self.closed = True

    def control(self, cmd, args, request_id):
        return dict(type='ack', id=request_id, cmd=cmd, ok=False, error='no simulator')


class SourceSwitchTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.runs = {}
        for name in ('a', 'b'):
            d = Path(self.tmp.name) / name
            d.mkdir()
            run = synthetic_run(d, scans=3)
            self.runs[run.pass_id + name] = run
        self.made = []

        def factory(kind, pass_name, on_message, on_connection):
            if kind == 'live':
                src = FakeLive(on_message, on_connection)
            else:
                if pass_name not in self.runs:
                    raise FileNotFoundError(f'{pass_name}: not found')
                src = ReplaySource(self.runs[pass_name], on_message, rate=None, status_hz=50, rtf_window_s=1)
            self.made.append(src)
            return src, dict(source=kind, replay_pass=pass_name)

        self.g = Gateway('replay', viewer_cfg=CFG.viewer, presets=PRESETS, instruments=instruments())
        self.addCleanup(self.g.close)
        self.g.set_source_factory(factory)
        first = sorted(self.runs)[0]
        on_message, on_connection = self.g.bound_callbacks()
        src, cfg = factory('replay', first, on_message, on_connection)
        self.g.client_config, self.g.replay_pass = cfg, first
        self.g.start(src)
        self.client = self.g.hub.connect()

    def events(self, window_s=0.5):
        import time
        out, end = [], time.monotonic() + window_s           # the replay publishes status continuously
        while time.monotonic() < end:
            item = self.client.get(0.05)
            if item is not None:
                out.append(item)
        return out

    def test_switch_replay_to_other_pass_and_live(self):
        names = sorted(self.runs)
        code, r = self.g.switch_source(dict(kind='replay', **{'pass': names[1]}))
        self.assertEqual((code, r['ok'], r['source'], r['replay_pass']), (200, True, 'replay', names[1]))
        self.assertTrue(any(e == 'source' and p['replay_pass'] == names[1] for e, p in self.events()))
        self.assertEqual(self.g.client_config['replay_pass'], names[1])
        self.assertTrue(self.made[0].stopped)                          # old replay closed
        self.assertEqual(self.g.control(dict(cmd='start'))[0], 200)
        self.assertTrue(wait_until(lambda: self.g.state.status and self.g.state.status.get('state') == 'completed'))
        code, r = self.g.switch_source(dict(kind='live'))
        self.assertEqual((code, r['source'], self.g.state.source, self.g.replay_pass), (200, 'live', 'live', None))
        self.assertFalse(self.g.state.sim_connected)
        self.assertEqual(self.g.list_runs()['source'], 'live')

    def test_messages_of_a_replaced_source_are_ignored(self):
        stale_on_message, _ = self.g.bound_callbacks()      # callbacks of a source that is then replaced
        self.g.switch_source(dict(kind='live'))
        before = self.g.counts['meta']
        stale_on_message(dict(type='meta', meta=dict(pass_id='stale', devices={}), epoch=9, generation='old'))
        self.assertEqual(self.g.counts['meta'], before)
        self.assertNotEqual(self.g.state.pass_id, 'stale')

    def test_invalid_requests_keep_the_running_source(self):
        cur = self.g.source
        for body in (None, {}, dict(kind='x'), dict(kind='replay'), dict(kind='live', **{'pass': 'a'}),
                     dict(kind='replay', **{'pass': 'p'}, x=1)):
            self.assertEqual(self.g.switch_source(body)[0], 400, body)
        self.assertEqual(self.g.switch_source(dict(kind='replay', **{'pass': 'missing'}))[0], 400)
        self.assertIs(self.g.source, cur)
        self.assertEqual(self.g.control(dict(cmd='start'))[0], 200)      # running source still answers

    def test_discover_runs_lists_observation_fields_only(self):
        root = Path(self.tmp.name) / 'a'
        runs = discover_runs(root)
        self.assertEqual(len(runs), 1)
        self.assertEqual(set(runs[0]), {'pass_id', 'created_utc', 'streams', 'completed', 'end_reason'})
        self.assertEqual(runs[0]['streams'], {'lidar': 2})
        raw = json.loads((root / runs[0]['pass_id'] / 'manifest.json').read_text(encoding='utf-8'))
        self.assertNotIn('plan', json.dumps(runs))
        self.assertIn('calibration', raw)
