"""Gateway data-source switching (viewer 2026-12-15): live <-> replay of any recorded pass at runtime."""
from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gateway.app import Gateway  # noqa: E402
from gateway.sources import ReplaySource, discover_runs  # noqa: E402
from portal_core import Run  # noqa: E402
from tests.test_live_viewer import CFG, PRESETS, instruments, synthetic_run, wait_until  # noqa: E402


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


if __name__ == '__main__':
    unittest.main()
