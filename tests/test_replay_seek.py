"""Replay seek (viewer redesign 2026-12-15): jump to a pass time by re-delivering the recording up to it, then hold."""
from __future__ import annotations

import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from portal_core.live.control import (BROWSER_COMMANDS, COMMANDS, COMPLETED, PAUSED, CommandRejected,  # noqa: E402
                                      parse_command)
from tests.test_live_viewer import synthetic_run, wait_until  # noqa: E402

P = dict(presets={'overview': {}}, speed_choices=(0.5, 1.0), allow_unthrottled=True)


class SeekContractTests(unittest.TestCase):
    def test_seek_is_a_browser_command_but_never_a_simulator_command(self):
        self.assertIn('seek', BROWSER_COMMANDS)
        self.assertNotIn('seek', COMMANDS)
        with self.assertRaises(CommandRejected):
            parse_command(dict(id='a', cmd='seek', args=dict(t=1.0)), **P)          # simulator side (allowed=COMMANDS)

    def test_seek_arguments_are_validated(self):
        ok = parse_command(dict(id='a', cmd='seek', args=dict(t=2)), **P, allowed=BROWSER_COMMANDS)
        self.assertEqual(ok.args, dict(t=2.0))
        for bad in (dict(), dict(t=-1.0), dict(t=True), dict(t='1'), dict(t=float('nan')), dict(t=1.0, x=1)):
            with self.assertRaises(CommandRejected, msg=bad):
                parse_command(dict(id='a', cmd='seek', args=bad), **P, allowed=BROWSER_COMMANDS)

    def test_live_link_rejects_seek_without_contacting_the_simulator(self):
        from backend.sources.live import LiveLink

        class NoClient:
            def request(self, *a, **k):
                raise AssertionError('seek must not reach the simulator')

        link = LiveLink.__new__(LiveLink)
        link.control_client, link.ack_timeout_s = NoClient(), 1.0
        a = link.control('seek', dict(t=1.0), 'r1')
        self.assertFalse(a['ok'])
        self.assertIn('recorded pass', a['error'])


class ReplaySeekTests(unittest.TestCase):
    def test_seek_redelivers_up_to_target_in_a_new_epoch_then_holds(self):
        from backend.sources.replay import ReplaySource
        with tempfile.TemporaryDirectory() as tmp:
            run = synthetic_run(tmp, scans=6)                 # scans end at 0.1 .. 0.6 s, two streams
            msgs = []
            src = ReplaySource(run, msgs.append, rate=1.0, status_hz=50, rtf_window_s=1)
            src.start()
            self.addCleanup(src.close)
            a = src.control('seek', dict(t=0.35), 'r1')
            self.assertEqual((a['ok'], a['state'], a['epoch']), (True, PAUSED, 1))
            self.assertTrue(wait_until(lambda: src.seek_to is None))
            scans = [m for m in msgs if m['type'] == 'scan' and m['acq']['epoch'] == 1]
            self.assertEqual(sorted(round(m['entry']['t_end'], 6) for m in scans), [0.1, 0.1, 0.2, 0.2, 0.3, 0.3])
            self.assertEqual((src.state, round(src.sim_t, 6)), (PAUSED, 0.3))
            time.sleep(0.2)                                   # held: nothing more is delivered while paused
            self.assertEqual(len([m for m in msgs if m['type'] == 'scan' and m['acq']['epoch'] == 1]), 6)
            self.assertIsNone(msgs[-1]['status']['seeking'] if msgs[-1]['type'] == 'status' else None)
            src.control('speed', dict(rate=None), 'r2')
            self.assertTrue(src.control('resume', {}, 'r3')['ok'])
            self.assertTrue(wait_until(lambda: src.state == COMPLETED))
            self.assertEqual(len([m for m in msgs if m['type'] == 'scan' and m['acq']['epoch'] == 1]), 12)

    def test_seek_backwards_and_past_the_end(self):
        from backend.sources.replay import ReplaySource
        with tempfile.TemporaryDirectory() as tmp:
            run = synthetic_run(tmp, scans=4)
            msgs = []
            src = ReplaySource(run, msgs.append, rate=None, status_hz=50, rtf_window_s=1)
            src.start()
            self.addCleanup(src.close)
            src.control('seek', dict(t=99.0), 'r1')
            self.assertTrue(wait_until(lambda: src.seek_to is None))
            self.assertEqual(len([m for m in msgs if m['type'] == 'scan' and m['acq']['epoch'] == 1]), 8)
            src.control('seek', dict(t=0.1), 'r2')
            self.assertTrue(wait_until(lambda: src.seek_to is None))
            ep2 = [m for m in msgs if m['type'] == 'scan' and m['acq']['epoch'] == 2]
            self.assertEqual([round(m['entry']['t_end'], 6) for m in ep2], [0.1, 0.1])
            self.assertEqual([m['epoch'] for m in msgs if m['type'] == 'meta'], [0, 1, 2])


class ReplayPrefetchTests(unittest.TestCase):
    def test_prefetch_delivers_the_same_messages_in_the_same_order(self):
        import numpy as np
        from backend.sources.replay import ReplaySource

        def replay(run, **kw):
            msgs = []
            src = ReplaySource(run, msgs.append, rate=None, status_hz=50, rtf_window_s=1, **kw)
            src.start()
            self.addCleanup(src.close)
            src.control('start', {}, 'r1')
            self.assertTrue(wait_until(lambda: src.state == COMPLETED))
            return [m for m in msgs if m['type'] == 'scan']

        with tempfile.TemporaryDirectory() as tmp:
            run = synthetic_run(tmp, scans=8)
            seq, par = replay(run), replay(run, prepare_threads=4, lookahead_items=6)
            self.assertEqual([(m['stream'], m['entry']['t_end']) for m in seq], [(m['stream'], m['entry']['t_end']) for m in par])
            for a, b in zip(seq, par):
                np.testing.assert_array_equal(a['points'], b['points'])


if __name__ == '__main__':
    unittest.main()
