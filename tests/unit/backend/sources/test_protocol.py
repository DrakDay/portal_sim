"""backend/sources/protocol.py: the message shapes both sources put on the wire, and the gateway contract.

Extracted with Commit 4.1 (2026-12-20). The gateway reads these messages by key, so the keys are the
interface: these tests pin them against what `LiveLink` and `ReplaySource` built inline before.
"""
from __future__ import annotations

import unittest

from backend.sources.protocol import (MessageSource, frame_message, meta_message, rejected_ack,
                                      scan_message, status_message)
from portal_core.live import acquisition

MANIFEST = dict(pass_id='p1', devices={}, streams={})


class MessageShapes(unittest.TestCase):
    def test_a_meta_message_carries_the_acquisition_identity_three_ways(self):
        """The gateway prefers `acq`; `generation` and `epoch` are the older spelling it falls back to."""
        m = meta_message(MANIFEST, 'gen1', 3, wall=100.0)
        self.assertEqual(m['type'], 'meta')
        self.assertIs(m['meta'], MANIFEST)
        self.assertEqual((m['generation'], m['epoch']), ('gen1', 3))
        self.assertEqual(m['acq'], acquisition('gen1', 3))
        self.assertEqual(m['received_wall'], 100.0)

    def test_a_scan_message_names_its_stream_beside_the_entry(self):
        points = object()
        m = scan_message('lidar_left', dict(t_start=1.0, t_end=1.1), points, 'g', 2, wall=50.0)
        self.assertEqual(m['type'], 'scan')
        self.assertEqual(m['stream'], 'lidar_left')
        self.assertIs(m['points'], points)
        self.assertEqual((m['received_wall'], m['published_wall']), (50.0, 50.0))
        self.assertEqual(m['acq'], acquisition('g', 2))

    def test_a_frame_message_names_its_stream_only_inside_the_entry(self):
        """GatewayState.on_frame reads entry['stream'], defaulting to presentation for V1 recordings."""
        m = frame_message(dict(stream='rgb_top', seq=4), b'jpeg', 'g', 1, wall=7.0)
        self.assertEqual(m['type'], 'frame')
        self.assertNotIn('stream', m)
        self.assertEqual(m['entry']['stream'], 'rgb_top')
        self.assertEqual(m['jpeg'], b'jpeg')

    def test_a_status_message_wraps_the_sources_own_status(self):
        st = dict(state='running', epoch=1)
        m = status_message(st, wall=9.0)
        self.assertEqual(m['type'], 'status')
        self.assertIs(m['status'], st)
        self.assertEqual((m['received_wall'], m['published_wall']), (9.0, 9.0))

    def test_the_wall_clock_defaults_to_now(self):
        self.assertGreater(meta_message(MANIFEST, 'g', 0)['received_wall'], 1.7e9)
        self.assertGreater(status_message(dict(state='idle'))['received_wall'], 1.7e9)


class RejectedAck(unittest.TestCase):
    def test_it_is_the_dict_livelink_used_to_build_by_hand(self):
        """Field for field: the browser must see no difference from before the extraction."""
        was = dict(type='ack', id='req-7', cmd='seek', ok=False, state=None, epoch=None, pass_id=None,
                   error='seek is only available when replaying a recorded pass', applied={})
        self.assertEqual(rejected_ack('seek', 'req-7', 'seek is only available when replaying a recorded pass'), was)

    def test_the_request_id_and_command_come_back_so_the_browser_can_match_it(self):
        out = rejected_ack('seek', 'abc', 'nope')
        self.assertEqual((out['id'], out['cmd'], out['ok']), ('abc', 'seek', False))


class GatewayContract(unittest.TestCase):
    def test_both_shipped_sources_satisfy_it(self):
        from backend.sources.live import LiveLink
        from backend.sources.replay import ReplaySource
        for cls in (LiveLink, ReplaySource):
            for name in ('start', 'control', 'close'):
                self.assertTrue(callable(getattr(cls, name, None)), f'{cls.__name__}.{name}')

    def test_an_object_missing_a_method_is_not_a_source(self):
        class Partial:
            def start(self):
                pass

        self.assertNotIsInstance(Partial(), MessageSource)


if __name__ == '__main__':
    unittest.main()
