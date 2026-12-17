"""backend/sources/live.py: the link to a running simulator."""
from __future__ import annotations

import unittest


class LiveLinkCommands(unittest.TestCase):
    """Commands the live source answers itself."""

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
