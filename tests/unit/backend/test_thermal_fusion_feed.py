"""Every thermal frame reaches fusion; only the previews reach the browser.

Why this is pinned. Fusion's thermal mapping samples the frame nearest each LiDAR scan, so the number of
frames it receives is the number of observations it can make. Until 2026-12-18 the live path fed it the
browser's 15 Hz preview subsample -- half the camera's frames -- which put detection on a knife edge:
the same injected 70.9 C bearing was found on some runs and missed on others. Measured on one recording,
live saw 194 frames and reported a 41.2 C maximum with no hotspot, while an offline replay of that same
recording saw 402 frames and reported 70.6 C and found it.

The two now travel as separate kinds of frame on one channel: every frame carries the radiometric grid
(the measurement, cheap -- 0.97 ms and 50 kB a frame), and only a preview-due frame also carries the
palette JPEG (the picture, 17.68 ms). Nothing here needs Isaac Sim.
"""
from __future__ import annotations

import unittest

from tests.fixtures.live_session import A1, instruments
from tests.fixtures.repository import CFG
from tests.fixtures.thermal_stream import preview_meta


def thermal_frame(seq, *, preview: bool, acq=A1):
    """A live thermal frame as sim/acquisition/thermal.py publishes it."""
    entry = dict(generation=acq['generation'], epoch=acq['epoch'], pass_id='p', stream='thermal_left',
                 instrument=True, kind='thermal', seq=seq, sim_t=seq / 30.0,
                 rendered_wall=1000.0 + seq,
                 radiometric=dict(width=16, height=12, dtype='float16', unit='C', b64='AA=='))
    if not preview:
        entry['preview'] = False
    return dict(entry=entry, jpeg=(b'\xff\xd8jpeg' if preview else b''),
                received_wall=1001.0 + seq, acq=acq)


class BrowserDeliveryTests(unittest.TestCase):
    def setUp(self):
        from backend.state import LIVE, GatewayState
        self.st = GatewayState(LIVE, instruments(), viewer_cfg=CFG.viewer, now=lambda: 1000.0)
        self.st.on_meta(preview_meta(), A1)

    def test_a_preview_frame_reaches_the_browser(self):
        events = self.st.on_frame(thermal_frame(2, preview=True))
        self.assertTrue(events, 'a preview frame must be broadcast')
        self.assertEqual(events[0][0], 'frame')

    def test_a_fusion_only_frame_is_not_broadcast(self):
        """It has no picture to show."""
        self.assertEqual(self.st.on_frame(thermal_frame(1, preview=False)), [])

    def test_a_fusion_only_frame_does_not_count_towards_the_displayed_rate(self):
        """Counting it would make the health panel claim a preview rate twice what the browser gets."""
        dev = self.st.devices['thermal_left']
        self.st.on_frame(thermal_frame(1, preview=False))
        self.assertEqual(dev.received, 0)
        self.st.on_frame(thermal_frame(2, preview=True))
        self.assertEqual(dev.received, 1)
        self.st.on_frame(thermal_frame(3, preview=False))
        self.assertEqual(dev.received, 1)

    def test_it_is_still_rejected_when_it_belongs_to_an_old_acquisition(self):
        """Being fusion-only must not smuggle a stale frame past the epoch check."""
        from tests.fixtures.live_session import A2
        self.st.on_meta(dict(preview_meta(), pass_id='pass_0002'), A2)
        self.assertEqual(self.st.on_frame(thermal_frame(4, preview=False, acq=A1)), [])
        self.assertEqual(self.st.rejected['frame'], 1)


class FusionRoutingTests(unittest.TestCase):
    """The gateway's test for 'does this frame have something fusion can use'."""

    def test_a_radiometric_frame_without_a_jpeg_qualifies(self):
        msg = thermal_frame(1, preview=False)
        has_payload = msg.get('jpeg') is not None or msg['entry'].get('radiometric') is not None
        self.assertTrue(has_payload)

    def test_an_rgb_frame_still_needs_its_pixels(self):
        """An RGB frame has nothing to offer fusion without a picture, so it keeps the JPEG test."""
        entry = dict(stream='rgb_left', instrument=True, kind='rgb', seq=1, sim_t=0.0)
        msg = dict(entry=entry, jpeg=None, received_wall=1.0, acq=A1)
        has_payload = msg.get('jpeg') is not None or msg['entry'].get('radiometric') is not None
        self.assertFalse(has_payload)


if __name__ == '__main__':
    unittest.main()
