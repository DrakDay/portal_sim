"""sim/liveview/payload_view.py: the payload's live pictures during a dispatch, on real encoder threads."""
from __future__ import annotations

import io
import types
import unittest

import numpy as np
from PIL import Image

from sim.liveview.payload_view import PayloadLiveView

RGB, THERMAL = 'ptz_rgb', 'ptz_thermal'
PREVIEW = dict(width=64, jpeg_quality=80, live_rate_hz=10)


class _Publisher:
    def __init__(self):
        self.frames = []

    def publish_frame(self, entry, jpeg):
        self.frames.append((entry, jpeg))


class _Capture:
    """Two heads; `answers` overrides what a head gives: None = the renderer had nothing, an exception is raised."""

    def __init__(self, **answers):
        self.channels, self.answers = {RGB: {}, THERMAL: {}}, answers

    def grab(self, which):
        answer = self.answers.get(which, np.full((72, 128, 4), 90, np.uint8))
        if isinstance(answer, Exception):
            raise answer
        return None if answer is None else (answer, {7: '/World/part'})

    def thermal_picture(self, frame):
        return frame


class _Synthesizer:
    """Turns prim ids into a picture; fails like the real one when it is not given the mapping."""

    def frame(self, ids, id_to_path, seq):
        if not id_to_path:
            raise ValueError('no mapping')
        return ids[..., :3]


def _run(updates, capture=None, synthesizer=_Synthesizer(), **preview):
    session = types.SimpleNamespace(publisher=_Publisher(), plan=types.SimpleNamespace(updates_hz=60.0), pass_id='p1',
                                    epoch=3, generation='g', _sim_t=lambda: 8.0)
    view = PayloadLiveView(session, capture or _Capture(), synthesizer, dict(PREVIEW, **preview))
    for _ in range(updates):
        view.step()
        if view.encoder is not None:                    # let the worker finish, so nothing is dropped for being late
            while view.encoder.q:
                pass
    view.close()
    return session.publisher.frames


class LivePictures(unittest.TestCase):
    def test_every_head_sends_at_the_configured_rate(self):
        frames = _run(60)
        for stream in ('ptz_rgb_live', 'ptz_thermal_live'):
            self.assertEqual(sum(e['stream'] == stream for e, _ in frames), 10)

    def test_a_picture_is_marked_as_the_robots_and_is_reduced(self):
        entry, jpeg = _run(6)[0]
        self.assertEqual(entry['stream'], 'ptz_rgb_live')
        self.assertEqual((entry['robot'], entry['live'], entry['instrument']), (True, True, False))
        self.assertNotIn('waypoint_id', entry, 'only a photograph belongs to an inspection point')
        self.assertEqual((entry['pass_id'], entry['epoch'], entry['generation']), ('p1', 3, 'g'))
        self.assertEqual(Image.open(io.BytesIO(jpeg)).size, (64, 36))
        self.assertEqual((entry['width'], entry['height']), (64, 36))

    def test_a_rate_of_zero_sends_nothing(self):
        self.assertEqual(_run(60, live_rate_hz=0), [])

    def test_without_a_temperature_model_there_is_no_thermal_picture(self):
        """The head delivers prim ids; shown as they are they would look like a thermal image and not be one."""
        self.assertEqual({e['stream'] for e, _ in _run(6, synthesizer=None)}, {'ptz_rgb_live'})

    def test_a_missing_or_failing_head_costs_neither_the_other_nor_the_dispatch(self):
        frames = _run(12, _Capture(ptz_thermal=None))
        self.assertEqual({e['stream'] for e, _ in frames}, {'ptz_rgb_live'})
        with self.assertLogs('sim.liveview.payload_view', 'ERROR') as log:
            frames = _run(12, _Capture(ptz_rgb=RuntimeError('no buffer')))
        self.assertEqual({e['stream'] for e, _ in frames}, {'ptz_thermal_live'})
        self.assertEqual(len(log.records), 1, 'said once, not at every picture')


if __name__ == '__main__':
    unittest.main()
