"""backend/subscriptions.py: what one browser asked to be sent, and the robot PTZ defect it fixes.

Added with Commit 4.1 (2026-12-20). The classification used to be written twice -- once in
`BrowserClient.wants()` and once inline in `push()` -- and the two had drifted: the second copy had no
robot branch, so a robot PTZ frame passed the first check and was dropped by the second whenever the
browser had the presentation stream off. That is exactly how the robot page is configured, so it
received no payload frames at all.

These tests pin the classifier, and then drive the real hub to show the frame now arrives.
"""
from __future__ import annotations

import unittest

from backend.api.hub import BrowserClient, BrowserHub
from backend.subscriptions import (INSTRUMENT_RGB, INSTRUMENT_THERMAL, PRESENTATION, ROBOT,
                                   classify_frame, default_subscriptions, frame_probe, newly_enabled,
                                   validate_subscription_request, wants_event, wants_frame)
from tests.fixtures.repository import CFG

LIMITS = dict(scan=4, frame=4, fusion=4, status=4)


def ptz_frame(stream='ptz_rgb', **extra):
    """A robot payload frame as sim/liveview/mission_phase.py publishes it."""
    return dict(stream=stream, instrument=False, robot=True, **extra)


def instrument_frame(stream='rgb_top', kind=None):
    return dict(stream=stream, instrument=True, kind=kind)


class FrameClassification(unittest.TestCase):
    def test_each_kind_of_frame_gets_its_own_role(self):
        self.assertEqual(classify_frame(ptz_frame()), ROBOT)
        self.assertEqual(classify_frame(instrument_frame('rgb_top')), INSTRUMENT_RGB)
        self.assertEqual(classify_frame(instrument_frame('thermal_left', 'thermal')), INSTRUMENT_THERMAL)
        self.assertEqual(classify_frame(dict(stream='presentation')), PRESENTATION)

    def test_a_robot_frame_marked_instrument_is_still_a_robot_frame(self):
        """The replay path stamps instrument=True on PTZ frames, so `robot` has to be tested first."""
        self.assertEqual(classify_frame(dict(stream='ptz_thermal', instrument=True, robot=True)), ROBOT)

    def test_a_payload_that_is_not_a_dict_is_treated_as_presentation(self):
        """V1 presentation entries carried no stream field; nothing else sends a non-dict frame."""
        for payload in (None, 'frame', 42):
            self.assertEqual(classify_frame(payload), PRESENTATION)


class WantsFrame(unittest.TestCase):
    def test_the_default_subscription_wants_everything(self):
        subs = default_subscriptions()
        for payload in (ptz_frame(), instrument_frame('rgb_top'),
                        instrument_frame('thermal_left', 'thermal'), dict(stream='presentation')):
            self.assertTrue(wants_frame(subs, payload), payload)

    def test_a_robot_frame_is_gated_by_the_robot_key_alone(self):
        """The defect: with presentation off, a robot frame must still arrive."""
        subs = dict(default_subscriptions(), presentation=False, rgb_streams=frozenset(), robot=True)
        self.assertTrue(wants_frame(subs, ptz_frame('ptz_rgb')))
        self.assertTrue(wants_frame(subs, ptz_frame('ptz_thermal')))
        self.assertFalse(wants_frame(subs, dict(stream='presentation')))

    def test_turning_the_robot_off_stops_its_frames_and_nothing_else(self):
        subs = dict(default_subscriptions(), robot=False)
        self.assertFalse(wants_frame(subs, ptz_frame()))
        self.assertTrue(wants_frame(subs, dict(stream='presentation')))
        self.assertTrue(wants_frame(subs, instrument_frame('rgb_top')))

    def test_a_stream_set_of_none_means_every_stream_of_that_kind(self):
        subs = dict(default_subscriptions(), rgb_streams=None)
        self.assertTrue(wants_frame(subs, instrument_frame('rgb_left')))
        self.assertTrue(wants_frame(subs, instrument_frame('a_stream_nobody_configured')))

    def test_an_empty_stream_set_is_not_the_same_as_none(self):
        subs = dict(default_subscriptions(), rgb_streams=frozenset())
        self.assertFalse(wants_frame(subs, instrument_frame('rgb_left')))

    def test_thermal_and_rgb_sets_are_independent(self):
        subs = dict(default_subscriptions(), rgb_streams=frozenset({'rgb_top'}),
                    thermal_streams=frozenset({'thermal_left'}))
        self.assertTrue(wants_frame(subs, instrument_frame('rgb_top')))
        self.assertFalse(wants_frame(subs, instrument_frame('rgb_left')))
        self.assertTrue(wants_frame(subs, instrument_frame('thermal_left', 'thermal')))
        self.assertFalse(wants_frame(subs, instrument_frame('thermal_right', 'thermal')))

    def test_only_scans_and_frames_are_gated(self):
        """A browser that missed a meta or a health event would show stale state with no way to notice."""
        subs = dict(default_subscriptions(), presentation=False, scans=False, robot=False)
        for event in ('meta', 'health', 'connection', 'ack', 'status', 'fusion', 'source', 'profile'):
            self.assertTrue(wants_event(subs, event, dict(anything=True)), event)
        self.assertFalse(wants_event(subs, 'scan', None))
        self.assertFalse(wants_event(subs, 'frame', ptz_frame()))


class HubDelivery(unittest.TestCase):
    """The real BrowserClient: `push` must agree with `wants`, which is what the defect broke."""

    def _client(self, **subs):
        c = BrowserClient(LIMITS)
        c.set_subscription(**subs)
        return c

    def drain(self, client):
        out = []
        while True:
            item = client.get(0.0)
            if item is None:
                return out
            out.append(item)

    def test_the_robot_page_receives_ptz_frames_with_presentation_off(self):
        """The defect, end to end: this is the robot page's subscription."""
        client = self._client(presentation=False, scans=False, rgb_streams=[], thermal_streams=[], robot=True)
        client.push('frame', ptz_frame('ptz_rgb'))
        client.push('frame', ptz_frame('ptz_thermal'))
        got = [p['stream'] for _, p in self.drain(client)]
        self.assertEqual(sorted(got), ['ptz_rgb', 'ptz_thermal'])

    def test_push_and_wants_agree_on_every_kind_of_frame(self):
        """They are the same question; two copies of the answer is what went wrong."""
        payloads = [ptz_frame('ptz_rgb'), ptz_frame('ptz_thermal'), instrument_frame('rgb_top'),
                    instrument_frame('thermal_left', 'thermal'), dict(stream='presentation')]
        for presentation in (True, False):
            for robot in (True, False):
                for rgb in (None, [], ['rgb_top']):
                    client = self._client(presentation=presentation, robot=robot, rgb_streams=rgb)
                    for payload in payloads:
                        with self.subTest(presentation=presentation, robot=robot, rgb=rgb,
                                          stream=payload['stream']):
                            client.push('frame', dict(payload))
                            delivered = bool(self.drain(client))
                            self.assertEqual(delivered, client.wants('frame', payload),
                                             'push dropped a frame wants() accepts, or the reverse')

    def test_turning_the_robot_subscription_off_stops_delivery(self):
        client = self._client(robot=False)
        client.push('frame', ptz_frame())
        self.assertEqual(self.drain(client), [])

    def test_scans_are_still_gated_by_their_own_key(self):
        client = self._client(scans=False)
        client.push('scan', dict(stream='lidar_left'))
        self.assertEqual(self.drain(client), [])
        client.set_subscription(scans=True)
        client.push('scan', dict(stream='lidar_left'))
        self.assertEqual(len(self.drain(client)), 1)

    def test_subscriptions_reports_the_robot_key(self):
        client = BrowserClient(LIMITS)
        self.assertTrue(client.subscriptions()['robot'])
        client.set_subscription(robot=False)
        self.assertFalse(client.subscriptions()['robot'])


class HubProbe(unittest.TestCase):
    """any_wants_frame: asked before a frame is encoded, so it must carry the robot flag too."""

    def hub(self):
        return BrowserHub(CFG.viewer.browser.queues)

    def test_a_probe_without_the_robot_flag_is_an_instrument_probe(self):
        probe = frame_probe('ptz_rgb', False)
        self.assertEqual(classify_frame(probe), PRESENTATION, 'which is exactly the bug, hence the flag')
        self.assertEqual(classify_frame(frame_probe('ptz_rgb', False, robot=True)), ROBOT)

    def test_the_robot_page_reports_wanting_ptz_frames(self):
        """Without `robot=True` the gateway answered "nobody wants it" and never encoded the picture."""
        hub = self.hub()
        client = hub.connect()
        client.set_subscription(presentation=False, rgb_streams=[], thermal_streams=[], robot=True)
        self.assertTrue(hub.any_wants_frame('ptz_rgb', False, robot=True))
        self.assertFalse(hub.any_wants_frame('presentation', False))

    def test_a_browser_with_the_robot_off_does_not_want_them(self):
        hub = self.hub()
        hub.connect().set_subscription(robot=False)
        self.assertFalse(hub.any_wants_frame('ptz_rgb', False, robot=True))

    def test_one_interested_browser_is_enough(self):
        hub = self.hub()
        hub.connect().set_subscription(robot=False)
        hub.connect().set_subscription(robot=True)
        self.assertTrue(hub.any_wants_frame('ptz_thermal', False, robot=True))

    def test_with_no_browser_ever_connected_everything_is_wanted(self):
        """A headless run records and fuses regardless; the first browser must find the caches filled."""
        self.assertTrue(self.hub().any_wants_frame('ptz_rgb', False, robot=True))


class RequestValidation(unittest.TestCase):
    def test_a_good_request_passes(self):
        self.assertIsNone(validate_subscription_request(dict(presentation=True, robot=False,
                                                             rgb_streams=['rgb_top'], thermal_streams=None)))

    def test_the_messages_name_the_offending_key(self):
        cases = [
            ({}, 'non-empty JSON object'),
            ('not a dict', 'non-empty JSON object'),
            (dict(nonsense=True), 'unknown subscription key(s): nonsense'),
            (dict(presentation='yes'), 'subscriptions.presentation must be a boolean'),
            (dict(robot=1), 'subscriptions.robot must be a boolean'),
            (dict(rgb_streams='rgb_top'), 'subscriptions.rgb_streams must be a list'),
            (dict(thermal_streams=['']), 'subscriptions.thermal_streams must be a list'),
        ]
        for body, needle in cases:
            with self.subTest(body=body):
                self.assertIn(needle, validate_subscription_request(body) or '')

    def test_the_robot_key_is_accepted(self):
        """It is in SUBSCRIPTION_KEYS; without it the robot page's own request would be a 400."""
        self.assertIsNone(validate_subscription_request(dict(robot=True)))


class Backfill(unittest.TestCase):
    def test_streams_turned_on_are_the_ones_to_backfill(self):
        prev = dict(rgb_streams=frozenset({'rgb_top'}))
        self.assertEqual(newly_enabled('rgb_streams', ['rgb_top', 'rgb_left'],
                                       dict(rgb_streams=['rgb_top', 'rgb_left']), prev), ['rgb_left'])

    def test_a_browser_that_already_had_them_all_gets_nothing_re_pushed(self):
        """None means every stream: it was already receiving them, so nothing is new."""
        self.assertEqual(newly_enabled('rgb_streams', ['rgb_top', 'rgb_left'],
                                       dict(rgb_streams=None), dict(rgb_streams=None)), [])

    def test_asking_for_all_backfills_every_available_stream_not_yet_held(self):
        prev = dict(thermal_streams=frozenset({'thermal_left'}))
        self.assertEqual(newly_enabled('thermal_streams', ['thermal_left', 'thermal_right'],
                                       dict(thermal_streams=None), prev), ['thermal_right'])


if __name__ == '__main__':
    unittest.main()
