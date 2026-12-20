"""The payload video's tally: sim/acquisition/payload_accounting.py.

tests/unit/sim/scene_builder/test_payload_video.py drives this through `PayloadCapture.record_video_frame`,
which is where the 2026-12-19 loss happened. These cases check the tally on its own, so the rule that came
out of that loss -- a frame the renderer never produced is a gap, and `frames` counts only what carried
pixels -- holds whoever is counting.
"""
from __future__ import annotations

import unittest

from sim.acquisition.payload_accounting import REASONS, VideoAccounting, new_counters

RGB, THERMAL = 'ptz_rgb', 'ptz_thermal'


class CountingTests(unittest.TestCase):
    def test_a_fresh_tally_starts_at_zero_for_every_reason(self):
        self.assertEqual(new_counters(), {r: 0 for r in REASONS})
        self.assertEqual(VideoAccounting([RGB]).counters[RGB], new_counters())

    def test_an_unknown_outcome_is_refused(self):
        """A typo must not silently create a new counter nobody reads."""
        acc = VideoAccounting([RGB])
        with self.assertRaises(ValueError):
            acc.count(RGB, 'dropped')

    def test_counting_a_camera_not_declared_up_front_still_works(self):
        acc = VideoAccounting()
        acc.count(RGB, 'recorded')
        self.assertEqual(acc.recorded(RGB), 1)


class FramesTests(unittest.TestCase):
    """`frames` is frames RECORDED, never sampling updates attempted. That distinction is the fix."""

    def test_an_empty_buffer_does_not_advance_the_frame_count(self):
        """The 2026-12-19 defect exactly: 83 % of a mission's frames vanished because this advanced."""
        acc = VideoAccounting([RGB])
        for _ in range(10):
            acc.count(RGB, 'empty_buffer')
        self.assertEqual(acc.frames, 0)
        self.assertEqual(acc.recorded(RGB), 0)

    def test_neither_do_rejected_or_unrenderable_frames(self):
        acc = VideoAccounting([RGB])
        acc.count(RGB, 'rejected')
        acc.count(RGB, 'not_renderable')
        self.assertEqual(acc.frames, 0)

    def test_frames_is_the_best_camera_not_the_sum(self):
        """Two heads record the same mission: 5 frames each is a 5-frame video, not a 10-frame one."""
        acc = VideoAccounting([RGB, THERMAL])
        for _ in range(5):
            acc.count(RGB, 'recorded')
            acc.count(THERMAL, 'recorded')
        self.assertEqual(acc.frames, 5)

    def test_one_head_failing_entirely_is_visible_in_the_other(self):
        """pass_20261219_203305: thermal rejected 607/607 while RGB recorded perfectly."""
        acc = VideoAccounting([RGB, THERMAL])
        for _ in range(7):
            acc.count(RGB, 'recorded')
            acc.count(THERMAL, 'rejected')
        self.assertEqual(acc.frames, 7)
        self.assertEqual(acc.recorded(THERMAL), 0)

    def test_no_cameras_at_all_is_zero_frames(self):
        self.assertEqual(VideoAccounting().frames, 0)


class SequenceNumberTests(unittest.TestCase):
    def test_recorded_is_the_next_sequence_number(self):
        """The synthesiser's noise model advances per frame; a frame that does not exist must not
        consume a sequence number."""
        acc = VideoAccounting([THERMAL])
        self.assertEqual(acc.recorded(THERMAL), 0)
        acc.count(THERMAL, 'recorded')
        self.assertEqual(acc.recorded(THERMAL), 1)
        acc.count(THERMAL, 'empty_buffer')
        self.assertEqual(acc.recorded(THERMAL), 1)

    def test_each_camera_keeps_its_own_sequence(self):
        acc = VideoAccounting([RGB, THERMAL])
        for _ in range(3):
            acc.count(RGB, 'recorded')
        self.assertEqual((acc.recorded(RGB), acc.recorded(THERMAL)), (3, 0))


class DiagnosticsTests(unittest.TestCase):
    def test_attempted_and_recorded_are_reported_apart(self):
        acc = VideoAccounting([RGB])
        for _ in range(3):
            acc.count(RGB, 'recorded')
        acc.count(RGB, 'empty_buffer')
        d = acc.diagnostics()[RGB]
        self.assertEqual(d['recorded'], 3)
        self.assertEqual(d['attempted'], 4)
        self.assertEqual(d['recorded_fraction'], 0.75)

    def test_the_tick_rate_is_carried_through(self):
        """So a short video can be read against the rate it was sampled at."""
        acc = VideoAccounting([RGB])
        acc.count(RGB, 'recorded')
        self.assertEqual(acc.diagnostics({RGB: 30.0})[RGB]['tick_rate_hz'], 30.0)
        self.assertEqual(acc.diagnostics()[RGB]['tick_rate_hz'], 0.0)

    def test_a_camera_that_attempted_nothing_reports_no_fraction(self):
        """0/0 is not 0 %: it means the video was never sampled, which is a different story."""
        d = VideoAccounting([RGB]).diagnostics()[RGB]
        self.assertEqual(d['attempted'], 0)
        self.assertNotIn('recorded_fraction', d)

    def test_diagnostics_does_not_alias_the_live_counters(self):
        acc = VideoAccounting([RGB])
        d = acc.diagnostics()
        acc.count(RGB, 'recorded')
        self.assertEqual(d[RGB]['recorded'], 0)


if __name__ == '__main__':
    unittest.main()
