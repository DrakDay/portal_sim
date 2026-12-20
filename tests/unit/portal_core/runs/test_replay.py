"""portal_core/runs/replay.py: merging and pacing the recorded streams of a pass.

Two near-identical iterators existed until 2026-12-20 -- Run.iter_scans and tools/run_fusion.py's
iter_scans_and_frames -- and a replay only means something if it delivers what the gateway delivers. These
tests pin the ordering both callers now share, and that Run.iter_scans still yields exactly what it did.
"""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import numpy as np

from portal_core import LIDAR_DTYPE, Run, RunWriter
from portal_core.runs.replay import iter_replay, pace, replay_items
from tests.fixtures.thermal_stream import thermal_run


def lidar_only_run(tmp: str, periods: int = 4) -> Run:
    """Two LiDAR streams over `periods` scan periods, nothing else."""
    w = RunWriter(Path(tmp))
    for k in range(periods):
        t0 = 1.0 + 0.1 * k
        for stream in ('lidar_left', 'lidar_right'):
            pts = np.zeros(8, LIDAR_DTYPE)
            pts['ring'] = np.arange(8, dtype=np.uint16)
            pts['t'] = t0 + 0.05
            w.write_lidar_scan(stream, pts, t0, t0 + 0.1, {})
    w.finish(dict(streams={s: dict(kind='lidar') for s in ('lidar_left', 'lidar_right')}))
    return Run(w.dir)


class Ordering(unittest.TestCase):
    def test_scans_come_in_acquisition_order_by_their_end(self):
        """A scan is complete only at t_end; that is when the gateway can deliver it."""
        with tempfile.TemporaryDirectory() as tmp:
            run = lidar_only_run(tmp)
            items = replay_items(run, feed_rgb=False, feed_thermal=False)
            self.assertEqual(len(items), 8)
            times = [t for t, _is_scan, _s, _e in items]
            self.assertEqual(times, sorted(times))
            for t, _is_scan, stream, entry in items:
                self.assertEqual(t, entry['t_end'])

    def test_ordering_is_deterministic_for_identically_stamped_streams(self):
        """Both LiDARs share every scan period, so only a stable tie-break keeps replays reproducible."""
        with tempfile.TemporaryDirectory() as tmp:
            run = lidar_only_run(tmp)
            first = [(t, s) for t, _i, s, _e in replay_items(run, feed_rgb=False, feed_thermal=False)]
            second = [(t, s) for t, _i, s, _e in replay_items(run, feed_rgb=False, feed_thermal=False)]
            self.assertEqual(first, second)

    def test_frames_are_ordered_by_sim_t_and_interleave_with_scans(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = thermal_run(tmp)
            items = replay_items(run, feed_rgb=False, feed_thermal=True)
            frames = [(t, s, e) for t, is_scan, s, e in items if not is_scan]
            self.assertEqual(len(frames), 6)
            for t, _s, entry in frames:
                self.assertEqual(t, entry['sim_t'])
            self.assertEqual(sorted(t for t, *_ in items), [t for t, *_ in items])

    def test_switching_a_modality_off_removes_only_that_modality(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = thermal_run(tmp)
            with_thermal = replay_items(run, feed_rgb=False, feed_thermal=True)
            without = replay_items(run, feed_rgb=False, feed_thermal=False)
            self.assertEqual(len(with_thermal) - len(without), 6)
            self.assertTrue(all(is_scan for _t, is_scan, _s, _e in without))


class Pacing(unittest.TestCase):
    def test_without_a_rate_nothing_sleeps_and_published_is_now(self):
        items = [(1.0, 1, 'a', {}), (99.0, 1, 'b', {})]
        out = list(pace(iter(items), None))
        self.assertEqual([i for i, _p in out], items)
        for (_item, published) in out:
            self.assertGreater(published, 0.0)

    def test_published_wall_follows_simulation_time_divided_by_the_rate(self):
        """At rate r, an item stamped dt after the first is published dt/r later -- the replay's whole point."""
        items = [(10.0, 1, 'a', {}), (10.2, 1, 'b', {}), (10.6, 1, 'c', {})]
        out = list(pace(iter(items), 1000.0))        # fast enough that the sleeps are negligible
        base = out[0][1]
        # The origin is read from the wall clock once, so the offsets carry its resolution (~30 ns here);
        # the tolerance is for the clock, not for the arithmetic, which is exact.
        self.assertAlmostEqual(out[1][1] - base, 0.2 / 1000.0, delta=1e-6)
        self.assertAlmostEqual(out[2][1] - base, 0.6 / 1000.0, delta=1e-6)
        self.assertAlmostEqual((out[2][1] - base) / (out[1][1] - base), 3.0, places=3)

    def test_an_empty_pass_does_not_divide_by_an_unset_origin(self):
        self.assertEqual(list(pace(iter([]), 1.0)), [])


class ShapeOfEachItem(unittest.TestCase):
    def test_a_scan_carries_what_fusion_and_the_live_source_both_expect(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = lidar_only_run(tmp, periods=1)
            scan = next(iter_replay(run))
            self.assertEqual(set(scan), {'stream', 'entry', 'points', 'received_wall', 'published_wall'})
            self.assertEqual(len(scan['points']), 8)

    def test_a_thermal_frame_is_fed_as_celsius_with_its_camera(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = thermal_run(tmp)
            frames = [i for i in iter_replay(run, feed_thermal=True) if i.get('kind') == 'frame']
            self.assertEqual(len(frames), 6)
            self.assertEqual(frames[0]['temp_c'].shape, (48, 64))
            self.assertAlmostEqual(float(np.nanmean(frames[3]['temp_c'])), 23.0, places=2)
            self.assertIn('camera', frames[0]['entry'])


class ReaderStillDelegates(unittest.TestCase):
    def test_run_iter_scans_yields_the_lidar_stream_and_nothing_else(self):
        """Run.iter_scans is this iterator with the frame streams off; a thermal pass must not change it."""
        with tempfile.TemporaryDirectory() as tmp:
            run = thermal_run(tmp)
            scans = list(run.iter_scans())
            self.assertEqual(len(scans), 1)
            self.assertEqual(scans[0]['stream'], 'lidar_left')
            self.assertNotIn('kind', scans[0])


if __name__ == '__main__':
    unittest.main()
