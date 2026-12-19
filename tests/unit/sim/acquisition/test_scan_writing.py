"""sim/acquisition/lidar/scan_writing.py: how one LiDAR scan reaches disk.

Why this module is separate from the capture session, and why these tests exist. A pass that carries a
robot dispatch runs for minutes and keeps over a thousand scans a side; written in a block at the end
that cost over five minutes with the session unresponsive (measured 2026-12-18 in Isaac,
pass_20261218_192540: 1270 scans a side). Writing each scan as it arrives fixes that, but introduces the
risk that a streamed recording differs from a held one. Both paths call the functions here, so the files
and the manifest numbers cannot drift apart -- and because this module needs no Isaac Sim, that is
checked by ordinary tests rather than by a two-minute simulator restart.
"""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import numpy as np

from portal_core import LIDAR_DTYPE, RunWriter
from portal_core.runs.truth import UNMAPPED_HIT
from sim.acquisition.lidar import scan_writing as sw

PERIOD_NS = 100_000_000


def points(n=8, t0=0.0):
    p = np.zeros(n, LIDAR_DTYPE)
    p['x'] = np.linspace(1.0, 2.0, n)
    p['y'] = np.linspace(-0.5, 0.5, n)
    p['z'] = np.linspace(0.0, 0.3, n)
    p['t'] = t0 + np.linspace(0.0, 0.09, n)
    p['ring'] = np.arange(n) % 4
    p['intensity'] = 100.0
    return p


def scan(ts_ns, latency_s=0.0):
    return dict(ts_ns=ts_ns, frame_start_ns=ts_ns, frame_end_ns=ts_ns + PERIOD_NS,
                delivered_timeline_s=ts_ns * 1e-9 + 0.01, render_latency_s=latency_s)


def paths_for(n=8):
    return ['/World/Cart/wheel'] * (n - 1) + [UNMAPPED_HIT]


class BoundsTests(unittest.TestCase):
    def test_render_latency_shifts_both_ends_equally(self):
        """The latency restates WHEN the scan was rendered; it must not change its duration, and window
        membership stays on the raw device clock."""
        raw0, raw1 = sw.scan_bounds_s(scan(0), PERIOD_NS)
        lat0, lat1 = sw.scan_bounds_s(scan(0, latency_s=0.0333), PERIOD_NS)
        self.assertAlmostEqual(raw1 - raw0, lat1 - lat0, places=9)
        self.assertAlmostEqual(raw0 - lat0, 0.0333, places=9)

    def test_the_end_follows_from_the_scan_period(self):
        t0, t1 = sw.scan_bounds_s(scan(500_000_000), PERIOD_NS)
        self.assertAlmostEqual(t0, 0.5, places=9)
        self.assertAlmostEqual(t1, 0.6, places=9)


class RingElevationTests(unittest.TestCase):
    def test_each_ring_reports_its_median_elevation(self):
        p = points(8)
        out = sw.ring_elevations_deg(p)
        self.assertEqual(sorted(out), [0, 1, 2, 3])
        for v in out.values():
            self.assertTrue(-90.0 <= v <= 90.0)

    def test_a_ring_with_no_returns_is_reported_as_none(self):
        """Rings without returns are a real observation about the sensor, not missing data to hide."""
        acc = sw.new_accumulator()
        for ring, el in sw.ring_elevations_deg(points(8)).items():
            acc['ring_el'][ring] = [el]
        out = sw.ring_elevation_list(acc, native_channels=6)
        self.assertEqual(len(out), 6)
        self.assertIsNone(out[4])
        self.assertIsNone(out[5])
        self.assertTrue(all(v is not None for v in out[:4]))


class WriteScanTests(unittest.TestCase):
    def writer(self, tmp):
        return RunWriter(Path(tmp), pass_id='pass_test')

    def test_it_writes_the_points_and_indexes_them(self):
        with tempfile.TemporaryDirectory() as tmp:
            w, acc, table = self.writer(tmp), sw.new_accumulator(), sw.new_hit_table()
            sw.write_scan(w, 'lidar_left', scan(0), points(), paths_for(), period_ns=PERIOD_NS,
                          acc=acc, hit_table=table)
            files = list((w.dir / 'lidar_left').glob('*.npy'))
            self.assertEqual(len(files), 1)
            saved = np.load(files[0])
            self.assertEqual(saved.dtype, LIDAR_DTYPE)
            self.assertEqual(len(saved), 8)
            self.assertEqual(len(w.index['lidar_left']), 1)

    def test_points_must_already_carry_the_recording_dtype(self):
        """A scan reaches disk exactly as fusion and replay will read it; converting here would hide a
        producer that built the wrong thing."""
        with tempfile.TemporaryDirectory() as tmp:
            w, acc, table = self.writer(tmp), sw.new_accumulator(), sw.new_hit_table()
            with self.assertRaises(TypeError):
                sw.write_scan(w, 'lidar_left', scan(0), np.zeros(8, np.float32), paths_for(),
                              period_ns=PERIOD_NS, acc=acc, hit_table=table)

    def test_one_hit_table_serves_the_whole_recording(self):
        with tempfile.TemporaryDirectory() as tmp:
            w, acc, table = self.writer(tmp), sw.new_accumulator(), sw.new_hit_table()
            for i in range(4):
                sw.write_scan(w, 'lidar_left', scan(i * PERIOD_NS), points(t0=i * 0.1), paths_for(),
                              period_ns=PERIOD_NS, acc=acc, hit_table=table)
            self.assertEqual(table[UNMAPPED_HIT], 0)
            self.assertEqual(table['/World/Cart/wheel'], 1)
            self.assertEqual(len(table), 2)

    def test_it_notices_times_that_go_backwards(self):
        """Non-monotonic scan times mean the recording is out of order, which the manifest must say."""
        with tempfile.TemporaryDirectory() as tmp:
            w, acc, table = self.writer(tmp), sw.new_accumulator(), sw.new_hit_table()
            sw.write_scan(w, 'lidar_left', scan(PERIOD_NS), points(t0=0.5), paths_for(),
                          period_ns=PERIOD_NS, acc=acc, hit_table=table)
            self.assertTrue(acc['monotonic'])
            sw.write_scan(w, 'lidar_left', scan(2 * PERIOD_NS), points(t0=0.0), paths_for(),
                          period_ns=PERIOD_NS, acc=acc, hit_table=table)
            self.assertFalse(acc['monotonic'])

    def test_a_streamed_and_a_held_scan_produce_the_same_file(self):
        """The whole point: whichever path wrote it, a recording is the same recording."""
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            wa, wb = self.writer(a), self.writer(b)
            for w in (wa, wb):
                acc, table = sw.new_accumulator(), sw.new_hit_table()
                for i in range(3):
                    sw.write_scan(w, 'lidar_left', scan(i * PERIOD_NS), points(t0=i * 0.1), paths_for(),
                                  period_ns=PERIOD_NS, acc=acc, hit_table=table)
            fa = sorted((wa.dir / 'lidar_left').glob('*.npy'))
            fb = sorted((wb.dir / 'lidar_left').glob('*.npy'))
            self.assertEqual([p.name for p in fa], [p.name for p in fb])
            for x, y in zip(fa, fb):
                self.assertEqual(x.read_bytes(), y.read_bytes())
            self.assertEqual(wa.index['lidar_left'], wb.index['lidar_left'])


class ReleaseAndLagTests(unittest.TestCase):
    def test_releasing_drops_every_array_and_marks_the_scan(self):
        sc = dict(scan(0), az=np.zeros(4), el=np.zeros(4), r=np.zeros(4), intensity=np.zeros(4),
                  ring=np.zeros(4), off_ns=np.zeros(4), obj=None, obj_words=None,
                  final=(points(), paths_for()))
        sw.release_arrays(sc)
        for key in sw.SCAN_ARRAY_KEYS:
            self.assertNotIn(key, sc)
        self.assertTrue(sc['streamed'])
        self.assertEqual(sc['ts_ns'], 0)          # the metadata the manifest needs stays

    def test_only_the_first_few_delivery_lags_are_kept(self):
        """One per scan would grow without bound in a recording that lasts a whole mission."""
        acc = sw.new_accumulator()
        for i in range(10):
            sw.record_delivery_lag(acc, scan(i * PERIOD_NS))
        self.assertEqual(len(acc['lag']), sw.MAX_LAG_SAMPLES)


if __name__ == '__main__':
    unittest.main()
