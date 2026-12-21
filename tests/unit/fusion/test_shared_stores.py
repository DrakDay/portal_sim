"""fusion/frame_store.py and fusion/voxel_store.py: the buffering and accumulation both modalities share.

These became shared on 2026-12-20 (Commit 3.1). Each base holds rules the two modalities had each
written out for themselves, so a failure here is a failure in RGB and thermal at once -- which is the
point, and the reason they are tested against both concrete subclasses rather than a stub.
"""
from __future__ import annotations

import unittest

import numpy as np

from fusion.frame_store import TimedFrameStore, nearest_frame
from fusion.rgb.frames import FrameStore
from fusion.rgb.voxels import VoxelColours
from fusion.thermal.frames import ThermalFrameStore
from fusion.thermal.voxels import VoxelThermal
from fusion.voxel_grid import voxel_keys


def _rgb_store(keep_s: float = 1.0) -> FrameStore:
    return FrameStore('rgb_top', None, keep_s, 64)


def _thermal_store(keep_s: float = 1.0) -> ThermalFrameStore:
    return ThermalFrameStore('thermal_left', None, keep_s, default_kelvin_per_lsb=0.01)


def _grid(value: float = 30.0) -> np.ndarray:
    return np.full((4, 4), value, np.float32)


class NearestFrame(unittest.TestCase):
    def test_picks_the_closest_within_tolerance(self):
        frames = [(1.0, 'a'), (1.4, 'b'), (2.0, 'c')]
        self.assertEqual(nearest_frame(frames, 1.35, 0.5)[1], 'b')
        self.assertEqual(nearest_frame(frames, 1.9, 0.5)[1], 'c')

    def test_returns_none_when_everything_is_too_far(self):
        self.assertIsNone(nearest_frame([(1.0, 'a'), (2.0, 'b')], 5.0, 0.5))
        self.assertIsNone(nearest_frame([], 1.0, 10.0))

    def test_tolerance_is_inclusive(self):
        self.assertEqual(nearest_frame([(1.0, 'a')], 1.5, 0.5)[1], 'a')
        self.assertIsNone(nearest_frame([(1.0, 'a')], 1.5 + 1e-9, 0.5))

    def test_the_earlier_of_two_equally_close_frames_wins(self):
        """Documented tie-break: `dt < best` is strict, so the first frame scanned keeps the tie."""
        frames = [(1.0, 'early'), (2.0, 'late')]
        self.assertEqual(nearest_frame(frames, 1.5, 1.0)[1], 'early')
        self.assertEqual(nearest_frame(list(reversed(frames)), 1.5, 1.0)[1], 'late')


class TimedBuffering(unittest.TestCase):
    """The two rules both stores share, checked on both of them."""

    def test_a_late_frame_is_refused_by_rgb_and_inserted_by_thermal(self):
        rgb = _rgb_store()
        rgb.add(dict(sim_t=1.0), jpeg=b'x')
        rgb.add(dict(sim_t=0.9), jpeg=b'y')                     # older
        rgb.add(dict(sim_t=1.0), jpeg=b'z')                     # exact repeat
        self.assertEqual([f[0] for f in rgb.frames], [1.0])
        self.assertEqual(rgb.received, 1)
        self.assertIs(rgb.frames[0][2], b'x', 'the first delivery is the one kept')

        th = _thermal_store()
        self.assertTrue(th.add(dict(sim_t=1.0), temp_c=_grid()))
        self.assertTrue(th.add(dict(sim_t=0.9), temp_c=_grid()))
        self.assertFalse(th.add(dict(sim_t=1.0), temp_c=_grid()), 'a repeat is still refused')
        self.assertEqual([f[0] for f in th.frames], [0.9, 1.0])
        self.assertEqual(th.received, 2)

    def test_thermal_hands_out_a_frame_too_old_to_buffer_without_keeping_it(self):
        th = _thermal_store(0.5)
        th.add(dict(sim_t=2.0), temp_c=_grid())
        item = th.accept(dict(sim_t=1.0), temp_c=_grid(44.0))
        self.assertEqual([f[0] for f in th.frames], [2.0])
        self.assertEqual(float(th.image(item)[0, 0]), 44.0)
        self.assertEqual(len(th._decoded), 0, 'nothing would ever evict it')

    def test_frames_older_than_keep_s_are_evicted_behind_the_newest(self):
        for store, add in ((_rgb_store(0.5), lambda s, t: s.add(dict(sim_t=t), jpeg=b'x')),
                           (_thermal_store(0.5), lambda s, t: s.add(dict(sim_t=t), temp_c=_grid()))):
            for t in (1.0, 1.2, 1.4, 1.6):
                add(store, t)
            self.assertEqual([f[0] for f in store.frames], [1.2, 1.4, 1.6], type(store).__name__)
            self.assertEqual(store.received, 4, 'received counts deliveries, not what is still buffered')

    def test_eviction_drops_the_decoded_image_with_the_frame(self):
        th = _thermal_store(0.2)
        th.add(dict(sim_t=1.0), temp_c=_grid(11.0))
        self.assertIsNotNone(th.image(th.frames[0]))
        self.assertEqual(len(th._decoded), 1)
        th.add(dict(sim_t=2.0), temp_c=_grid(12.0))              # evicts the first
        self.assertEqual([f[0] for f in th.frames], [2.0])
        self.assertEqual(len(th._decoded), 0, 'the decoded array must go with the frame it belongs to')

    def test_a_non_finite_time_is_refused_only_where_the_modality_refuses_it(self):
        """Thermal raises on NaN; RGB does not look, and that difference is deliberate."""
        with self.assertRaises(ValueError) as ctx:
            _thermal_store().add(dict(sim_t=float('nan')), temp_c=_grid())
        self.assertIn('finite', str(ctx.exception))
        base = TimedFrameStore('any', 1.0)
        self.assertEqual(base._accept_time(dict(sim_t=3.0)), 3.0)

    def test_nearest_is_the_shared_lookup_on_both_stores(self):
        rgb, th = _rgb_store(10.0), _thermal_store(10.0)
        for t in (1.0, 1.5, 2.0):
            rgb.add(dict(sim_t=t), jpeg=b'x')
            th.add(dict(sim_t=t), temp_c=_grid())
        self.assertEqual(rgb.nearest(1.6, 0.3)[0], 1.5)
        self.assertEqual(th.nearest(1.6, 0.3)[0], 1.5)
        self.assertIsNone(rgb.nearest(5.0, 0.3))
        self.assertIsNone(th.nearest(5.0, 0.3))


class VoxelRingBehaviour(unittest.TestCase):
    """The ring and the row addressing, checked on both accumulators."""

    def _keys(self, n: int) -> np.ndarray:
        xyz = np.stack([np.arange(n) * 0.02, np.zeros(n), np.zeros(n)], axis=1)
        return voxel_keys(xyz, 0.01)

    def test_rows_are_in_first_observation_order_and_never_move(self):
        vt = VoxelThermal(samples=4, min_observations=1)
        first = self._keys(3)
        vt.add(first, np.array([20.0, 21.0, 22.0], np.float32), np.ones(3, bool),
               cam_idx=np.zeros(3, np.int64), frame_seq=np.zeros(3, np.int32), frame_t=np.zeros(3))
        rows_before = vt.lookup(first)[5].copy()
        later = voxel_keys(np.array([[9.0, 0.0, 0.0]]), 0.01)     # a new voxel, far from the first three
        vt.add(later, np.array([30.0], np.float32), np.ones(1, bool),
               cam_idx=np.zeros(1, np.int64), frame_seq=np.zeros(1, np.int32), frame_t=np.zeros(1))
        np.testing.assert_array_equal(vt.lookup(first)[5], rows_before)

    def test_unknown_voxels_are_reported_as_unknown_not_as_row_zero(self):
        for store, ask in ((VoxelColours(), lambda s, k: s.lookup(k)[1]),
                           (VoxelThermal(min_observations=1), lambda s, k: s.lookup(k)[4])):
            counts = ask(store, self._keys(3))
            np.testing.assert_array_equal(counts, [0, 0, 0], type(store).__name__)

    def test_counts_is_exact_and_not_capped_at_the_ring_size(self):
        vc = VoxelColours('median', samples=2)
        key = self._keys(1)
        for _ in range(7):
            vc.add(key, np.array([1.0]), np.array([[10.0, 20.0, 30.0]]), np.array([True]))
        self.assertEqual(int(vc.lookup(key)[1][0]), 7, 'the count is exact even though the ring holds 2')
        self.assertEqual(int(vc.counts(key)[0]), 7)

    def test_the_ring_keeps_the_most_recent_k_observations(self):
        vt = VoxelThermal(samples=3, min_observations=1)
        key = self._keys(1)
        for temp in (10.0, 20.0, 30.0, 40.0, 50.0):
            vt.add(key, np.array([temp], np.float32), np.ones(1, bool),
                   cam_idx=np.zeros(1, np.int64), frame_seq=np.zeros(1, np.int32), frame_t=np.zeros(1))
        med, _, tmax, _, count, _ = vt.lookup(key)
        self.assertEqual(int(count[0]), 5)
        self.assertEqual(float(tmax[0]), 50.0)
        self.assertEqual(float(med[0]), 40.0, 'the ring holds 30, 40, 50 -- the last three')

    def test_one_scan_bringing_more_than_k_observations_writes_only_its_last_k(self):
        """The per-voxel rank, not arrival order: otherwise the writes would collide in one slot."""
        vt = VoxelThermal(samples=2, min_observations=1)
        key = self._keys(1)
        five = np.repeat(key, 5)
        vt.add(five, np.array([1.0, 2.0, 3.0, 4.0, 5.0], np.float32), np.ones(5, bool),
               cam_idx=np.zeros(5, np.int64), frame_seq=np.zeros(5, np.int32), frame_t=np.zeros(5))
        med, _, tmax, _, count, _ = vt.lookup(key)
        self.assertEqual(int(count[0]), 5)
        self.assertEqual(float(tmax[0]), 5.0)
        self.assertEqual(float(med[0]), 4.5, 'slots hold 4 and 5')

    def test_growth_keeps_every_earlier_row_intact(self):
        """Past 1024 voxels the sample store is reallocated; nothing already recorded may be lost."""
        vt = VoxelThermal(samples=2, min_observations=1)
        keys = self._keys(1500)
        temps = np.arange(1500, dtype=np.float32)
        vt.add(keys, temps, np.ones(1500, bool), cam_idx=np.zeros(1500, np.int64),
               frame_seq=np.zeros(1500, np.int32), frame_t=np.zeros(1500))
        med, _, _, observed, count, _ = vt.lookup(keys)
        self.assertTrue(observed.all())
        np.testing.assert_array_equal(count, np.ones(1500, np.int64))
        np.testing.assert_allclose(med, temps)

    def test_a_ring_of_one_sample_is_allowed_and_zero_is_refused(self):
        self.assertEqual(VoxelThermal(samples=1, min_observations=1).k, 1)
        self.assertEqual(VoxelColours('median', samples=1).k, 1)
        for build, needle in ((lambda: VoxelThermal(samples=0), 'thermal.accumulation_samples'),
                              (lambda: VoxelColours('median', 0), 'rgb_colour.accumulation_samples')):
            with self.assertRaises(ValueError) as ctx:
                build()
            self.assertIn(needle, str(ctx.exception))

    def test_mean_accumulation_keeps_no_ring_at_all(self):
        """'mean' is an exact running sum: no per-observation memory, and nothing to grow."""
        vc = VoxelColours('mean')
        self.assertIsNone(vc._samples)
        keys = self._keys(2000)
        rgb = np.tile(np.array([[10.0, 20.0, 30.0]]), (2000, 1))
        vc.add(keys, np.ones(2000), rgb, np.ones(2000, bool))
        out, count, _ = vc.lookup(keys)
        np.testing.assert_array_equal(count, np.ones(2000, np.int64))
        np.testing.assert_array_equal(out[0], [10, 20, 30])
