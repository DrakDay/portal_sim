"""Colour quality options of stage 8 (fusion/rgb/colouring.py): lossless offline source width, bilinear sampling and
robust per-voxel accumulation. Deterministic synthetic fixtures only."""
from __future__ import annotations

import unittest

import numpy as np

from fusion.rgb.frames import FrameStore
from fusion.rgb.colouring import VoxelColours, robust_colour, sample_colours
from portal_core.config import load_config
from test_rgb_colour import cloud, colouriser, down_camera, image, scan
from tools.run_fusion import resolve_rgb_source


class LosslessSourceTests(unittest.TestCase):
    def test_lossless_arrays_reduce_to_their_own_width(self):
        arr = np.zeros((48, 640, 3), np.uint8)
        arr[:, 1::2] = 200                                         # alternating columns: box reduction averages them
        for width, shape, value in ((640, (48, 640, 3), None), (320, (24, 320, 3), 100), (100, (8, 107, 3), None)):
            store = FrameStore('cam', None, 1.0, 64, lossless_width_px=width)
            store.add(dict(sim_t=0.0), rgb=arr)
            img = store.image(store.frames[0])
            self.assertEqual(img.shape, shape)
            if value is not None:
                self.assertTrue((img == value).all())

    def test_lossless_width_defaults_to_jpeg_sample_width(self):
        store = FrameStore('cam', None, 1.0, 160)
        store.add(dict(sim_t=0.0), rgb=np.zeros((48, 640, 3), np.uint8))
        self.assertEqual(store.image(store.frames[0]).shape[1], 160)

    def test_colouriser_passes_lossless_width_and_reports_it(self):
        col = colouriser({'cam': down_camera([0.0, 0.0, 2.0])}, lossless_sample_width_px=32)
        col.add_frame('cam', dict(sim_t=0.0), rgb=image((10, 20, 30)))
        scan(col, [[0.0, 0.0, 0.0]])
        self.assertEqual(col.stores['cam'].image(col.stores['cam'].frames[0]).shape[1], 32)
        summary = cloud(col, [[0.0, 0.0, 0.0]])['summary']
        self.assertEqual((summary['lossless_sample_width_px'], summary['sampling'], summary['accumulation']),
                         (32, 'nearest', 'mean'))

    def test_replay_source_comes_from_config_live_stays_jpeg(self):
        self.assertEqual(resolve_rgb_source(live=False, configured='png', override=None), 'png')
        self.assertEqual(resolve_rgb_source(live=False, configured='png', override='jpeg'), 'jpeg')
        self.assertEqual(resolve_rgb_source(live=False, configured='jpeg', override=None), 'jpeg')
        self.assertEqual(resolve_rgb_source(live=True, configured='png', override=None), 'live_jpeg')
        rc = load_config().as_dict()['fusion']['rgb_colour']
        for key in ('offline_source', 'lossless_sample_width_px', 'sampling', 'accumulation', 'accumulation_samples',
                    'trim_fraction'):
            self.assertIn(key, rc)


class BilinearSamplingTests(unittest.TestCase):
    def setUp(self):
        self.img = np.zeros((2, 2, 3), np.uint8)
        self.img[0, 0], self.img[0, 1], self.img[1, 0], self.img[1, 1] = (0, 0, 0), (100, 0, 0), (0, 200, 0), (100, 200, 40)

    def test_pixel_centres_return_exact_pixels(self):
        u, v = np.array([0.5, 1.5, 0.5, 1.5]), np.array([0.5, 0.5, 1.5, 1.5])
        for method in ('nearest', 'bilinear'):
            got = sample_colours(self.img, u, v, 2, 2, method)
            np.testing.assert_array_equal(got, self.img[[0, 0, 1, 1], [0, 1, 0, 1]].astype(float))

    def test_bilinear_interpolates_between_centres_and_clamps_at_edges(self):
        got = sample_colours(self.img, np.array([1.0, 1.25, 0.0, 2.0]), np.array([1.0, 0.5, 0.0, 2.0]), 2, 2, 'bilinear')
        np.testing.assert_allclose(got[0], [50.0, 100.0, 10.0])         # centre of the four pixels
        np.testing.assert_allclose(got[1], [75.0, 0.0, 0.0])            # 3/4 of the way from pixel 0 to pixel 1
        np.testing.assert_allclose(got[2], [0.0, 0.0, 0.0])             # clamp to the corner pixel
        np.testing.assert_allclose(got[3], [100.0, 200.0, 40.0])
        nearest = sample_colours(self.img, np.array([1.0]), np.array([1.0]), 2, 2, 'nearest')
        np.testing.assert_array_equal(nearest[0], [100.0, 200.0, 40.0])

    def test_bilinear_scales_full_resolution_coordinates_to_reduced_image(self):
        ramp = np.repeat(np.repeat(np.arange(4, dtype=np.uint8)[None, :, None] * 60, 2, axis=0), 3, axis=2)  # (2,4,3)
        # Full-resolution 8 px wide: reduced pixel i covers full u in [2i, 2i+2); centre at 2i+1.
        got = sample_colours(ramp, np.array([3.0, 4.0]), np.array([2.0, 2.0]), 8, 4, 'bilinear')
        np.testing.assert_allclose(got[:, 0], [60.0, 90.0])

    def test_unknown_method_rejected(self):
        with self.assertRaises(ValueError):
            sample_colours(self.img, np.zeros(1), np.zeros(1), 2, 2, 'bicubic')
        with self.assertRaises(ValueError):
            colouriser({'cam': down_camera([0.0, 0.0, 2.0])}, sampling='bicubic')

    def test_colouriser_bilinear_blends_an_edge(self):
        cam = down_camera([0.0, 0.0, 2.0])                               # point (0,0,0) projects to the image centre
        img = image((200, 0, 0), bottom=(0, 0, 200))                     # colour edge exactly at v = cy
        for method, expected in (('nearest', [0, 0, 200]), ('bilinear', [100, 0, 100])):
            col = colouriser({'cam': cam}, sampling=method)
            col.add_frame('cam', dict(sim_t=0.0), rgb=img)
            scan(col, [[0.0, 0.0, 0.0]])
            self.assertEqual(cloud(col, [[0.0, 0.0, 0.0]])['rgb'][0].tolist(), expected, method)


class RobustAccumulationTests(unittest.TestCase):
    OBS = [[100, 10, 0], [102, 12, 0], [98, 8, 0], [101, 11, 0], [255, 255, 255]]   # one occlusion-leak outlier

    def accumulate(self, estimator, obs=None, *, samples=32, trim=0.25, per_scan=1):
        vc = VoxelColours(estimator, samples, trim)
        obs = np.asarray(self.OBS if obs is None else obs, float)
        for i in range(0, len(obs), per_scan):
            chunk = obs[i:i + per_scan]
            vc.add(np.full(len(chunk), 5), np.ones(len(chunk)), chunk, np.ones(len(chunk), bool))
        return vc.lookup(np.array([5]))

    def test_mean_unchanged(self):
        rgb, count, _ = self.accumulate('mean')
        self.assertEqual((rgb[0].tolist(), int(count[0])), ([131, 59, 51], 5))

    def test_median_rejects_outlier(self):
        rgb, count, _ = self.accumulate('median')
        self.assertEqual((rgb[0].tolist(), int(count[0])), ([101, 11, 0], 5))

    def test_trimmed_mean_rejects_outlier(self):
        rgb, _, _ = self.accumulate('trimmed_mean', trim=0.2)            # drops 1 lowest + 1 highest per channel
        self.assertEqual(rgb[0].tolist(), [101, 11, 0])

    def test_even_count_median_averages_middle_pair(self):
        out = robust_colour(np.array([[[10, 0, 0], [20, 0, 0], [40, 0, 0], [0, 0, 0]]], np.uint8), np.array([3]), 'median')
        np.testing.assert_allclose(out, [[20, 0, 0]])
        out = robust_colour(np.array([[[10, 0, 0], [20, 0, 0], [40, 0, 0], [90, 0, 0]]], np.uint8), np.array([4]), 'median')
        np.testing.assert_allclose(out, [[30, 0, 0]])

    def test_same_result_whether_observations_arrive_together_or_one_per_scan(self):
        for est in ('median', 'trimmed_mean'):
            together = self.accumulate(est, per_scan=5)[0]
            single = self.accumulate(est, per_scan=1)[0]
            np.testing.assert_array_equal(together, single)

    def test_ring_is_bounded_and_keeps_most_recent_samples(self):
        obs = [[0, 0, 0]] * 6 + [[200, 100, 50]] * 4                      # samples=4 keeps only the last four
        for per_scan in (1, 3, 10):
            rgb, count, _ = self.accumulate('median', obs, samples=4, per_scan=per_scan)
            self.assertEqual((rgb[0].tolist(), int(count[0])), ([200, 100, 50], 10), per_scan)
        vc = VoxelColours('median', 4)
        vc.add(np.arange(3000), np.ones(3000), np.zeros((3000, 3)), np.ones(3000, bool))
        self.assertEqual(vc._samples.shape[1:], (4, 3))
        self.assertEqual(vc._samples.dtype, np.uint8)

    def test_uncoloured_and_unknown_voxels_stay_uncoloured(self):
        vc = VoxelColours('median', 8)
        vc.add(np.array([1, 2]), np.array([1.0, 2.0]), np.array([[10, 20, 30], [99, 99, 99]], float),
               np.array([True, False]))
        rgb, count, rng = vc.lookup(np.array([1, 2, 3]))
        self.assertEqual(rgb.tolist(), [[10, 20, 30], [0, 0, 0], [0, 0, 0]])
        self.assertEqual(count.tolist(), [1, 0, 0])
        np.testing.assert_allclose(rng[:2], [1.0, 2.0])
        np.testing.assert_array_equal(vc.counts(np.array([1, 2, 3])), [1, 0, 0])

    def test_incremental_lookup_matches_fresh_evaluation(self):
        rng = np.random.default_rng(7)
        keys = rng.integers(0, 50, 400)
        cols = rng.integers(0, 256, (400, 3)).astype(float)
        vc = VoxelColours('trimmed_mean', 6, 0.2)
        fresh = VoxelColours('trimmed_mean', 6, 0.2)
        for i in range(0, 400, 40):                                        # lookups between batches (dirty caching)
            sl = slice(i, i + 40)
            vc.add(keys[sl], np.ones(40), cols[sl], np.ones(40, bool))
            fresh.add(keys[sl], np.ones(40), cols[sl], np.ones(40, bool))
            vc.lookup(np.arange(50))
        np.testing.assert_array_equal(vc.lookup(np.arange(50))[0], fresh.lookup(np.arange(50))[0])

    def test_invalid_settings_rejected(self):
        for args in (('mode',), ('median', 0), ('trimmed_mean', 8, 0.5)):
            with self.assertRaises(ValueError):
                VoxelColours(*args)

    def test_colouriser_uses_configured_estimator(self):
        cam = down_camera([0.0, 0.0, 2.0])
        col = colouriser({'cam': cam}, accumulation='median', accumulation_samples=8)
        for i, colour in enumerate([(100, 0, 0), (104, 0, 0), (250, 250, 250)]):
            col.add_frame('cam', dict(sim_t=0.1 * i), rgb=image(colour))
            scan(col, [[0.0, 0.0, 0.0]], times=[0.1 * i])
        c = cloud(col, [[0.0, 0.0, 0.0]])
        self.assertEqual((c['rgb'][0].tolist(), int(c['count'][0]), c['summary']['accumulation_samples']),
                         ([104, 0, 0], 3, 8))


if __name__ == '__main__':
    unittest.main()
