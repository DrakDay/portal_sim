"""fusion/thermal/mapping.py: radiometric frames to per-voxel temperatures (projection, occlusion, time
alignment, robust statistics). Synthetic frames only.
"""
from __future__ import annotations

import os
import time
import unittest

import numpy as np

from fusion.projection import sample_scalar
from fusion.thermal.voxels import VoxelThermal, robust_thermal
from fusion.voxel_grid import voxel_keys
from portal_core.config import load_config
from portal_core.sensors import thermal as th
from tests.fixtures.rgb_colouring import down_camera
from tests.fixtures.thermal_mapping import (calibrated_thermal_cameras, make_mapper, paint_thermal_frame,
                                            thermal_entry)


class ThermalProjectionTests(unittest.TestCase):
    def setUp(self):
        self.cfg_dict = load_config(environ={}).as_dict()
        self.cams = calibrated_thermal_cameras(self.cfg_dict)

    def test_known_hot_parts_project_through_flir_k1_distortion_and_png16(self):
        mapper = make_mapper(self.cams, cfg_over=dict(min_observations=2, sampling='nearest'))
        # Left bearing points within FLIR A70 95 deg FOV at y=+0.4655 (|x| <= 0.270 m) and right wheel at y=-0.4035.
        p_left_hot = np.array([[-0.266, 0.4655, 0.114], [-0.256, 0.4655, 0.114], [-0.246, 0.4655, 0.114]])
        p_left_cool = np.array([[0.10, 0.455, 0.16], [0.12, 0.455, 0.16]])
        p_right_hot = np.array([[0.266, -0.4035, 0.06], [0.256, -0.4035, 0.06], [0.276, -0.4035, 0.06]])
        p_right_cool = np.array([[-0.10, -0.455, 0.16], [-0.12, -0.455, 0.16]])
        pts = np.vstack([p_left_hot, p_left_cool, p_right_hot, p_right_cool])
        temps = np.array([75.0] * 3 + [24.0] * 2 + [62.0] * 3 + [23.0] * 2)

        img_l = paint_thermal_frame(self.cams['thermal_left'], np.vstack([p_left_hot, p_left_cool]),
                                     np.array([75.0] * 3 + [24.0] * 2), base_c=20.0, radius_px=4)
        img_r = paint_thermal_frame(self.cams['thermal_right'], np.vstack([p_right_hot, p_right_cool]),
                                     np.array([62.0] * 3 + [23.0] * 2), base_c=20.0, radius_px=4)
        png_l = th.encode_png16(th.celsius_to_raw(img_l, 0.01))
        png_r = th.encode_png16(th.celsius_to_raw(img_r, 0.01))

        for k in range(2):
            t_s = 1.0 + k * 0.1
            self.assertTrue(mapper.add_frame('thermal_left', thermal_entry('thermal_left', t_s, seq=10 + k), png16=png_l))
            self.assertTrue(mapper.add_frame('thermal_right', thermal_entry('thermal_right', t_s, seq=20 + k), png16=png_r))
            mapper.map_scan('lidar_left', np.vstack([p_left_hot, p_left_cool]), np.full(5, t_s),
                            np.zeros(5), 0.0, pts)
            mapper.map_scan('lidar_right', np.vstack([p_right_hot, p_right_cool]), np.full(5, t_s),
                            np.zeros(5), 0.0, pts)

        keys = voxel_keys(pts, 0.01)
        rows = np.column_stack([pts, np.zeros(len(pts))])
        out = mapper.cloud_thermal(rows, keys, cart_center_x=0.0)
        self.assertTrue(out['observed'].all())
        np.testing.assert_allclose(out['temperature'], temps, atol=0.02)
        np.testing.assert_allclose(out['p90'], temps, atol=0.02)
        np.testing.assert_array_equal(out['observations'], np.full(len(pts), 2))
        self.assertEqual(mapper.stores['thermal_left'].decoded, 2)

    def test_raw_zero_no_data_sentinel_and_bilinear_sampling(self):
        cam = down_camera([0.0, 0.0, 2.0])
        mapper_n = make_mapper({'thermal_left': cam}, cfg_over=dict(min_observations=1, sampling='nearest'),
                                proj_over=dict(image_margin_px=0, occlusion=False))
        raw = th.celsius_to_raw(np.full((48, 64), 40.0), 0.01)
        raw[24, 32] = 0  # exact centre pixel is no-data sentinel
        mapper_n.add_frame('thermal_left', thermal_entry('thermal_left', 1.0, 1, width=64, height=48), raw=raw)
        r = mapper_n.map_scan('lidar_left', np.array([[0.0, 0.0, 0.0], [0.2, 0.0, 0.0]]),
                              np.array([1.0, 1.0]), np.zeros(2), 0.0, np.zeros((0, 3)))
        self.assertEqual(r['mapped'], 1)
        keys = voxel_keys(np.array([[0.0, 0.0, 0.0], [0.2, 0.0, 0.0]]), 0.01)
        out = mapper_n.cloud_thermal(np.array([[0.0, 0.0, 0.0, 0.0], [0.2, 0.0, 0.0, 0.0]]), keys, cart_center_x=0.0)
        self.assertEqual(out['observed'].tolist(), [False, True])
        self.assertTrue(np.isnan(out['temperature'][0]))
        self.assertAlmostEqual(float(out['temperature'][1]), 40.0, places=2)

        # Bilinear blends an edge at v = cy; NaN neighbour with zero weight does not taint pixel centre.
        img2 = np.array([[20.0, 40.0], [60.0, np.nan]], np.float32)
        got = sample_scalar(img2, np.array([0.5, 1.0, 1.0]), np.array([0.5, 0.5, 1.0]), 2, 2, 'bilinear')
        self.assertAlmostEqual(float(got[0]), 20.0, places=5)
        self.assertAlmostEqual(float(got[1]), 30.0, places=5)
        self.assertTrue(np.isnan(got[2]))

    def test_radiometric_grid_accepted_and_palette_only_rejected(self):
        cam = self.cams['thermal_left']
        mapper = make_mapper({'thermal_left': cam}, cfg_over=dict(min_observations=1, sampling='nearest'),
                              proj_over=dict(occlusion=False))
        # Palette-only entry (no radiometric grid / png16 / raw / temp_c) must be ignored.
        self.assertFalse(mapper.add_frame('thermal_left', thermal_entry('thermal_left', 1.0, 1)))
        # Live preview radiometric grid (160x120 float16) is accepted and sampled at full-res coordinates.
        full_t = np.full((480, 640), 55.25, np.float32)
        grid = th.radiometric_grid(full_t, (160, 120))
        entry = thermal_entry('thermal_left', 1.0, 2, radiometric=grid)
        self.assertTrue(mapper.add_frame('thermal_left', entry))
        pt = np.array([[0.0, 0.45, 0.17]])
        r = mapper.map_scan('lidar_left', pt, np.array([1.0]), np.zeros(1), 0.0, np.zeros((0, 3)))
        self.assertEqual(r['mapped'], 1)
        out = mapper.cloud_thermal(np.column_stack([pt, [0.0]]), voxel_keys(pt, 0.01), cart_center_x=0.0)
        self.assertAlmostEqual(float(out['temperature'][0]), 55.25, places=1)


class ThermalOcclusionTests(unittest.TestCase):
    def test_front_plane_occludes_hot_back_plane(self):
        cam = self.cams = calibrated_thermal_cameras(load_config(environ={}).as_dict())['thermal_left']
        # Front 1 cm grid plane at y = +0.46 (depth ~0.253 m from thermal_left at y=0.713)
        xs = np.arange(-0.15, 0.151, 0.01)
        zs = np.arange(0.05, 0.251, 0.01)
        gx, gz = np.meshgrid(xs, zs, indexing='ij')
        front = np.column_stack([gx.ravel(), np.full(gx.size, 0.46), gz.ravel()])
        # Back points 6 cm behind front plane (at y = +0.40)
        back = np.array([[0.0, 0.40, 0.15], [0.02, 0.40, 0.15], [-0.02, 0.40, 0.15]])
        query = np.vstack([[[0.0, 0.46, 0.15]], back])
        img = np.full((480, 640), 75.0, np.float32)

        mapper = make_mapper({'thermal_left': cam}, cfg_over=dict(min_observations=1), proj_over=dict(occlusion=True))
        mapper.add_frame('thermal_left', thermal_entry('thermal_left', 1.0, 1), temp_c=img)
        r = mapper.map_scan('lidar_left', query, np.ones(len(query)), np.zeros(len(query)), 0.0, front)
        self.assertEqual(r['mapped'], 1)
        out = mapper.cloud_thermal(np.column_stack([query, np.zeros(len(query))]),
                                   voxel_keys(query, 0.01), cart_center_x=0.0)
        self.assertEqual(out['observed'].tolist(), [True, False, False, False])
        self.assertTrue(np.isnan(out['temperature'][1:]).all())

        # Disabling occlusion maps all four points.
        mapper_no_occ = make_mapper({'thermal_left': cam}, cfg_over=dict(min_observations=1),
                                     proj_over=dict(occlusion=False))
        mapper_no_occ.add_frame('thermal_left', thermal_entry('thermal_left', 1.0, 1), temp_c=img)
        self.assertEqual(mapper_no_occ.map_scan('lidar_left', query, np.ones(len(query)),
                                                np.zeros(len(query)), 0.0, front)['mapped'], 4)


class ThermalTimeAlignmentTests(unittest.TestCase):
    def test_motion_compensation_shifts_point_by_v_est_dt(self):
        cam = down_camera([0.0, 0.0, 2.0])
        # Top half (v < cy, +X) is 80 C; bottom half (v >= cy, -X) is 25 C.
        img = np.full((48, 64), 80.0, np.float32)
        img[24:, :] = 25.0
        for v_est, expected in ((0.5, 80.0), (0.0, 25.0)):
            mapper = make_mapper({'thermal_left': cam},
                                  cfg_over=dict(min_observations=1, max_frame_offset_s=0.05),
                                  proj_over=dict(image_margin_px=0, occlusion=False))
            mapper.add_frame('thermal_left', thermal_entry('thermal_left', 1.04, 1, width=64, height=48), temp_c=img)
            # Point at x = -0.01 at t = 1.00; at t_f = 1.04 with v_est = 0.5 -> x = +0.01 (80 C half).
            pt = np.array([[-0.01, 0.0, 0.0]])
            r = mapper.map_scan('lidar_left', pt, np.array([1.00]), np.array([0.0]), v_est, np.zeros((0, 3)))
            self.assertEqual(r['mapped'], 1)
            self.assertAlmostEqual(r['frame_offset_s']['thermal_left'], 0.04)
            out = mapper.cloud_thermal(np.column_stack([pt, [0.0]]), voxel_keys(pt, 0.01), cart_center_x=0.0)
            self.assertAlmostEqual(float(out['temperature'][0]), expected, places=3)

    def test_max_offset_nearest_selection_and_buffer_eviction(self):
        cam = down_camera([0.0, 0.0, 2.0])
        mapper = make_mapper({'thermal_left': cam},
                              cfg_over=dict(min_observations=1, max_frame_offset_s=0.017, frame_buffer_s=0.2),
                              proj_over=dict(image_margin_px=0, occlusion=False))
        mapper.add_frame('thermal_left', thermal_entry('thermal_left', 1.00, 1, width=64, height=48),
                         temp_c=np.full((48, 64), 30.0, np.float32))
        # Out-of-order / duplicate timestamp ignored.
        self.assertFalse(mapper.add_frame('thermal_left', thermal_entry('thermal_left', 1.00, 2, width=64, height=48),
                                          temp_c=np.full((48, 64), 99.0, np.float32)))
        mapper.add_frame('thermal_left', thermal_entry('thermal_left', 1.033, 3, width=64, height=48),
                         temp_c=np.full((48, 64), 60.0, np.float32))
        mapper.add_frame('thermal_left', thermal_entry('thermal_left', 1.066, 4, width=64, height=48),
                         temp_c=np.full((48, 64), 45.0, np.float32))

        pt = np.array([[0.0, 0.0, 0.0]])
        # t_ref = 1.10 is 0.034 s from latest frame > 0.017 s -> skipped.
        r_far = mapper.map_scan('lidar_left', pt, np.array([1.10]), np.zeros(1), 0.0, np.zeros((0, 3)))
        self.assertEqual((r_far['mapped'], r_far['frame_offset_s']['thermal_left']), (0, None))
        # t_ref = 1.040 is 0.007 s from 1.033 (60 C) -> selects 60 C.
        r_near = mapper.map_scan('lidar_left', pt, np.array([1.040]), np.zeros(1), 0.0, np.zeros((0, 3)))
        self.assertEqual(r_near['mapped'], 1)
        out = mapper.cloud_thermal(np.column_stack([pt, [0.0]]), voxel_keys(pt, 0.01), cart_center_x=0.0)
        self.assertAlmostEqual(float(out['temperature'][0]), 60.0, places=3)

        # Adding frame at t = 1.30 evicts frames older than 1.10 (frame_buffer_s = 0.2).
        mapper.add_frame('thermal_left', thermal_entry('thermal_left', 1.30, 5, width=64, height=48),
                         temp_c=np.full((48, 64), 22.0, np.float32))
        self.assertEqual(len(mapper.stores['thermal_left'].frames), 1)

    def test_alignment_counts_scans_without_a_frame_per_camera(self):
        cam = down_camera([0.0, 0.0, 2.0])
        mapper = make_mapper({'thermal_left': cam, 'thermal_right': cam})
        mapper.add_frame('thermal_left', thermal_entry('thermal_left', 1.0, 1, width=64, height=48),
                         temp_c=np.full((48, 64), 30.0, np.float32))
        for t in (1.0, 2.0):
            mapper.map_scan('lidar_left', np.zeros((1, 3)), np.array([t]), np.zeros(1), 0.0, np.zeros((0, 3)))
        got = mapper.alignment()
        self.assertEqual((got['thermal_left']['scans'], got['thermal_left']['with_frame']), (2, 1))
        self.assertEqual((got['thermal_right']['scans'], got['thermal_right']['with_frame']), (2, 0))
        self.assertEqual((got['thermal_left']['newest_t'], got['thermal_right']['newest_t']), (1.0, None))

    def test_fusion_maps_every_scan_at_preview_cadence(self):
        """15 Hz preview frames vs 10 Hz scans whose mean time sits 17.2 ms from the nearest frame."""
        import numpy as np
        cam = down_camera([0.0, 0.0, 2.0])
        def mapped(meta_streams):
            mapper = make_mapper({'thermal_left': cam}, cfg_over=dict(min_observations=1),
                                  proj_over=dict(image_margin_px=0, occlusion=False), manifest_extra=meta_streams)
            # acquisition order: preview frames (seq 2, 4, ... at 15 Hz) and scans whose mean time is 17.2 ms from the
            # nearest frame (pass_0010: 16.5-16.8 ms, within 0.5 ms of the 30 Hz tolerance; drift pushes it past)
            items = [(seq / 30, 'frame', seq) for seq in range(2, 40, 2)]
            # a scan is delivered at its end, half a 10 Hz period after its mean point time
            items += [(0.1 + i * 0.1 + 0.0172 + 0.05, 'scan', 0.1 + i * 0.1 + 0.0172) for i in range(10)]
            out = []
            for t, kind, seq in sorted(items):
                if kind == 'scan':
                    t = seq
                if kind == 'frame':
                    mapper.add_frame('thermal_left', thermal_entry('thermal_left', t, seq, width=64, height=48),
                                     temp_c=np.full((48, 64), 30.0, np.float32))
                else:
                    r = mapper.map_scan('lidar_left', np.array([[0.0, 0.0, 0.0]]), np.array([t]), np.array([0.0]), 0.0,
                                        np.zeros((0, 3)))
                    out.append(r['mapped'])
            return out
        thirty = dict(devices={'thermal_left': dict(kind='thermal', effective=dict(fps=30.0))})
        preview = dict(thirty, streams={'thermal_left': dict(kind='thermal', preview_hz=15.0)})
        self.assertTrue(all(mapped(preview)))                           # every scan mapped at the delivered cadence
        self.assertFalse(all(mapped(thirty)))                           # the 30 Hz tolerance loses some (old behaviour)


class LateFrames(unittest.TestCase):
    """A scan waits per camera for its frame; delivery time must not change what is measured."""

    CAMS = ('thermal_left', 'thermal_right')

    def mapper(self, cams=CAMS):
        cam = down_camera([0.0, 0.0, 2.0])
        rate = {c: dict(kind='thermal', effective=dict(fps=30.0)) for c in cams}
        return make_mapper({c: cam for c in cams}, cfg_over=dict(min_observations=1, max_frame_offset_s=0.017),
                           proj_over=dict(image_margin_px=0, occlusion=False), manifest_extra=dict(devices=rate))

    def frame(self, mapper, cam, t, temp):
        return mapper.add_frame(cam, thermal_entry(cam, t, round(t * 30), width=64, height=48),
                                temp_c=np.full((48, 64), temp, np.float32))

    def scan(self, mapper, t):
        return mapper.map_scan('lidar_left', np.zeros((1, 3)), np.array([t]), np.zeros(1), 0.0, np.zeros((0, 3)))

    def temperature(self, mapper):
        pt = np.zeros((1, 3))
        out = mapper.cloud_thermal(np.zeros((1, 4)), voxel_keys(pt, 0.01), cart_center_x=0.0)
        return float(out['temperature'][0]), int(out['observations'][0])

    def drain(self, mapper, **kw):
        return mapper.drain(np.zeros((0, 3)), **kw)

    def test_a_late_frame_is_mapped_when_it_arrives(self):
        m = self.mapper(('thermal_left',))
        r = self.scan(m, 1.0)
        self.assertEqual((r['mapped'], r['waiting'], m.waiting('thermal_left')), (0, ['thermal_left'], 1))
        self.frame(m, 'thermal_left', 1.0, 71.0)
        self.assertEqual(m.waiting('thermal_left'), 1, 'arrived but not mapped yet is still outstanding')
        self.assertEqual(self.drain(m), 1)
        self.assertEqual((m.waiting('thermal_left'), self.temperature(m)), (0, (71.0, 1)))
        self.assertEqual(m.alignment()['thermal_left']['with_frame'], 1)

    def test_a_burst_after_the_stop_reaches_every_scan_though_the_buffer_is_short(self):
        m = self.mapper(('thermal_left',))
        for k in range(60):
            self.scan(m, 1.0 + 0.1 * k)
        for k in range(180):                                  # 6 s of frames at once; the buffer keeps far less
            self.frame(m, 'thermal_left', 1.0 + k / 30, 40.0)
        self.assertEqual(self.drain(m), 60)
        self.assertEqual(m.alignment()['thermal_left'], dict(scans=60, with_frame=60, waiting=0,
                                                             newest_t=1.0 + 179 / 30))

    def test_a_stuck_camera_does_not_hold_back_the_other_and_no_return_counts_twice(self):
        m = self.mapper()
        self.frame(m, 'thermal_left', 1.0, 71.0)
        r = self.scan(m, 1.0)
        self.assertEqual((r['mapped'], r['waiting']), (1, ['thermal_right']))
        self.frame(m, 'thermal_right', 1.0, 20.0)
        self.assertEqual(self.drain(m), 0)
        self.assertEqual(self.temperature(m), (71.0, 1))
        self.assertEqual(m.waiting('thermal_right'), 0)

    def test_a_lost_frame_is_not_waited_for_but_still_used_if_it_comes_out_of_order(self):
        m = self.mapper(('thermal_left',))
        self.scan(m, 1.0)
        self.frame(m, 'thermal_left', 1.1, 20.0)              # the camera is past the scan
        self.assertEqual((self.drain(m), m.waiting('thermal_left')), (0, 0))
        self.assertTrue(self.frame(m, 'thermal_left', 1.0, 71.0))
        self.assertEqual((self.drain(m), self.temperature(m)), (1, (71.0, 1)))

    def test_the_nearest_frame_wins_whatever_the_delivery_order(self):
        for order in ((0.99, 1.002), (1.002, 0.99)):
            m = make_mapper({'thermal_left': down_camera([0.0, 0.0, 2.0])},
                            cfg_over=dict(min_observations=1, max_frame_offset_s=0.05),
                            proj_over=dict(image_margin_px=0, occlusion=False))
            self.scan(m, 1.0)
            for t in order:
                self.frame(m, 'thermal_left', t, 71.0 if t > 1 else 20.0)
            self.drain(m)
            self.assertEqual(self.temperature(m)[0], 71.0, order)

    def test_final_takes_the_best_frame_there_is(self):
        m = make_mapper({'thermal_left': down_camera([0.0, 0.0, 2.0])},
                        cfg_over=dict(min_observations=1, max_frame_offset_s=0.05),
                        proj_over=dict(image_margin_px=0, occlusion=False))
        self.frame(m, 'thermal_left', 0.98, 33.0)             # a nearer one could still come: no rate is known
        self.assertEqual(self.scan(m, 1.0)['mapped'], 0)
        self.assertEqual((self.drain(m), self.drain(m, final=True)), (0, 1))


class VoxelThermalStatsTests(unittest.TestCase):
    def test_robust_stats_match_numpy_and_reject_outlier(self):
        obs = np.array([25.0, 26.0, 24.5, 25.5, 25.0, 26.0, 25.0, 25.5, 24.5, 95.0], np.float32)
        med, p90, tmax = robust_thermal(obs[None, :], np.array([len(obs)]))
        self.assertAlmostEqual(float(med[0]), float(np.median(obs)), places=4)
        self.assertAlmostEqual(float(p90[0]), float(np.percentile(obs, 90)), places=4)
        self.assertAlmostEqual(float(tmax[0]), float(np.max(obs)), places=4)
        self.assertLess(float(med[0]), 26.0)

    def test_ring_bound_min_observations_and_incremental_lookup(self):
        vt = VoxelThermal(samples=4, min_observations=2)
        # 1 observation -> not yet observed (NaN), exact count == 1.
        vt.add(np.array([10]), np.array([30.0]), np.array([True]),
               cam_idx=np.array([0]), frame_seq=np.array([1]), frame_t=np.array([1.0]), lidar_bit=1)
        med, p90, tmax, obs, cnt, _ = vt.lookup(np.array([10, 99]))
        self.assertEqual(obs.tolist(), [False, False])
        self.assertEqual(cnt.tolist(), [1, 0])
        self.assertTrue(np.isnan(med).all() and np.isnan(p90).all() and np.isnan(tmax).all())

        # Add 5 more observations (last 4 are 50, 52, 54, 56); exact count = 6, ring holds last 4.
        vals = np.array([20.0, 50.0, 52.0, 54.0, 56.0])
        vt.add(np.full(5, 10), vals, np.ones(5, bool),
               cam_idx=np.zeros(5, int), frame_seq=np.arange(2, 7), frame_t=np.linspace(1.1, 1.5, 5), lidar_bit=1)
        med, p90, tmax, obs, cnt, rows = vt.lookup(np.array([10]))
        self.assertEqual((bool(obs[0]), int(cnt[0])), (True, 6))
        self.assertAlmostEqual(float(med[0]), 53.0, places=4)
        self.assertAlmostEqual(float(p90[0]), float(np.percentile([50, 52, 54, 56], 90)), places=4)
        self.assertAlmostEqual(float(tmax[0]), 56.0, places=4)
        ev = vt.cluster_evidence(rows, ['thermal_left'], ['lidar_left'])
        self.assertEqual(ev['streams'], ['thermal_left', 'lidar_left'])
        self.assertEqual(ev['frame_seqs'], [3, 4, 5, 6])
        self.assertAlmostEqual(ev['t_first'], 1.0)
        self.assertAlmostEqual(ev['t_last'], 1.5)


PERF_TESTS = os.environ.get('PORTAL_SIM_PERF_TESTS') == '1'


class ThermalBudgetTests(unittest.TestCase):
    """Typical cart/scan sizes (synthetic). The default suite checks the mapping deterministically (sizes, layer); the
    wall-clock budget (target <= 3.0 ms per scan on a desktop CPU) runs only with PORTAL_SIM_PERF_TESTS=1, because a
    timing assertion fails under machine load. Recorded passes: tools/bench_fusion.py stage 9_thermal."""

    def test_typical_size_mapping_is_complete(self):
        self._run(check_budget=False)

    @unittest.skipUnless(PERF_TESTS, 'wall-clock budget: set PORTAL_SIM_PERF_TESTS=1 (or use tools/bench_fusion.py)')
    def test_per_scan_mapping_within_3ms_budget(self):
        self._run(check_budget=True)

    def _run(self, check_budget: bool):
        cfg_dict = load_config(environ={}).as_dict()
        cams = calibrated_thermal_cameras(cfg_dict)
        mapper = make_mapper(cams)

        rng = np.random.default_rng(7)
        # Typical accumulated cart model (~18,000 voxels) and one side LiDAR scan (~2,500 foreground returns).
        model_l = np.column_stack([rng.uniform(-0.38, 0.38, 9000), rng.uniform(0.38, 0.47, 9000),
                                   rng.uniform(0.0, 0.26, 9000)])
        model_r = np.column_stack([rng.uniform(-0.38, 0.38, 9000), rng.uniform(-0.47, -0.38, 9000),
                                   rng.uniform(0.0, 0.26, 9000)])
        model = np.vstack([model_l, model_r])
        n_fg = 2500
        fg_l = np.column_stack([rng.uniform(-0.35, 0.35, n_fg), rng.uniform(0.42, 0.47, n_fg),
                                rng.uniform(0.02, 0.24, n_fg)])
        fg_r = np.column_stack([rng.uniform(-0.35, 0.35, n_fg), rng.uniform(-0.47, -0.42, n_fg),
                                rng.uniform(0.02, 0.24, n_fg)])
        img_l = np.full((480, 640), 26.0, np.float32)
        img_l[200:260, 260:340] = 75.0
        img_r = np.full((480, 640), 25.0, np.float32)

        # Warm-up scan (JIT/cache/allocation warm-up excluded from steady-state median).
        mapper.add_frame('thermal_left', thermal_entry('thermal_left', 0.9, 0), temp_c=img_l)
        mapper.add_frame('thermal_right', thermal_entry('thermal_right', 0.9, 0), temp_c=img_r)
        mapper.map_scan('lidar_left', fg_l, np.full(n_fg, 0.9), np.zeros(n_fg), 0.25, model)

        scan_ms, mapped = [], []
        for i in range(20):
            t_s = 1.0 + i * 0.05
            mapper.add_frame('thermal_left', thermal_entry('thermal_left', t_s, 1 + i), temp_c=img_l)
            mapper.add_frame('thermal_right', thermal_entry('thermal_right', t_s, 1 + i), temp_c=img_r)
            stream = 'lidar_left' if i % 2 == 0 else 'lidar_right'
            fg = fg_l if i % 2 == 0 else fg_r
            times = t_s + np.linspace(-0.005, 0.005, n_fg)
            disp = 0.25 * (times - t_s)
            r = mapper.map_scan(stream, fg, times, disp, 0.25, model)
            scan_ms.append(r['thermal_s'] * 1e3)
            mapped.append(r)

        p50 = float(np.median(scan_ms))
        p95 = float(np.percentile(scan_ms, 95))
        # Also time hotspot + thermal layer build on the 18,000-voxel cloud.
        keys, first = np.unique(voxel_keys(model, 0.01), return_index=True)
        rows = np.column_stack([model[first], np.zeros(len(first))])
        t0 = time.perf_counter()
        out = mapper.cloud_thermal(rows, keys)
        cloud_ms = (time.perf_counter() - t0) * 1e3
        th.validate_thermal_layer(out['layer'], len(rows))
        self.assertEqual(len(scan_ms), 20)
        self.assertTrue(all(m['mapped'] > 0 for m in mapped), [m['mapped'] for m in mapped])
        if not check_budget:
            return
        # Target <= 3.0 ms/scan on desktop CPU (p50).
        self.assertLessEqual(p50, 3.0, f'thermal map_scan p50={p50:.2f} ms (p95={p95:.2f} ms, cloud={cloud_ms:.2f} ms) exceeded 3.0 ms budget')
