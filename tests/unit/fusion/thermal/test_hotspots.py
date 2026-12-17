"""fusion/thermal/hotspots.py: hotspot rules (apparent rise, minimum size, clustering) and part association."""
from __future__ import annotations

import unittest
from fnmatch import fnmatchcase

import numpy as np

from fusion.thermal.hotspots import detect_hotspots
from fusion.voxel_grid import voxel_keys
from portal_core.config import load_config
from portal_core.sensors import thermal as th
from tests.fixtures.thermal_mapping import (calibrated_thermal_cameras, make_mapper, paint_thermal_frame,
                                            synthetic_cart_points, thermal_entry)


class HotspotAndSchemaTests(unittest.TestCase):
    def setUp(self):
        self.cfg_dict = load_config(environ={}).as_dict()
        self.cams = calibrated_thermal_cameras(self.cfg_dict)

    def _run_synthetic_cart(self, hot_specs: list[tuple[np.ndarray, float, float]], x_origin: float = 1.37):
        """Run a synthetic cart with arbitrary X origin through thermal_left/thermal_right and return cloud_thermal."""
        cart_pts = synthetic_cart_points(x_origin=x_origin)
        temps = np.full(len(cart_pts), 24.0, np.float32)
        for center_rel, radius_m, temp_c in hot_specs:
            c_cart = np.asarray(center_rel, float).copy()
            c_cart[0] += x_origin
            d = np.linalg.norm(cart_pts - c_cart, axis=1)
            temps[d <= radius_m] = float(temp_c)

        mapper = make_mapper(self.cams, cfg_over=dict(min_observations=2, sampling='nearest'))
        left_mask = cart_pts[:, 1] > 0.0
        right_mask = cart_pts[:, 1] < 0.0
        # Traverse cart through the portal so both front axle (+0.266) and rear axle (-0.266) pass squarely
        # through thermal_left / thermal_right FOV (half-width ~0.27 m at bearing cap).
        for scan_i, dx_portal in enumerate((-0.25, -0.20, 0.0, 0.20, 0.25)):
            t_s = 2.0 + scan_i * 0.1
            disp = dx_portal - x_origin
            portal_pts = cart_pts.copy()
            portal_pts[:, 0] += disp
            img_l = paint_thermal_frame(self.cams['thermal_left'], portal_pts[left_mask], temps[left_mask],
                                         base_c=20.0, radius_px=3)
            img_r = paint_thermal_frame(self.cams['thermal_right'], portal_pts[right_mask], temps[right_mask],
                                         base_c=20.0, radius_px=3)
            mapper.add_frame('thermal_left', thermal_entry('thermal_left', t_s, seq=10 + scan_i),
                             png16=th.encode_png16(th.celsius_to_raw(img_l, 0.01)))
            mapper.add_frame('thermal_right', thermal_entry('thermal_right', t_s, seq=50 + scan_i),
                             png16=th.encode_png16(th.celsius_to_raw(img_r, 0.01)))
            n_l = int(left_mask.sum())
            n_r = int(right_mask.sum())
            mapper.map_scan('lidar_left', portal_pts[left_mask], np.full(n_l, t_s),
                            np.full(n_l, disp), 0.25, cart_pts)
            mapper.map_scan('lidar_right', portal_pts[right_mask], np.full(n_r, t_s),
                            np.full(n_r, disp), 0.25, cart_pts)

        # Deduplicate cart_pts into voxel cloud rows/keys just like CartAccumulator.cloud_keys()
        keys, first = np.unique(voxel_keys(cart_pts, 0.01), return_index=True)
        rows = np.column_stack([cart_pts[first], np.zeros(len(first))])
        return mapper.cloud_thermal(rows, keys), rows

    def test_healthy_cart_has_zero_hotspots_and_valid_schema(self):
        out, rows = self._run_synthetic_cart([])
        self.assertEqual(out['hotspots'], [])
        layer = out['layer']
        self.assertEqual(set(layer.keys()), set(th.THERMAL_LAYER_KEYS))
        th.validate_thermal_layer(layer, len(rows))
        dec = th.decode_thermal_layer(layer)
        np.testing.assert_array_equal(dec['observed'], out['observed'])
        np.testing.assert_allclose(dec['temperature'][dec['observed']], out['temperature'][out['observed']])

    def test_hot_bearing_left_detected_associated_and_schema_valid(self):
        out, rows = self._run_synthetic_cart([([-0.266, 0.4655, 0.114], 0.035, 75.0)], x_origin=1.37)
        th.validate_thermal_layer(out['layer'], len(rows))
        self.assertEqual(len(out['hotspots']), 1)
        h = out['hotspots'][0]
        th.validate_hotspot(h)
        self.assertEqual(set(h.keys()), set(th.HOTSPOT_KEYS) | set(th.HOTSPOT_OPTIONAL_KEYS))   # additive 2026-12-14
        self.assertEqual((h['id'], h['side'], h['part'], h['state']), (0, 'left', 'bearing_1_left', 'candidate'))
        self.assertAlmostEqual(h['part_distance_m'], 0.0, places=3)
        self.assertGreaterEqual(h['n_voxels'], 10)
        self.assertAlmostEqual(h['t_peak_c'], 75.0, delta=0.5)
        self.assertAlmostEqual(h['t_reference_c'], 24.0, delta=0.5)
        self.assertAlmostEqual(h['delta_c'], h['t_stat_c'] - h['t_reference_c'], places=4)
        self.assertIn('thermal_left', h['evidence']['streams'])
        self.assertIn('lidar_left', h['evidence']['streams'])
        # Rear axle bearing (-0.266) is inside thermal_left FOV on scans at dx_portal = 0.0, 0.20, 0.25 (seqs 12, 13, 14).
        self.assertEqual(h['evidence']['frame_seqs'], [12, 13, 14])
        self.assertAlmostEqual(h['evidence']['t_first'], 2.2)
        self.assertAlmostEqual(h['evidence']['t_last'], 2.4)

    def test_two_hotspots_bearing_left_and_wheel_right(self):
        out, rows = self._run_synthetic_cart([
            ([-0.266, 0.4655, 0.114], 0.03, 80.0),
            ([0.266, -0.4035, 0.02], 0.05, 62.0),
        ], x_origin=-0.85)
        th.validate_thermal_layer(out['layer'], len(rows))
        self.assertEqual(len(out['hotspots']), 2)
        h0, h1 = out['hotspots']
        self.assertEqual((h0['id'], h0['side'], h0['part']), (0, 'left', 'bearing_1_left'))
        self.assertEqual((h1['id'], h1['side'], h1['part']), (1, 'right', 'wheel_2_right'))
        self.assertGreater(h0['t_peak_c'], h1['t_peak_c'])

    def test_clustering_gap_min_voxels_unassociated_part_and_thresholds(self):
        # Two clusters of 4 voxels each separated by 2 voxel steps along X (0.02 m -> gap = 2).
        c1 = np.array([[0.00, 0.00, 0.25], [0.01, 0.00, 0.25], [0.00, 0.01, 0.25], [0.01, 0.01, 0.25]])
        c2 = c1 + np.array([0.03, 0.0, 0.0])  # X indices 0,1 vs 3,4 -> Chebyshev gap = 2
        cool = np.column_stack([np.linspace(-0.3, 0.3, 40), np.zeros(40), np.full(40, 0.25)])
        pts = np.vstack([c1, c2, cool])
        keys = voxel_keys(pts, 0.01)
        rows = np.column_stack([pts, np.zeros(len(pts))])
        med = np.array([65.0] * 4 + [60.0] * 4 + [22.0] * len(cool), np.float32)
        obs = np.ones(len(pts), bool)
        parts = [dict(p) for p in self.cfg_dict['fusion']['thermal']['nominal_parts']]
        ev = lambda idx: dict(streams=['thermal_left'], frame_seqs=[1], t_first=1.0, t_last=1.0)  # noqa: E731

        # gap=1 -> 2 distinct clusters, both far from nominal_parts -> part=None, part_distance_m=None.
        h_gap1 = detect_hotspots(rows, keys, med, med, obs,
                                 hotspot_cfg=dict(abs_threshold_c=50.0, apparent_rise_c=15.0, statistic='p90',
                                                  min_voxels=3, cluster_gap_voxels=1, max_part_distance_m=0.08),
                                 nominal_parts=parts, cart_center_x=0.0, evidence_fn=ev)
        self.assertEqual(len(h_gap1), 2)
        self.assertEqual((h_gap1[0]['part'], h_gap1[0]['part_distance_m']), (None, None))
        th.validate_hotspot(h_gap1[0])

        # gap=2 -> bridges the 2-voxel gap into 1 cluster of 8 voxels.
        h_gap2 = detect_hotspots(rows, keys, med, med, obs,
                                 hotspot_cfg=dict(abs_threshold_c=50.0, apparent_rise_c=15.0, statistic='p90',
                                                  min_voxels=3, cluster_gap_voxels=2, max_part_distance_m=0.08),
                                 nominal_parts=parts, cart_center_x=0.0, evidence_fn=ev)
        self.assertEqual((len(h_gap2), h_gap2[0]['n_voxels']), (1, 8))

        # min_voxels=5 rejects the 4-voxel clusters when gap=1.
        h_min5 = detect_hotspots(rows, keys, med, med, obs,
                                 hotspot_cfg=dict(abs_threshold_c=50.0, apparent_rise_c=15.0, statistic='p90',
                                                  min_voxels=5, cluster_gap_voxels=1, max_part_distance_m=0.08),
                                 nominal_parts=parts, cart_center_x=0.0, evidence_fn=ev)
        self.assertEqual(h_min5, [])

        # Warm ambient (median 44 C) + cluster at 52 C -> delta = 8 < 15, still caught by abs_threshold_c=50.
        med_warm = np.array([52.0] * 4 + [44.0] * (len(pts) - 4), np.float32)
        h_abs = detect_hotspots(rows, keys, med_warm, med_warm, obs,
                                hotspot_cfg=dict(abs_threshold_c=50.0, apparent_rise_c=15.0, statistic='median',
                                                 min_voxels=3, cluster_gap_voxels=1, max_part_distance_m=0.08),
                                nominal_parts=parts, cart_center_x=0.0, evidence_fn=ev)
        self.assertEqual(len(h_abs), 1)

        # Cool ambient (median 18 C) + cluster at 42 C -> below abs 50, caught by apparent_rise_c=15 (18+15=33).
        med_rel = np.array([42.0] * 4 + [18.0] * (len(pts) - 4), np.float32)
        h_rel = detect_hotspots(rows, keys, med_rel, med_rel, obs,
                                hotspot_cfg=dict(abs_threshold_c=50.0, apparent_rise_c=15.0, statistic='p90',
                                                 min_voxels=3, cluster_gap_voxels=1, max_part_distance_m=0.08),
                                nominal_parts=parts, cart_center_x=0.0, evidence_fn=ev)
        self.assertEqual(len(h_rel), 1)


CONFIG = load_config(environ={}).as_dict()
HOT = CONFIG['fusion']['thermal']['hotspot']


def cloud(n_hot: int, hot_c: float, cool_c: float = 26.8, centre=(0.5, 0.0, 0.1)):
    """n_hot connected voxels at hot_c next to a large cool background (median = cool_c)."""
    hot = np.array([[centre[0] + 0.01 * i, centre[1], centre[2]] for i in range(n_hot)])
    cool = np.array([[-0.3 + 0.01 * (i % 40), -0.3, 0.01 * (i // 40)] for i in range(400)])
    pts = np.vstack([hot, cool]) + 0.005                     # voxel centres
    med = np.array([hot_c] * n_hot + [cool_c] * len(cool), np.float32)
    return np.column_stack([pts, np.zeros(len(pts))]), voxel_keys(pts, 0.01), med


EV = lambda idx: dict(streams=['thermal_left'], frame_seqs=[1], t_first=1.0, t_last=1.0)  # noqa: E731


PARTS = CONFIG['fusion']['thermal']['nominal_parts']


def detect(rows, keys, med, **over):
    return detect_hotspots(rows, keys, med, med, np.ones(len(med), bool), hotspot_cfg=dict(HOT, **over),
                           nominal_parts=PARTS, cart_center_x=0.0, evidence_fn=EV)


def emissivity_of(part_name: str) -> float:
    """temperatures.yaml cart part rule of a fault part (first matching rule, as synth/thermal_parts.py)."""
    for rule in CONFIG['temperatures']['cart_parts']:
        if any(fnmatchcase(part_name, m) for m in rule['match']):
            return float(rule['emissivity'])
    raise KeyError(part_name)


class ApparentRise(unittest.TestCase):
    def test_threshold_admits_the_smallest_configured_fault(self):
        """apparent_rise_c <= emissivity(part) x smallest true delta_c of every configured fault type."""
        faults = CONFIG['temperatures']['faults']
        need = {}
        for kind, f in faults.items():
            part = f['parts'][0].format(axle=1, side='left')
            need[kind] = emissivity_of(part) * float(f['delta_c'][0])
        self.assertLessEqual(HOT['apparent_rise_c'], min(need.values()), need)

    def test_wheel_16c_true_rise_is_detected_on_the_apparent_rise(self):
        """+16.1 C true on a wheel (emissivity 0.85) is about +13.7 C apparent: detected at 12, not at 15."""
        rise = 16.1 * emissivity_of('wheel_1_left')
        rows, keys, med = cloud(HOT['min_voxels'] + 5, 26.8 + rise)
        self.assertEqual(len(detect(rows, keys, med)), 1)
        self.assertEqual(len(detect(rows, keys, med, apparent_rise_c=15.0)), 0)   # old placeholder threshold


class MinimumSize(unittest.TestCase):
    def test_leak_fragments_below_min_voxels_are_dropped(self):
        n = HOT['min_voxels']
        for size, expect in ((n - 1, 0), (n, 1)):
            rows, keys, med = cloud(size, 60.0)
            self.assertEqual(len(detect(rows, keys, med)), expect, size)
        self.assertGreaterEqual(n, 11)           # batch2: leak fragments up to 10 voxels (fusion.yaml comment)


class HotspotRecord(unittest.TestCase):
    """A hotspot names its part and the other plausible parts."""

    def test_hotspot_record_carries_candidates_and_validates(self):
        bearing = next(p for p in PARTS if p['name'] == 'bearing_2_right')
        rows, keys, med = cloud(HOT['min_voxels'] + 2, 70.0, centre=bearing['xyz_m'])
        rows[:, 0] -= 0.01 * (HOT['min_voxels'] + 2) / 2                    # centroid on the bearing centre
        hs = detect(rows, voxel_keys(rows[:, :3], 0.01), med)
        self.assertEqual(hs[0]['part'], 'bearing_2_right')
        self.assertEqual([c['name'] for c in hs[0]['part_candidates']], ['wheel_2_right'])
        th.validate_hotspot(hs[0])
        legacy = {k: v for k, v in hs[0].items() if k != 'part_candidates'}  # older recordings: field absent
        th.validate_hotspot(legacy)
