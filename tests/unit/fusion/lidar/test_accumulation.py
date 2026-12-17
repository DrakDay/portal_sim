"""fusion/lidar/accumulation.py: the accumulated cart cloud and the dimensions derived from it."""
from __future__ import annotations

import json
import unittest
from pathlib import Path

import numpy as np

from fusion.lidar.accumulation import CartAccumulator
from fusion.voxel_grid import key_indices
from portal_core.config import ConfigError, load_config
from tests.fixtures.repository import CFG


class CartAccumulatorTests(unittest.TestCase):
    def test_counts_each_voxel_once_per_scan_and_preserves_first_observation(self):
        acc = CartAccumulator(voxel_m=0.1, min_observations=2)
        points = np.array([[0.32, 0.0, 0.13], [0.44, 0.0, 0.13], [0.67, 0.0, 0.13]])
        self.assertEqual(acc.add(points, np.array([0.20, 0.30, 0.30]), source=0), 2)
        self.assertEqual(acc.cloud().shape, (0, 4))
        self.assertEqual(acc.add(np.array([[0.41, 0, 0.13]]), np.array([0.28]), source=1), 0)
        np.testing.assert_allclose(acc.cloud(), [[0.12, 0, 0.13, 0]])
        np.testing.assert_allclose(acc.cloud(1), [[0.12, 0, 0.13, 0], [0.37, 0, 0.13, 0]])
        np.testing.assert_array_equal(acc.model_keys, sorted(acc.keys))

    def test_incremental_grid_has_exact_model_membership(self):
        rng = np.random.default_rng(4)
        acc = CartAccumulator(0.01, 2)
        for i in range(40):
            acc.add(rng.uniform([-0.2 + 0.01 * i, -0.4, 0.0], [0.2 + 0.01 * i, 0.4, 0.3], (800, 3)),
                    np.zeros(800), 0)
            if i % 3 == 0:
                grid, lo = acc.occupancy()                        # built, then updated incrementally by add()
                cells = np.argwhere(grid) + lo
                np.testing.assert_array_equal(np.sort(cells, axis=0), np.sort(key_indices(acc.model_keys), axis=0))

    def test_cloud_keys_rows_match_cloud_and_keys_match_voxels(self):
        from fusion.lidar.accumulation import CartAccumulator
        from fusion.voxel_grid import voxel_keys
        rng = np.random.default_rng(1)
        acc = CartAccumulator(0.01, 2)
        for i in range(30):
            acc.add(rng.uniform(-0.2, 0.2, (400, 3)), rng.uniform(0, 0.01, 400), i % 2)
        rows, keys = acc.cloud_keys()
        np.testing.assert_array_equal(rows, acc.cloud())
        np.testing.assert_array_equal(voxel_keys(rows[:, :3], 0.01), keys)
        self.assertEqual(len(acc.positions()), len(acc.keys))


class CartDimensions(unittest.TestCase):
    """Cart length, width, height and portal bounding box come from the fused cloud only."""

    def test_cart_bbox_portal_is_derived_from_fusion_estimate_only(self):
        from fusion.lidar.accumulation import cart_bbox_portal
        dims = dict(length_m=0.76, width_m=0.94, height_m=0.27, min=[-0.98, -0.47, 0.0], max=[-0.22, 0.47, 0.27])
        bbox = cart_bbox_portal(dims, displacement=0.60, v_est=0.25, v_scan=0.24, t=2.8)
        self.assertEqual(bbox['source'], 'fusion_estimate')
        self.assertEqual(bbox['frame'], 'portal')
        np.testing.assert_allclose(bbox['min'], [-0.38, -0.47, 0.0])
        np.testing.assert_allclose(bbox['max'], [0.38, 0.47, 0.27])
        np.testing.assert_allclose(bbox['center'], [0.0, 0.0, 0.135])
        self.assertIsNone(cart_bbox_portal(None, 0.6, v_est=0.25, v_scan=0.25, t=1.0))
        self.assertIsNone(cart_bbox_portal(dims, None, v_est=0.25, v_scan=0.25, t=1.0))

    def test_shared_cloud_dimensions_rejects_leaked_rail_voxel_and_matches_m1(self):
        import tempfile
        from evaluation.m1_lidar import fusion_section
        from fusion.lidar.accumulation import cart_bbox_portal, cloud_dimensions

        # Dense 0.77 x 0.94 x 0.27 m cart cloud (2000 voxels) + 1 far leaked rail voxel at x = -2.258 m
        rng = np.random.default_rng(42)
        cart_pts = np.column_stack([
            rng.uniform(-1.16, -0.39, 2000),
            rng.uniform(-0.47, 0.47, 2000),
            rng.uniform(0.0, 0.27, 2000),
            np.zeros(2000),
        ])
        leaked_rail = np.array([[-2.2585, 0.3939, -0.0022, 0.0]])
        cloud = np.vstack([cart_pts, leaked_rail])

        pcts = CFG.fusion.lidar_online.extent_percentiles
        dims = cloud_dimensions(cloud, pcts)
        self.assertIsNotNone(dims)
        self.assertAlmostEqual(dims['length_m'], 0.77, delta=0.025)
        self.assertAlmostEqual(dims['width_m'], 0.94, delta=0.025)
        self.assertAlmostEqual(dims['height_m'], 0.27, delta=0.015)
        self.assertGreater(dims['min'][0], -1.20)                    # leaked -2.258m voxel excluded
        bbox = cart_bbox_portal(dims, displacement=1.20, v_est=0.25, v_scan=0.25, t=6.0)
        self.assertAlmostEqual(bbox['length_m'], dims['length_m'], places=9)
        self.assertAlmostEqual(bbox['min'][0], dims['min'][0] + 1.20, places=9)
        self.assertAlmostEqual(bbox['max'][0], dims['max'][0] + 1.20, places=9)

        with self.assertRaises(ValueError):
            cloud_dimensions(cloud, (99.5, 0.5))
        with self.assertRaisesRegex(ConfigError, 'increasing'):
            load_config(environ={}, overrides={'fusion': {'lidar_online': {'extent_percentiles': [99.5, 0.5]}}})

        # Confirm evaluation/m1_lidar.py::fusion_section uses the exact same shared function
        with tempfile.TemporaryDirectory() as tmp:
            tdir = Path(tmp)
            cart_dir = tdir / 'pass_fake'
            fdir = cart_dir / 'fusion_online_replay'
            fdir.mkdir(parents=True)
            manifest = dict(pass_id='pass_fake', plan=dict(motion_window_s=[1.0, 7.0], speed_mps=0.25, x_start=-0.8, x_end=0.8))
            (cart_dir / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
            res_json = dict(summary=dict(mode='replay', pass_id='pass_fake', scans=1,
                                         per_period_ms_p95=10.0, per_period_ms_max=10.0,
                                         periods_over_budget=0, budget_ms=100.0,
                                         latency_ms_p50=5.0, latency_ms_p95=5.0),
                            scans=[dict(t_start=3.0, v_est=0.25)])
            (fdir / 'results.json').write_text(json.dumps(res_json), encoding='utf-8')
            np.save(fdir / 'cart_cloud.npy', cloud)
            sec = fusion_section(cart_dir, fdir, [[-0.38, -0.47, 0.0], [0.39, 0.47, 0.27]],
                                 resources=CFG.resources, motion_margin_s=0.5, extent_percentiles=pcts)
            self.assertEqual(sec['cart_cloud']['extent_p0_5_p99_5_m'],
                             [round(dims['length_m'], 3), round(dims['width_m'], 3), round(dims['height_m'], 3)])
