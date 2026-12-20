"""fusion/projection.py against the inline projection and occlusion code it was factored out of: RGB colours
bit for bit, and the two-stage z-buffer against the naive one.
"""
from __future__ import annotations

import unittest

import numpy as np

from fusion.projection import depth_buffer, dilate_cells_for_depth, visible_in_camera
from fusion.rgb.colouring import sample_colours, select_colours
from fusion.rgb.voxels import VoxelColours
from fusion.voxel_grid import voxel_keys
from portal_core.calibration.pinhole import project_compact, project_points
from portal_core.config import load_config
from tests.fixtures.reference_fusion_loops import project_occluders_inline
from tests.fixtures.rgb_colouring import colouriser, down_camera
from tests.fixtures.thermal_mapping import calibrated_thermal_cameras


class CompactOccluderProjectionTests(unittest.TestCase):
    """portal_core.calibration.pinhole.project_compact against the `_project_occluders` it replaced.

    Commit 3.1 deleted fusion/projection.py's own transcription of the camera model and routed the
    occluder path through the one in portal_core. Every z-buffer this project has recorded was built
    with the deleted version, so bit equality with it -- not merely "the same projection" -- is the
    claim being made here. All three of its modes are covered: the plain projection, the eye shift that
    stands in for translating the occluders, and the precomputed-depth path that skips a matmul.
    """

    def test_compact_reproduces_the_deleted_inline_projection_bit_for_bit(self):
        rng = np.random.default_rng(23)
        cams = [down_camera([0.1, -0.05, 2.0], distortion=d) for d in (
            None,
            dict(k1=-0.21, k2=0.043, p1=0.0, p2=0.0, k3=-0.0031),        # radial only: the short-circuit branch
            dict(k1=-0.18, k2=0.03, p1=0.0012, p2=-0.0008, k3=0.0),      # full Brown-Conrady
        )]
        checked = 0
        for _ in range(40):
            n = int(rng.integers(0, 800))
            pts = rng.uniform([-0.6, -0.6, -0.4], [0.6, 0.6, 2.4], (n, 3))   # spans behind the camera
            for cam in cams:
                pose = cam['pose']
                fwd = np.asarray(pose['forward'], np.float64)
                eye = np.asarray(pose['eye'], np.float64)
                for shift in (0.0, 0.37, -1.25):
                    for precomputed in (False, True):
                        # Exactly the depths visible_in_camera has already computed for its own pruning.
                        depths = (pts @ fwd + (shift * float(fwd[0]) - float(eye @ fwd))) if precomputed else None
                        ref = project_occluders_inline(pts, cam, min_depth_m=0.05, shift_x=shift,
                                                       precomp_depth=depths)
                        got = project_compact(pts, cam, min_depth_m=0.05, shift_x=shift, depths=depths)
                        for a, b, label in zip(got, ref, ('u', 'v', 'depth')):
                            np.testing.assert_array_equal(a, b, f'{label} (n={n}, shift={shift}, '
                                                                f'precomputed={precomputed})')
                        checked += 1
        self.assertGreater(checked, 500, 'the sweep must actually have run')


class RgbProjectionBitIdentityTests(unittest.TestCase):
    """Proves factoring shared projection/occlusion helpers out of fusion/rgb/colouring.py keeps RGB outputs bit-identical."""

    def test_rgb_colouriser_matches_inline_reference_bit_for_bit(self):
        rng = np.random.default_rng(42)
        dist = dict(k1=-0.18, k2=0.03, p1=0.001, p2=-0.001, k3=0.0)
        cams = {
            'cam_a': down_camera([0.1, 0.05, 1.8], fx=40.0, distortion=dist),
            'cam_b': down_camera([-0.15, -0.05, 2.2], fx=36.0, distortion=dist),
        }
        img_a = rng.integers(0, 256, (48, 64, 3), dtype=np.uint8)
        img_b = rng.integers(0, 256, (48, 64, 3), dtype=np.uint8)
        xyz = rng.uniform([-0.4, -0.3, 0.0], [0.4, 0.3, 0.4], (200, 3))
        model = rng.uniform([-0.4, -0.3, 0.0], [0.4, 0.3, 0.4], (500, 3))
        times = np.linspace(1.0, 1.04, len(xyz))
        v_est = 0.3
        disp = v_est * times
        t_fa, t_fb = 1.01, 1.03

        for selection in ('nearest', 'centre', 'weighted'):
            for sampling in ('nearest', 'bilinear'):
                for acc in ('mean', 'median'):
                    col = colouriser(cams, selection=selection, sampling=sampling, accumulation=acc,
                                     image_margin_px=2, occlusion=True, zbuffer_width_cells=32)
                    col.add_frame('cam_a', dict(sim_t=t_fa), rgb=img_a)
                    col.add_frame('cam_b', dict(sim_t=t_fb), rgb=img_b)
                    r = col.colour_scan('lidar_left', xyz, times, disp, v_est, model)
                    cart = xyz.copy()
                    cart[:, 0] -= disp
                    keys = voxel_keys(cart, 0.01)
                    out = col.cloud_colours(keys)

                    # Independent reference reproducing pre-factor stage-8 arithmetic directly.
                    views, cols = [], []
                    for name, t_f, im in (('cam_a', t_fa, img_a), ('cam_b', t_fb, img_b)):
                        pts = xyz.copy()
                        pts[:, 0] += v_est * (t_f - times)
                        s_f = float(disp[0] + v_est * (t_f - times[0]))
                        occ = model.copy()
                        occ[:, 0] += s_f
                        cal = cams[name]
                        intr = cal['intrinsics']
                        w, h = int(intr['width']), int(intr['height'])
                        u, v, d, valid = project_points(pts, cal, min_depth_m=col.proj_cfg['min_depth_m'])
                        m = float(col.proj_cfg['image_margin_px'])
                        inside = valid & (u >= m) & (u < w - m) & (v >= m) & (v < h - m)
                        vis = inside.copy()
                        if inside.any():
                            ou, ov, od, ovl = project_points(occ, cal, min_depth_m=col.proj_cfg['min_depth_m'])
                            au = np.concatenate([ou[ovl], u[inside]])
                            av = np.concatenate([ov[ovl], v[inside]])
                            ad = np.concatenate([od[ovl], d[inside]])
                            cw = int(col.proj_cfg['zbuffer_width_cells'])
                            sc = cw / float(w)
                            dil = dilate_cells_for_depth(ad, intr['fx'], intr['fy'], sc,
                                                         float(col.proj_cfg['zbuffer_dilate_voxels']) * 0.01,
                                                         int(col.proj_cfg['zbuffer_max_dilate_cells']))
                            grid, sc = depth_buffer(au, av, ad, w, h, cw, dil)
                            idx = np.flatnonzero(inside)
                            zb = grid[np.floor(v[idx] * sc).astype(np.int64), np.floor(u[idx] * sc).astype(np.int64)]
                            vis[idx] = d[idx] <= zb + float(col.proj_cfg['occlusion_tolerance_m'])
                        rad = np.full(len(pts), np.inf)
                        rad[inside] = np.hypot((u[inside] - intr['cx']) / intr['fx'],
                                               (v[inside] - intr['cy']) / intr['fy'])
                        c_arr = np.zeros((len(pts), 3))
                        if vis.any():
                            ix = np.flatnonzero(vis)
                            c_arr[ix] = sample_colours(im, u[ix], v[ix], w, h, sampling)
                        views.append(dict(u=u, v=v, depth=d, radius=rad, visible=vis))
                        cols.append(c_arr)
                    ref_rgb, ref_ok, _ = select_colours(views, cols, selection, len(xyz))
                    self.assertEqual(r['coloured'], int(ref_ok.sum()), (selection, sampling, acc))
                    vc = VoxelColours(acc, 32, 0.25)
                    ranges = np.linalg.norm(xyz - np.array([0.0, 1.0, 0.5]), axis=1)
                    vc.add(keys, ranges, ref_rgb, ref_ok)
                    ref_c, ref_cnt, ref_rng = vc.lookup(keys)
                    np.testing.assert_array_equal(out['rgb'], ref_c)
                    np.testing.assert_array_equal(out['count'], ref_cnt)
                    np.testing.assert_array_equal(out['range_m'], ref_rng)

    def test_large_occluder_two_stage_and_roi_zbuffer_matches_naive_bit_for_bit(self):
        rng = np.random.default_rng(99)
        cams = calibrated_thermal_cameras(load_config(environ={}).as_dict())
        # The shared projection block: these keys moved out of rgb_colour on 2026-12-19.
        cfg = load_config(environ={}).as_dict()['fusion']['projection']
        # 4,000 occluders (> 2,000 threshold) with near + far layers so two-stage pruning and ROI crop both execute.
        occ = np.vstack([
            np.column_stack([rng.uniform(-0.35, 0.35, 2000), rng.uniform(0.38, 0.46, 2000), rng.uniform(0.0, 0.25, 2000)]),
            np.column_stack([rng.uniform(-0.35, 0.35, 2000), rng.uniform(-0.46, -0.38, 2000), rng.uniform(0.0, 0.25, 2000)]),
        ])
        pts = np.vstack([
            np.column_stack([rng.uniform(-0.35, 0.35, 300), rng.uniform(0.42, 0.47, 300), rng.uniform(0.02, 0.24, 300)]),
            np.column_stack([rng.uniform(-0.35, 0.35, 300), rng.uniform(-0.47, 0.47, 300), rng.uniform(0.02, 0.24, 300)]),
        ])
        for name, cal in cams.items():
            got = visible_in_camera(pts, occ, cal, cfg, voxel_m=0.01)
            # Exact naive reference (all occluders projected, full grid depth_buffer, per-point dilation).
            intr = cal['intrinsics']
            w, h = int(intr['width']), int(intr['height'])
            u, v, d, valid = project_points(pts, cal, min_depth_m=cfg['min_depth_m'])
            m = float(cfg['image_margin_px'])
            inside = valid & (u >= m) & (u < w - m) & (v >= m) & (v < h - m)
            vis = inside.copy()
            ou, ov, od, ovl = project_points(occ, cal, min_depth_m=cfg['min_depth_m'])
            au = np.concatenate([ou[ovl], u[inside]])
            av = np.concatenate([ov[ovl], v[inside]])
            ad = np.concatenate([od[ovl], d[inside]])
            cw = int(cfg['zbuffer_width_cells'])
            sc = cw / float(w)
            dil = dilate_cells_for_depth(ad, intr['fx'], intr['fy'], sc,
                                         float(cfg['zbuffer_dilate_voxels']) * 0.01,
                                         int(cfg['zbuffer_max_dilate_cells']))
            grid, sc = depth_buffer(au, av, ad, w, h, cw, dil)
            idx = np.flatnonzero(inside)
            zb = grid[np.floor(v[idx] * sc).astype(np.int64), np.floor(u[idx] * sc).astype(np.int64)]
            vis[idx] = d[idx] <= zb + float(cfg['occlusion_tolerance_m'])
            np.testing.assert_array_equal(got['visible'], vis, name)
            np.testing.assert_array_equal(got['u'][vis], u[vis], name)
            np.testing.assert_array_equal(got['v'][vis], v[vis], name)
            np.testing.assert_array_equal(got['depth'][vis], d[vis], name)
