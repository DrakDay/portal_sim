"""M3 T4 thermal fusion tests (fusion/thermal_map.py, fusion/projection.py, fusion/online.py).

All tests run on deterministic SYNTHETIC data (no thermal recordings exist yet; no Isaac Sim, no GPU).
Covers: RGB bit-identity after factoring shared projection helpers, projection of known hot parts with FLIR A70
k1 distortion and PNG16 0.01 K encoding, occlusion, nearest-frame time alignment and motion compensation,
robust per-voxel statistics, 3D hotspot clustering and nominal part association, contract schema conformance,
OnlineLidarFusion failure isolation, and desktop CPU per-scan timing budget (target <= 3 ms/scan).
"""
from __future__ import annotations

import math
import time
import os
import unittest
from unittest.mock import patch

import numpy as np

from fusion.accumulation import CartAccumulator
from fusion.background import voxel_keys
from fusion.online import OnlineLidarFusion
from fusion.projection import (depth_buffer, dilate_cells_for_depth, sample_scalar, select_scalar,
                               visible_in_camera)
from fusion.rgb_colour import RgbColouriser, sample_colours, select_colours
from fusion.thermal_map import (ThermalFrameStore, ThermalMapper, VoxelThermal, cluster_voxel_keys,
                                detect_hotspots, robust_thermal)
from portal_core import LIDAR_DTYPE
from portal_core.camera import instrument_camera_calibration, project_points
from portal_core.config import load_config, load_scene_calibration
from portal_core import thermal as th

from test_rgb_colour import BLUE, GREEN, RED, colouriser, down_camera, image as rgb_image, scan as rgb_scan


def _rpy_to_rotmat(rpy_deg) -> np.ndarray:
    r, p, y = (math.radians(float(a)) for a in rpy_deg)
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], float)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], float)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], float)
    return rz @ ry @ rx


def _calibrated_thermal_cameras(cfg_dict: dict) -> dict[str, dict]:
    """Build portal_core thermal calibrations for thermal_left / thermal_right from sensors.yaml + scene_calibration."""
    baseline = load_scene_calibration()
    out = {}
    for inst in cfg_dict['sensors']['instances']:
        if inst['type'] != 'thermal':
            continue
        sid = inst['id']
        prm = th.thermal_camera_parameters(cfg_dict['sensors'], inst)
        cal_rec = baseline[sid]
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = _rpy_to_rotmat(cal_rec['rpy_deg'])
        T[:3, 3] = cal_rec['origin']
        out[sid] = instrument_camera_calibration(prm, cfg_dict['sensors']['camera_defaults'], T, cal_rec['frame_id'])
    return out


def _thermal_entry(stream: str, sim_t: float, seq: int = 0, *, width: int = 640, height: int = 480,
                   kelvin_per_lsb: float = 0.01, **extra) -> dict:
    e = dict(generation='synth', epoch=1, pass_id='pass_synth', stream=stream, instrument=True, kind='thermal',
             seq=seq, sim_t=float(sim_t), raw_sim_t=float(sim_t),
             reference_time=dict(referenceTimeNumerator=seq, referenceTimeDenominator=30),
             width=width, height=height, encoding='png16_kelvin', kelvin_per_lsb=kelvin_per_lsb)
    e.update(extra)
    return e


def _paint_thermal_frame(calib: dict, pts_portal: np.ndarray, temps_c: np.ndarray,
                         base_c: float = 20.0, radius_px: int = 3) -> np.ndarray:
    """Synthetic radiometric image (H, W) float32: base_c background with projected hot patches painted around pts."""
    intr = calib['intrinsics']
    w, h = int(intr['width']), int(intr['height'])
    img = np.full((h, w), float(base_c), np.float32)
    u, v, _, valid = project_points(pts_portal, calib, min_depth_m=0.05)
    # Paint colder points first so hotter visible patches win deterministically if overlapping.
    order = np.argsort(temps_c)
    for i in order:
        if not valid[i]:
            continue
        cx, cy = int(math.floor(u[i])), int(math.floor(v[i]))
        x0, x1 = max(0, cx - radius_px), min(w, cx + radius_px + 1)
        y0, y1 = max(0, cy - radius_px), min(h, cy + radius_px + 1)
        if x0 < x1 and y0 < y1:
            img[y0:y1, x0:x1] = float(temps_c[i])
    return img


def _make_mapper(cameras: dict[str, dict], *, cfg_over: dict | None = None, proj_over: dict | None = None,
                 voxel_m: float = 0.01, manifest_extra: dict | None = None) -> ThermalMapper:
    cfg_dict = load_config(environ={}).as_dict()
    tc = dict(cfg_dict['fusion']['thermal'])
    if cfg_over:
        if 'hotspot' in cfg_over:
            tc['hotspot'] = dict(tc['hotspot'], **cfg_over['hotspot'])
        tc.update({k: v for k, v in cfg_over.items() if k != 'hotspot'})
    rc = dict(cfg_dict['fusion']['rgb_colour'])
    if proj_over:
        rc.update(proj_over)
    manifest = dict(
        streams={s: dict(kind='thermal', kelvin_per_lsb=0.01) for s in cameras},
        calibration=dict(cameras),
    )
    for key, val in (manifest_extra or {}).items():              # e.g. devices, streams.<s>.preview_hz
        if key == 'streams':
            manifest['streams'] = {s: dict(manifest['streams'].get(s, {}), **v) for s, v in val.items()}
        else:
            manifest[key] = val
    return ThermalMapper(manifest, tc, voxel_m, projection_cfg=rc)


def _synthetic_cart_points(x_origin: float = 1.37) -> np.ndarray:
    """Dense synthetic cart surfaces (left/right side frames + 4 bearings + 4 wheels) shifted by arbitrary x_origin."""
    pts = []
    # Left & right side panels with open wheel arches (z >= 0.09 over the wheels, z >= 0.04 in the centre bay)
    xs = np.arange(-0.36, 0.361, 0.02)
    zs = np.arange(0.04, 0.241, 0.02)
    xx, zz = np.meshgrid(xs, zs, indexing='ij')
    keep_panel = ~(((np.abs(xx + 0.266) <= 0.09) | (np.abs(xx - 0.266) <= 0.09)) & (zz < 0.09))
    for sy in (0.455, -0.455):
        panel = np.column_stack([xx[keep_panel], np.full(int(keep_panel.sum()), sy), zz[keep_panel]])
        pts.append(panel)
    # Four bearing caps near nominal bearing positions (y = +-0.4655, x = +-0.266, z = 0.114, 1 cm grid patch)
    for bx in (-0.266, 0.266):
        for by in (0.4655, -0.4655):
            dx = np.arange(-0.02, 0.021, 0.01)
            dz = np.arange(-0.02, 0.021, 0.01)
            gx, gz = np.meshgrid(dx, dz, indexing='ij')
            patch = np.column_stack([bx + gx.ravel(), np.full(gx.size, by), 0.114 + gz.ravel()])
            pts.append(patch)
    # Four wheel faces exposed below the side frame (y = +-0.4035, x = +-0.266, z in [0.005, 0.035], below panel z=0.04)
    for wx in (-0.266, 0.266):
        for wy in (0.4035, -0.4035):
            dx = np.arange(-0.04, 0.041, 0.01)
            dz = np.arange(0.005, 0.036, 0.01)
            gx, gz = np.meshgrid(dx, dz, indexing='ij')
            patch = np.column_stack([wx + gx.ravel(), np.full(gx.size, wy), gz.ravel()])
            pts.append(patch)
    all_pts = np.vstack(pts)
    all_pts[:, 0] += x_origin
    return all_pts


class RgbProjectionBitIdentityTests(unittest.TestCase):
    """Proves factoring shared projection/occlusion helpers out of fusion/rgb_colour.py keeps RGB outputs bit-identical."""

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
                        u, v, d, valid = project_points(pts, cal, min_depth_m=col.c['min_depth_m'])
                        m = float(col.c['image_margin_px'])
                        inside = valid & (u >= m) & (u < w - m) & (v >= m) & (v < h - m)
                        vis = inside.copy()
                        if inside.any():
                            ou, ov, od, ovl = project_points(occ, cal, min_depth_m=col.c['min_depth_m'])
                            au = np.concatenate([ou[ovl], u[inside]])
                            av = np.concatenate([ov[ovl], v[inside]])
                            ad = np.concatenate([od[ovl], d[inside]])
                            cw = int(col.c['zbuffer_width_cells'])
                            sc = cw / float(w)
                            dil = dilate_cells_for_depth(ad, intr['fx'], intr['fy'], sc,
                                                         float(col.c['zbuffer_dilate_voxels']) * 0.01,
                                                         int(col.c['zbuffer_max_dilate_cells']))
                            grid, sc = depth_buffer(au, av, ad, w, h, cw, dil)
                            idx = np.flatnonzero(inside)
                            zb = grid[np.floor(v[idx] * sc).astype(np.int64), np.floor(u[idx] * sc).astype(np.int64)]
                            vis[idx] = d[idx] <= zb + float(col.c['occlusion_tolerance_m'])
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
                    from fusion.rgb_colour import VoxelColours
                    vc = VoxelColours(acc, 32, 0.25)
                    ranges = np.linalg.norm(xyz - np.array([0.0, 1.0, 0.5]), axis=1)
                    vc.add(keys, ranges, ref_rgb, ref_ok)
                    ref_c, ref_cnt, ref_rng = vc.lookup(keys)
                    np.testing.assert_array_equal(out['rgb'], ref_c)
                    np.testing.assert_array_equal(out['count'], ref_cnt)
                    np.testing.assert_array_equal(out['range_m'], ref_rng)

    def test_large_occluder_two_stage_and_roi_zbuffer_matches_naive_bit_for_bit(self):
        rng = np.random.default_rng(99)
        cams = _calibrated_thermal_cameras(load_config(environ={}).as_dict())
        cfg = load_config(environ={}).as_dict()['fusion']['rgb_colour']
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


class ThermalProjectionTests(unittest.TestCase):
    def setUp(self):
        self.cfg_dict = load_config(environ={}).as_dict()
        self.cams = _calibrated_thermal_cameras(self.cfg_dict)

    def test_known_hot_parts_project_through_flir_k1_distortion_and_png16(self):
        mapper = _make_mapper(self.cams, cfg_over=dict(min_observations=2, sampling='nearest'))
        # Left bearing points within FLIR A70 95 deg FOV at y=+0.4655 (|x| <= 0.270 m) and right wheel at y=-0.4035.
        p_left_hot = np.array([[-0.266, 0.4655, 0.114], [-0.256, 0.4655, 0.114], [-0.246, 0.4655, 0.114]])
        p_left_cool = np.array([[0.10, 0.455, 0.16], [0.12, 0.455, 0.16]])
        p_right_hot = np.array([[0.266, -0.4035, 0.06], [0.256, -0.4035, 0.06], [0.276, -0.4035, 0.06]])
        p_right_cool = np.array([[-0.10, -0.455, 0.16], [-0.12, -0.455, 0.16]])
        pts = np.vstack([p_left_hot, p_left_cool, p_right_hot, p_right_cool])
        temps = np.array([75.0] * 3 + [24.0] * 2 + [62.0] * 3 + [23.0] * 2)

        img_l = _paint_thermal_frame(self.cams['thermal_left'], np.vstack([p_left_hot, p_left_cool]),
                                     np.array([75.0] * 3 + [24.0] * 2), base_c=20.0, radius_px=4)
        img_r = _paint_thermal_frame(self.cams['thermal_right'], np.vstack([p_right_hot, p_right_cool]),
                                     np.array([62.0] * 3 + [23.0] * 2), base_c=20.0, radius_px=4)
        png_l = th.encode_png16(th.celsius_to_raw(img_l, 0.01))
        png_r = th.encode_png16(th.celsius_to_raw(img_r, 0.01))

        for k in range(2):
            t_s = 1.0 + k * 0.1
            self.assertTrue(mapper.add_frame('thermal_left', _thermal_entry('thermal_left', t_s, seq=10 + k), png16=png_l))
            self.assertTrue(mapper.add_frame('thermal_right', _thermal_entry('thermal_right', t_s, seq=20 + k), png16=png_r))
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
        mapper_n = _make_mapper({'thermal_left': cam}, cfg_over=dict(min_observations=1, sampling='nearest'),
                                proj_over=dict(image_margin_px=0, occlusion=False))
        raw = th.celsius_to_raw(np.full((48, 64), 40.0), 0.01)
        raw[24, 32] = 0  # exact centre pixel is no-data sentinel
        mapper_n.add_frame('thermal_left', _thermal_entry('thermal_left', 1.0, 1, width=64, height=48), raw=raw)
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
        mapper = _make_mapper({'thermal_left': cam}, cfg_over=dict(min_observations=1, sampling='nearest'),
                              proj_over=dict(occlusion=False))
        # Palette-only entry (no radiometric grid / png16 / raw / temp_c) must be ignored.
        self.assertFalse(mapper.add_frame('thermal_left', _thermal_entry('thermal_left', 1.0, 1)))
        # Live preview radiometric grid (160x120 float16) is accepted and sampled at full-res coordinates.
        full_t = np.full((480, 640), 55.25, np.float32)
        grid = th.radiometric_grid(full_t, (160, 120))
        entry = _thermal_entry('thermal_left', 1.0, 2, radiometric=grid)
        self.assertTrue(mapper.add_frame('thermal_left', entry))
        pt = np.array([[0.0, 0.45, 0.17]])
        r = mapper.map_scan('lidar_left', pt, np.array([1.0]), np.zeros(1), 0.0, np.zeros((0, 3)))
        self.assertEqual(r['mapped'], 1)
        out = mapper.cloud_thermal(np.column_stack([pt, [0.0]]), voxel_keys(pt, 0.01), cart_center_x=0.0)
        self.assertAlmostEqual(float(out['temperature'][0]), 55.25, places=1)


class ThermalOcclusionTests(unittest.TestCase):
    def test_front_plane_occludes_hot_back_plane(self):
        cam = self.cams = _calibrated_thermal_cameras(load_config(environ={}).as_dict())['thermal_left']
        # Front 1 cm grid plane at y = +0.46 (depth ~0.253 m from thermal_left at y=0.713)
        xs = np.arange(-0.15, 0.151, 0.01)
        zs = np.arange(0.05, 0.251, 0.01)
        gx, gz = np.meshgrid(xs, zs, indexing='ij')
        front = np.column_stack([gx.ravel(), np.full(gx.size, 0.46), gz.ravel()])
        # Back points 6 cm behind front plane (at y = +0.40)
        back = np.array([[0.0, 0.40, 0.15], [0.02, 0.40, 0.15], [-0.02, 0.40, 0.15]])
        query = np.vstack([[[0.0, 0.46, 0.15]], back])
        img = np.full((480, 640), 75.0, np.float32)

        mapper = _make_mapper({'thermal_left': cam}, cfg_over=dict(min_observations=1), proj_over=dict(occlusion=True))
        mapper.add_frame('thermal_left', _thermal_entry('thermal_left', 1.0, 1), temp_c=img)
        r = mapper.map_scan('lidar_left', query, np.ones(len(query)), np.zeros(len(query)), 0.0, front)
        self.assertEqual(r['mapped'], 1)
        out = mapper.cloud_thermal(np.column_stack([query, np.zeros(len(query))]),
                                   voxel_keys(query, 0.01), cart_center_x=0.0)
        self.assertEqual(out['observed'].tolist(), [True, False, False, False])
        self.assertTrue(np.isnan(out['temperature'][1:]).all())

        # Disabling occlusion maps all four points.
        mapper_no_occ = _make_mapper({'thermal_left': cam}, cfg_over=dict(min_observations=1),
                                     proj_over=dict(occlusion=False))
        mapper_no_occ.add_frame('thermal_left', _thermal_entry('thermal_left', 1.0, 1), temp_c=img)
        self.assertEqual(mapper_no_occ.map_scan('lidar_left', query, np.ones(len(query)),
                                                np.zeros(len(query)), 0.0, front)['mapped'], 4)


class ThermalTimeAlignmentTests(unittest.TestCase):
    def test_motion_compensation_shifts_point_by_v_est_dt(self):
        cam = down_camera([0.0, 0.0, 2.0])
        # Top half (v < cy, +X) is 80 C; bottom half (v >= cy, -X) is 25 C.
        img = np.full((48, 64), 80.0, np.float32)
        img[24:, :] = 25.0
        for v_est, expected in ((0.5, 80.0), (0.0, 25.0)):
            mapper = _make_mapper({'thermal_left': cam},
                                  cfg_over=dict(min_observations=1, max_frame_offset_s=0.05),
                                  proj_over=dict(image_margin_px=0, occlusion=False))
            mapper.add_frame('thermal_left', _thermal_entry('thermal_left', 1.04, 1, width=64, height=48), temp_c=img)
            # Point at x = -0.01 at t = 1.00; at t_f = 1.04 with v_est = 0.5 -> x = +0.01 (80 C half).
            pt = np.array([[-0.01, 0.0, 0.0]])
            r = mapper.map_scan('lidar_left', pt, np.array([1.00]), np.array([0.0]), v_est, np.zeros((0, 3)))
            self.assertEqual(r['mapped'], 1)
            self.assertAlmostEqual(r['frame_offset_s']['thermal_left'], 0.04)
            out = mapper.cloud_thermal(np.column_stack([pt, [0.0]]), voxel_keys(pt, 0.01), cart_center_x=0.0)
            self.assertAlmostEqual(float(out['temperature'][0]), expected, places=3)

    def test_max_offset_nearest_selection_and_buffer_eviction(self):
        cam = down_camera([0.0, 0.0, 2.0])
        mapper = _make_mapper({'thermal_left': cam},
                              cfg_over=dict(min_observations=1, max_frame_offset_s=0.017, frame_buffer_s=0.2),
                              proj_over=dict(image_margin_px=0, occlusion=False))
        mapper.add_frame('thermal_left', _thermal_entry('thermal_left', 1.00, 1, width=64, height=48),
                         temp_c=np.full((48, 64), 30.0, np.float32))
        # Out-of-order / duplicate timestamp ignored.
        self.assertFalse(mapper.add_frame('thermal_left', _thermal_entry('thermal_left', 1.00, 2, width=64, height=48),
                                          temp_c=np.full((48, 64), 99.0, np.float32)))
        mapper.add_frame('thermal_left', _thermal_entry('thermal_left', 1.033, 3, width=64, height=48),
                         temp_c=np.full((48, 64), 60.0, np.float32))
        mapper.add_frame('thermal_left', _thermal_entry('thermal_left', 1.066, 4, width=64, height=48),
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
        mapper.add_frame('thermal_left', _thermal_entry('thermal_left', 1.30, 5, width=64, height=48),
                         temp_c=np.full((48, 64), 22.0, np.float32))
        self.assertEqual(len(mapper.stores['thermal_left'].frames), 1)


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


class HotspotAndSchemaTests(unittest.TestCase):
    def setUp(self):
        self.cfg_dict = load_config(environ={}).as_dict()
        self.cams = _calibrated_thermal_cameras(self.cfg_dict)

    def _run_synthetic_cart(self, hot_specs: list[tuple[np.ndarray, float, float]], x_origin: float = 1.37):
        """Run a synthetic cart with arbitrary X origin through thermal_left/thermal_right and return cloud_thermal."""
        cart_pts = _synthetic_cart_points(x_origin=x_origin)
        temps = np.full(len(cart_pts), 24.0, np.float32)
        for center_rel, radius_m, temp_c in hot_specs:
            c_cart = np.asarray(center_rel, float).copy()
            c_cart[0] += x_origin
            d = np.linalg.norm(cart_pts - c_cart, axis=1)
            temps[d <= radius_m] = float(temp_c)

        mapper = _make_mapper(self.cams, cfg_over=dict(min_observations=2, sampling='nearest'))
        left_mask = cart_pts[:, 1] > 0.0
        right_mask = cart_pts[:, 1] < 0.0
        # Traverse cart through the portal so both front axle (+0.266) and rear axle (-0.266) pass squarely
        # through thermal_left / thermal_right FOV (half-width ~0.27 m at bearing cap).
        for scan_i, dx_portal in enumerate((-0.25, -0.20, 0.0, 0.20, 0.25)):
            t_s = 2.0 + scan_i * 0.1
            disp = dx_portal - x_origin
            portal_pts = cart_pts.copy()
            portal_pts[:, 0] += disp
            img_l = _paint_thermal_frame(self.cams['thermal_left'], portal_pts[left_mask], temps[left_mask],
                                         base_c=20.0, radius_px=3)
            img_r = _paint_thermal_frame(self.cams['thermal_right'], portal_pts[right_mask], temps[right_mask],
                                         base_c=20.0, radius_px=3)
            mapper.add_frame('thermal_left', _thermal_entry('thermal_left', t_s, seq=10 + scan_i),
                             png16=th.encode_png16(th.celsius_to_raw(img_l, 0.01)))
            mapper.add_frame('thermal_right', _thermal_entry('thermal_right', t_s, seq=50 + scan_i),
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


class OnlineThermalIntegrationTests(unittest.TestCase):
    def _build_online(self):
        cfg_dict = load_config(environ={}).as_dict()
        lidar_cfg = cfg_dict['sensors']['lidar']
        fusion_cfg = dict(cfg_dict['fusion'], rgb_colour=dict(cfg_dict['fusion']['rgb_colour'], decode_threads=0))
        portal_cfg = dict(cart=dict(width_y=cfg_dict['portal']['cart']['width_y'],
                                    height=cfg_dict['portal']['cart']['height']),
                          envelope=cfg_dict['portal']['envelope'])
        cams = _calibrated_thermal_cameras(cfg_dict)
        stream = 'lidar_left'
        manifest = dict(
            pass_id='pass_thermal_synth',
            streams={stream: dict(kind='lidar'), 'thermal_left': dict(kind='thermal', kelvin_per_lsb=0.01)},
            devices={stream: dict(kind='lidar', native_channels=64,
                                  emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 64).tolist(),
                                  hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10, horizontal_resolution=512))},
            calibration={stream: dict(sensor_to_portal=np.eye(4).tolist()), 'thermal_left': cams['thermal_left']},
        )
        return OnlineLidarFusion(manifest, lidar_cfg, fusion_cfg, portal_cfg, None), cams['thermal_left']

    def test_online_end_to_end_and_failure_isolation(self):
        fusion, cam = self._build_online()
        self.addCleanup(fusion.close)
        self.assertEqual(fusion.thermal_cameras, ['thermal_left'])

        rng = np.random.default_rng(13)
        xs = rng.uniform(-0.35, 0.35, 350)
        ys = np.full(350, 0.455)
        zs = rng.uniform(0.05, 0.23, 350)

        def make_scan(t0, dx):
            pts = np.zeros(len(xs), LIDAR_DTYPE)
            pts['x'], pts['y'], pts['z'] = xs + dx, ys, zs
            pts['ring'] = np.arange(len(xs)) % 64
            pts['t'] = t0 + np.linspace(0.0, 0.04, len(xs))
            return dict(stream='lidar_left', entry=dict(t_start=t0, t_end=t0 + 0.1),
                        points=pts, published_wall=time.time())

        # Feed valid thermal frames and process 4 scans -> geometry + thermal layer emitted.
        for i in range(4):
            t0 = 1.0 + i * 0.1
            img = np.full((480, 640), 25.0, np.float32)
            fusion.add_frame('thermal_left', _thermal_entry('thermal_left', t0 + 0.02, seq=i),
                             png16=th.encode_png16(th.celsius_to_raw(img, 0.01)))
            res = fusion.process(make_scan(t0, i * 0.025))
            self.assertIsNotNone(res['thermal'] if i >= 2 else True)

        rows, thermal = fusion.thermal_cart_cloud()
        self.assertGreater(len(rows), 50)
        self.assertIsNotNone(thermal)
        th.validate_thermal_layer(thermal['layer'], len(rows))
        self.assertEqual(fusion.thermal_layer(), thermal['layer'])
        self.assertGreater(thermal['summary']['observed'], 0)
        self.assertEqual(thermal['summary']['thermal_errors'], 0)

        # Exception inside map_scan: geometry/tracking still emitted, thermal marked unavailable.
        with (self.assertLogs('fusion.online', level='WARNING'),
              patch.object(fusion._thermal, 'map_scan', side_effect=RuntimeError('synthetic thermal boom'))):
            res_err = fusion.process(make_scan(1.4, 0.10))
        self.assertIsNotNone(res_err['v_est'])
        self.assertIsNotNone(res_err['bbox_portal'])
        self.assertFalse(res_err['thermal']['available'])
        self.assertIn('synthetic thermal boom', res_err['thermal']['error'])
        self.assertEqual(res_err['thermal_hotspots'], [])

        # Exception inside cloud_thermal: geometry rows still returned, thermal is None.
        with (self.assertLogs('fusion.online', level='WARNING'),
              patch.object(fusion._thermal, 'cloud_thermal', side_effect=RuntimeError('cloud thermal boom'))):
            rows_err, th_err = fusion.thermal_cart_cloud()
        self.assertEqual(len(rows_err), len(fusion.cart_cloud()))
        self.assertIsNone(th_err)

        # Corrupt PNG16 bytes: marked failed once, never retried, never crashes fusion.
        fusion.add_frame('thermal_left', _thermal_entry('thermal_left', 1.52, seq=99), png16=b'not-a-png')
        with self.assertLogs('fusion.thermal_map', level='WARNING'):
            r_corrupt = fusion.process(make_scan(1.5, 0.125))
        self.assertIsNotNone(r_corrupt['v_est'])
        self.assertEqual(fusion._thermal.stores['thermal_left'].decode_errors, 1)
        fusion.process(make_scan(1.505, 0.126))
        self.assertEqual(fusion._thermal.stores['thermal_left'].decode_errors, 1)

        # Malformed calibration disables camera cleanly without raising.
        with self.assertLogs('fusion.thermal_map', level='WARNING'):
            bad = _make_mapper({'thermal_left': dict(intrinsics=dict(width=-1), pose={})})
        bad.add_frame('thermal_left', _thermal_entry('thermal_left', 1.0, 1),
                      temp_c=np.full((480, 640), 30.0, np.float32))
        self.assertEqual(bad.map_scan('lidar_left', np.array([[0.0, 0.45, 0.15]]),
                                      np.array([1.0]), np.zeros(1), 0.0, np.zeros((0, 3)))['mapped'], 0)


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
        cams = _calibrated_thermal_cameras(cfg_dict)
        mapper = _make_mapper(cams)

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
        mapper.add_frame('thermal_left', _thermal_entry('thermal_left', 0.9, 0), temp_c=img_l)
        mapper.add_frame('thermal_right', _thermal_entry('thermal_right', 0.9, 0), temp_c=img_r)
        mapper.map_scan('lidar_left', fg_l, np.full(n_fg, 0.9), np.zeros(n_fg), 0.25, model)

        scan_ms, mapped = [], []
        for i in range(20):
            t_s = 1.0 + i * 0.05
            mapper.add_frame('thermal_left', _thermal_entry('thermal_left', t_s, 1 + i), temp_c=img_l)
            mapper.add_frame('thermal_right', _thermal_entry('thermal_right', t_s, 1 + i), temp_c=img_r)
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


if __name__ == '__main__':
    unittest.main()
