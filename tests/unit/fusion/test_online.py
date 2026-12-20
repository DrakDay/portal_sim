"""fusion/online.py: the per-scan orchestration of the stages (geometry, colour, thermal, alert)."""
from __future__ import annotations

import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from fusion.decision import validate_alert
from fusion.online import RGB, THERMAL, OnlineLidarFusion
from fusion.stages import ModalityStage, StageRunner
from portal_core import LIDAR_DTYPE
from portal_core.config import load_config
from portal_core.sensors import thermal as th
from tests.fixtures.lidar_recording import lidar_points, lidar_run
from tests.fixtures.repository import CFG, without_segmentation
from tests.fixtures.rgb_colouring import RED, colouriser, down_camera, image
from tests.fixtures.thermal_mapping import calibrated_thermal_cameras, make_mapper, thermal_entry


def _with_segmentation_off(fusion_cfg: dict) -> dict:
    """fusion config with object segmentation disabled (see tests.fixtures.repository.without_segmentation).

    The cases below drive the pipeline with synthetic point bodies standing in for the cart. Segmentation
    groups whole scans into objects and tells them apart by how fast each travels, which a sparse
    synthetic body cannot exercise; these cases test motion, accumulation and the stages after them.
    Segmentation is covered against recorded scans in tests/unit/fusion/lidar/test_segmentation.py.
    """
    return {**fusion_cfg, 'lidar_online': without_segmentation(fusion_cfg['lidar_online'])}



class SyntheticCartPass(unittest.TestCase):
    def test_speed_and_length_of_synthetic_cart(self):
        """Rigid 0.8 m point body passing at 0.3 m/s, seen by two sensors; each scan sees a moving window of it."""
        rng = np.random.default_rng(1)
        body = np.c_[rng.uniform(-0.4, 0.4, 6000), rng.choice([-0.45, 0.45], 6000) + rng.normal(0, 0.002, 6000),
                     np.round(rng.uniform(0.02, 0.26, 6000) / 0.02) * 0.02]
        body = body[(np.abs(body[:, 0] % 0.1) > 0.02)]               # periodic gaps give structure to register on
        v, x0, scans = 0.3, -0.8, {'lidar_left': [], 'lidar_right': []}
        for k in range(30):
            t0 = 1.0 + 0.1 * k
            for side, sgn in (('lidar_left', 1), ('lidar_right', -1)):
                sel = body[body[:, 1] * sgn > 0]
                t = t0 + rng.uniform(0, 0.1, len(sel))
                xyz = sel.copy()
                xyz[:, 0] += x0 + v * (t - 1.0)
                vis = np.abs(xyz[:, 0]) < 0.6                         # field of view window fixed in the portal frame
                scans[side].append((t0, lidar_points(xyz[vis], t[vis], ring=0)))
        with tempfile.TemporaryDirectory() as d:
            run = lidar_run(Path(d), scans)
            cfg = load_config().as_dict()
            lidar = dict(channels=128, min_range_m=0.0, rotation_hz=10)
            f = OnlineLidarFusion(run.manifest, lidar, _with_segmentation_off(cfg['fusion']), cfg['portal'], background=None)
            for s in run.iter_scans():
                f.process(s)
            vs = [r['v_est'] for r in f.results[10:] if r['v_est'] is not None]
            self.assertAlmostEqual(float(np.median(vs)), v, delta=0.01)
            cloud = f.cart_cloud()
            self.assertAlmostEqual(float(np.ptp(cloud[:, 0])), 0.8, delta=0.03)


class EndOfPassAccumulationTests(unittest.TestCase):
    def test_abrupt_stop_and_corridor_exit_keep_cart_length_and_pose_stable(self):
        from fusion.online import OnlineLidarFusion
        from portal_core.config import ConfigError

        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'fusion': {'lidar_online': {'min_accumulate_speed_mps': -0.1}}})
        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'fusion': {'lidar_online': {'max_accumulate_register_delta_m': 0.0}}})

        cfg = load_config(environ={}).as_dict()
        lidar_cfg = cfg['sensors']['lidar']
        portal_cfg = dict(cart=dict(width_y=cfg['portal']['cart']['width_y'],
                                    height=cfg['portal']['cart']['height']),
                          envelope=cfg['portal']['envelope'])
        elev = list(np.linspace(-44.5, 44.5, 64))
        manifest = {
            'pass_id': 'pass_exit_unit',
            'devices': {
                s: {'kind': 'lidar', 'scan_period_ns': 100_000_000, 'emitter_elevation_deg_attr': elev,
                    'hardware': {'channels': 64, 'min_range_m': 0.0, 'rotation_hz': 10.0}}
                for s in ('lidar_left', 'lidar_right')
            },
            'calibration': {
                s: {'frame_id': f'portal/{s}', 'sensor_to_portal': np.eye(4).tolist()}
                for s in ('lidar_left', 'lidar_right')
            },
        }
        rng = np.random.default_rng(7)
        body = np.column_stack([rng.uniform(-0.38, 0.38, 400),
                                rng.uniform(-0.45, 0.45, 400),
                                rng.uniform(0.02, 0.27, 400)])

        # (a) Fast cart (0.6 m/s) abruptly stops for 2.5 s -> registration loses lock; cloud must NOT smear to 2.5 m
        #     and window displacement must freeze rather than dead-reckon into space.
        f_fast = OnlineLidarFusion(manifest, lidar_cfg, _with_segmentation_off(cfg['fusion']), portal_cfg, None)
        mid_L = None
        disp_at_stop = None
        for w in range(45):
            t0 = 1.0 + 0.1 * w
            for stream, off in (('lidar_left', 0.085), ('lidar_right', 0.015)):
                t_pts = t0 + off + np.linspace(-0.005, 0.005, len(body))
                x_cart = np.where(t_pts <= 3.0, -0.8 + 0.6 * (t_pts - 1.0), -0.8 + 0.6 * 2.0)
                pts = np.zeros(len(body), LIDAR_DTYPE)
                pts['x'], pts['y'], pts['z'] = body[:, 0] + x_cart, body[:, 1], body[:, 2]
                pts['t'], pts['ring'], pts['intensity'] = t_pts, np.arange(len(body)) % 64, 0.4
                r = f_fast.process(dict(stream=stream, entry=dict(t_start=t0, t_end=t0 + 0.1), points=pts, published_wall=0.0))
            if w == 15:
                mid_L = f_fast.cart_dimensions()['length_m']
            if w == 22:
                disp_at_stop = r['displacement']
        end_dims = f_fast.cart_dimensions()
        self.assertIsNotNone(mid_L)
        self.assertAlmostEqual(end_dims['length_m'], mid_L, delta=0.02)
        self.assertAlmostEqual(f_fast.results[-1]['displacement'], disp_at_stop, delta=0.02)

        # (b) Normal 0.25 m/s pass followed by 1.5 s stationary tail with stray corridor noise far from the cart:
        #     accumulation freezes once stopped, so neither robust nor raw length grows.
        f_stop = OnlineLidarFusion(manifest, lidar_cfg, _with_segmentation_off(cfg['fusion']), portal_cfg, None)
        stray_rail = np.array([[-1.45, 0.40, 0.005], [-1.44, 0.40, 0.005], [-1.46, 0.40, 0.005]])
        mid_L_s = None
        vox_before_tail = None
        for w in range(40):
            t0 = 1.0 + 0.1 * w
            for stream, off in (('lidar_left', 0.085), ('lidar_right', 0.015)):
                t_pts = t0 + off + np.linspace(-0.005, 0.005, len(body))
                x_cart = np.where(t_pts <= 3.5, -0.8 + 0.25 * (t_pts - 1.0), -0.8 + 0.25 * 2.5)
                xyz = np.column_stack([body[:, 0] + x_cart, body[:, 1], body[:, 2]])
                tt = t_pts
                if w >= 26:  # stationary tail with leaked static rail hits 1.5 m behind the cart
                    xyz = np.vstack([xyz, stray_rail])
                    tt = np.concatenate([tt, np.full(len(stray_rail), t0 + off)])
                pts = np.zeros(len(xyz), LIDAR_DTYPE)
                pts['x'], pts['y'], pts['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
                pts['t'], pts['ring'], pts['intensity'] = tt, np.arange(len(xyz)) % 64, 0.4
                f_stop.process(dict(stream=stream, entry=dict(t_start=t0, t_end=t0 + 0.1), points=pts, published_wall=0.0))
            if w == 20:
                mid_L_s = f_stop.cart_dimensions()['length_m']
            if w == 27:
                vox_before_tail = len(f_stop.cart_cloud())
        c_stop = f_stop.cart_cloud()
        dims_stop = f_stop.cart_dimensions(c_stop)
        raw_L_stop = float(c_stop[:, 0].max() - c_stop[:, 0].min())
        self.assertAlmostEqual(dims_stop['length_m'], mid_L_s, delta=0.02)
        self.assertAlmostEqual(raw_L_stop, mid_L_s, delta=0.03)
        self.assertEqual(len(c_stop), vox_before_tail)               # zero voxels added while stopped


class WindowDisplacement(unittest.TestCase):
    """Displacement of the display window follows the estimated motion, including a reversal."""

    def test_online_fusion_window_displacement_monotonic_and_preserves_reversal(self):
        from fusion.online import OnlineLidarFusion

        cdict = CFG.as_dict()
        lidar_cfg = cdict['sensors']['lidar']
        portal_cfg = dict(cart=dict(width_y=cdict['portal']['cart']['width_y'],
                                    height=cdict['portal']['cart']['height']),
                          envelope=cdict['portal']['envelope'])
        elev = list(np.linspace(-44.5, 44.5, 64))
        manifest = {
            'pass_id': 'pass_win_test',
            'devices': {
                s: {'kind': 'lidar', 'scan_period_ns': 100_000_000, 'emitter_elevation_deg_attr': elev,
                    'hardware': {'channels': 64, 'min_range_m': 0.0, 'rotation_hz': 10.0}}
                for s in ('lidar_left', 'lidar_right')
            },
            'calibration': {
                s: {'frame_id': f'portal/{s}', 'sensor_to_portal': np.eye(4).tolist()}
                for s in ('lidar_left', 'lidar_right')
            },
        }
        fusion = OnlineLidarFusion(manifest, lidar_cfg, _with_segmentation_off(cdict['fusion']), portal_cfg, None)
        window = fusion._window        # the tracker the pipeline coalesces with, driven directly here

        # Forward motion: lidar_left sweeps at t_start+89ms (+4.5mm), lidar_right at t_start+9ms (-4.5mm)
        v_fwd = 0.25
        raw_disps, win_disps = [], []
        for w in range(6):
            t_start = 6.0 + 0.1 * w
            t_end = t_start + 0.1
            for stream, offset_s, bias_m in (('lidar_left', 0.089, +0.0045), ('lidar_right', 0.009, -0.0045)):
                tt = t_start + offset_s
                raw_d = v_fwd * (tt - 1.0) + bias_m
                raw_disps.append(raw_d)
                win_disps.append(window.update(stream, t_end, (tt, raw_d), v_fwd))

        self.assertLess(float(np.diff(raw_disps).min()), -0.025)         # raw input reproduces A-B-A-B jump
        pub_fwd = [d for d in win_disps if d is not None]
        self.assertGreaterEqual(len(pub_fwd), 6)
        self.assertGreaterEqual(float(np.diff(pub_fwd).min()), -1e-9)    # window-aligned displacement is monotonic
        # Completed final window matches true s(t_end = 6.6) = 0.25 * 5.6 = 1.400 m to <1mm
        self.assertAlmostEqual(pub_fwd[-1], v_fwd * (6.6 - 1.0), delta=0.001)

        # Genuine direction reversal (-0.25 m/s) is NOT hidden by any monotonic clamp!
        s_turn = pub_fwd[-1]
        t_turn = 6.6
        rev_disps = []
        v_rev = -0.25
        for w in range(4):
            t_start = t_turn + 0.1 * w
            t_end = t_start + 0.1
            for stream, offset_s, bias_m in (('lidar_left', 0.089, -0.004), ('lidar_right', 0.009, +0.004)):
                tt = t_start + offset_s
                raw_d = s_turn + v_rev * (tt - t_turn) + bias_m
                rev_disps.append(window.update(stream, t_end, (tt, raw_d), v_rev))
        self.assertLess(rev_disps[-1], s_turn - 0.09)
        self.assertLessEqual(float(np.diff(rev_disps).max()), 1e-9)


class ColouredCloud(unittest.TestCase):
    """The coloured cloud has the rows of the cart cloud."""

    def test_online_fusion_exposes_coloured_cloud_aligned_with_cart_cloud(self):
        from fusion.online import OnlineLidarFusion
        fusion = OnlineLidarFusion.__new__(OnlineLidarFusion)
        from fusion.lidar.accumulation import CartAccumulator
        fusion._accumulator = CartAccumulator(0.01, 1)
        colour = colouriser({'cam': down_camera([0.0, 0.0, 2.0])})
        fusion.stages = {RGB: ModalityStage(RGB, colour, scan_method='colour_scan', result_keys=('coloured',))}
        fusion._runner = StageRunner()
        colour.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
        xyz = np.array([[0.0, 0.0, 0.0], [5.0, 0.0, 0.0]])
        disp = np.zeros(2)
        fusion._accumulator.add(xyz, disp, 0)
        colour.colour_scan('lidar_left', xyz, np.zeros(2), disp, 0.0, fusion._accumulator.positions())
        rows, colour = fusion.coloured_cart_cloud()
        np.testing.assert_allclose(rows, fusion.cart_cloud())
        by_x = {round(r[0], 2): (bool(f), tuple(c)) for r, f, c in zip(rows, colour['coloured'], colour['rgb'])}
        self.assertEqual(by_x, {0.0: (True, RED), 5.0: (False, (0, 0, 0))})
        self.assertEqual(len(fusion._accumulator.positions()), 2)

    def test_colour_failure_still_emits_geometry(self):
        cfg_dict = load_config(environ={}).as_dict()
        lidar_cfg = cfg_dict['sensors']['lidar']
        fusion_cfg = dict(cfg_dict['fusion'], rgb_colour=dict(cfg_dict['fusion']['rgb_colour'], decode_threads=0))
        portal_cfg = dict(cart=dict(width_y=cfg_dict['portal']['cart']['width_y'],
                                    height=cfg_dict['portal']['cart']['height']),
                          envelope=cfg_dict['portal']['envelope'])
        stream = 'lidar_left'
        cam = down_camera([0.0, 0.0, 2.0])
        manifest = dict(
            pass_id='pass_err',
            streams={stream: dict(kind='lidar'), 'rgb_top': dict(kind='rgb')},
            devices={stream: dict(kind='lidar', native_channels=64,
                                  emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 64).tolist(),
                                  hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10, horizontal_resolution=512))},
            calibration={stream: dict(sensor_to_portal=np.eye(4).tolist()), 'rgb_top': cam},
        )
        rng = np.random.default_rng(7)
        xs = rng.uniform(-0.3, 0.3, 300)
        ys = rng.uniform(-0.3, 0.3, 300)
        zs = rng.uniform(0.05, 0.25, 300)

        def make_scan(t0, dx):
            pts = np.zeros(len(xs), LIDAR_DTYPE)
            pts['x'], pts['y'], pts['z'] = xs + dx, ys, zs
            pts['ring'] = np.arange(len(xs)) % 64
            pts['t'] = t0 + np.linspace(0.0, 0.09, len(xs))
            return dict(stream=stream, entry=dict(t_start=t0, t_end=t0 + 0.1), points=pts, published_wall=time.time())

        # An exception in the colour stage is isolated: the scan still yields v_est, dimensions and the bbox.
        fusion = OnlineLidarFusion(manifest, lidar_cfg, _with_segmentation_off(fusion_cfg), portal_cfg, None)
        self.addCleanup(fusion.close)
        for i in range(3):
            fusion.process(make_scan(i * 0.1, i * 0.025))
        with (self.assertLogs('fusion.stages', level='WARNING'),
              patch.object(fusion.modality(RGB), 'colour_scan', side_effect=RuntimeError('synthetic colour boom'))):
            res = fusion.process(make_scan(0.3, 0.075))
        self.assertIsNotNone(res['v_est'])
        self.assertIsNotNone(res['bbox_portal'])
        self.assertIsNotNone(fusion.cart_dimensions())
        self.assertIsInstance(res['colour'], dict)
        self.assertFalse(res['colour'].get('available', True))
        self.assertIn('synthetic colour boom', res['colour'].get('error', ''))

        # A corrupt JPEG does not fail fusion and is not decoded again on the following scans.
        fusion.add_frame('rgb_top', dict(sim_t=0.4), jpeg=b'not-a-valid-jpeg')
        with self.assertLogs('fusion.rgb', level='WARNING'):
            r1 = fusion.process(make_scan(0.4, 0.100))
        self.assertIsNotNone(r1['v_est'])
        err_after_first = fusion.modality(RGB).stores['rgb_top'].decode_errors
        self.assertEqual(err_after_first, 1)
        fusion.process(make_scan(0.42, 0.105))
        self.assertEqual(fusion.modality(RGB).stores['rgb_top'].decode_errors, 1)  # failed frame not retried


class ThermalStage(unittest.TestCase):
    def _build_online(self):
        cfg_dict = load_config(environ={}).as_dict()
        lidar_cfg = cfg_dict['sensors']['lidar']
        fusion_cfg = dict(cfg_dict['fusion'], rgb_colour=dict(cfg_dict['fusion']['rgb_colour'], decode_threads=0))
        portal_cfg = dict(cart=dict(width_y=cfg_dict['portal']['cart']['width_y'],
                                    height=cfg_dict['portal']['cart']['height']),
                          envelope=cfg_dict['portal']['envelope'])
        cams = calibrated_thermal_cameras(cfg_dict)
        stream = 'lidar_left'
        manifest = dict(
            pass_id='pass_thermal_synth',
            streams={stream: dict(kind='lidar'), 'thermal_left': dict(kind='thermal', kelvin_per_lsb=0.01)},
            devices={stream: dict(kind='lidar', native_channels=64,
                                  emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 64).tolist(),
                                  hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10, horizontal_resolution=512))},
            calibration={stream: dict(sensor_to_portal=np.eye(4).tolist()), 'thermal_left': cams['thermal_left']},
        )
        return OnlineLidarFusion(manifest, lidar_cfg, _with_segmentation_off(fusion_cfg), portal_cfg, None), cams['thermal_left']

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
            fusion.add_frame('thermal_left', thermal_entry('thermal_left', t0 + 0.02, seq=i),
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
        with (self.assertLogs('fusion.stages', level='WARNING'),
              patch.object(fusion.modality(THERMAL), 'map_scan', side_effect=RuntimeError('synthetic thermal boom'))):
            res_err = fusion.process(make_scan(1.4, 0.10))
        self.assertIsNotNone(res_err['v_est'])
        self.assertIsNotNone(res_err['bbox_portal'])
        self.assertFalse(res_err['thermal']['available'])
        self.assertIn('synthetic thermal boom', res_err['thermal']['error'])
        self.assertEqual(res_err['thermal_hotspots'], [])

        # Exception inside cloud_thermal: geometry rows still returned, thermal is None.
        with (self.assertLogs('fusion.online', level='WARNING'),
              patch.object(fusion.modality(THERMAL), 'cloud_thermal', side_effect=RuntimeError('cloud thermal boom'))):
            rows_err, th_err = fusion.thermal_cart_cloud()
        self.assertEqual(len(rows_err), len(fusion.cart_cloud()))
        self.assertIsNone(th_err)

        # Corrupt PNG16 bytes: marked failed once, never retried, never crashes fusion.
        fusion.add_frame('thermal_left', thermal_entry('thermal_left', 1.52, seq=99), png16=b'not-a-png')
        with self.assertLogs('fusion.thermal', level='WARNING'):
            r_corrupt = fusion.process(make_scan(1.5, 0.125))
        self.assertIsNotNone(r_corrupt['v_est'])
        self.assertEqual(fusion.modality(THERMAL).stores['thermal_left'].decode_errors, 1)
        fusion.process(make_scan(1.505, 0.126))
        self.assertEqual(fusion.modality(THERMAL).stores['thermal_left'].decode_errors, 1)

        # Malformed calibration disables camera cleanly without raising.
        with self.assertLogs('fusion.thermal', level='WARNING'):
            bad = make_mapper({'thermal_left': dict(intrinsics=dict(width=-1), pose={})})
        bad.add_frame('thermal_left', thermal_entry('thermal_left', 1.0, 1),
                      temp_c=np.full((480, 640), 30.0, np.float32))
        self.assertEqual(bad.map_scan('lidar_left', np.array([[0.0, 0.45, 0.15]]),
                                      np.array([1.0]), np.zeros(1), 0.0, np.zeros((0, 3)))['mapped'], 0)


class AlertOutput(unittest.TestCase):
    """Every scan result carries an Alert in the contract format."""

    def test_every_scan_result_carries_a_contract_alert(self):
        from fusion.online import OnlineLidarFusion
        from portal_core import LIDAR_DTYPE
        d = CFG.as_dict()
        portal_cfg = dict(cart=dict(width_y=d['portal']['cart']['width_y'], height=d['portal']['cart']['height']),
                          envelope=d['portal']['envelope'])
        manifest = dict(pass_id='pass_alert', streams={'lidar_left': dict(kind='lidar')},
                        devices={'lidar_left': dict(kind='lidar', native_channels=64,
                                                    emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 64).tolist(),
                                                    hardware=dict(channels=64, min_range_m=0.0, rotation_hz=10,
                                                                  horizontal_resolution=512))},
                        calibration={'lidar_left': dict(sensor_to_portal=np.eye(4).tolist())})
        fusion = OnlineLidarFusion(manifest, d['sensors']['lidar'], _with_segmentation_off(d['fusion']), portal_cfg, None)
        self.addCleanup(fusion.close)
        pts = np.zeros(300, LIDAR_DTYPE)
        pts['x'], pts['y'], pts['z'] = np.linspace(-0.3, 0.3, 300), 0.4, 0.1
        pts['t'] = np.linspace(1.0, 1.05, 300)
        r = fusion.process(dict(stream='lidar_left', entry=dict(t_start=1.0, t_end=1.1), points=pts,
                                published_wall=time.time()))
        validate_alert(r['alert'])
        self.assertEqual((r['alert']['pass_id'], r['alert']['timestamp'], r['alert']['defects']), ('pass_alert', 1.1, []))
        self.assertIn('abstained', r['alert_diagnostics'])
