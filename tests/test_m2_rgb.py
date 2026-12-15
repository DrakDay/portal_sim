"""Deterministic M2 contracts. Synthetic pixels only; no simulator or truth reads."""
import json
import subprocess
import tempfile
import threading
import unittest
from pathlib import Path

import numpy as np

from portal_core import Run, RunWriter, LivePublisher, LiveSource
from portal_core.camera import instrument_camera_calibration, project_point, sensor_parameters
from portal_core.config import load_config, ConfigError
from portal_core.image_stream import FrameSchedule
from gateway.hub import BrowserClient
from gateway.sources import ReplaySource
from gateway.state import GatewayState

ROOT = Path(__file__).resolve().parents[1]


def top_parameters(cfg: dict) -> dict:
    return sensor_parameters(cfg, next(i for i in cfg['instances'] if i['id'] == 'rgb_top'))


def calibration():
    cfg = load_config(environ={}).as_dict()['sensors']
    # Measured overhead body x=-world Z, body y=world Y, body z=world X.
    T = [[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, .935], [0, 0, 0, 1]]
    return instrument_camera_calibration(top_parameters(cfg), cfg['camera_defaults'], T, 'portal/rgb_top')


def write_fixture(root):
    writer = RunWriter(root)
    pixels = np.arange(8 * 6 * 3, dtype=np.uint8).reshape(6, 8, 3)
    writer.write_rgb_frame('rgb_top', pixels, dict(seq=1, sim_t=1.000000001, generation='recording', epoch=9))
    writer.finish(dict(streams={'rgb_top': dict(kind='rgb', directory='rgb_top')},
                       devices={'rgb_top': dict(kind='rgb', profile=dict(fps=30, jpeg_quality=80))},
                       calibration={'rgb_top': calibration()}, labels={'not': 'observable'}))
    return Run(writer.dir), pixels, writer


class RgbContracts(unittest.TestCase):
    def test_side_mounts_coverage_and_browser_bases(self):
        from sim.scene.placement import place_all
        from sim.geometry import rotmat_rpy_deg
        from gateway.__main__ import build_client_config
        cfg = load_config(environ={})
        data = cfg.as_dict()
        placements = place_all(data['portal'], data['sensors'])
        self.assertEqual(len(placements), 9)
        boxes = {}
        for p in placements:
            R = rotmat_rpy_deg(*p.rpy_deg)
            extent = np.abs(R) @ (p.size_xyz / 2)
            boxes[p.id] = (p.center - extent, p.center + extent)
        client = build_client_config(cfg, source_kind='live', bg_pass=None, replay_pass=None)
        rgb_ids = [i['id'] for i in client['instruments'] if i['type'] == 'rgb']
        self.assertEqual(rgb_ids, ['rgb_top', 'rgb_left', 'rgb_right'])
        for p in (p for p in placements if p.type == 'rgb' and p.side):
            for name, box in boxes.items():
                if name != p.id:
                    self.assertTrue(np.any(boxes[p.id][0] > box[1]) or np.any(box[0] > boxes[p.id][1]),
                                    (p.id, name))
            inst = next(i for i in data['sensors']['instances'] if i['id'] == p.id)
            params = sensor_parameters(data['sensors'], inst)
            T = np.eye(4)
            T[:3, :3] = rotmat_rpy_deg(*p.rpy_deg)
            T[:3, 3] = p.origin
            for profile in ('live', 'dataset'):
                prm = dict(params, **params['profiles'][profile])
                cam = instrument_camera_calibration(prm, data['sensors']['camera_defaults'], T, p.frame_id)
                # 4 mm lens scans the passing cart: in the frame where it passes the camera, the side frame from rail
                # top to cart top and one whole wheel (flange circle) are visible; the pass covers the whole side.
                sign = 1 if p.side == 'left' else -1
                wheel = data['cart_model']['wheel']
                frame_y = data['portal']['cart']['width_y'] / 2 * sign
                wheel_y = (wheel['center_y'] + wheel['width'] / 2) * sign
                x0 = p.origin[0]
                points = [[x0, frame_y, 0.0], [x0, frame_y, data['portal']['cart']['height']]]
                points += [[x0 + dx, wheel_y, wheel['tread_radius'] + dz] for dx, dz in
                           ((-wheel['flange_radius'], 0), (wheel['flange_radius'], 0), (0, -wheel['flange_radius']),
                            (0, wheel['flange_radius']))]
                for point in points:
                    u, v, depth = project_point(point, cam)
                    self.assertGreater(depth, 0)
                    self.assertTrue(0 <= u <= prm['resolution'][0], (p.id, point, u))
                    self.assertTrue(0 <= v <= prm['resolution'][1], (p.id, point, v))
                script = ("const L=require('./viewer/fusion_logic.js');const a=JSON.parse(process.argv[1]);"
                          "const layers=L.createLayerState();L.syncRgbLayers(layers,a.rgbIds,0.85);"
                          "console.log(JSON.stringify({mode:L.resolveViewMode({currentMode:a.camId,source:'live',userChoseMode:true}).mode,"
                          "hasLayer:Boolean(layers.rgb_cameras[a.camId])}));")
                result = subprocess.run(['node', '-e', script, json.dumps(dict(camId=p.id, rgbIds=rgb_ids))],
                                        cwd=ROOT, capture_output=True, text=True, timeout=10)
                self.assertEqual(result.returncode, 0, result.stderr)
                parsed = json.loads(result.stdout)
                self.assertEqual(parsed['mode'], 'sim')
                self.assertTrue(parsed['hasLayer'])

    def test_side_mount_parameters_are_independent(self):
        from sim.scene.placement import place_all
        original = load_config(environ={}).as_dict()
        changed = load_config(environ={}, overrides={'sensors': {'rgb': {'side_mount': {
            'mount_x': {'left': .22}, 'mount_z': {'right': .15}}}}}).as_dict()
        before = {p.id: p for p in place_all(original['portal'], original['sensors'])}
        after = {p.id: p for p in place_all(changed['portal'], changed['sensors'])}
        self.assertAlmostEqual(after['rgb_left'].origin[0], .22)
        self.assertAlmostEqual(after['rgb_right'].origin[2], .15)
        np.testing.assert_allclose(after['rgb_top'].origin, before['rgb_top'].origin)
        self.assertAlmostEqual(after['rgb_left'].origin[2], before['rgb_left'].origin[2])
        self.assertAlmostEqual(after['rgb_right'].origin[0], before['rgb_right'].origin[0])

    def test_lossless_roundtrip_append_only_and_allowlist(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, pixels, writer = write_fixture(Path(tmp))
            entry = run.frames('rgb_top')[0]
            self.assertEqual(entry['sim_t'], 1.000000001)
            np.testing.assert_array_equal(run.load_rgb('rgb_top', entry), pixels)
            self.assertTrue(run.frame_jpeg('rgb_top', entry).startswith(b'\xff\xd8'))
            self.assertNotIn('labels', run.manifest)
            before = (writer.dir / 'rgb_top' / entry['file']).read_bytes()
            with self.assertRaises(ValueError):
                writer.write_rgb_frame('rgb_top', pixels, entry)
            self.assertEqual((writer.dir / 'rgb_top' / entry['file']).read_bytes(), before)
            with self.assertRaises(ValueError):
                run.load_rgb('rgb_top', dict(file='../manifest.json'))

    def test_m1_without_rgb_remains_readable(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            writer.finish(dict(streams={}))
            run = Run(writer.dir)
            self.assertEqual(run.rgb_streams, [])
            source = ReplaySource(run, lambda _: None, rate=None, status_hz=10, rtf_window_s=2)
            self.assertEqual(source.items, [])

    def test_config_profiles_and_exposure_validation(self):
        cfg = load_config(environ={})
        self.assertEqual(cfg.sensors.rgb.profiles.live.resolution, (1224, 1024))      # 2x2 binning
        self.assertEqual(cfg.sensors.rgb.profiles.dataset.resolution, (2448, 2048))   # full sensor (user 2026-12-14)
        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'sensors': {'rgb': {'exposure_s': 1}}})
        with self.assertRaises(ConfigError):
            load_config(environ={}, overrides={'sensors': {'rgb': {'jpeg_quality': 101}}})

    def test_cadence_float64_and_missing_slots(self):
        schedule = FrameSchedule(1, 7.7, 30)
        samples = [schedule.select(i / 60) for i in range(480)]
        self.assertEqual([s for s in samples if s is not None], list(range(1, 202)))
        self.assertEqual(schedule.missing, 0)
        schedule = FrameSchedule(1, 1.1, 30)
        self.assertEqual(schedule.select(1.0), 1)
        self.assertIsNone(schedule.select(1.0))
        self.assertEqual(schedule.select(1.07), 3)
        self.assertEqual(schedule.missing, 1)

    def test_nanosecond_quantized_camera_cadence_has_no_false_loss(self):
        import math
        schedule = FrameSchedule(1, 7.7, 30)
        times = [math.floor(i / 30 * 1e9) / 1e9 for i in range(30, 231)]
        self.assertEqual([schedule.select(t) for t in times], list(range(1, 202)))
        self.assertEqual(schedule.missing, 0)

    def test_overhead_projection_and_browser_parity(self):
        cam = calibration()
        intr = cam['intrinsics']
        # 2448 x 2048 (not 16:9): square pixels, fx = width x focal / sensor width, principal point at the centre.
        self.assertAlmostEqual(intr['fx'], 2448 * 3.5 / (2448 * 2.74e-3), places=9)
        self.assertEqual((intr['width'], intr['height'], intr['cx'], intr['cy']), (2448, 2048, 1224.0, 1024.0))
        self.assertEqual(intr['fy'], intr['fx'])
        cases = [[0, 0, .266], [.1, 0, .266], [0, .1, .266]]
        expected = [project_point(point, cam) for point in cases]
        np.testing.assert_allclose(expected[0], [1224, 1024, .669])
        self.assertLess(expected[1][1], 1024)  # image up is world +X
        self.assertLess(expected[2][0], 1224)  # image right is world -Y
        script = "const p=require('./viewer/projection.js'); const a=JSON.parse(process.argv[1]); console.log(JSON.stringify(a.points.map(x=>p.projectPoint(x,a.cam))));"
        result = subprocess.run(['node', '-e', script, json.dumps(dict(cam=cam, points=cases))],
                                cwd=ROOT, capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        actual = json.loads(result.stdout)
        np.testing.assert_allclose([[p['u'], p['v'], p['depth']] for p in actual], expected)

    def test_replay_frame_identity_and_recorded_camera(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, _, _ = write_fixture(Path(tmp))
            frames, arrived = [], threading.Event()
            def receive(msg):
                if msg['type'] == 'frame':
                    frames.append(msg)
                    arrived.set()
            source = ReplaySource(run, receive, rate=None, status_hz=100, rtf_window_s=2)
            source.start()
            try:
                source.control('start', {}, 'test')
                self.assertTrue(arrived.wait(5))
                frame = frames[0]
                self.assertEqual(frame['entry']['camera'], run.manifest['calibration']['rgb_top'])
                self.assertEqual(frame['acq'], dict(generation=source.generation, epoch=1))
                self.assertEqual(frame['entry']['epoch'], 1)
                self.assertEqual(frame['entry']['sim_t'], run.frames('rgb_top')[0]['sim_t'])
            finally:
                source.close()

    def test_live_identity_relay_and_per_stream_cache(self):
        cfg = load_config(environ={})
        pub = LivePublisher('127.0.0.1', 0, 8, settings=cfg.runtime.live)
        self.addCleanup(pub.close)
        meta = dict(devices={'rgb_top': dict(kind='rgb', profile=dict(fps=30))},
                    streams={'rgb_top': dict(kind='rgb'), 'presentation': dict(kind='presentation')})
        pub.set_meta(meta, epoch=2, generation='new')
        src = LiveSource('127.0.0.1', pub.server.getsockname()[1], settings=cfg.runtime.live)
        self.addCleanup(src.sock.close)
        src.sock.settimeout(3)
        pub.publish_frame(dict(stream='rgb_top', generation='old', epoch=2, seq=1, sim_t=1, rendered_wall=1), b'old')
        pub.publish_frame(dict(stream='rgb_top', generation='new', epoch=2, seq=2, sim_t=1.1, rendered_wall=1), b'new')
        messages = src.iter_messages()
        old, new = next(messages), next(messages)
        state = GatewayState('live', [], viewer_cfg=cfg.viewer)
        state.on_meta(meta, dict(generation='new', epoch=2))
        self.assertEqual(state.on_frame(old), [])
        self.assertEqual(state.on_frame(new)[0][1]['jpeg_b64'], 'bmV3')
        self.assertIsNone(state.last_frame)
        self.assertIn('rgb_top', state.snapshot()['frames'])
        self.assertEqual(state.health()['devices']['rgb_top']['nominal_hz'], 30)
        client = BrowserClient(dict(frame=3))
        client.push('frame', dict(stream='rgb_top'))
        client.push('frame', dict(stream='presentation'))
        self.assertEqual(len(client.q), 2)



def rgb_instance(cfg: dict, cam_id: str) -> dict:
    return next(i for i in cfg['sensors']['instances'] if i['id'] == cam_id)


TOP_T = [[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, .935], [0, 0, 0, 1]]
NONZERO = dict(model='opencv_pinhole', k1=-0.21, k2=0.043, p1=0.0012, p2=-0.0008, k3=-0.0031)


class RgbResolutionConfig(unittest.TestCase):
    """Resolution and rate are config settings (per profile, per camera) within the sensor limits; intrinsics follow
    the lens focal length, sensor size and resolution."""

    def resolved(self, overrides=None, cam='rgb_top', profile='dataset'):
        from portal_core.camera import rgb_acquisition_parameters, rgb_device_record
        cfg = load_config(environ={}, overrides=overrides).as_dict()
        prm = rgb_acquisition_parameters(cfg['sensors'], rgb_instance(cfg, cam), profile)
        cal = instrument_camera_calibration(prm, cfg['sensors']['camera_defaults'], TOP_T, 'portal/' + cam)
        return prm, cal, rgb_device_record(prm, cal, 'ideal pinhole, no distortion')

    def test_profiles_default_full_and_binned_at_23_hz(self):
        from portal_core.camera import rgb_acquisition_parameters
        cfg = load_config(environ={}).as_dict()
        expected = dict(live=([1224, 1024], 23, 2.0), dataset=([2448, 2048], 23, 1.0))
        for inst in (i for i in cfg['sensors']['instances'] if i['type'] == 'rgb'):
            for profile, want in expected.items():
                prm = rgb_acquisition_parameters(cfg['sensors'], inst, profile)
                self.assertEqual((prm['resolution'], prm['fps'], prm['binning']), want, (inst['id'], profile))

    def test_config_only_switch_scales_recorded_resolution_intrinsics_and_projection(self):
        base_prm, base_cal, base_dev = self.resolved()
        half = {'sensors': {'rgb': {'profiles': {'dataset': {'resolution': [1224, 1024]}}}}}
        prm, cal, dev = self.resolved(half)
        self.assertEqual(dev['effective']['resolution'], [1224, 1024])
        self.assertEqual(base_dev['effective']['resolution'], [2448, 2048])
        self.assertEqual(dev['effective']['source']['resolution'], 'profiles.dataset')
        for k in ('fx', 'fy', 'cx', 'cy'):
            self.assertAlmostEqual(cal['intrinsics'][k], 0.5 * base_cal['intrinsics'][k], places=9)
        self.assertAlmostEqual(cal['intrinsics']['hfov_deg'], base_cal['intrinsics']['hfov_deg'], places=9)
        for point in ([0, 0, .266], [.3, -.4, .266], [-.2, .35, .1]):
            u0, v0, d0 = project_point(point, base_cal)
            u1, v1, d1 = project_point(point, cal)
            self.assertAlmostEqual(u1, 0.5 * u0, places=7)
            self.assertAlmostEqual(v1, 0.5 * v0, places=7)
            self.assertEqual(d1, d0)
        self.assertEqual(self.resolved(half, profile='live')[0]['resolution'], [1224, 1024])

    def test_per_camera_override_only_changes_that_camera(self):
        o = {'sensors': {'rgb': {'camera_overrides': {'rgb_left': {'live': {'resolution': [2448, 2048], 'fps': 15}}}}}}
        prm, _, dev = self.resolved(o, cam='rgb_left', profile='live')
        self.assertEqual((prm['resolution'], prm['fps']), ([2448, 2048], 15))
        self.assertEqual(dev['effective']['source'], dict(resolution='camera_overrides.rgb_left.live',
                                                          fps='camera_overrides.rgb_left.live'))
        self.assertEqual(self.resolved(o, cam='rgb_left')[0]['resolution'], [2448, 2048])        # dataset default
        self.assertEqual(self.resolved(o, cam='rgb_top', profile='live')[0]['resolution'], [1224, 1024])
        self.assertEqual(self.resolved(o, cam='rgb_right', profile='live')[0]['resolution'], [1224, 1024])

    def test_resolution_and_rate_validation_names_the_key(self):
        bad = {
            'odd': ({'profiles': {'live': {'resolution': [1225, 1025]}}}, 'sensors.rgb.profiles.live.resolution'),
            'aspect': ({'profiles': {'dataset': {'resolution': [1920, 1080]}}}, 'sensors.rgb.profiles.dataset.resolution'),
            'above sensor': ({'profiles': {'dataset': {'resolution': [4896, 4096]}}}, 'sensors.rgb.profiles.dataset.resolution'),
            'zero': ({'profiles': {'dataset': {'resolution': [0, 0]}}}, 'sensors.rgb.profiles.dataset.resolution'),
            'camera': ({'camera_overrides': {'rgb_top': {'live': {'resolution': [1224, 1022]}}}},
                       'sensors.rgb.camera_overrides.rgb_top.live.resolution'),
            'unknown camera': ({'camera_overrides': {'lidar_left': {'live': {'fps': 10}}}},
                               'sensors.rgb.camera_overrides.lidar_left'),
            'fps above sensor': ({'camera_overrides': {'rgb_right': {'dataset': {'fps': 30}}}},
                                 'sensors.rgb.camera_overrides.rgb_right.dataset.fps'),
            'profile fps': ({'profiles': {'live': {'fps': 24}}}, 'sensors.rgb.profiles.live.fps'),
            'sensor size': ({'sensor': {'size_mm': [7.2, 5.61]}}, 'sensors.rgb.sensor.size_mm.0'),
            'image circle': ({'side_mount': {'lens': {'min_image_circle_mm': 8.0}}},
                             'sensors.rgb.side_mount.lens.min_image_circle_mm'),
        }
        for name, (rgb, key) in bad.items():
            with self.subTest(name), self.assertRaises(ConfigError) as ctx:
                load_config(environ={}, overrides={'sensors': {'rgb': rgb}})
            self.assertIn(key, str(ctx.exception))
        ok = load_config(environ={}, overrides={'sensors': {'rgb': {'profiles': {'live': {'resolution': [612, 512]}}}}})
        self.assertEqual(ok.sensors.rgb.profiles.live.resolution, (612, 512))

    def test_fov_follows_focal_length_and_sensor_size(self):
        import math
        from portal_core.camera import rgb_fov_deg
        cfg = load_config(environ={}).as_dict()
        sw, sh = 2448 * 2.74e-3, 2048 * 2.74e-3
        for cam, focal in (('rgb_top', 3.5), ('rgb_left', 4.0), ('rgb_right', 4.0)):
            prm = sensor_parameters(cfg['sensors'], rgb_instance(cfg, cam))
            self.assertEqual(prm['focal_mm'], focal)
            self.assertAlmostEqual(prm['hfov_deg'], math.degrees(2 * math.atan(sw / (2 * focal))), places=9)
            self.assertAlmostEqual(prm['vfov_deg'], math.degrees(2 * math.atan(sh / (2 * focal))), places=9)
            cal = instrument_camera_calibration(prm, cfg['sensors']['camera_defaults'], TOP_T, 'portal/' + cam)
            self.assertAlmostEqual(cal['intrinsics']['hfov_deg'], prm['hfov_deg'], places=9)
        longer = load_config(environ={}, overrides={'sensors': {'rgb': {'lens': {'focal_length_mm': 6.0}}}}).as_dict()
        top = sensor_parameters(longer['sensors'], rgb_instance(longer, 'rgb_top'))
        self.assertAlmostEqual(top['hfov_deg'], rgb_fov_deg(longer['sensors']['rgb']['sensor'], 6.0)[0])
        self.assertLess(top['hfov_deg'], 60)

    def test_top_roof_coverage_and_blur_free_exposure(self):
        from portal_core.camera import blur_free_exposure_s, rgb_footprint_m
        cfg = load_config(environ={}).as_dict()
        rgb, portal = cfg['sensors']['rgb'], cfg['portal']
        distance = portal['portal']['beam_underside_z'] - rgb['body_length'] - portal['cart']['height']
        self.assertAlmostEqual(distance, 0.669, places=3)
        cover = rgb_footprint_m(distance, rgb['sensor'], rgb['lens']['focal_length_mm'], rgb['sensor']['resolution'])
        # Long side (2448 px) across the track.
        self.assertGreaterEqual(cover['width_m'], rgb['coverage_requirement']['across_y'])
        self.assertGreaterEqual(cover['height_m'], rgb['coverage_requirement']['along_x'])
        speed = cfg['capture']['pass']['speed_mps']
        full = blur_free_exposure_s(distance, rgb['sensor'], 3.5, [2448, 2048], speed)
        binned = blur_free_exposure_s(distance, rgb['sensor'], 3.5, [1224, 1024], speed)
        self.assertAlmostEqual(full, distance * 2.74e-6 / 3.5e-3 / speed, places=12)
        self.assertAlmostEqual(binned, 2 * full, places=12)
        self.assertLessEqual(rgb['exposure_s'], full)            # default 0 (ideal) is blur-free


class LensDistortionModel(unittest.TestCase):
    """Decision C: one OpenCV pinhole model in portal_core and the viewer; zero reproduces the pinhole exactly."""

    def cam(self, distortion):
        cfg = load_config(environ={}).as_dict()['sensors']
        prm = dict(top_parameters(cfg))
        if distortion == 'absent':
            prm.pop('distortion')
        else:
            prm['distortion'] = distortion
        return instrument_camera_calibration(prm, cfg['camera_defaults'], TOP_T, 'portal/rgb_top')

    def points(self):
        rng = np.random.default_rng(20261214)
        xy = rng.uniform([-.45, -.5], [.45, .5], size=(200, 2))
        return [[x, y, z] for (x, y), z in zip(xy, rng.uniform(0, .3, size=200))]

    def test_config_default_is_zero_and_reproduces_pinhole_bit_for_bit(self):
        cfg = load_config(environ={}).as_dict()['sensors']['rgb']
        for d in (cfg['distortion'], cfg['side_mount']['distortion']):
            self.assertEqual(d['model'], 'opencv_pinhole')
            self.assertTrue(all(d[k] == 0.0 for k in ('k1', 'k2', 'p1', 'p2', 'k3')))
        zero, absent = self.cam(cfg['distortion']), self.cam('absent')
        for p in self.points():
            self.assertEqual(project_point(p, zero), project_point(p, absent))   # exact equality, not approx

    def test_nonzero_round_trip_python_and_browser_parity(self):
        from portal_core.camera import distort_normalized, pixel_ray, undistort_normalized
        cam = self.cam(NONZERO)
        ideal = self.cam('absent')
        pts = self.points()
        moved = 0
        for p in pts:
            u, v, depth = project_point(p, cam)
            ray = pixel_ray(u, v, cam)
            want = np.asarray(p, float) - np.asarray(cam['pose']['eye'], float)
            np.testing.assert_allclose(ray, want / np.linalg.norm(want), atol=1e-10)
            moved += abs(u - project_point(p, ideal)[0]) > 1.0
        self.assertGreater(moved, 100)          # the coefficients really distort
        for x, y in ((.4, -.3), (-.6, .2), (0.0, 0.0)):
            xd, yd = distort_normalized(x, y, NONZERO)
            np.testing.assert_allclose(undistort_normalized(xd, yd, NONZERO), (x, y), atol=1e-12)
        script = ("const p=require('./viewer/projection.js'); const a=JSON.parse(process.argv[1]); "
                  "console.log(JSON.stringify(a.points.map(x=>p.projectPoint(x,a.cam))));")
        result = subprocess.run(['node', '-e', script, json.dumps(dict(cam=cam, points=pts))],
                                cwd=ROOT, capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        js = [[q['u'], q['v'], q['depth']] for q in json.loads(result.stdout)]
        np.testing.assert_allclose(js, [project_point(p, cam) for p in pts], rtol=0, atol=1e-9)


class OffLoopEncoding(unittest.TestCase):
    """Decision F: asynchronous PNG keeps recorded pixels, order and index; live JPEG drops only display frames."""

    def frames(self, n=12):
        rng = np.random.default_rng(7)
        return [rng.integers(0, 256, size=(18, 32, 3), dtype=np.uint8) for _ in range(n)]

    def test_async_png_identical_to_sync_and_never_drops(self):
        from portal_core.image_stream import PngSink
        frames = self.frames()
        with tempfile.TemporaryDirectory() as tmp:
            runs = {}
            for threads, level in ((0, 6), (3, 6), (3, 1), (2, 0)):
                writer = RunWriter(Path(tmp) / f'{threads}_{level}')
                sink = PngSink(threads, max_pending=2)
                for k, px in enumerate(frames):
                    sink.submit(writer, 'rgb_top', px, dict(seq=k + 1, sim_t=1 + k / 30), level)
                sink.drain()
                sink.close()
                writer.finish(dict(streams={'rgb_top': dict(kind='rgb', directory='rgb_top')}))
                run = Run(writer.dir)
                runs[(threads, level)] = run
                self.assertEqual([e['seq'] for e in run.frames('rgb_top')], list(range(1, len(frames) + 1)))
                for e, px in zip(run.frames('rgb_top'), frames):
                    np.testing.assert_array_equal(run.load_rgb('rgb_top', e), px)
            sync, threaded = runs[(0, 6)], runs[(3, 6)]
            for a, b in zip(sync.frames('rgb_top'), threaded.frames('rgb_top')):
                self.assertEqual((sync.dir / 'rgb_top' / a['file']).read_bytes(),
                                 (threaded.dir / 'rgb_top' / b['file']).read_bytes())

    def test_rgba_buffer_stores_the_same_rgb_pixels_and_jpeg(self):
        from portal_core.image_stream import PngSink, encode_jpeg
        frames = self.frames(4)
        rgba = [np.dstack([f, np.full(f.shape[:2], 17 * k, np.uint8)]) for k, f in enumerate(frames)]
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            sink = PngSink(2, max_pending=3)
            for k, px in enumerate(rgba):
                sink.submit(writer, 'rgb_top', px, dict(seq=k + 1, sim_t=2 + k / 30), 6)
            sink.drain()
            sink.close()
            writer.finish(dict(streams={'rgb_top': dict(kind='rgb', directory='rgb_top')}))
            run = Run(writer.dir)
            for e, px in zip(run.frames('rgb_top'), frames):
                self.assertEqual((e['width'], e['height']), (32, 18))
                np.testing.assert_array_equal(run.load_rgb('rgb_top', e), px)
        self.assertEqual(encode_jpeg(rgba[1], 80), encode_jpeg(frames[1], 80))

    def test_png_failures_are_reported_not_swallowed(self):
        from portal_core.image_stream import PngSink
        for threads in (0, 2):
            with self.subTest(threads=threads), tempfile.TemporaryDirectory() as tmp:
                writer = RunWriter(Path(tmp))
                (writer.dir / 'rgb_top').mkdir()
                px = self.frames(2)
                name = f'{1.0:020.9f}.png'
                (writer.dir / 'rgb_top' / name).write_bytes(b'existing')
                sink = PngSink(threads, max_pending=1)
                sink.submit(writer, 'rgb_top', px[0], dict(seq=1, sim_t=1.0), 6)
                sink.submit(writer, 'rgb_top', px[1], dict(seq=2, sim_t=1.1), 6)
                failures = sink.close()                       # close drains: no worker error is lost
                self.assertEqual([(s, n, type(e)) for s, n, e in failures], [('rgb_top', name, FileExistsError)])
                self.assertEqual(sink.written, 1)
                self.assertEqual((writer.dir / 'rgb_top' / name).read_bytes(), b'existing')
                self.assertEqual(sink.close(), failures)      # idempotent

    def test_unclaimed_png_failures_are_logged_once(self):
        """Review M2-R2 N2: a pass stopped by before_close and never finished still reports its PNG failures."""
        from portal_core.image_stream import PngSink
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            (writer.dir / 'rgb_top').mkdir()
            (writer.dir / 'rgb_top' / f'{1.0:020.9f}.png').write_bytes(b'existing')
            sink = PngSink(2, max_pending=2)
            sink.submit(writer, 'rgb_top', self.frames(1)[0], dict(seq=1, sim_t=1.0), 6)
            sink.close()                                   # stop(): drained, not yet reported
            with self.assertLogs('portal_core.image_stream', 'ERROR') as logs:
                self.assertEqual(sink.log_unclaimed(), 1)
            self.assertIn('FileExistsError', logs.output[0])
            self.assertEqual(sink.log_unclaimed(), 0)          # once
            claimed = PngSink(0, max_pending=1)
            claimed.failures.append(('rgb_top', 'x.png', OSError('disk full')))
            self.assertEqual(len(claimed.take_failures()), 1)  # finish() reported them
            self.assertEqual(claimed.log_unclaimed(), 0)

    def test_incomplete_marker(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            try:
                raise RuntimeError('render product lost')
            except RuntimeError:
                marker = writer.mark_incomplete('RuntimeError: render product lost', end_reason='error', epoch=3)
            data = json.loads(marker.read_text(encoding='utf-8'))
            self.assertEqual(marker.name, 'INCOMPLETE.json')
            self.assertEqual((data['pass_id'], data['end_reason'], data['epoch'], data['manifest_written']),
                             (writer.pass_id, 'error', 3, False))
            self.assertIn('render product lost', data['traceback'])

    def test_live_jpeg_drops_oldest_and_counts(self):
        from portal_core.image_stream import JpegPublisher

        class Gate:
            def __init__(self):
                self.go, self.sent = threading.Event(), []

            def publish_frame(self, entry, jpeg):
                self.go.wait(5)
                self.sent.append(entry['seq'])

        gate = Gate()
        pub = JpegPublisher(gate, 80, capacity=2)
        px = self.frames(1)[0]
        pub.submit(px, dict(seq=1))
        import time
        deadline = time.monotonic() + 5
        while pub.q and time.monotonic() < deadline:     # worker has taken seq 1 and blocks in publish
            time.sleep(0.01)
        for seq in range(2, 6):
            pub.submit(px, dict(seq=seq))
        gate.go.set()
        pub.close(5)
        self.assertEqual(gate.sent, [1, 4, 5])
        self.assertEqual(pub.counters(), dict(published=3, dropped=2, errors=0, pending_at_close=0, last_error=None))
        pub.submit(px, dict(seq=6))                      # after close: counted, never published
        self.assertEqual((pub.dropped, gate.sent[-1]), (3, 5))

    def test_live_jpeg_errors_counted_and_logged_pending_reported(self):
        from portal_core.image_stream import JpegPublisher

        class Failing:
            def publish_frame(self, entry, jpeg):
                raise ConnectionError('subscriber gone')

        px = self.frames(1)[0]
        for capacity in (0, 3):
            pub = JpegPublisher(Failing(), 80, capacity=capacity)
            with self.assertLogs('portal_core.image_stream', 'ERROR') as logs:
                for seq in (1, 2):
                    pub.submit(px, dict(seq=seq))
                pub.close(5)
            self.assertEqual((pub.errors, pub.published), (2, 0))
            self.assertIn('ConnectionError', pub.last_error)
            self.assertEqual(len(logs.records), 1)       # first failure logged with traceback, the rest counted

        class Stuck:
            def __init__(self):
                self.release = threading.Event()

            def publish_frame(self, entry, jpeg):
                self.release.wait(10)

        stuck = Stuck()
        pub = JpegPublisher(stuck, 80, capacity=4)
        for seq in range(1, 4):
            pub.submit(px, dict(seq=seq))
        with self.assertLogs('portal_core.image_stream', 'WARNING'):
            pub.close(0.2)
        self.assertEqual(pub.pending_at_close, 3)        # one in flight + two queued
        stuck.release.set()

    def test_delivery_gate_accounts_every_payload_and_keeps_one_per_slot(self):
        from portal_core.image_stream import DeliveryGate
        sched = FrameSchedule(1.0, 2.0, 30)
        gate = DeliveryGate(sched, (18, 32), max_bad=3)
        px = self.frames(1)[0]
        to_t = lambda r: r[0] / r[1]  # noqa: E731
        kept = []
        # 60 Hz renders from 0.9 s to 2.05 s, each delivered once, some twice (repeated payload), one without time
        for k in range(54, 124):
            ref = (k * 1_000_000_000 // 60, 1_000_000_000)
            for _ in range(2 if k % 7 == 0 else 1):
                r = gate.accept(ref, px, to_t)
                if r:
                    kept.append(r[0])
        self.assertIsNone(gate.accept(None, px, to_t))
        c = gate.counters
        self.assertEqual(kept, list(range(1, 31)))
        self.assertEqual(sched.missing, 0)
        self.assertEqual(c['delivered'], c['kept'] + sum(c[r] for r in DeliveryGate.REASONS))
        self.assertEqual((c['kept'], c['same_slot'], c['no_reference_time']), (30, 30, 1))
        self.assertEqual(c['repeated_reference_time'], sum(1 for k in range(54, 124) if k % 7 == 0))
        self.assertGreater(c['outside_window'], 0)

    def test_delivery_gate_mismatched_buffers(self):
        from portal_core.image_stream import DeliveryGate
        gate = DeliveryGate(FrameSchedule(0.0, 10.0, 30), (18, 32), max_bad=3)
        to_t = lambda r: r[0] / r[1]  # noqa: E731
        good, wrong = self.frames(1)[0], np.zeros((20, 32, 3), np.uint8)
        self.assertIsNone(gate.accept((0, 30), np.zeros((0,), np.uint8), to_t))      # empty: counted, slot stays open
        self.assertEqual(gate.accept((1, 30), good, to_t), (2, 1 / 30))
        self.assertIsNone(gate.accept((2, 30), wrong, to_t))
        self.assertEqual(gate.accept((3, 30), good, to_t)[0], 4)                    # a good frame resets the run
        self.assertIsNone(gate.accept((4, 30), wrong, to_t))
        self.assertIsNone(gate.accept((5, 30), wrong, to_t))
        with self.assertRaisesRegex(RuntimeError, 'resolution mismatch'):
            gate.accept((6, 30), wrong, to_t)
        self.assertEqual((gate.counters['empty_buffer'], gate.counters['shape_mismatch'], gate.anomalies), (1, 4, 5))

    def test_23_hz_on_60_hz_timeline_counts_only_renderable_slots(self):
        """Basler 23 Hz: the last slot of [1.0, 7.7) starts at 7.6957 s and holds no 60 Hz render instant."""
        import math
        s = FrameSchedule(1.0, 7.7, 23, step=1 / 60)
        self.assertEqual((s.expected_nominal, s.expected), (155, 154))
        renders = [math.floor((60 + k) / 60 * 1e9) / 1e9 for k in range(0, 402)]     # 1.0 .. 7.6833, ns-quantized
        kept = [q for q in (s.select(t) for t in renders) if q is not None]
        self.assertEqual(kept, list(range(1, 155)))
        self.assertEqual(s.missing, 0)
        self.assertEqual(FrameSchedule(1.0, 7.7, 30, step=1 / 60).expected, 201)     # divisor rate: unchanged
        with self.assertRaises(ValueError):
            FrameSchedule(0, 1, 23, step=0)

    def test_render_tick_keeps_exactly_the_same_frames_with_fewer_renders(self):
        """Per-camera render tick: rendering only on due updates keeps the same frame instants (ns-quantized times)."""
        import math
        from portal_core.image_stream import RenderTick
        dt, start, end = 1 / 60, 1.0, 7.7
        updates = [math.floor((k + 1) / 60 * 1e9) / 1e9 for k in range(0, 470)]       # render time of update k
        for fps in (23, 30, 10):
            every = FrameSchedule(start, end, fps, step=dt)
            kept_every = [t for t in updates if every.select(t) is not None]
            tick = RenderTick(start, end, fps, dt, prewarm_updates=2)
            ticked = FrameSchedule(start, end, fps, step=dt)
            rendered = [t for t in updates if tick.due(t)]
            kept_tick = [t for t in rendered if ticked.select(t) is not None]
            with self.subTest(fps=fps):
                self.assertEqual(kept_tick, kept_every)
                self.assertEqual(ticked.missing, 0)
                in_window = [t for t in rendered if t >= start - 1e-9]
                self.assertEqual(len(in_window), every.expected)                  # one render per kept frame
                self.assertEqual(len(rendered) - len(in_window), 2)               # prewarm
                self.assertLessEqual(len(rendered), 0.55 * len([t for t in updates if start - 3 * dt <= t < end]))
        tick = RenderTick(start, end, 23, dt, prewarm_updates=0)
        self.assertFalse(tick.due(start - dt))
        self.assertTrue(tick.due(start))
        self.assertFalse(tick.due(end))
        self.assertFalse(tick.due(float('nan')))
        with self.assertRaises(ValueError):
            RenderTick(start, end, 23, 0.0, 2)

    def test_schedule_peek_does_not_consume(self):
        s = FrameSchedule(0, 1, 30)
        self.assertEqual(s.peek(0.0), 1)
        self.assertEqual(s.peek(0.0), 1)
        self.assertEqual(s.received, 0)
        s.commit(1)
        self.assertIsNone(s.peek(0.01))
        self.assertEqual(s.peek(1 / 30), 2)
        with self.assertRaises(ValueError):
            s.commit(1)


if __name__ == '__main__':
    unittest.main()
