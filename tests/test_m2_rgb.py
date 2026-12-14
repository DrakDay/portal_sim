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


def calibration():
    cfg = load_config(environ={}).as_dict()['sensors']
    # Measured overhead body x=-world Z, body y=world Y, body z=world X.
    T = [[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, .935], [0, 0, 0, 1]]
    return instrument_camera_calibration(cfg['rgb'], cfg['camera_defaults'], T, 'portal/rgb_top')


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
                # Existing modeled overall length exceeds the nominal specification; cover it at X=0.
                side_y = data['portal']['cart']['width_y'] / 2 * (1 if p.side == 'left' else -1)
                for x in (-.7691 / 2, .7691 / 2):
                    for z in (0, data['portal']['cart']['height']):
                        u, v, depth = project_point([x, side_y, z], cam)
                        self.assertGreater(depth, 0)
                        self.assertTrue(0 <= u <= prm['resolution'][0], (p.id, u))
                        self.assertTrue(0 <= v <= prm['resolution'][1], (p.id, v))
                script = "const L=require('./viewer/fusion_logic.js');const a=JSON.parse(process.argv[1]);console.log(JSON.stringify(L.resolveBaseMode(a)));"
                result = subprocess.run(['node', '-e', script, json.dumps(dict(currentBase=p.id, rgbIds=rgb_ids,
                                         source='live', userChoseBase=True))], cwd=ROOT, capture_output=True,
                                        text=True, timeout=10)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(json.loads(result.stdout)['base'], p.id)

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
        self.assertEqual(cfg.sensors.rgb.profiles.live.resolution, (1920, 1080))
        self.assertEqual(cfg.sensors.rgb.profiles.dataset.resolution, (3840, 2160))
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
        self.assertAlmostEqual(cam['intrinsics']['fx'], 1920)
        cases = [[0, 0, .266], [.1, 0, .266], [0, .1, .266]]
        expected = [project_point(point, cam) for point in cases]
        np.testing.assert_allclose(expected[0], [1920, 1080, .669])
        self.assertLess(expected[1][1], 1080)  # image up is world +X
        self.assertLess(expected[2][0], 1920)  # image right is world -Y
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


if __name__ == '__main__':
    unittest.main()
