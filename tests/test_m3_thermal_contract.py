"""M3 T0: thermal config validation and the recorded/live/fusion contract (portal_core.sensors.thermal). No Isaac, no truth."""
import ast
import math
import re
import unittest
from dataclasses import asdict
from pathlib import Path

import numpy as np

from portal_core.calibration.pinhole import instrument_camera_calibration, project_point
from portal_core.config import ConfigError, load_config
from portal_core.sensors import thermal as th

ROOT = Path(__file__).resolve().parents[1]
SIDE_T = [[0, 1, 0, 0], [-1, 0, 0, .713], [0, 0, 1, .173], [0, 0, 0, 1]]   # body +X -> world -Y (left camera)


def thermal_params(cfg=None):
    cfg = cfg or load_config(environ={}).as_dict()
    inst = next(i for i in cfg['sensors']['instances'] if i['id'] == 'thermal_left')
    return th.thermal_camera_parameters(cfg['sensors'], inst), cfg


class ThermalConfig(unittest.TestCase):
    def test_defaults_and_placeholders(self):
        cfg = load_config(environ={})
        t = cfg.sensors.thermal
        self.assertEqual((t.resolution, t.fov_deg, t.fps, t.render_mode), ((640, 480), (95.0, 74.0), 30.0, 'rtx_multitick'))
        self.assertEqual((t.recording.format, t.recording.kelvin_per_lsb), ('png16_kelvin', 0.01))
        self.assertEqual((t.preview.rate_hz, t.preview.palette, t.synthesis.bolometer_tau_s), (15.0, 'iron', 0.0))
        self.assertEqual(cfg.temperatures.ambient_c, 20.0)
        self.assertEqual(cfg.capture.pass_.defects, ())
        self.assertEqual(cfg.temperatures.batch.passes, 10)
        # D2: every temperature / emissivity / overheat value is marked as a placeholder pending the user
        for line in Path(cfg.files['temperatures']).read_text(encoding='utf-8').splitlines():
            if re.search(r'(normal_c|emissivity|delta_c|ambient_c):\s*[-\[\d]', line) or 'normal_c' in line:
                self.assertIn('[PLACEHOLDER, to be confirmed by user]', line, line)

    def test_spec_fov_through_distortion(self):
        prm, cfg = thermal_params()
        cal = instrument_camera_calibration(prm, cfg['sensors']['camera_defaults'], SIDE_T, 'portal/thermal_left')
        intr = cal['intrinsics']
        self.assertAlmostEqual(intr['fx'], 341.515, places=2)
        self.assertAlmostEqual(prm['vfov_deg'], 74.0, places=3)
        eye = np.array([0.0, .713, .173])
        d = 0.5                                          # point at the horizontal / vertical spec half-angles
        right_edge = eye + d * np.array([0.0, -1.0, 0.0]) + d * math.tan(math.radians(47.5)) * np.array([-1.0, 0, 0])
        top_edge = eye + d * np.array([0.0, -1.0, 0.0]) + d * math.tan(math.radians(37.0)) * np.array([0, 0, 1.0])
        u, v, _ = project_point(right_edge, cal)
        self.assertAlmostEqual(u, 640.0, places=6)
        self.assertAlmostEqual(v, 240.0, places=6)
        u, v, _ = project_point(top_edge, cal)
        self.assertAlmostEqual(u, 320.0, places=6)
        self.assertAlmostEqual(v, 0.0, places=3)                     # k1 stored to 6 decimals

    def test_validation_names_the_key(self):
        bad = {
            'distortion vs fov': ({'sensors': {'thermal': {'distortion': {'k1': 0.0}}}}, 'sensors.thermal.distortion'),
            'grid': ({'sensors': {'thermal': {'preview': {'grid': [150, 120]}}}}, 'sensors.thermal.preview.grid'),
            'preview rate': ({'sensors': {'thermal': {'preview': {'rate_hz': 40}}}}, 'sensors.thermal.preview.rate_hz'),
            'range': ({'sensors': {'thermal': {'preview': {'range_c': [80.0, 15.0]}}}}, 'sensors.thermal.preview.range_c'),
            'render mode': ({'sensors': {'thermal': {'render_mode': 'sometimes'}}}, 'sensors.thermal.render_mode'),
            'emissivity': ({'temperatures': {'background': {'emissivity': 1.5}}}, 'temperatures.background.emissivity'),
            'catch-all': ({'temperatures': {'cart_parts': [{'name': 'bearing', 'match': ['bearing_*'], 'normal_c': 35.0,
                                                            'emissivity': 0.9}]}}, 'temperatures.cart_parts.0.match'),
            'scene path': ({'temperatures': {'static_parts': [{'name': 'x', 'scene_path': 'nope', 'normal_c': 20.0,
                                                               'emissivity': 0.9}]}}, 'temperatures.static_parts.0.scene_path'),
            'defect type': ({'capture': {'pass': {'defects': [{'type': 'hot_axle', 'axle': 1, 'side': 'left', 'delta_c': 30.0}]}}},
                            'capture.pass.defects.0.type'),
            'defect delta': ({'capture': {'pass': {'defects': [{'type': 'hot_bearing', 'axle': 1, 'side': 'left', 'delta_c': 90.0}]}}},
                             'capture.pass.defects.0.delta_c'),
            'defect axle': ({'capture': {'pass': {'defects': [{'type': 'hot_wheel', 'axle': 3, 'side': 'right', 'delta_c': 20.0}]}}},
                            'capture.pass.defects.0.axle'),
            'batch axle': ({'temperatures': {'batch': {'axles': [1, 5]}}}, 'temperatures.batch.axles.1'),
            'part names': ({'fusion': {'thermal': {'nominal_parts': [{'name': 'a', 'xyz_m': [0, 0, 0], 'radius_m': 0.1},
                                                                     {'name': 'a', 'xyz_m': [1, 0, 0], 'radius_m': 0.1}]}}},
                           'fusion.thermal.nominal_parts'),
        }
        for name, (o, key) in bad.items():
            with self.subTest(name), self.assertRaises(ConfigError) as ctx:
                load_config(environ={}, overrides=o)
            self.assertIn(key, str(ctx.exception))
        ok = load_config(environ={}, overrides={'capture': {'pass': {'defects': [
            {'type': 'hot_bearing', 'axle': 2, 'side': 'right', 'delta_c': 40.0}]}}})
        self.assertEqual(asdict(ok.capture.pass_.defects[0]), dict(type='hot_bearing', axle=2, side='right', delta_c=40.0))


class ThermalContract(unittest.TestCase):
    def test_radiometric_png16_round_trip(self):
        t = np.array([[-40.0, 0.0, 20.004, 20.006], [35.5, 80.0, 200.0, np.nan]])
        raw = th.celsius_to_raw(t, 0.01)
        self.assertEqual(raw.dtype, np.uint16)
        back = th.raw_to_celsius(th.decode_png16(th.encode_png16(raw)), 0.01)
        np.testing.assert_allclose(back[np.isfinite(t)], t[np.isfinite(t)], atol=0.005 + 1e-9)
        self.assertEqual(raw[1, 3], 0)                                   # NaN -> 0 (no data)
        self.assertEqual(th.celsius_to_raw(1000.0, 0.01), 65535)         # saturates
        with self.assertRaises(ValueError):
            th.encode_png16(raw.astype(np.int32))

    def test_radiometric_grid(self):
        t = np.add.outer(np.arange(480.0), np.arange(640.0)) / 100.0
        grid = th.radiometric_grid(t, (160, 120))
        a = th.decode_grid(grid)
        self.assertEqual(a.shape, (120, 160))
        self.assertAlmostEqual(float(a[0, 0]), t[:4, :4].mean(), places=2)
        with self.assertRaises(ValueError):
            th.radiometric_grid(t, (150, 120))
        with self.assertRaises(ValueError):
            th.decode_grid(dict(grid, unit='K'))

    def entry(self, **kw):
        e = dict(generation='g', epoch=1, pass_id='pass_0001', stream='thermal_left', instrument=True, kind='thermal',
                 seq=3, sim_t=1.0666666, raw_sim_t=1.0666666, reference_time=dict(referenceTimeNumerator=16, referenceTimeDenominator=15),
                 width=640, height=480, encoding='png16_kelvin', kelvin_per_lsb=0.01)
        e.update(kw)
        return e

    def test_frame_entries(self):
        th.validate_frame_entry(self.entry())
        live = self.entry(camera={}, palette='iron', range_c=[15.0, 80.0], rendered_wall=0.0,
                          radiometric=th.radiometric_grid(np.full((480, 640), 25.0), (160, 120)))
        th.validate_frame_entry(live, live=True)
        for bad in (self.entry(kind='rgb'), self.entry(encoding='png8'), {k: v for k, v in self.entry().items() if k != 'seq'}):
            with self.assertRaises(ValueError):
                th.validate_frame_entry(bad)
        with self.assertRaises(ValueError):
            th.validate_frame_entry(dict(live, palette=''), live=True)   # names: sensors.thermal.palettes (config)

    def hotspot(self, **kw):
        h = dict(id=0, side='left', centroid_cart_m=[0.1, 0.46, 0.11], bbox_cart_m=dict(min=[0, 0, 0], max=[1, 1, 1]),
                 centroid_rel_m=[-0.26, 0.46, 0.11], n_voxels=12, t_peak_c=75.0, t_stat_c=70.0, t_reference_c=28.0,
                 delta_c=42.0, part='bearing_1_left', part_distance_m=0.0,
                 evidence=dict(streams=['thermal_left', 'lidar_left'], frame_seqs=[10, 11], t_first=3.1, t_last=3.4),
                 state='candidate')
        h.update(kw)
        return h

    def test_thermal_layer_round_trip(self):
        n = 50
        temp = np.linspace(20, 80, n).astype(np.float32)
        temp[::7] = np.nan
        layer = th.encode_thermal_layer(temp, temp + 1, np.isfinite(temp), np.arange(n), range_c=(15, 80),
                                        hotspots=[self.hotspot()], streams=['thermal_left'])
        th.validate_thermal_layer(layer, n)
        arrays = th.decode_thermal_layer(layer)
        np.testing.assert_array_equal(arrays['temperature'], temp)
        np.testing.assert_array_equal(arrays['observed'], np.isfinite(temp))
        with self.assertRaises(ValueError):
            th.validate_thermal_layer(layer, n + 1)
        for bad in (self.hotspot(side='top'), self.hotspot(part=None), self.hotspot(state='alert'), self.hotspot(n_voxels=0)):
            with self.assertRaises(ValueError):
                th.validate_hotspot(bad)
        th.validate_hotspot(self.hotspot(part=None, part_distance_m=None))

    def test_part_association(self):
        parts = [dict(p) for p in load_config(environ={}).as_dict()['fusion']['thermal']['nominal_parts']]
        self.assertEqual(th.associate_part([-0.266, 0.47, 0.12], parts, 0.08)[0], 'bearing_1_left')
        self.assertEqual(th.associate_part([0.30, -0.40, 0.05], parts, 0.08)[0], 'wheel_2_right')
        self.assertEqual(th.associate_part([0.0, 0.0, 0.26], parts, 0.08), (None, None))


class ThermalSynthesisParts(unittest.TestCase):
    def setUp(self):
        cfg = load_config(environ={}).as_dict()
        self.t, self.paths = cfg['temperatures'], cfg['scene']['paths']

    def test_parts_faults_and_apparent_temperature(self):
        from synth.thermal_parts import apparent_temperature_c, check_defect, reflected_temperature_c, resolve
        self.assertEqual(reflected_temperature_c(self.t), 20.0)
        cart = self.paths['cart_component']
        hot = [dict(type='hot_bearing', axle=1, side='left', delta_c=40.0)]
        self.assertEqual(resolve(f'{cart}/bearing_1_left_washer', self.t, self.paths, hot).temperature_c, 75.0)
        self.assertEqual(resolve(f'{cart}/bearing_1_left', self.t, self.paths, hot).fault, 'hot_bearing')
        self.assertEqual(resolve(f'{cart}/bearing_2_left', self.t, self.paths, hot).temperature_c, 35.0)
        wheel = resolve(f'{cart}/wheel_2_right/profile/tread', self.t, self.paths,
                        [dict(type='hot_wheel', axle=2, side='right', delta_c=20.0)])
        self.assertEqual((wheel.part, wheel.temperature_c), ('wheel', 48.0))
        self.assertEqual(resolve(f'{cart}/side_frame_left_top_bar', self.t, self.paths).part, 'body')
        self.assertEqual(resolve(self.paths['rails'] + '/rail_left', self.t, self.paths).part, 'rails')
        self.assertEqual(resolve('', self.t, self.paths).part, 'background')
        np.testing.assert_allclose(apparent_temperature_c([50.0], [1.0], 20.0), [50.0])
        a = float(apparent_temperature_c(50.0, 0.3, 20.0))
        self.assertTrue(20.0 < a < 50.0)
        with self.assertRaises(ValueError):
            check_defect(self.t, dict(type='hot_bearing', axle=1, side='left', delta_c=5.0), 2)


class ThermalBoundaries(unittest.TestCase):
    def test_fusion_and_gateway_never_read_generation_temperatures(self):
        offenders = []
        for d in ('fusion', 'gateway'):
            for p in sorted((ROOT / d).rglob('*.py')):
                tree = ast.parse(p.read_text(encoding='utf-8-sig'))
                for node in ast.walk(tree):
                    if isinstance(node, ast.Attribute) and node.attr == 'temperatures':
                        offenders.append(f'{p.relative_to(ROOT)}:{node.lineno} .temperatures')
                    if isinstance(node, ast.Constant) and node.value in ('temperatures', 'temperatures.yaml'):
                        offenders.append(f'{p.relative_to(ROOT)}:{node.lineno} {node.value!r}')
                    if isinstance(node, (ast.Import, ast.ImportFrom)):
                        mods = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module or '']
                        offenders += [f'{p.relative_to(ROOT)}:{node.lineno} import {m}' for m in mods if m.split('.')[0] == 'synth']
        self.assertEqual(offenders, [])

    def test_contract_module_is_pure(self):
        source = (ROOT / 'portal_core' / 'sensors' / 'thermal.py').read_text(encoding='utf-8')
        tree = ast.parse(source)
        mods = {a.name.split('.')[0] for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
        mods |= {(n.module or '').split('.')[0] for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
        self.assertFalse(mods & {'isaacsim', 'omni', 'pxr', 'carb', 'synth', 'evaluation'}, mods)
        self.assertNotIn('truth', source.replace('no truth', ''))


if __name__ == '__main__':
    unittest.main()


class ThermalRecording(unittest.TestCase):
    """T2 writer / reader: recorded radiometric frames and generation truth (no Isaac)."""

    def entry(self, seq, sim_t):
        return dict(generation='g', epoch=1, pass_id='x', stream='thermal_left', instrument=True, kind='thermal', seq=seq,
                    sim_t=sim_t, raw_sim_t=sim_t, reference_time=dict(referenceTimeNumerator=0, referenceTimeDenominator=1),
                    encoding='png16_kelvin', kelvin_per_lsb=0.01)

    def test_frames_round_trip_and_truth_isolation(self):
        import json
        import tempfile
        from concurrent.futures import ThreadPoolExecutor
        from portal_core import Run, RunWriter
        rng = np.random.default_rng(3)
        temps = [rng.uniform(15, 90, (48, 64)) for _ in range(3)]
        temps[1][0, 0] = np.nan                                         # no data -> raw 0 -> NaN when read
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            with ThreadPoolExecutor(2) as pool:
                futures = [writer.write_thermal_frame('thermal_left', th.celsius_to_raw(t, 0.01), self.entry(k + 1, 1 + k / 30),
                                                      executor=pool) for k, t in enumerate(temps)]
                futures += [writer.write_thermal_mask('thermal_left', 1 + k / 30, np.full((48, 64), k, np.uint16), executor=pool)
                            for k in range(3)]
                for f in futures:
                    f.result()
            writer.write_thermal_instances('thermal_left', {'0': '', '1': '/World/Cart/test/bearing_1_left'})
            writer.write_thermal_events(dict(defects=[], parts={}))
            with self.assertRaises(ValueError):                         # times must increase
                writer.write_thermal_frame('thermal_left', th.celsius_to_raw(temps[0], 0.01), self.entry(9, 1.0))
            with self.assertRaises(ValueError):                         # contract: kind / encoding
                writer.write_thermal_frame('thermal_left', th.celsius_to_raw(temps[0], 0.01), dict(self.entry(9, 2.0), kind='rgb'))
            writer.finish(dict(streams={'thermal_left': dict(kind='thermal', instrument=True, directory='thermal_left',
                                                             encoding='png16_kelvin', unit='K', kelvin_per_lsb=0.01)}))
            run = Run(writer.dir)
            self.assertEqual(run.thermal_streams, ['thermal_left'])
            frames = run.frames('thermal_left')
            self.assertEqual([f['seq'] for f in frames], [1, 2, 3])
            for f, t in zip(frames, temps):
                back = run.load_thermal_c('thermal_left', f)
                ok = np.isfinite(t)
                np.testing.assert_allclose(back[ok], t[ok], atol=0.005 + 1e-9)
                self.assertTrue(np.isnan(back[~ok]).all())
            truth = writer.dir / 'truth' / 'thermal_left'
            self.assertEqual(len(list(truth.glob('*.png'))), 3)
            self.assertEqual(json.loads((truth / 'instances.json').read_text())['1'], '/World/Cart/test/bearing_1_left')
            self.assertTrue((writer.dir / 'truth' / 'thermal_events.json').exists())
            with self.assertRaises(ValueError):                         # observation reader cannot reach truth/
                run.load_thermal_c('thermal_left', dict(file='../truth/thermal_events.json'))
            with self.assertRaises(ValueError):
                run.load_thermal_c('rgb_top', frames[0])


class ThermalCaptureHelpers(unittest.TestCase):
    def test_iron_palette_from_config(self):
        from portal_core.config import load_config
        stops = load_config(environ={}).as_dict()['sensors']['thermal']['palettes']['iron']
        rgb = th.colourise(np.array([[15.0, 80.0, 47.5, np.nan, 200.0]]), (15.0, 80.0), stops)
        self.assertEqual(rgb[0, 0].tolist(), [0, 0, 10])                   # stop 0.00
        self.assertEqual(rgb[0, 1].tolist(), [255, 253, 232])              # stop 1.00
        self.assertEqual(rgb[0, 2].tolist(), [184, 36, 107])               # stop 0.50
        self.assertEqual(rgb[0, 3].tolist(), [0, 0, 10])                   # NaN -> cold end
        self.assertEqual(rgb[0, 4].tolist(), [255, 253, 232])              # clipped
        u = (0.41 * 65 + 15.0)                                             # between stops 0.32 and 0.50, JS Math.round
        a, b = stops[2], stops[3]
        f = (0.41 - a[0]) / (b[0] - a[0])
        want = [int(np.floor(a[i] + (b[i] - a[i]) * f + 0.5)) for i in (1, 2, 3)]
        self.assertEqual(th.colourise(np.array([[u]]), (15.0, 80.0), stops)[0, 0].tolist(), want)
        with self.assertRaises(ValueError):
            th.colourise(np.zeros((1, 1)), (15, 80), [[0.0, 0, 0, 0]])

    def test_delivery_gate_for_segmentation_buffers(self):
        from portal_core.sensors.image_stream import DeliveryGate, FrameSchedule
        gate = DeliveryGate(FrameSchedule(0.0, 1.0, 30, step=1 / 60), (4, 6), 3, dtype=np.uint32, channels=None)
        ok = np.zeros((4, 6), np.uint32)
        self.assertEqual(gate.accept((0, 1), ok, lambda r: r[0] / r[1])[0], 1)
        self.assertIsNone(gate.accept((1, 30), np.zeros((4, 6, 1), np.uint32), lambda r: r[0] / r[1]))   # 3-D rejected
        self.assertIsNone(gate.accept((2, 30), ok.astype(np.uint16), lambda r: r[0] / r[1]))             # dtype rejected
        self.assertEqual(gate.counters['shape_mismatch'], 2)
        with self.assertRaises(RuntimeError):                                                                 # persistent
            gate.accept((3, 30), ok[:2], lambda r: r[0] / r[1])
        self.assertTrue(DeliveryGate(FrameSchedule(0, 1, 30), (4, 6), 2).accept((0, 1), np.zeros((4, 6, 3), np.uint8),
                                                                                lambda r: 0.0))      # RGB default
