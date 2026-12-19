"""portal_core/sensors/thermal.py: radiometric encoding, frame entries, thermal layer, palette, part association."""
from __future__ import annotations

import re
import unittest
from pathlib import Path

import numpy as np

from portal_core.config import load_config
from portal_core.sensors import thermal as th
from tests.fixtures.thermal_stream import PREVIEW, STOPS, preview_meta


class ThermalConfig(unittest.TestCase):
    def test_defaults_and_placeholders(self):
        cfg = load_config(environ={})
        t = cfg.sensors.thermal
        self.assertEqual((t.resolution, t.fov_deg, t.fps, t.render_mode), ((640, 480), (95.0, 74.0), 30.0, 'rtx_multitick'))
        self.assertEqual((t.recording.format, t.recording.kelvin_per_lsb), ('png16_kelvin', 0.01))
        self.assertEqual((t.preview.rate_hz, t.preview.palette, t.synthesis.bolometer_tau_s), (15.0, 'iron', 0.0))
        self.assertEqual(cfg.temperatures.ambient_c, 20.0)
        self.assertEqual(cfg.temperatures.batch.passes, 10)
        # The shipped pass injects one hot bearing, so the demonstration has something real to flag:
        # the thermal cameras see it, fusion judges it and the alert dispatches the robot (user's
        # decision, 2026-12-18). Pinned here because the thermal defaults are read against it -- a
        # defect whose delta_c leaves the configured fault range would make this suite's temperatures
        # mean something else. Clear capture.pass.defects to record a no-defect baseline.
        defects = cfg.capture.pass_.defects
        self.assertEqual(len(defects), 1)
        self.assertEqual((defects[0].type, defects[0].axle, defects[0].side), ('hot_bearing', 1, 'left'))
        lo, hi = cfg.temperatures.faults['hot_bearing'].delta_c
        self.assertTrue(lo <= defects[0].delta_c <= hi,
                        f'{defects[0].delta_c} outside the configured hot_bearing range [{lo}, {hi}]')
        # D2: every temperature / emissivity / overheat value is marked as a placeholder pending the user
        for line in Path(cfg.files['temperatures']).read_text(encoding='utf-8').splitlines():
            if re.search(r'(normal_c|emissivity|delta_c|ambient_c):\s*[-\[\d]', line) or 'normal_c' in line:
                self.assertIn('[PLACEHOLDER, to be confirmed by user]', line, line)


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


class ThermalPalette(unittest.TestCase):
    """Temperature to display colour, identical in Python and in the browser."""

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


class LiveFrame(unittest.TestCase):
    def test_live_entry_follows_the_contract(self):
        entry = dict(generation='g', epoch=1, pass_id='p', stream='thermal_left', instrument=True, kind='thermal', seq=2,
                     sim_t=1.0, raw_sim_t=1.0, reference_time={}, width=64, height=48, encoding='png16_kelvin',
                     kelvin_per_lsb=0.01, file='x.png')
        t_c = np.linspace(10, 90, 64 * 48).reshape(48, 64)
        live, jpeg = th.live_frame(entry, t_c, dict(frame_id='thermal_left'), PREVIEW, 123.0, STOPS)
        th.validate_frame_entry(live, live=True)
        self.assertEqual(jpeg[:2], b'\xff\xd8')
        self.assertEqual(th.decode_grid(live['radiometric']).shape, (12, 16))
        self.assertEqual(live['jpeg_bytes'], len(jpeg))

    def test_a_fusion_only_frame_carries_temperatures_and_no_picture(self):
        """Fusion reads every thermal frame; the browser reads a preview every n-th one.

        Binding the two to one channel fed fusion the preview subsample, which halved its thermal
        observations and made the injected hot bearing a coin flip (measured 2026-12-18: live reported a
        41.2 C maximum and no hotspot where an offline replay of the SAME recording reported 70.6 C and
        found it). So a frame published between previews keeps the radiometric grid -- the measurement --
        and drops the palette JPEG, which is the expensive part and only the display needs.
        """
        entry = dict(generation='g', epoch=1, pass_id='p', stream='thermal_left', instrument=True,
                     kind='thermal', seq=3, sim_t=1.0, raw_sim_t=1.0, reference_time={}, width=64,
                     height=48, encoding='png16_kelvin', kelvin_per_lsb=0.01, file='x.png')
        t_c = np.linspace(10, 90, 64 * 48).reshape(48, 64)
        live, jpeg = th.live_frame(entry, t_c, dict(frame_id='thermal_left'), PREVIEW, 123.0, STOPS,
                                   with_jpeg=False)
        self.assertEqual(jpeg, b'')
        self.assertEqual(live['jpeg_bytes'], 0)
        self.assertIs(live['preview'], False)
        # The temperatures are the point of the frame and must survive untouched.
        grid = th.decode_grid(live['radiometric'])
        self.assertEqual(grid.shape, (12, 16))
        self.assertGreater(float(grid.max()), 80.0)

    def test_the_two_kinds_agree_on_their_temperatures(self):
        """A preview frame and a fusion-only frame of the same scene must read the same, or fusion's
        observations would depend on whether the browser happened to be due a picture."""
        entry = dict(generation='g', epoch=1, pass_id='p', stream='thermal_left', instrument=True,
                     kind='thermal', seq=4, sim_t=1.0, raw_sim_t=1.0, reference_time={}, width=64,
                     height=48, encoding='png16_kelvin', kelvin_per_lsb=0.01, file='x.png')
        t_c = np.linspace(10, 90, 64 * 48).reshape(48, 64)
        with_pic, _ = th.live_frame(entry, t_c, dict(frame_id='t'), PREVIEW, 1.0, STOPS, with_jpeg=True)
        without, _ = th.live_frame(entry, t_c, dict(frame_id='t'), PREVIEW, 1.0, STOPS, with_jpeg=False)
        np.testing.assert_array_equal(th.decode_grid(with_pic['radiometric']),
                                      th.decode_grid(without['radiometric']))


class PreviewStreams(unittest.TestCase):
    """Stream metadata states the rate at which preview frames are delivered."""

    def test_meta_publishes_the_delivered_rate(self):
        m = preview_meta()
        self.assertEqual(m['streams']['thermal_left'], dict(kind='thermal', preview_hz=15.0))


CONFIG = load_config(environ={}).as_dict()
HOT = CONFIG['fusion']['thermal']['hotspot']
PARTS = CONFIG['fusion']['thermal']['nominal_parts']


class PartAssociation(unittest.TestCase):
    def test_bearing_inside_wheel_hub_wins_and_wheel_is_a_candidate(self):
        bearing = next(p for p in PARTS if p['name'] == 'bearing_1_left')
        part, dist, cands = th.associate_part_candidates(bearing['xyz_m'], PARTS, HOT['max_part_distance_m'])
        self.assertEqual((part, dist), ('bearing_1_left', 0.0))
        self.assertEqual([c['name'] for c in cands], ['wheel_1_left'])
        self.assertEqual(th.associate_part(bearing['xyz_m'], PARTS, HOT['max_part_distance_m']), ('bearing_1_left', 0.0))

    def test_wheel_face_outside_the_bearing_is_the_wheel(self):
        wheel = next(p for p in PARTS if p['name'] == 'wheel_1_right')
        c = np.asarray(wheel['xyz_m']) + np.array([0.0, 0.0, 0.09])          # rim, outside the bearing sphere
        part, dist, cands = th.associate_part_candidates(c, PARTS, HOT['max_part_distance_m'])
        self.assertEqual((part, dist, cands), ('wheel_1_right', 0.0, []))

    def test_outside_all_volumes_nearest_surface_with_nearby_candidates(self):
        part, dist, cands = th.associate_part_candidates([0.0, 0.0, 0.26], PARTS, HOT['max_part_distance_m'])
        self.assertEqual((part, dist, cands), (None, None, []))
