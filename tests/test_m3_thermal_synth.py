"""M3 T1: thermal synthesis (synth/thermal.py). Synthetic instance images only; no Isaac."""
import unittest

import numpy as np

from portal_core.config import load_config
from portal_core.sensors.thermal import raw_to_celsius
from synth.thermal import ThermalSynthesizer, blur, gaussian_kernel
from synth.thermal_parts import apparent_temperature_c


class ThermalSynthesis(unittest.TestCase):
    def setUp(self):
        cfg = load_config(environ={}).as_dict()
        self.t, self.paths, self.th = cfg['temperatures'], cfg['scene']['paths'], cfg['sensors']['thermal']
        cart = self.paths['cart_component']
        self.id_to_path = {7: f'{cart}/bearing_1_left', 9: f'{cart}/wheel_1_left/profile/tread',
                           12: self.paths['rails'] + '/rail_left', 3: '/World/Environment/room'}
        img = np.full((480, 640), 3, np.uint32)          # 3DGS room
        img[:, :200] = 12                                 # rail
        img[100:300, 200:400] = 9                         # wheel
        img[150:250, 250:350] = 7                         # bearing
        img[0:10, 600:] = 55                              # ID missing from the map -> background
        self.img = img

    def synth(self, **kw):
        th = dict(self.th, synthesis=dict(self.th['synthesis'], **kw.pop('synthesis', {})))
        return ThermalSynthesizer(temperatures=self.t, scene_paths=self.paths, thermal=th, seed=42, stream='thermal_left', **kw)

    def test_temperatures_faults_and_truth(self):
        hot = [dict(type='hot_bearing', axle=1, side='left', delta_c=40.0)]
        f = self.synth(defects=hot, synthesis=dict(psf_sigma_px=0.0)).frame(self.img, self.id_to_path, seq=1)
        want = float(apparent_temperature_c(75.0, 0.90, 20.0))
        self.assertAlmostEqual(float(f.apparent_c[200, 300]), want, places=9)               # bearing centre
        self.assertAlmostEqual(float(f.apparent_c[120, 210]), float(apparent_temperature_c(28.0, 0.85, 20.0)), places=9)
        self.assertAlmostEqual(float(f.apparent_c[5, 650 - 20]), 20.0, places=9)            # unknown ID -> background
        self.assertAlmostEqual(float(f.apparent_c[400, 500]), 20.0, places=9)               # 3DGS room
        np.testing.assert_allclose(raw_to_celsius(f.raw, 0.01), f.observed_c, atol=0.005 + 1e-9)
        s = self.synth(defects=hot)
        s.frame(self.img, self.id_to_path, seq=1)
        inst = s.instances()
        self.assertEqual(inst['0'], '')
        self.assertEqual(sorted(inst.values())[1:], sorted(self.id_to_path.values()))
        mask = s.frame(self.img, self.id_to_path, seq=2).mask
        self.assertEqual(inst[str(int(mask[200, 300]))], self.id_to_path[7])
        self.assertEqual(int(mask[5, 630]), 0)
        ev = s.events()
        bearing = ev['parts'][self.id_to_path[7]]
        self.assertEqual((bearing['fault'], bearing['temperature_c']), ('hot_bearing', 75.0))
        self.assertEqual(ev['defects'], hot)

    def test_reproducible_noise_independent_of_order(self):
        a, b = self.synth(), self.synth()
        f1, f2 = a.frame(self.img, self.id_to_path, 5), a.frame(self.img, self.id_to_path, 6)
        g2, g1 = b.frame(self.img, self.id_to_path, 6), b.frame(self.img, self.id_to_path, 5)
        np.testing.assert_array_equal(f1.raw, g1.raw)
        np.testing.assert_array_equal(f2.raw, g2.raw)
        self.assertFalse(np.array_equal(f1.raw, f2.raw))
        other = ThermalSynthesizer(temperatures=self.t, scene_paths=self.paths, thermal=self.th, seed=42, stream='thermal_right')
        self.assertFalse(np.array_equal(other.frame(self.img, self.id_to_path, 5).raw, f1.raw))

    def test_noise_matches_netd_and_blur_keeps_levels(self):
        f = self.synth().frame(self.img, self.id_to_path, 9)
        noise = (f.observed_c - blur(f.apparent_c, self.th['synthesis']['psf_sigma_px']))[300:, 400:]
        self.assertAlmostEqual(float(noise.std()), self.th['netd_mk'] * 1e-3, delta=0.003)
        self.assertAlmostEqual(float(noise.mean()), 0.0, delta=0.002)
        uniform = blur(np.full((20, 30), 25.0), 0.5)
        np.testing.assert_allclose(uniform, 25.0)
        step = np.zeros((10, 10)); step[:, 5:] = 10.0
        b = blur(step, 0.5)
        self.assertTrue(0 < b[5, 4] < 10 and 0 < b[5, 5] < 10)
        self.assertAlmostEqual(float(b.sum()), float(step.sum()), places=9)
        np.testing.assert_allclose(gaussian_kernel(0.0), [1.0])
        self.assertAlmostEqual(float(gaussian_kernel(0.5).sum()), 1.0, places=12)

    def test_detector_lag_off_by_default_and_converges_when_set(self):
        self.assertEqual(self.th['synthesis']['bolometer_tau_s'], 0.0)
        hot = {7: self.id_to_path[7]}
        img = np.full((48, 64), 7, np.uint32)
        cold = np.full((48, 64), 3, np.uint32)
        s = self.synth(synthesis=dict(bolometer_tau_s=0.1, psf_sigma_px=0.0))
        s.netd_k = 0.0
        s.frame(cold, {3: '/World/Environment/room'}, 0)
        values = [float(s.frame(img, hot, k).observed_c[20, 30]) for k in range(1, 41)]
        target = float(apparent_temperature_c(35.0, 0.9, 20.0))
        self.assertLess(values[0], target - 5)                                          # lags behind the step
        self.assertTrue(all(b >= a for a, b in zip(values, values[1:])))
        self.assertAlmostEqual(values[-1], target, delta=0.05)

    def test_bad_image(self):
        with self.assertRaises(ValueError):
            self.synth().frame(np.zeros((2, 3, 4), np.uint32), self.id_to_path, 0)


if __name__ == '__main__':
    unittest.main()
