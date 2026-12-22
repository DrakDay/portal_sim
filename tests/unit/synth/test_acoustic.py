"""synth/acoustic.py: what the microphones hear follows from the geometry and the configured levels."""
from __future__ import annotations

import unittest

import numpy as np

from portal_core.sensors.acoustic import P_REF_PA
from synth.acoustic import AcousticSynthesizer, SoundField, SoundSource, cart_sources
from tests.fixtures.repository import CFG

QUIET = dict(level_db=-200.0, band_hz=(100, 8000))
RATE = 50000


def tone_free_field(x_of_t, sources, seed=1):
    return SoundField(sources, cart_x=x_of_t, wheel_radius_m=0.1, window=(0.0, 1.0), rate_hz=200000,
                      speed_of_sound_mps=343.0, seed=seed)


def level_db(x):
    return 20 * np.log10(np.sqrt(np.mean(np.square(x, dtype=np.float64))) / P_REF_PA)


class SoundFieldTests(unittest.TestCase):
    SOURCE = SoundSource('wheel_1_left', 'rolling', (0.0, 0.0, 0.0), 80.0, (500, 4000), 0.0)

    def block(self, mics, t=0.3, n=20000, cart_x=lambda t: 0.01 * np.asarray(t), sources=None, seed=1):
        field = tone_free_field(cart_x, [self.SOURCE] if sources is None else sources, seed)
        return AcousticSynthesizer(field, np.asarray(mics, float), stream='a', seed=seed, background=QUIET,
                                   rate_hz=RATE).block(0, t, n)

    def test_level_is_the_configured_one_at_one_metre_and_falls_with_distance(self):
        near, far = self.block([[0, 1, 0], [0, 2, 0]])
        self.assertAlmostEqual(level_db(near), 80.0, delta=0.5)
        self.assertAlmostEqual(level_db(near) - level_db(far), 6.02, delta=0.3)

    def test_a_farther_microphone_hears_the_same_sound_later(self):
        near, far = self.block([[0, 1, 0], [0, 1.343, 0]])
        lag = np.argmax(np.correlate(far[2000:6000], near[1500:5500], 'full')) - 3999 + 500
        self.assertEqual(lag, round(0.343 / 343.0 * RATE))

    def test_a_standing_cart_is_silent(self):
        self.assertTrue((np.abs(self.block([[0, 1, 0]], cart_x=lambda t: np.zeros_like(t))) < 1e-9).all())

    def test_consecutive_blocks_join_without_a_seam(self):
        mics = np.array([[0.0, 1.0, 0.0]])
        field = tone_free_field(lambda t: 0.25 * np.asarray(t), [self.SOURCE])
        whole = field.sample(mics, 0.2, 1000, RATE)
        halves = np.hstack([field.sample(mics, 0.2, 500, RATE), field.sample(mics, 0.21, 500, RATE)])
        np.testing.assert_allclose(halves, whole, atol=np.abs(whole).max() * 1e-2)

    def test_a_block_outside_the_window_is_refused(self):
        with self.assertRaises(ValueError):
            tone_free_field(lambda t: np.asarray(t), [self.SOURCE]).sample(np.zeros((1, 3)), 0.95, 5000, RATE)

    def test_same_seed_same_sound(self):
        np.testing.assert_array_equal(self.block([[0, 1, 0]]), self.block([[0, 1, 0]]))
        self.assertFalse(np.array_equal(self.block([[0, 1, 0]]), self.block([[0, 1, 0]], seed=2)))


class CartSourceTests(unittest.TestCase):
    def test_every_wheel_rolls_and_a_fault_sits_on_its_part(self):
        c = CFG.as_dict()
        out = cart_sources(c['sounds'], c['cart_model'], [dict(type='noisy_bearing', axle=2, side='right', level_db=80.0)])
        self.assertEqual([s.kind for s in out], ['rolling'] * 4 + ['noisy_bearing'])
        fault = out[-1]
        self.assertEqual((fault.name, fault.level_db), ('bearing_2_right', 80.0))
        self.assertAlmostEqual(fault.xyz_m[0], c['cart_model']['axle']['x'][1])
        self.assertLess(fault.xyz_m[1], 0)


if __name__ == '__main__':
    unittest.main()
