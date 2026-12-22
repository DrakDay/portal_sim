"""fusion/acoustic: which axle end is loud, from the arrays' blocks and a cart track."""
from __future__ import annotations

import copy
import functools
import unittest

import numpy as np

from fusion.acoustic.evidence import AcousticMapper, axle_ends, solve_sources
from tests.fixtures.acoustic_pass import record, sound_defect
from tests.fixtures.repository import CFG

C = CFG.as_dict()
AC, PARTS = C['fusion']['acoustic'], C['fusion']['thermal']['nominal_parts']
FAULTS = C['sounds']['faults']


@functools.lru_cache(maxsize=None)
def recorded(faults: tuple = ()):
    """One pass, at half the delivered rate (the detection band is well below its Nyquist frequency); kept, it is slow."""
    cfg = copy.deepcopy(C)
    cfg['sensors']['acoustic']['decimation'] *= 2
    return record([sound_defect(*f) for f in faults], cfg=cfg)


def listen(*faults,  centre_error_m=0.0, drop=lambda b: False, track_until=9.0):
    cap, manifest, blocks = recorded(faults)
    mapper = AcousticMapper(manifest, AC, PARTS)
    for b in blocks:
        if not drop(b):
            mapper.add_block(b.stream, b.entry, b.samples)
    x0 = float(cap.plan.cart_x(1.0))
    for t in np.arange(1.1, min(track_until, cap.plan.window[1] + 0.05), 0.1):
        mapper.note_cart(t, float(cap.plan.cart_x(t)) - x0, t)
    mapper.update(x0 + centre_error_m)
    return mapper


def found(mapper):
    return [c['part'] for c in mapper.candidates(['lidar_left'])]


class DetectionTests(unittest.TestCase):
    QUIETEST = (('noisy_bearing', 2, 'right', FAULTS['noisy_bearing']['level_db'][0]),
                ('noisy_wheel', 1, 'left', FAULTS['noisy_wheel']['level_db'][0]))

    def test_a_healthy_cart_gives_four_levels_and_no_candidate(self):
        healthy = listen()
        self.assertEqual(sorted(v['name'] for v in healthy.levels), [e['name'] for e in axle_ends(PARTS)])
        self.assertEqual(found(healthy), [])

    def test_the_quietest_configured_faults_are_both_found_at_their_axle_ends(self):
        self.assertEqual(sorted(found(listen(*self.QUIETEST))), ['axle_1_left', 'axle_2_right'])

    def test_the_loudest_fault_does_not_accuse_the_other_side(self):
        m = listen(('noisy_bearing', 1, 'left', FAULTS['noisy_bearing']['level_db'][1]), centre_error_m=0.03)
        self.assertEqual(found(m), ['axle_1_left'])

    def test_a_candidate_names_both_parts_it_could_be(self):
        c = next(c for c in listen(*self.QUIETEST).candidates(['lidar_left']) if c['part'] == 'axle_1_left')
        self.assertEqual({p['name'] for p in c['part_candidates']}, {'bearing_1_left', 'wheel_1_left'})
        self.assertEqual(c['evidence']['streams'], ['acoustic_left', 'lidar_left'])
        self.assertGreater(c['level_db'], c['threshold_db'])

    def test_a_level_says_where_its_axle_end_is_and_how_far_its_parts_reach(self):
        m = listen(centre_error_m=0.02)
        level = next(v for v in m.levels if v['name'] == 'axle_2_right')
        parts = [p for p in PARTS if p['name'].endswith('_2_right')]
        centre = float(recorded(())[0].plan.cart_x(1.0)) + 0.02
        for p in parts:
            away = np.linalg.norm(np.array(p['xyz_m']) + [centre, 0.0, 0.0] - level['nominal_cart_m'])
            self.assertLessEqual(away + p['radius_m'], level['radius_m'] + 1e-9)
        self.assertLess(level['radius_m'], 0.2)


class CoverageTests(unittest.TestCase):
    def test_lost_blocks_are_counted_and_the_end_they_covered_is_unmeasured(self):
        m = listen(drop=lambda b: b.stream == 'acoustic_left' and 3.0 < b.entry['t_start'] < 4.6)
        c = m.coverage()['acoustic_left']
        self.assertEqual((c['measured'], c['unmeasured']), (['axle_2_left'], ['axle_1_left']))
        self.assertGreater(c['missing'], 10)
        self.assertEqual(m.coverage()['acoustic_right']['unmeasured'], [])

    def test_waiting_while_the_array_is_behind_the_last_scan(self):
        m = listen(drop=lambda b: b.stream == 'acoustic_left' and b.entry['t_start'] > 5.0)
        self.assertTrue(m.coverage()['acoustic_left']['waiting'])
        self.assertFalse(m.coverage()['acoustic_right']['waiting'])

    def test_repeats_are_ignored_and_a_wrong_rate_is_an_error(self):
        _, manifest, blocks = record(until=1.15)
        m = AcousticMapper(manifest, AC, PARTS)
        b = blocks[0]
        self.assertTrue(m.add_block(b.stream, b.entry, b.samples))
        self.assertFalse(m.add_block(b.stream, b.entry, b.samples))
        self.assertFalse(m.add_block('lidar_left', b.entry, b.samples))
        with self.assertRaises(ValueError):
            m.add_block(b.stream, dict(b.entry, seq=1, sample_rate_hz=48000), b.samples)

    def test_the_image_matches_its_declared_grid(self):
        _, manifest, blocks = record(until=1.15)
        m = AcousticMapper(manifest, AC, PARTS)
        self.assertEqual(m.images(), {})
        m.add_block(blocks[0].stream, blocks[0].entry, blocks[0].samples)
        image = m.images()[blocks[0].stream]
        self.assertEqual(len(image['level_db']), image['nx'] * image['nz'])
        self.assertEqual(len(image['spectrum_hz']), len(image['spectrum_db']))


class SolveTests(unittest.TestCase):
    def test_non_negative_powers_explain_the_measurement(self):
        r = np.array([[1, 0.3], [0.2, 1]])
        np.testing.assert_allclose(solve_sources(r, r @ [2.0, 0.0]), [2.0, 0.0], atol=1e-9)


if __name__ == '__main__':
    unittest.main()
