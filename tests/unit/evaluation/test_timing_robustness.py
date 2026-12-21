"""evaluation/timing_robustness.py: how a recorded pass is perturbed, and how the outcomes are summarised."""
from __future__ import annotations

import unittest
from pathlib import Path

import numpy as np

from evaluation import timing_robustness as tr
from portal_core.config.loader import load_experiment_yaml

ROOT = Path(__file__).resolve().parents[3]
MODALITY = dict(lidar_left='lidar', lidar_right='lidar', thermal_left='thermal', thermal_right='thermal')


def items():
    out = [(round(0.1 * (k + 1), 6), 1, s, dict(t_start=0.1 * k, t_end=0.1 * (k + 1)))
           for s in ('lidar_left', 'lidar_right') for k in range(10)]
    out += [(k / 30, 0, s, dict(sim_t=k / 30, seq=k)) for s in ('thermal_left', 'thermal_right') for k in range(31)]
    return sorted(out, key=lambda i: i[:3])


def perturb(seed=1, **effects):
    return tr.perturb(items(), dict(name='c', group='g', **effects), MODALITY, seed)


def of(samples, stream):
    return [s for s in samples if s['stream'] == stream]


class Perturb(unittest.TestCase):
    def test_no_effect_keeps_the_replay_order_and_stamps(self):
        got = perturb()
        self.assertEqual([(s['t'], s['is_scan'], s['stream']) for s in got], [i[:3] for i in items()])
        self.assertTrue(all(s['stamp_shift_s'] == 0 and s['deliver_t'] == s['t'] for s in got))

    def test_a_clock_offset_changes_the_stamp_and_not_the_delivery(self):
        got = perturb(offset_ms=dict(thermal=20, thermal_left=5))
        self.assertTrue(np.allclose([s['stamp_shift_s'] for s in of(got, 'thermal_left')], 0.025))
        self.assertTrue(np.allclose([s['stamp_shift_s'] for s in of(got, 'thermal_right')], 0.020))
        self.assertTrue(all(s['stamp_shift_s'] == 0 for s in of(got, 'lidar_left')))
        self.assertTrue(all(s['deliver_t'] == s['t'] for s in got))

    def test_late_delivery_keeps_the_stamp_and_moves_frames_behind_scans(self):
        got = perturb(delay_ms=dict(thermal=50))
        self.assertTrue(all(s['stamp_shift_s'] == 0 for s in got))
        before = [s['t'] for s in got[:got.index(of(got, 'lidar_left')[0])] if s['stream'] == 'thermal_left']
        self.assertLessEqual(max(before), 0.05 + 1e-9)       # scan ending at 0.1 s has seen frames up to 0.05 s only

    def test_held_samples_arrive_at_the_release(self):
        got = of(perturb(hold_s=dict(thermal=[0.2, 0.5, 2.0])), 'thermal_left')
        self.assertTrue(all(s['deliver_t'] == (2.0 if 0.2 <= s['t'] < 0.5 else s['t']) for s in got))

    def test_loss(self):
        self.assertEqual(of(perturb(drop=dict(thermal_left=1.0)), 'thermal_left'), [])
        self.assertEqual(len(of(perturb(drop=dict(thermal_left=1.0)), 'thermal_right')), 31)
        self.assertFalse([s for s in of(perturb(gap_s=dict(thermal=[0.2, 0.5])), 'thermal_left') if 0.2 <= s['t'] < 0.5])

    def test_random_draws_repeat_per_seed_and_are_independent_between_streams(self):
        def shifts(seed, stream='thermal_left', **effects):
            return [s['stamp_shift_s'] for s in of(perturb(seed, **effects), stream)]
        self.assertEqual(shifts(1, jitter_ms=dict(thermal=5)), shifts(1, jitter_ms=dict(thermal=5)))
        self.assertNotEqual(shifts(1, jitter_ms=dict(thermal=5)), shifts(2, jitter_ms=dict(thermal=5)))
        self.assertEqual(shifts(1, jitter_ms=dict(thermal=5)), shifts(1, jitter_ms=dict(thermal=5, lidar=5)))


class Delivery(unittest.TestCase):
    def test_a_scan_shift_reaches_every_time_it_carries_and_not_the_cached_points(self):
        class FakeRun:
            points = np.zeros(3, dtype=[('x', 'f4'), ('t', 'f8')])

            def load_scan(self, stream, entry):
                return self.points
        run = FakeRun()
        sample = dict(stream='lidar_left', is_scan=1, entry=dict(t_start=1.0, t_end=1.1), stamp_shift_s=0.02)
        scan, = tr.deliveries([sample], tr.SampleCache(run), {})
        self.assertAlmostEqual(scan['entry']['t_start'], 1.02)
        self.assertAlmostEqual(scan['entry']['t_end'], 1.12)
        self.assertTrue(np.allclose(scan['points']['t'], 0.02))
        self.assertTrue((run.points['t'] == 0).all())


class Plan(unittest.TestCase):
    def test_misspelt_cases_are_rejected(self):
        with self.assertRaisesRegex(ValueError, 'unknown keys'):
            tr.check_case(dict(name='c', group='g', offset=dict(thermal=1)), MODALITY)
        with self.assertRaisesRegex(ValueError, 'thermal_top'):
            tr.check_case(dict(name='c', group='g', offset_ms=dict(thermal_top=1)), MODALITY)

    def test_an_override_must_name_an_existing_setting(self):
        cfg = dict(thermal=dict(max_frame_offset_s=0.017))
        self.assertEqual(tr.with_overrides(cfg, {'thermal.max_frame_offset_s': 0.03})['thermal']['max_frame_offset_s'], 0.03)
        self.assertEqual(cfg['thermal']['max_frame_offset_s'], 0.017)
        with self.assertRaises(KeyError):
            tr.with_overrides(cfg, {'thermal.max_offset': 1})

    def test_the_versioned_plan_is_valid(self):
        plan = load_experiment_yaml(ROOT / tr.DEFAULT_EXPERIMENT)
        for case in plan['cases']:
            tr.check_case(case, MODALITY)
        self.assertEqual(plan['cases'][0], dict(name='baseline', group='baseline'))
        self.assertEqual(len({c['name'] for c in plan['cases']}), len(plan['cases']))


class Summary(unittest.TestCase):
    @staticmethod
    def outcome(hotspot, fn=(), fp=()):
        return dict(tp=[], fn=list(fn), fp=list(fp), hotspot=hotspot, scans_accumulated=10, scans_without_thermal=2,
                    frames_refused=0, thermal_coverage=0.4, speed_rmse_mps=0.01, dimensions=dict(length_m=0.75))

    def test_a_row_is_the_worst_run_and_counts_a_missed_hotspot_as_zero_voxels(self):
        base = self.outcome(dict(n_voxels=70, delta_c=40.0, centroid_rel_m=[0, 0, 0]))
        moved = self.outcome(dict(n_voxels=50, delta_c=39.0, centroid_rel_m=[0.003, 0, 0.004]))
        row = tr.summarise(dict(name='c', group='g'), 'v', [base, moved, self.outcome(None, fn=['x'])], base)
        self.assertEqual((row['alerts_correct'], row['missed'], row['hotspot_voxels']), (2, 1, 0))
        self.assertAlmostEqual(row['hotspot_shift_mm'], 5.0)
        self.assertAlmostEqual(row['without_thermal_share'], 0.2)

    def test_speed_error_ignores_the_stop(self):
        t = np.linspace(0, 10, 1001)
        x = -0.25 * np.minimum(t, 6.0)
        results = [dict(t_end=3.0, v_est=-0.26), dict(t_end=8.0, v_est=5.0), dict(t_end=2.0, v_est=None)]
        self.assertAlmostEqual(tr.speed_rmse(results, (t, x), 0.5), 0.01, places=6)


if __name__ == '__main__':
    unittest.main()
