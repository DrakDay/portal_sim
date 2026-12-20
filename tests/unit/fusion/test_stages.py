"""fusion/stages.py: the modality registry, the shared failure policy and the stage observer.

Added with Commit 3.2 (2026-12-20), which replaced two hand-written modality branches in
fusion/online.py with a registry. These tests cover what the registry promises: an enabled modality is
in the pipeline and a disabled one is not; a stage that raises costs its own result and nothing else;
and a caller can time the stages without touching them, which is what tools/bench_fusion.py now does
instead of monkey-patching six private attributes.
"""
from __future__ import annotations

import unittest

import numpy as np

from fusion.stages import (MODALITY_STAGE_FACTORIES, ModalityStage, NullObserver, StageObserver,
                           StageRunner, TimingObserver, VoxelModalityStage, build_stages)
from portal_core.config import load_config


class FakeModality:
    """Stands in for RgbColouriser / ThermalMapper: records its calls, fails when told to."""

    def __init__(self, *, cameras=('cam_a',), fail=None):
        self.cameras = list(cameras)
        self.fail = fail
        self.scans: list[tuple] = []
        self.frames: list[tuple] = []

    def run_scan(self, stream, xyz, times, displacement, v_est, model_xyz):
        if self.fail is not None:
            raise self.fail
        self.scans.append((stream, len(xyz), float(v_est)))
        return dict(available=True, points=len(xyz), counted=len(xyz))

    def add_frame(self, stream, entry, **payload):
        self.frames.append((stream, entry, payload))
        return True


def _stage(impl=None, name='fake', keys=('counted',)) -> ModalityStage:
    return ModalityStage(name, impl if impl is not None else FakeModality(),
                         scan_method='run_scan', result_keys=keys)


def _scan_args(n=5):
    return ('lidar_left', np.zeros((n, 3)), np.zeros(n), np.zeros(n), 0.25, np.zeros((0, 3)))


class StageAdapter(unittest.TestCase):
    def test_a_stage_names_its_section_and_reports_its_cameras(self):
        stage = _stage(FakeModality(cameras=('cam_a', 'cam_b')), name='rgb_colour')
        self.assertEqual(stage.name, 'rgb_colour')
        self.assertEqual(stage.cameras, ['cam_a', 'cam_b'])
        stage.impl.cameras.append('cam_c')
        self.assertEqual(stage.cameras, ['cam_a', 'cam_b', 'cam_c'], 'cameras are read, not snapshotted')

    def test_an_implementation_without_the_scan_method_is_refused_at_construction(self):
        """Caught where the pipeline is built, not on the first scan of a 20-minute run."""
        class NoScan:
            cameras: list = []

        with self.assertRaises(TypeError) as ctx:
            ModalityStage('broken', NoScan(), scan_method='run_scan', result_keys=())
        self.assertIn('run_scan', str(ctx.exception))

    def test_the_scan_method_is_resolved_per_scan_not_bound_once(self):
        """A test or a profiler that replaces the method must actually be called.

        Binding at construction made the stage immune to patching, which silently turned a
        failure-isolation test into a test of nothing (caught 2026-12-20 by exactly such a test).
        """
        impl = FakeModality()
        stage = _stage(impl)
        calls = []

        def replacement(*args):
            calls.append(args)
            return dict(available=True, points=0, counted=0)

        impl.run_scan = replacement
        stage.process_scan(*_scan_args())
        self.assertEqual(len(calls), 1)
        self.assertEqual(impl.scans, [], 'the original must not have run')

    def test_a_failed_scan_still_carries_the_fields_a_reader_looks_for(self):
        stage = _stage(keys=('coloured', 'mapped'))
        out = stage.empty_result(42, 'RuntimeError: boom')
        self.assertFalse(out['available'])
        self.assertEqual(out['error'], 'RuntimeError: boom')
        self.assertEqual(out['points'], 42)
        self.assertEqual((out['coloured'], out['mapped']), (0, 0))

    def test_the_concrete_stages_satisfy_the_protocol(self):
        self.assertIsInstance(_stage(), VoxelModalityStage)


class FailurePolicy(unittest.TestCase):
    def test_a_stage_that_raises_is_logged_counted_and_reported_not_propagated(self):
        stage = _stage(FakeModality(fail=RuntimeError('synthetic stage boom')))
        runner = StageRunner()
        with self.assertLogs('fusion.stages', level='WARNING') as logs:
            out = runner.run(stage, *_scan_args(7), t_end=12.5)
        self.assertFalse(out['available'])
        self.assertIn('RuntimeError: synthetic stage boom', out['error'])
        self.assertEqual(out['points'], 7)
        self.assertEqual(runner.errors, {'fake': 1})
        self.assertTrue(any('fake' in m and 'lidar_left' in m for m in logs.output))

    def test_a_second_failure_adds_to_the_count(self):
        stage = _stage(FakeModality(fail=ValueError('again')))
        runner = StageRunner()
        with self.assertLogs('fusion.stages', level='WARNING'):
            runner.run(stage, *_scan_args(), t_end=1.0)
            runner.run(stage, *_scan_args(), t_end=2.0)
        self.assertEqual(runner.errors['fake'], 2)

    def test_one_stage_failing_does_not_touch_another(self):
        good, bad = _stage(name='good'), _stage(FakeModality(fail=RuntimeError('boom')), name='bad')
        runner = StageRunner()
        with self.assertLogs('fusion.stages', level='WARNING'):
            bad_out = runner.run(bad, *_scan_args(3), t_end=1.0)
        good_out = runner.run(good, *_scan_args(3), t_end=1.0)
        self.assertFalse(bad_out['available'])
        self.assertTrue(good_out['available'])
        self.assertEqual(runner.errors, {'bad': 1}, 'only the stage that failed is counted')

    def test_a_successful_scan_passes_its_arguments_through_untouched(self):
        impl = FakeModality()
        out = StageRunner().run(_stage(impl), *_scan_args(9), t_end=3.0)
        self.assertTrue(out['available'])
        self.assertEqual(impl.scans, [('lidar_left', 9, 0.25)])

    def test_errors_can_be_counted_outside_a_scan(self):
        runner = StageRunner()
        self.assertEqual(runner.count_error('thermal'), 1)
        self.assertEqual(runner.count_error('thermal'), 2)
        self.assertEqual(runner.errors, {'thermal': 2})


class Observers(unittest.TestCase):
    def test_the_default_observer_records_nothing_and_raises_nothing(self):
        runner = StageRunner()
        self.assertIsInstance(runner.observer, NullObserver)
        runner.run(_stage(), *_scan_args(), t_end=1.0)       # must not raise

    def test_a_timing_observer_accumulates_wall_time_per_stage(self):
        timer = TimingObserver()
        runner = StageRunner(timer)
        for name in ('rgb_colour', 'rgb_colour', 'thermal'):
            runner.run(_stage(name=name), *_scan_args(), t_end=1.0)
        self.assertEqual(timer.counts, {'rgb_colour': 2, 'thermal': 1})
        self.assertGreaterEqual(timer.seconds('rgb_colour'), 0.0)
        self.assertEqual(timer.seconds('nothing_ran'), 0.0)

    def test_a_failed_stage_is_still_timed(self):
        """Otherwise a modality that fails every scan would appear to cost nothing at all."""
        timer = TimingObserver()
        runner = StageRunner(timer)
        with self.assertLogs('fusion.stages', level='WARNING'):
            runner.run(_stage(FakeModality(fail=RuntimeError('boom')), name='thermal'), *_scan_args(), t_end=1.0)
        self.assertEqual(timer.counts, {'thermal': 1})

    def test_resetting_a_timing_observer_clears_it(self):
        timer = TimingObserver()
        StageRunner(timer).run(_stage(name='rgb_colour'), *_scan_args(), t_end=1.0)
        timer.reset()
        self.assertEqual(timer.totals, {})
        self.assertEqual(timer.counts, {})

    def test_both_observers_satisfy_the_protocol(self):
        for obs in (NullObserver(), TimingObserver()):
            self.assertIsInstance(obs, StageObserver, type(obs).__name__)


class Registry(unittest.TestCase):
    """build_stages against the real configuration: which modalities the shipped config puts in the pipeline."""

    def setUp(self):
        self.cfg = load_config(environ={}).as_dict()['fusion']
        self.manifest = dict(
            pass_id='pass_0000',
            streams={'rgb_top': dict(kind='rgb'), 'thermal_left': dict(kind='thermal')},
            calibration={}, devices={})

    def _build(self, fusion_cfg):
        return build_stages(self.manifest, fusion_cfg, voxel_m=0.01, sensor_origins={})

    def test_the_registry_covers_the_modalities_that_have_an_implementation(self):
        self.assertEqual(sorted(MODALITY_STAGE_FACTORIES), ['rgb_colour', 'thermal'])

    def test_an_enabled_modality_is_built_and_a_disabled_one_is_not(self):
        cfg = dict(self.cfg)
        cfg['rgb_colour'] = dict(cfg['rgb_colour'], enabled=True)
        cfg['thermal'] = dict(cfg['thermal'], enabled=False)
        names = [s.name for s in self._build(cfg)]
        self.assertEqual(names, ['rgb_colour'])

    def test_both_disabled_gives_a_pipeline_with_no_modality_stages(self):
        cfg = dict(self.cfg)
        cfg['rgb_colour'] = dict(cfg['rgb_colour'], enabled=False)
        cfg['thermal'] = dict(cfg['thermal'], enabled=False)
        self.assertEqual(self._build(cfg), [])

    def test_a_missing_section_is_simply_not_a_stage(self):
        """The acoustic arrays are configured with no synthesizer; a modality with no section is absent, not an error."""
        cfg = {k: v for k, v in self.cfg.items() if k != 'thermal'}
        names = [s.name for s in self._build(cfg)]
        self.assertNotIn('thermal', names)

    def test_every_stage_resolves_its_own_projection_overrides(self):
        """Never another modality's block: that is how the thermal projection silently followed RGB's (2026-12-19)."""
        cfg = dict(self.cfg)
        cfg['rgb_colour'] = dict(cfg['rgb_colour'], enabled=True,
                                 projection=dict(selection='centre'))
        cfg['thermal'] = dict(cfg['thermal'], enabled=True)
        stages = {s.name: s for s in self._build(cfg)}
        self.assertEqual(stages['rgb_colour'].impl.proj_cfg['selection'], 'centre')
        self.assertEqual(stages['thermal'].impl.proj_cfg['selection'], cfg['projection']['selection'])
