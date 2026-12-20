"""portal_core/config/loader.py: defaults, overlays, environment and command-line precedence, resource roots."""
from __future__ import annotations

import copy
import json
import re
import shutil
import tempfile
import unittest
from dataclasses import FrozenInstanceError
from pathlib import Path

from portal_core.calibration.scene_baseline import check_scene_calibration, load_scene_calibration
from portal_core.config import ConfigError, load_config, load_experiment_yaml
from portal_core.config.loader import discover
from portal_core.config.schema.runtime import ISAAC_PYTHON_SERVER_PORT
from sim.acquisition.lidar.rtx_attributes import rtx_range_attributes
from tests.fixtures.repository import ROOT


class LoaderTests(unittest.TestCase):
    def setUp(self):
        tmp = self.enterContext(tempfile.TemporaryDirectory())
        self.root = Path(tmp)
        shutil.copytree(ROOT / 'config', self.root / 'config')

    def test_defaults_are_typed_frozen_and_derived(self):
        cfg = load_config(self.root, environ={})
        resolved = cfg.as_dict()
        self.assertEqual(resolved['runtime']['seed'], cfg.runtime.seed)
        self.assertEqual(cfg.resources.runs, self.root / 'runs')
        self.assertTrue(cfg.resources.local_runs)
        self.assertEqual(resolved['cart_model']['wheel']['center_y'], cfg.portal.rail.gauge / 2)
        simulator = resolved['sensors']['lidar']
        self.assertNotIn('sim_attribute_overrides', simulator)
        self.assertEqual(list(rtx_range_attributes(simulator['sim_min_range_m']).values()), [cfg.sensors.lidar.sim_min_range_m] * 2)
        self.assertEqual(json.loads(json.dumps(resolved)), resolved)
        with self.assertRaises(FrozenInstanceError):
            cfg.runtime.seed = 2
        with self.assertRaises(TypeError):
            cfg.presentation.presets['other'] = None

    def test_overlay_environment_and_cli_precedence(self):
        (self.root / 'config' / 'runtime.yaml').write_text('seed: 17\n', encoding='utf-8')
        envdir = self.root / 'config' / 'env'
        # The repository ships overlays of its own now (config/env/robot.yaml), and this fixture copies
        # the config tree, so the directory may already be there.
        envdir.mkdir(exist_ok=True)
        (envdir / 'bench.yaml').write_text(
            'runtime: {gpu_device: cuda:1, live: {port: 4567, drain_timeout_s: 2}}\n'
            'fusion: {lidar_online: {background_voxel_m: 0.025}}\n', encoding='utf-8')
        env = dict(PORTAL_SIM_ENV='bench', PORTAL_SIM_GPU_DEVICE='cuda:2', PORTAL_SIM_LIVE_PORT='4568',
                   PORTAL_SIM_BASELINE='p0-independent-variable')
        cfg = load_config(self.root, environ=env, overrides={'runtime': {'gpu_device': 'cpu'}})
        self.assertEqual(cfg.runtime.gpu_device, 'cpu')
        self.assertEqual(cfg.runtime.seed, 17)
        self.assertEqual(cfg.runtime.live.port, 4568)
        self.assertEqual(cfg.runtime.live.drain_timeout_s, 2.0)
        self.assertEqual(cfg.fusion.lidar_online.background_voxel_m, 0.025)
        self.assertIn('environment', cfg.hashes('runtime'))

    def test_hashes_cover_every_part_of_a_split_section(self):
        """A section split across files is hashed in full, or a manifest's config_sha16 would not move.

        config/sensors/ is one section in five files plus the registry. Hashing only sensors.yaml meant
        editing lidar.yaml left the pass manifest's config_sha16 and the scene sidecar's config_sha256
        unchanged -- the hash recording which configuration produced a run would miss the edit entirely
        (2026-12-19).
        """
        cfg = load_config(self.root, environ={})
        hashes = cfg.hashes('sensors')
        expected = {'sensors', 'sensors.rgb', 'sensors.thermal', 'sensors.lidar', 'sensors.acoustic', 'sensors.ptz'}
        self.assertEqual(set(hashes), expected)
        self.assertEqual(len(set(hashes.values())), len(expected), 'each file hashes to its own value')
        # Asking for an unsplit section still returns exactly that one.
        self.assertEqual(set(cfg.hashes('runtime')), {'runtime'})
        # A misspelled name used to return nothing, so a manifest quietly recorded one fewer hash than
        # the caller asked for -- the same silent gap this expansion exists to close.
        with self.assertRaises(KeyError):
            cfg.hashes('sensosr')
        # And editing one part changes the section's hashes.
        lidar = self.root / 'config' / 'sensors' / 'lidar.yaml'
        lidar.write_text(lidar.read_text(encoding='utf-8-sig') + '\n# touched\n', encoding='utf-8')
        after = load_config(self.root, environ={}).hashes('sensors')
        self.assertNotEqual(after['sensors.lidar'], hashes['sensors.lidar'])
        self.assertEqual(after['sensors'], hashes['sensors'], 'the registry file itself is unchanged')

    def test_a_file_name_repeated_across_folders_is_refused(self):
        """Two files claiming one section name: whichever lost would be silently ignored."""
        (self.root / 'config' / 'platforms' / 'runtime.yaml').write_text('seed: 3\n', encoding='utf-8')
        with self.assertRaisesRegex(ConfigError, r'duplicate configuration section'):
            load_config(self.root, environ={})

    def test_an_unknown_yaml_file_in_a_section_folder_is_refused(self):
        """A misspelled file name must fail loudly, not be skipped: that is the point of discovery."""
        (self.root / 'config' / 'sensors' / 'rgbb.yaml').write_text('model: x\n', encoding='utf-8')
        with self.assertRaisesRegex(ConfigError, r'neither a configuration section nor a field of sensors'):
            load_config(self.root, environ={})

    def test_an_unknown_yaml_file_at_the_top_level_is_refused(self):
        (self.root / 'config' / 'sensosr.yaml').write_text('a: 1\n', encoding='utf-8')
        with self.assertRaisesRegex(ConfigError, r'unknown config section'):
            load_config(self.root, environ={})

    def test_a_part_file_may_not_duplicate_a_key_of_its_parent(self):
        """Two sources for sensors.lidar: the merge order would decide which wins, invisibly."""
        sensors = self.root / 'config' / 'sensors' / 'sensors.yaml'
        sensors.write_text(sensors.read_text(encoding='utf-8-sig') + '\nlidar:\n  channels: 64\n', encoding='utf-8')
        with self.assertRaisesRegex(ConfigError, r'sensors\.lidar: also defined in sensors\.yaml'):
            load_config(self.root, environ={})

    def test_the_overlay_directory_is_not_a_section_folder(self):
        """config/env/ holds overlays selected by PORTAL_SIM_ENV, never sections to discover."""
        found = discover(self.root)
        self.assertNotIn('env', found)
        self.assertNotIn('robot.robot', found)
        # The shipped overlay is a real file in that directory, and discovery must ignore it.
        self.assertTrue((self.root / 'config' / 'env' / 'robot.yaml').is_file())

    def test_mistyped_yaml_key_names_full_path(self):
        # The LiDAR block is its own file under config/sensors/ (split 2026-12-19), so this also proves
        # that a part file's keys are reported under the section's dotted path, not the file's own name.
        lidar = self.root / 'config' / 'sensors' / 'lidar.yaml'
        source = lidar.read_text(encoding='utf-8-sig')
        lidar.write_text(source.replace('min_range_m: 0.0', 'min_ragne_m: 0.0'), encoding='utf-8')
        with self.assertRaisesRegex(ConfigError, r'^sensors\.lidar\.min_ragne_m: unknown key$') as err:
            load_config(self.root, environ={})
        print(f'Mistyped scratch key: {err.exception}', flush=True)

    def test_missing_invalid_and_cross_file_errors(self):
        for overrides, message in (
            ({'scene': {'camera_hidden_paths': None}}, 'scene.camera_hidden_paths: expected a sequence'),
            ({'scene': {'shadow_excluded_paths': None}}, 'scene.shadow_excluded_paths: expected a sequence'),
            ({'portal': {'scene': {'output': 'x.usd'}}}, 'portal.scene: unknown key'),
            ({'capture': {'pass': {'speed_mps': True}}}, 'capture.pass.speed_mps: expected a finite number'),
            ({'capture': {'lidar': {'sides': ['left', 'left']}}}, 'capture.lidar.sides: expected unique'),
            ({'sensors': {'lidar': {'rotation_hz': 20}}}, 'sensors.lidar.rotation_hz: does not match'),
            ({'sensors': {'lidar': {'min_range_m': -1}}}, 'sensors.lidar.min_range_m: expected'),
            ({'portal': {'rail': {'gauge': 0.8}}}, 'lab_room.measured.gauge_center_to_center: does not match'),
            ({'runtime': {'live': {'host': '0.0.0.0'}}}, 'runtime.live.host: expected one of'),
            ({'runtime': {'live': {'port': ISAAC_PYTHON_SERVER_PORT}}}, 'runtime.live.port: reserved'),
        ):
            with self.subTest(overrides=overrides), self.assertRaisesRegex(ConfigError, re.escape(message)):
                load_config(self.root, environ={}, overrides=overrides)
        lidar = self.root / 'config' / 'sensors' / 'lidar.yaml'
        lines = lidar.read_text(encoding='utf-8-sig').splitlines()
        lidar.write_text('\n'.join(line for line in lines if not line.startswith('min_range_m:')), encoding='utf-8')
        with self.assertRaisesRegex(ConfigError, r'^sensors\.lidar\.min_range_m: missing$'):
            load_config(self.root, environ={})

    def test_protected_roots_and_asset_remapping(self):
        env = dict(PORTAL_SIM_RUNS_ROOT='shared/recordings', PORTAL_SIM_OUTPUT_ROOT='session/results',
                   PORTAL_SIM_LAB_ASSETS_ROOT='session/lab', PORTAL_SIM_SOURCE_SCAN_ROOT='shared/scans')
        cfg = load_config(self.root, environ=env)
        r = cfg.resources
        self.assertEqual(r.run_input('runs/pass_0005'), r.runs / 'pass_0005')
        self.assertEqual(r.run_input('pass_0005'), r.runs / 'pass_0005')
        self.assertEqual(r.run_input('runs/archive/pass_0005'), r.runs / 'archive/pass_0005')
        self.assertEqual(r.result_dir('pass_0005', 'evaluation_m1'), r.output / 'pass_0005/evaluation_m1')
        self.assertEqual(cfg.as_dict()['lab_room']['source']['dir'], 'shared/scans/projectroom/scan')
        self.assertEqual(cfg.as_dict()['lab_room']['cart_display']['output'],
                         'session/lab/projectroom/derived/gs_cart_only.usdc')
        with self.assertRaisesRegex(ConfigError, 'overlaps the read-only runs root'):
            r.writable(r.runs / 'pass_0005')
        # An environment holds the capture and this project's derived assets side by side, so the
        # read-only rule is about the capture DIRECTORY, not the whole root (2026-12-18): writing
        # beside a scan is fine, writing into one is not.
        with self.assertRaisesRegex(ConfigError, 'read-only capture'):
            r.writable(r.source_scan / 'projectroom' / 'scan' / 'gs.usdc')
        r.writable(r.source_scan / 'projectroom' / 'derived' / 'gs_cleaned.usdc')
        with self.assertRaisesRegex(ConfigError, 'invalid directory name'):
            r.result_dir('../pass_0005')
        with self.assertRaisesRegex(ConfigError, 'runtime.output_root: overlaps the read-only runs root'):
            load_config(self.root, environ=env, overrides={'runtime': {'output_root': 'shared'}})

    def test_resolved_roots_use_repo_relative_paths_when_possible(self):
        runtime = load_config(self.root, environ={}).as_dict()['runtime']
        self.assertEqual({k: runtime[k] for k in ('runs_root', 'output_root', 'lab_assets_root', 'source_scan_root')},
                         dict(runs_root='runs', output_root='runs', lab_assets_root='assets/environments',
                              source_scan_root='assets/environments'))
        external = Path(self.enterContext(tempfile.TemporaryDirectory()))
        cfg = load_config(self.root, environ={}, overrides={'runtime': {
            'runs_root': str(self.root / 'recordings'), 'output_root': str(external),
        }})
        self.assertEqual(cfg.as_dict()['runtime']['runs_root'], 'recordings')
        self.assertEqual(cfg.as_dict()['runtime']['output_root'], external.as_posix())

    def test_calibration_required_and_checked_against_existing_scene_data(self):
        baseline = load_scene_calibration(ROOT)
        scene = json.loads((ROOT / 'assets' / 'portal_scene.json').read_text(encoding='utf-8'))
        # The tracked scene asset must contain exactly the configured instruments (exact key set and values).
        check_scene_calibration(scene['sensors'], baseline)
        from sim.scene_builder.portal.placement import place_all, calibration_record
        cfg = load_config(environ={}).as_dict()
        check_scene_calibration({p.id: calibration_record(p) for p in place_all(cfg['portal'], cfg['sensors'])}, baseline)
        (self.root / 'config' / 'scene' / 'scene_calibration.json').unlink()
        with self.assertRaisesRegex(ConfigError, 'scene_calibration.json'):
            load_scene_calibration(self.root)
        shifted = copy.deepcopy(baseline)
        shifted['lidar_left']['origin'][2] += 0.01
        with self.assertRaisesRegex(ConfigError, r'scene\.sensors\.lidar_left\.origin: differs'):
            check_scene_calibration(shifted, baseline)


class EnvironmentParsing(unittest.TestCase):
    def test_bool_and_optional_runtime_keys(self):
        for raw, want in (('1', True), ('true', True), ('ON', True), ('0', False), ('false', False), ('off', False)):
            self.assertIs(load_config(environ={'PORTAL_SIM_PROFILING_ENABLED': raw}).runtime.profiling.enabled, want, raw)
        with self.assertRaisesRegex(ConfigError, 'runtime.profiling.enabled'):
            load_config(environ={'PORTAL_SIM_PROFILING_ENABLED': 'maybe'})
        self.assertEqual(load_config(environ={'PORTAL_SIM_PROFILING_SESSION': 'abc'}).runtime.profiling.session, 'abc')
        self.assertEqual(load_config(environ={'PORTAL_SIM_LIVE_PORT': '9001'}).runtime.live.port, 9001)


class ExperimentFiles(unittest.TestCase):
    """experiments/*.yaml is read through the same loader."""

    def test_experiment_yaml_loads_through_config_loader(self):
        exp = load_experiment_yaml(ROOT / 'experiments' / 'icp_comparison.yaml')
        names = [m['name'] for m in exp['methods']]
        self.assertIn('ours_numpy', names)
        self.assertIn('kiss_merged_v002_extdeskew', names)
        self.assertIn('small_gicp_map_4t', names)
        self.assertIn('small_plane_icp_map_4t', names)
        self.assertGreaterEqual(len(exp['stress_cases']), 5)
