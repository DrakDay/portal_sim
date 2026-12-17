"""P1 configuration contract and non-Isaac integration checks."""
from __future__ import annotations

import ast
import contextlib
import copy
import io
import json
import re
import shutil
import socket
import sys
import tempfile
import threading
import time
import unittest
from dataclasses import FrozenInstanceError, is_dataclass, replace
from pathlib import Path, PureWindowsPath
from typing import Annotated, get_args, get_origin, get_type_hints
from unittest.mock import patch

import numpy as np

from evaluation import m1_lidar
from portal_core import LIDAR_DTYPE, LivePublisher, LiveSource, RunWriter
from portal_core.config import Config, ConfigError, load_config
from portal_core.calibration.scene_baseline import check_scene_calibration, load_scene_calibration
from portal_core.config.schema.runtime import ISAAC_PYTHON_SERVER_PORT
from portal_core.sensors.lidar import resolve_lidar_devices
from sim.scene_builder.environment.signatures import (gaussian_signatures, gaussian_source, room_proxy_signature,
                                                      room_proxy_source)
from sim.acquisition.lidar.rtx_attributes import rtx_range_attributes
from tools import pointcloud_view, run_fusion

ROOT = Path(__file__).resolve().parents[1]
# P0 local-only, excluded scripts were explicitly frozen for the refactor.
LEGACY_HARNESS = {'tests/test_m1_regression.py', 'tests/test_pure_functions.py', 'tools/scene_snapshot.py'}


def sources():
    for package in ('portal_core', 'sim', 'synth', 'fusion', 'evaluation', 'backend', 'gateway', 'tools', 'tests'):
        for path in sorted((ROOT / package).rglob('*.py')):     # includes the sim/scene_builder/ package
            relative = path.relative_to(ROOT).as_posix()
            if relative not in LEGACY_HARNESS and path != Path(__file__) and 'fixtures' not in path.parts:
                yield relative, ast.parse(path.read_text(encoding='utf-8-sig'))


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
        envdir.mkdir()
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

    def test_mistyped_yaml_key_names_full_path(self):
        sensors = self.root / 'config' / 'sensors.yaml'
        source = sensors.read_text(encoding='utf-8-sig')
        sensors.write_text(source.replace('  min_range_m: 0.0', '  min_ragne_m: 0.0'), encoding='utf-8')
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
        sensors = self.root / 'config' / 'sensors.yaml'
        lines = sensors.read_text(encoding='utf-8-sig').splitlines()
        sensors.write_text('\n'.join(line for line in lines if not line.startswith('  min_range_m:')), encoding='utf-8')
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
        self.assertEqual(cfg.as_dict()['lab_room']['source']['dir'], 'shared/scans/projectroom')
        self.assertEqual(cfg.as_dict()['lab_room']['cart_display']['output'], 'session/lab/projectroom_gs_cart_only.usdc')
        with self.assertRaisesRegex(ConfigError, 'overlaps the read-only runs root'):
            r.writable(r.runs / 'pass_0005')
        with self.assertRaisesRegex(ConfigError, 'overlaps the read-only source scan root'):
            r.writable(r.source_scan / 'projectroom')
        with self.assertRaisesRegex(ConfigError, 'invalid directory name'):
            r.result_dir('../pass_0005')
        with self.assertRaisesRegex(ConfigError, 'runtime.output_root: overlaps the read-only runs root'):
            load_config(self.root, environ=env, overrides={'runtime': {'output_root': 'shared'}})

    def test_resolved_roots_use_repo_relative_paths_when_possible(self):
        runtime = load_config(self.root, environ={}).as_dict()['runtime']
        self.assertEqual({k: runtime[k] for k in ('runs_root', 'output_root', 'lab_assets_root', 'source_scan_root')},
                         dict(runs_root='runs', output_root='runs', lab_assets_root='assets/lab', source_scan_root='assets/source'))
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
        (self.root / 'config' / 'scene_calibration.json').unlink()
        with self.assertRaisesRegex(ConfigError, 'scene_calibration.json'):
            load_scene_calibration(self.root)
        shifted = copy.deepcopy(baseline)
        shifted['lidar_left']['origin'][2] += 0.01
        with self.assertRaisesRegex(ConfigError, r'scene\.sensors\.lidar_left\.origin: differs'):
            check_scene_calibration(shifted, baseline)


class SidecarTests(unittest.TestCase):
    def test_resolved_defaults_preserve_existing_asset_signatures(self):
        lab = load_config(environ={}).as_dict()['lab_room']

        def recorded(group: str) -> dict:
            path = ROOT / lab[group]['output']
            return json.loads(path.with_suffix('.json').read_text(encoding='utf-8'))

        cart = recorded('cart_display')
        source = (Path(lab['source']['dir']) / lab['source']['gaussians']).as_posix()
        origin = np.asarray(lab['registration']['origin_in_room'])
        origin[0] += lab['registration']['cart_x_in_portal_frame']
        gaussian = gaussian_signatures(lab, source, cart['source_sha256'], origin.round(6).tolist())
        for kind, group in dict(hollow='hollow_cart', cart_only='cart_display', cleaned='background_cleanup').items():
            with self.subTest(kind=kind):
                sidecar = recorded(group)
                self.assertEqual(gaussian[kind], {key: sidecar[key] for key in gaussian[kind]})
        proxy = recorded('lidar_room_proxy')
        # The checked-in sidecar was created on Windows.
        cleaned = str(PureWindowsPath(lab['background_cleanup']['output']))
        signature, tag = room_proxy_signature(lab, cleaned, proxy['signature']['source_size'], proxy['signature']['source_mtime'])
        self.assertEqual(signature, proxy['signature'])
        self.assertEqual(tag, proxy['tag'])

    def test_signatures_do_not_depend_on_asset_roots(self):
        """P1 fix: shared read-only asset roots outside the checkout must still match the recorded sidecars."""
        tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))
        environ = {'PORTAL_SIM_LAB_ASSETS_ROOT': str(tmp / 'lab'), 'PORTAL_SIM_SOURCE_SCAN_ROOT': str(tmp / 'source')}
        cfg = load_config(environ=environ)
        self.assertTrue(Path(cfg.as_dict()['lab_room']['source']['dir']).is_absolute())   # IO paths follow the roots
        lab = cfg.as_dict(resolve_paths=False)['lab_room']
        recorded = {group: json.loads((ROOT / 'assets/lab' / Path(lab[group]['output']).name).with_suffix('.json')
                                      .read_text(encoding='utf-8'))
                    for group in ('hollow_cart', 'cart_display', 'background_cleanup', 'lidar_room_proxy')}
        origin = np.asarray(lab['registration']['origin_in_room'])
        origin[0] += lab['registration']['cart_x_in_portal_frame']
        gaussian = gaussian_signatures(lab, gaussian_source(ROOT, lab), recorded['cart_display']['source_sha256'],
                                       origin.round(6).tolist())
        for kind, group in dict(hollow='hollow_cart', cart_only='cart_display', cleaned='background_cleanup').items():
            with self.subTest(kind=kind):
                self.assertEqual(gaussian[kind], {key: recorded[group][key] for key in gaussian[kind]})
        proxy = recorded['lidar_room_proxy']
        source = room_proxy_source(ROOT, lab)
        if sys.platform != 'win32':   # the checked-in sidecar was created on Windows
            source = str(PureWindowsPath(source))
        _, tag = room_proxy_signature(lab, source, proxy['signature']['source_size'], proxy['signature']['source_mtime'])
        self.assertEqual(tag, proxy['tag'])


class SourceContractTests(unittest.TestCase):
    def test_only_loader_can_read_yaml_or_build_yaml_paths(self):
        for path, tree in sources():
            if path == 'portal_core/config/loader.py':
                continue
            with self.subTest(path=path):
                for node in ast.walk(tree):
                    if isinstance(node, (ast.Import, ast.ImportFrom)):
                        names = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module]
                        self.assertNotIn('yaml', names)
                    if isinstance(node, ast.Call):
                        func = node.func
                        self.assertFalse(isinstance(func, ast.Attribute) and func.attr == 'safe_load', path)
                        is_path = (isinstance(func, ast.Name) and func.id == 'Path'
                                   or isinstance(func, ast.Attribute) and func.attr == 'joinpath')
                    else:
                        is_path = isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div)
                    if is_path:
                        strings = [n.value.replace('\\', '/') for n in ast.walk(node)
                                   if isinstance(n, ast.Constant) and isinstance(n.value, str)]
                        builds_yaml = any('.yaml' in s or '.yml' in s for s in strings)
                        self.assertFalse(builds_yaml and any('config' in s.split('/') for s in strings), path)

    def test_schema_fields_are_read_or_recorded(self):
        """Operational keys have a consumer. Spec-only keys ride in the manifest snapshot."""
        metadata = {
            'portal.cart': {'model', 'length_x', 'length_x_with_wheels'},
            'portal.cart.motion': {'speed'},
            'portal.rail': {'superelevation'},
            'portal.requested_measurements': {'frame_length', 'wheel_diameter_approx', 'axle_spacing_approx'},
            'sensors.rgb': {'model', 'purpose', 'pixel_format', 'distortion',
                            'coverage_requirement', 'body_length_sweep'},
            'sensors.rgb.sensor': {'chip', 'shutter', 'interface'},
            'sensors.rgb.coverage_requirement': {'across_y', 'along_x'},
            'sensors.lidar': {'model', 'purpose', 'usd_asset', 'vertical_fov_deg', 'range_precision_m', 'range_accuracy_m'},
            'sensors.thermal': {'model', 'purpose', 'spectral_band_um', 'fps', 'netd_mk', 'ifov_mrad',
                                'bit_depth', 'min_focus_m', 'distortion'},
            'sensors.acoustic': {'model', 'purpose', 'sample_rate_hz', 'bit_depth'},
            'sensors.acoustic.array_geometry': {'type', 'pitch_m'},
            'lab_room.source': {'scene', 'collision_proxy', 'scale_check'},
            'lab_room.hollow_cart': {'margin'},
            'presentation': {'jpeg_quality'},
            'presentation.presets.*': {'label'},
        }
        # M3 thermal (T0 2026-12-14): every operational key has landed (T1 synthesis, T2 render_mode, T4 fusion.thermal,
        # T6 temperatures.batch).
        # Measured source data is retained as a group. The loader also checks the gauge used by the wheel.
        metadata_groups = {'lab_room.measured'}
        consumed = set()
        for path, tree in sources():
            if path.startswith(('tests/', 'portal_core/config/schema/')):       # a field's own declaration is no consumer
                continue
            for node in ast.walk(tree):
                if isinstance(node, ast.Constant) and isinstance(node.value, str):
                    consumed.add(node.value)
                elif isinstance(node, ast.Attribute):
                    consumed.add(node.attr)
        cfg = load_config(environ={}).as_dict()
        unused = []

        def visit(kind, path, resolved):
            origin = get_origin(kind)
            args = get_args(kind)
            if is_dataclass(kind) and isinstance(resolved, dict):
                for field, annotation in get_type_hints(kind, include_extras=True).items():
                    key = field.removesuffix('_')
                    if not path and key in ('resources', 'files'):
                        continue
                    self.assertIn(key, resolved, f'{path}.{key}')
                    if not any(path == group or path.startswith(group + '.') for group in metadata_groups):
                        if key not in consumed and key not in metadata.get(path, set()):
                            unused.append(f'{path}.{key}'.lstrip('.'))
                    visit(annotation, f'{path}.{key}'.lstrip('.'), resolved[key])
            elif origin is Annotated:
                visit(args[0], path, resolved)
            elif origin is dict:
                for value in resolved.values():
                    visit(args[1], path + '.*', value)
            elif origin is tuple:
                for value, member in zip(resolved, [args[0]] * len(resolved) if args[-1] is Ellipsis else args):
                    visit(member, path + '.*', value)
            elif args and isinstance(resolved, dict):
                for member in args:
                    if is_dataclass(member):
                        visit(member, path, resolved)

        visit(Config, '', cfg)
        self.assertEqual(sorted(set(unused)), [])
        self.assertTrue(any('resolved_config' in ast.unparse(tree) for name, tree in sources() if name == 'sim/acquisition/session.py'))

    def test_literal_reads_from_config_snapshots_exist(self):
        # The compatibility dictionary is used by Isaac-side code we cannot import in this suite.
        # Check fully qualified literal accesses, including the known section aliases in scene/capture.
        resolved = load_config(environ={}).as_dict()
        aliases = {'CFG': resolved}
        # These scene_builder modules bind config sections to these local names (ctx.portal, ctx.sensors, ...); the other
        # modules of the package use the same short names for other things.
        scene_modules = {'sim/scene_builder/' + m for m in (
            'build.py', 'context.py', 'export.py', 'checks.py', 'track.py', 'visibility.py', 'environment/stage.py',
            'portal/frame.py', 'portal/placement.py', 'portal/instruments.py', 'cart/build.py', 'cart/frozen_asset.py')}
        self.assertTrue(all((ROOT / m).is_file() for m in scene_modules), scene_modules)
        scene = {k: resolved[v] for k, v in dict(P='portal', S='sensors', CM='cart_model', lab='lab_room', sc='scene').items()}
        scene['col'] = resolved['scene']['display_colors']
        lidar = dict(resolved['sensors']['lidar'], sim_attribute_overrides=rtx_range_attributes(resolved['sensors']['lidar']['sim_min_range_m']))
        # sim/acquisition/session.py binds config sections to these local names; sim/acquisition/lidar/returns.py takes them as arguments.
        capture = {'cfg': resolved, 'cap': resolved['capture'], 'cap_lidar': resolved['capture']['lidar'],
                   'lidar_cfg': lidar, 'scene_cfg': resolved['scene']}
        returns = {'capture_lidar': resolved['capture']['lidar'], 'lidar': lidar,
                   'nz': resolved['sensors']['lidar']['range_noise']}
        unknown = object()

        def evaluate(node, bindings):
            if isinstance(node, ast.Name):
                return bindings.get(node.id, unknown)
            if isinstance(node, ast.Subscript):
                base = evaluate(node.value, bindings)
                if isinstance(base, dict) and isinstance(node.slice, ast.Constant):
                    self.assertIn(node.slice.value, base, f'{name}:{node.lineno} {ast.unparse(node)}')
                    return base[node.slice.value]
            return unknown

        for name, tree in sources():
            bindings = aliases | (scene if name in scene_modules else capture if name == 'sim/acquisition/session.py'
                                  else returns if name == 'sim/acquisition/lidar/returns.py'
                                  else {'cfg': resolved} if name == 'tools/audit_scene.py' else {})
            for node in ast.walk(tree):
                if isinstance(node, ast.Subscript):
                    evaluate(node, bindings)


class OfflineProcessingTests(unittest.TestCase):
    def test_device_manifest_and_legacy_precedence(self):
        lidar = load_config(environ={}).as_dict()['sensors']['lidar']
        manifest = {'devices': {
            'lidar_left': {'kind': 'lidar', 'hardware': {'channels': 32, 'min_range_m': 0.3, 'rotation_hz': 20}},
            'lidar_right': {'kind': 'lidar', 'scan_period_ns': 50_000_000, 'sim_variant': 'OS0_REV7_128ch20hz512res'},
        }}
        effective = resolve_lidar_devices(manifest, lidar)
        self.assertEqual(effective['lidar_left'].values['channels'], 32)
        self.assertEqual(effective['lidar_left'].sources['channels'], 'manifest.hardware')
        self.assertEqual(effective['lidar_right'].values['rotation_hz'], 20)
        self.assertEqual(effective['lidar_right'].values['horizontal_resolution'], 512)
        self.assertEqual(effective['lidar_right'].sources['channels'], 'legacy_config_fallback')
        overridden = resolve_lidar_devices(manifest, lidar, override=True)
        self.assertEqual(overridden['lidar_left'].values['channels'], lidar['channels'])
        self.assertEqual(overridden['lidar_left'].sources['min_range_m'], 'config_override')

    def test_replay_entrypoint_writes_results_and_cache_outside_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            read_root, out = root / 'recorded', root / 'derived'
            stream = 'lidar_left'
            pts = np.zeros(2, LIDAR_DTYPE)
            pts['x'], pts['z'], pts['ring'], pts['t'] = [0.2, 0.8], 0.1, [0, 4], [1.0, 1.05]
            device = dict(kind='lidar', native_channels=128,
                          emitter_elevation_deg_attr=np.linspace(44.5, -44.5, 128).tolist(),
                          hardware=dict(channels=32, min_range_m=0.3, rotation_hz=20, horizontal_resolution=512))
            for _ in range(2):
                writer = RunWriter(read_root)
                for i in range(12):
                    t0 = 1 + i * 0.05
                    scan = pts.copy()
                    scan['t'] += t0 - 1
                    writer.write_lidar_scan(stream, scan, t0, t0 + 0.05, {})
                    writer.write_lidar_hits(stream, t0, np.zeros(len(pts), np.uint16))
                writer.write_hit_prims({'0': '/World/Cart/test'})
                writer.finish(dict(
                    streams={stream: dict(kind='lidar')}, devices={stream: dict(device, rings_without_returns=[])},
                    capture_diagnostics=dict(wall_time_s=1, sim_time_s=1, realtime_factor=1, **{
                        stream: dict(scans_dropped_warmup_or_boundary=0, times_monotonic=True, empty_outputs=0)},
                        lidar_bodies=dict(mode='only_self', body_returns={'left': 3}, occluders={}, note='placeholder boxes')),
                    calibration={stream: dict(sensor_to_portal=np.eye(4).tolist())}))
            inputs = {p: p.read_bytes() for p in read_root.rglob('*') if p.is_file()}
            for override, count in ((False, 1), (True, 2)):
                args = ['run_fusion.py', '--replay', 'runs/pass_0002', '--background', 'pass_0001',
                        '--rate', '0', '--quiet', '--output-root', str(out)]
                if override:
                    args.append('--use-current-lidar-config')
                with (patch.dict('os.environ', {'PORTAL_SIM_RUNS_ROOT': str(read_root)}, clear=True),
                      patch.object(sys, 'argv', args), contextlib.redirect_stdout(io.StringIO())):
                    run_fusion.main()
                result = json.loads((out / 'pass_0002' / 'fusion_online_replay_x0' / 'results.json').read_text(encoding='utf-8'))
                self.assertEqual(result['scans'][0]['profile_points'], count)
                self.assertEqual(result['summary']['lidar_config_override'], override)
                config_used = result['resolved_config']
                self.assertEqual(config_used.keys(), {'fusion', 'portal'})
                self.assertEqual(config_used['portal'].keys(), {'cart', 'envelope'})
                self.assertEqual(config_used['portal']['cart'].keys(), {'width_y', 'height'})
                self.assertEqual(result['summary']['lidar_devices'][stream]['sources']['channels'],
                                 'config_override' if override else 'manifest.hardware')
            env = {'PORTAL_SIM_RUNS_ROOT': str(read_root), 'PORTAL_SIM_OUTPUT_ROOT': str(out)}
            with patch.dict('os.environ', env, clear=True), contextlib.redirect_stdout(io.StringIO()):
                with patch.object(sys, 'argv', ['m1_lidar.py', '--cart', 'pass_0002', '--empty', 'pass_0001']):
                    m1_lidar.main()
                with patch.object(sys, 'argv', ['pointcloud_view.py', 'runs/pass_0002', '--use-current-lidar-config']):
                    pointcloud_view.main()
            report = json.loads((out / 'pass_0002/evaluation_m1/report.json').read_text(encoding='utf-8'))
            self.assertEqual(report['rings_and_classes'][stream]['profile_rings'], 32)
            self.assertEqual(report['capture']['body_visibility']['body_returns'], {'left': 3})
            markdown = (out / 'pass_0002/evaluation_m1/report.md').read_text(encoding='utf-8')
            self.assertIn('LiDAR bodies: only_self', markdown)
            self.assertIn('placeholder boxes', markdown)
            self.assertIn('OS0 model', markdown)
            html = (out / 'pass_0002/viewer_hw/pointcloud.html').read_text(encoding='utf-8')
            self.assertIn('"lidar_config_override": true', html)
            self.assertIn('"channels": "config_override"', html)
            self.assertEqual({p: p.read_bytes() for p in read_root.rglob('*') if p.is_file()}, inputs)
            self.assertEqual(len(list((out / 'pass_0001').glob('background_*.npz'))), 2)
            # New capture IDs must leave the recorded passes addressable via the read-only root.
            self.assertEqual(RunWriter(out, reserved_root=read_root).pass_id, 'pass_0003')


class LiveDrainTests(unittest.TestCase):
    def test_close_drains_queued_scans_before_end(self):
        settings = replace(load_config(environ={}).runtime.live, subscriber_poll_s=0.01, drain_timeout_s=2)
        pub = LivePublisher(settings.host, 0, 8, settings=settings)
        self.addCleanup(pub.close)
        port = pub.server.getsockname()[1]
        pub.set_meta({'pass_id': 'pass_live'})
        src = LiveSource(settings.host, port, settings=settings)
        self.addCleanup(src.sock.close)
        self.assertTrue(pub.wait_for_subscriber(1))
        pts = np.zeros(65_536, dtype=LIDAR_DTYPE)
        for i in range(4):
            pub.publish_scan('lidar_left', {'seq': i}, pts)
        close = threading.Thread(target=pub.close)
        close.start()
        got = [scan['entry']['seq'] for scan in src.iter_scans()]
        close.join(3)
        self.assertFalse(close.is_alive())
        self.assertFalse(pub.listener.is_alive())
        self.assertEqual(got, list(range(4)))

    def test_close_bounds_a_stalled_sender(self):
        settings = replace(load_config(environ={}).runtime.live, subscriber_poll_s=0.01, drain_timeout_s=0.15)
        pub = LivePublisher(settings.host, 0, 4, settings=settings)
        self.addCleanup(pub.close)
        pub.set_meta({'pass_id': 'pass_live'})
        src = LiveSource(settings.host, pub.server.getsockname()[1], settings=settings)
        self.addCleanup(src.sock.close)
        self.assertTrue(pub.wait_for_subscriber(1))
        with pub.lock:
            client = pub.clients[0]
            client['sock'].setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
        pts = np.zeros(262_144, dtype=LIDAR_DTYPE)
        pub.publish_scan('lidar_left', {'seq': 1}, pts)
        began = time.monotonic()
        pub.close()
        # Liveness, not performance: close() must not block on a stalled subscriber (drain_timeout_s 0.15 s). The bound
        # only has to separate "returned" from "hung", so it is generous enough for a loaded machine.
        self.assertLess(time.monotonic() - began, 10.0)
        client['thread'].join(10.0)
        self.assertFalse(client['thread'].is_alive())


if __name__ == '__main__':
    unittest.main()
