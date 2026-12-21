"""config/*.yaml is read in one place, and every schema field has a consumer or is recorded."""
from __future__ import annotations

import ast
import unittest
from dataclasses import is_dataclass
from typing import Annotated, get_args, get_origin, get_type_hints

from portal_core.config import Config, load_config
from sim.acquisition.lidar.rtx_attributes import rtx_range_attributes
from tests.fixtures.repository import ROOT


SCANNED = ('portal_core', 'sim', 'synth', 'fusion', 'decision', 'orchestration', 'evaluation', 'backend', 'tools', 'tests')
# Tests that are ABOUT specific configuration files, and so must name them. The loader's own tests write
# YAML into a temporary copy of config/ to exercise it; the fast_smoke test reads that one overlay's text
# to check which sections it touches. They may name the files -- they still may not PARSE them, which the
# yaml import and safe_load checks below continue to enforce everywhere.
LOADER_TESTS = 'tests/unit/portal_core/config/test_loader.py'
CONFIG_FILE_TESTS = (LOADER_TESTS, 'tests/unit/portal_core/config/test_fast_smoke_env.py')


def sources():
    for package in SCANNED:
        for path in sorted((ROOT / package).rglob('*.py')):
            yield path.relative_to(ROOT).as_posix(), ast.parse(path.read_text(encoding='utf-8-sig'))


class SourceContractTests(unittest.TestCase):
    def test_only_loader_can_read_yaml_or_build_yaml_paths(self):
        for path, tree in sources():
            if path == 'portal_core/config/loader.py':
                continue
            # These may NAME a config file; they still may not parse one, so the yaml checks run on them
            # and only the path-building check is skipped.
            may_name_config_files = path in CONFIG_FILE_TESTS
            with self.subTest(path=path):
                for node in ast.walk(tree):
                    if isinstance(node, (ast.Import, ast.ImportFrom)):
                        names = [a.name for a in node.names] if isinstance(node, ast.Import) else [node.module]
                        self.assertNotIn('yaml', names)
                    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
                        self.assertNotEqual(node.func.attr, 'safe_load', path)
                    if may_name_config_files:
                        continue
                    if isinstance(node, ast.Call):
                        func = node.func
                        is_path = (isinstance(func, ast.Name) and func.id == 'Path'
                                   or isinstance(func, ast.Attribute) and func.attr == 'joinpath')
                    else:
                        is_path = isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div)
                    if is_path:
                        strings = [n.value.replace('\\', '/') for n in ast.walk(node)
                                   if isinstance(n, ast.Constant) and isinstance(n.value, str)]
                        builds_yaml = any('.yaml' in s or '.yml' in s for s in strings)
                        self.assertFalse(builds_yaml and any('config' in s.split('/') for s in strings), path)

    def test_robot_payload_code_never_reads_the_portal_rgb_block(self):
        """The robot's cameras are not the portal's. Each device reads its own configuration section.

        Until 2026-12-19 every camera read `sensors.rgb.video` for its recording settings, so the three
        Basler cameras' 2x2 binned 1224x1024 was applied to the 640x480 portal thermal heads and to the
        robot's 1920x1080 PTZ head, and turning the portal RGB video off turned all of them off. Nothing
        in the code said so; it only showed up in the recorded MP4s.

        The one legal reader is portal_core's video resolver, which is handed a single stream's block and
        that stream's own native resolution, so it cannot reach another device's values.
        """
        watched = ('sim/scene_builder/robot/', 'sim/liveview/mission_phase.py', 'sim/acquisition/thermal.py')
        allowed = ('portal_core/config/video.py',)
        for path, tree in sources():
            if not path.startswith(watched) or path in allowed:
                continue
            with self.subTest(path=path):
                for node in ast.walk(tree):
                    # sensors['rgb'] / ...['sensors']['rgb']
                    if isinstance(node, ast.Subscript):
                        key = node.slice
                        if isinstance(key, ast.Constant) and key.value == 'rgb':
                            source = ast.unparse(node)
                            self.assertNotIn("['sensors']", source,
                                             f'{path}: reads the portal RGB block; read this device\'s own section')
                            self.assertFalse(source.startswith('sensors['),
                                             f'{path}: reads the portal RGB block; read this device\'s own section')
                    # sensors.rgb / cfg.sensors.rgb
                    if isinstance(node, ast.Attribute) and node.attr == 'rgb':
                        value = node.value
                        if isinstance(value, ast.Attribute) and value.attr == 'sensors':
                            self.fail(f'{path}: reads sensors.rgb; the payload has sensors.ptz.rgb')
                        if isinstance(value, ast.Name) and value.id == 'sensors':
                            self.fail(f'{path}: reads sensors.rgb; the payload has sensors.ptz.rgb')

    def test_thermal_projection_does_not_inherit_the_rgb_colouriser(self):
        """fusion.projection is resolved per modality; neither block is passed as the other's fallback.

        ThermalMapper was constructed with `projection_cfg=rc`, the RGB colouriser's whole block, and read
        the eight projection keys out of it as a fallback. Changing the RGB colouring silently changed the
        thermal projection, with nothing in the configuration to show the two were linked (2026-12-19).

        Since Commit 3.2 (2026-12-20) the stages are built by fusion/stages.py build_stages, so that is
        where the shared block is read and handed to each one; fusion/online.py no longer names either
        modality's configuration at all.
        """
        source = (ROOT / 'fusion' / 'stages.py').read_text(encoding='utf-8-sig')
        self.assertIn("fusion_cfg['projection']", source, 'the shared block must be read explicitly')
        online = (ROOT / 'fusion' / 'online.py').read_text(encoding='utf-8-sig')
        for text in (source, online):
            self.assertNotIn('projection_cfg=rc', text, "the RGB colouriser's block is not a projection source")
        # Every stage is built from one loop that passes the shared block, so no stage can be handed a
        # different one: there is exactly one `factory(...)` call in build_stages.
        tree = ast.parse(source)
        builder = next(n for n in ast.walk(tree)
                       if isinstance(n, ast.FunctionDef) and n.name == 'build_stages')
        factory_calls = [n for n in ast.walk(builder)
                         if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'factory']
        self.assertEqual(len(factory_calls), 1, 'build_stages must construct every stage the same way')
        kwargs = {kw.arg for kw in factory_calls[0].keywords}
        self.assertIn('projection_cfg', kwargs, 'the shared block reaches every stage')
        mapping = (ROOT / 'fusion' / 'thermal' / 'mapping.py').read_text(encoding='utf-8-sig')
        self.assertIn('resolve_projection(', mapping)
        # The old key-by-key fallback loop is what made the inheritance invisible.
        self.assertNotIn('elif projection_cfg is not None and k in projection_cfg', mapping)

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
            # Measured rail numbers the extruded rails used to be built from (2026-12-18, see metadata_groups).
            'portal.rail': {'head_width', 'superelevation'},
            'lab_room.source': {'scene', 'scale_check'},
            'lab_room.hollow_cart': {'margin'},
            'presentation': {'jpeg_quality'},
            'presentation.presets.*': {'label'},
        }
        # Measured source data is retained as a group. The loader also checks the gauge used by the wheel.
        # portal.portal and portal.rail.profile joined them on 2026-12-18: the posts, beam, arch plates and
        # rail cross-section used to be extruded by track.py and portal/frame.py, which the unified room
        # mesh replaced. The numbers are the measured rig and stay recorded in every manifest -- the
        # clearance checks, the browser's 3D view and the waypoint rules still read parts of them.
        metadata_groups = {'lab_room.measured', 'portal.portal', 'portal.rail.profile'}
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
            'build.py', 'context.py', 'export.py', 'checks.py', 'visibility.py', 'environment/stage.py',
            'environment/room_unified.py', 'portal/placement.py', 'portal/instruments.py',
            'cart/build.py', 'cart/frozen_asset.py')}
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
