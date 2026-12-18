"""config/*.yaml is read in one place, and every schema field has a consumer or is recorded."""
from __future__ import annotations

import ast
import unittest
from dataclasses import is_dataclass
from typing import Annotated, get_args, get_origin, get_type_hints

from portal_core.config import Config, load_config
from sim.acquisition.lidar.rtx_attributes import rtx_range_attributes
from tests.fixtures.repository import ROOT


SCANNED = ('portal_core', 'sim', 'synth', 'fusion', 'evaluation', 'backend', 'tools', 'tests')
# The loader's own tests write YAML into a temporary copy of config/ to exercise it.
LOADER_TESTS = 'tests/unit/portal_core/config/test_loader.py'


def sources():
    for package in SCANNED:
        for path in sorted((ROOT / package).rglob('*.py')):
            yield path.relative_to(ROOT).as_posix(), ast.parse(path.read_text(encoding='utf-8-sig'))


class SourceContractTests(unittest.TestCase):
    def test_only_loader_can_read_yaml_or_build_yaml_paths(self):
        for path, tree in sources():
            if path in ('portal_core/config/loader.py', LOADER_TESTS):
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
            # Measured rail numbers the extruded rails used to be built from (2026-12-18, see metadata_groups).
            'portal.rail': {'head_width', 'superelevation'},
            'lab_room.source': {'scene', 'collision_proxy', 'scale_check'},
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
