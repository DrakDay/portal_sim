"""P2 scene layer: pure geometry, sensor placement from config, path conventions and config validation (no Isaac)."""
from __future__ import annotations

import ast
import copy
import json
import os
import shutil
import sys
import tempfile
import unittest
from pathlib import Path
from typing import get_args

import numpy as np

from portal_core.config import ConfigError, load_config
from portal_core.calibration.scene_baseline import check_scene_calibration, load_scene_calibration
from portal_core.config.schema.sensors import SUPPORTED_MOUNTS, Mount, SensorType
from sim.scene_builder.authoring.geometry import ear_clip, quat_rpy_deg_wxyz, rotmat_rpy_deg
from sim.scene_builder.cart import frozen_asset
from sim.scene_builder.portal.placement import MOUNTS, calibration_record, place, place_all
from sim.scene_builder.authoring.prim_paths import ScenePaths

ROOT = Path(__file__).resolve().parents[1]


def signed_area(poly):
    return 0.5 * sum(poly[i - 1][0] * poly[i][1] - poly[i][0] * poly[i - 1][1] for i in range(len(poly)))


def quat_matrix(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class GeometryTests(unittest.TestCase):
    def check_triangulation(self, poly):
        tris = ear_clip(poly)
        self.assertEqual(len(tris), len(poly) - 2)
        self.assertEqual(sorted({i for t in tris for i in t}), list(range(len(poly))))
        areas = [signed_area([poly[i] for i in t]) for t in tris]
        self.assertTrue(all(a > 0 for a in areas), areas)                    # CCW output for either input winding
        self.assertAlmostEqual(sum(areas), abs(signed_area(poly)), places=12)

    def test_ear_clip_convex_concave_and_winding(self):
        square = [(0, 0), (1, 0), (1, 1), (0, 1)]
        l_shape = [(0, 0), (2, 0), (2, 1), (1, 1), (1, 2), (0, 2)]
        for poly in (square, square[::-1], l_shape, l_shape[::-1]):
            with self.subTest(poly=poly):
                self.check_triangulation(poly)

    def test_ear_clip_rail_profile_outline(self):
        head, foot, web, h, ht, ft = 0.038, 0.045, 0.007, 0.13, 0.018, 0.015
        outline = [(-head, 0), (head, 0), (head, -ht), (web, -ht), (web, -h + ft), (foot, -h + ft),
                   (foot, -h), (-foot, -h), (-foot, -h + ft), (-web, -h + ft), (-web, -ht), (-head, -ht)]
        self.check_triangulation(outline)

    def test_ear_clip_rejects_polygon_without_ears(self):
        with self.assertRaisesRegex(ValueError, 'not simple'):
            ear_clip([(0, 0), (1, 0), (2, 0), (3, 0)])            # degenerate: no strictly convex vertex

    def test_rotmat_conventions(self):
        np.testing.assert_allclose(rotmat_rpy_deg(0, 90, 0) @ [1, 0, 0], [0, 0, -1], atol=1e-15)   # rgb_top looks down
        np.testing.assert_allclose(rotmat_rpy_deg(0, 0, -90) @ [1, 0, 0], [0, -1, 0], atol=1e-15)  # left post looks -Y
        np.testing.assert_allclose(rotmat_rpy_deg(90, 0, 0) @ [0, 1, 0], [0, 0, 1], atol=1e-15)
        r, p, y = 10.0, -20.0, 30.0
        rx, ry, rz = rotmat_rpy_deg(r, 0, 0), rotmat_rpy_deg(0, p, 0), rotmat_rpy_deg(0, 0, y)
        np.testing.assert_allclose(rotmat_rpy_deg(r, p, y), rz @ ry @ rx, atol=1e-15)          # fixed-axis Z-Y-X

    def test_quaternion_matches_rotation_matrix(self):
        rng = np.random.default_rng(7)
        for r, p, y in rng.uniform(-180, 180, (50, 3)):
            q = np.array(quat_rpy_deg_wxyz(r, p, y))
            self.assertAlmostEqual(float(np.linalg.norm(q)), 1.0, places=12)
            m = rotmat_rpy_deg(r, p, y)
            np.testing.assert_allclose(quat_matrix(*q), m, atol=1e-12)
            self.assertAlmostEqual(float(np.linalg.det(m)), 1.0, places=12)


class PlacementTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(environ={}).as_dict()

    def test_configured_instruments_match_calibration_baseline(self):
        placements = place_all(self.cfg['portal'], self.cfg['sensors'])
        self.assertEqual([p.id for p in placements], [i['id'] for i in self.cfg['sensors']['instances']])
        check_scene_calibration({p.id: calibration_record(p) for p in placements}, load_scene_calibration(ROOT))

    def test_instrument_set_comes_from_config(self):
        sensors = copy.deepcopy(self.cfg['sensors'])
        sensors['instances'] = [i for i in sensors['instances'] if i['type'] != 'acoustic']
        placements = place_all(self.cfg['portal'], sensors)
        self.assertEqual(len(placements), len(sensors['instances']))
        with self.assertRaisesRegex(ConfigError, 'sensor names differ'):
            check_scene_calibration({p.id: calibration_record(p) for p in placements}, load_scene_calibration(ROOT))

    def test_right_side_mirrors_left(self):
        by_id = {p.id: p for p in place_all(self.cfg['portal'], self.cfg['sensors'])}
        for kind in ('lidar', 'thermal', 'acoustic'):
            left, right = by_id[f'{kind}_left'], by_id[f'{kind}_right']
            self.assertEqual(right.rpy_deg[2], -left.rpy_deg[2])
            self.assertAlmostEqual(left.origin[0], right.origin[0], places=12)       # same position along the track

    def test_every_type_and_mount_has_a_builder(self):
        self.assertEqual(set(MOUNTS), set(get_args(Mount)))
        self.assertEqual(set(SUPPORTED_MOUNTS), set(get_args(Mount)))
        self.assertEqual(set().union(*SUPPORTED_MOUNTS.values()), set(get_args(SensorType)))
        tree = ast.parse((ROOT / 'sim/scene_builder/portal/instruments.py').read_text(encoding='utf-8'))
        registered = {d.args[0].value for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) for d in n.decorator_list
                      if isinstance(d, ast.Call) and getattr(d.func, 'id', '') == 'sensor_type'}
        self.assertEqual(registered, set(get_args(SensorType)))


    def test_every_supported_combination_places(self):
        """Config validation accepts exactly what the placement code can build (review finding 1)."""
        for mount_name, types in SUPPORTED_MOUNTS.items():
            for sensor_type in sorted(types):
                for side in (('left', 'right') if mount_name == 'post_inner_face' else (None,)):
                    inst = dict(id=f'{sensor_type}_x', type=sensor_type, mount=mount_name, side=side, frame='portal/x')
                    with self.subTest(inst=inst):
                        p = place(self.cfg['portal'], self.cfg['sensors'], inst)
                        self.assertTrue(np.isfinite(p.origin).all())


class ScenePathTests(unittest.TestCase):
    def test_default_paths_keep_the_usd_contract(self):
        paths = ScenePaths.from_config(load_config(environ={}).as_dict()['scene']['paths'])
        self.assertEqual(paths.sensor_body('lidar_left'), '/World/Portal/sensors/lidar_left/body')
        self.assertEqual(paths.sensor_camera('rgb_top'), '/World/Portal/sensors/rgb_top/camera')
        self.assertEqual(paths.cart_component, '/World/Cart/test')
        self.assertEqual(paths.cart_component_name, 'test')
        self.assertEqual(paths.lidar_proxy_room(), '/World/LidarProxy/room')
        self.assertEqual(paths.environment_room(), '/World/Environment/room')

    def test_portal_scene_compatibility_view(self):
        resolved = load_config(environ={}).as_dict()
        self.assertIs(resolved['portal']['scene'], resolved['scene'])       # evaluation/m1_lidar.py until P3


class SceneConfigValidationTests(unittest.TestCase):
    def setUp(self):
        self.instances = copy.deepcopy(load_config(environ={}).as_dict()['sensors']['instances'])

    def expect(self, overrides, message):
        with self.assertRaisesRegex(ConfigError, message):
            load_config(environ={}, overrides=overrides)

    def test_instance_rules(self):
        bad_frame = copy.deepcopy(self.instances)
        bad_frame[1]['frame'] = 'portal/lidar_x'
        self.expect({'sensors': {'instances': bad_frame}}, r'sensors\.instances\.1\.frame: expected portal/rgb_left')
        duplicate = self.instances + [dict(self.instances[0])]
        self.expect({'sensors': {'instances': duplicate}}, 'duplicate instrument id')
        no_side = copy.deepcopy(self.instances)
        del no_side[3]['side']
        self.expect({'sensors': {'instances': no_side}}, r'sensors\.instances\.3\.side: required')
        self.expect({'sensors': {'instances': []}}, r'sensors\.instances: expected at least one item')
        unknown = copy.deepcopy(self.instances)
        unknown[0]['type'] = 'radar'
        self.expect({'sensors': {'instances': unknown}}, r'sensors\.instances\.0\.type: expected one of')
        rgb_on_post = copy.deepcopy(self.instances)
        rgb_on_post[0].update(mount='post_inner_face', side='left')
        self.expect({'sensors': {'instances': rgb_on_post}},
                    r"sensors\.instances\.1: same type, mount and side as sensors\.instances\.0")
        thermal_on_beam = copy.deepcopy(self.instances)
        thermal_on_beam[5].update(mount='beam_underside', side=None)
        self.expect({'sensors': {'instances': thermal_on_beam}},
                    r"sensors\.instances\.5\.mount: beam_underside cannot place type 'thermal'")
        same_pose = self.instances + [dict(self.instances[1], id='lidar_spare', frame='portal/lidar_spare')]
        self.expect({'sensors': {'instances': same_pose}}, r'sensors\.instances\.9: same type, mount and side as sensors\.instances\.1')
        no_rgb = [i for i in self.instances if i['type'] != 'rgb']
        self.assertEqual(len(load_config(environ={}, overrides={'sensors': {'instances': no_rgb}}).sensors.instances), 6)
        no_lidar = [i for i in self.instances if i['type'] != 'lidar']
        self.expect({'sensors': {'instances': no_lidar}}, 'capture.lidar.sides: expected unique configured LiDAR sides')

    def test_path_rules(self):
        self.expect({'scene': {'paths': {'cart': '/Elsewhere/Cart'}}}, r'scene\.paths\.cart: must be under /World')
        for component in ('/World/Other/test', '/World/Cart/nested/test'):
            self.expect({'scene': {'paths': {'cart_component': component}}},
                        r'scene\.paths\.cart_component: must be a direct child of scene\.paths\.cart')
        renamed = load_config(environ={}, overrides={'scene': {'paths': {'cart_component': '/World/Cart/mesh'}}})
        self.assertEqual(ScenePaths.from_config(renamed.as_dict()['scene']['paths']).cart_component_name, 'mesh')
        self.expect({'scene': {'paths': {'lights': 'World/Lights'}}}, r'scene\.paths\.lights: invalid USD prim path')
        self.expect({'scene': {'camera_hidden_paths': ['/Other/Rails']}}, r"scene\.camera_hidden_paths: '/Other/Rails' must be under")
        self.expect({'scene': {'shadow_excluded_paths': ['/Other/LidarProxy']}}, r"scene\.shadow_excluded_paths: '/Other/LidarProxy' must be under")
        self.expect({'scene': {'shadow_excluded_paths': ['World/LidarProxy']}}, r"scene\.shadow_excluded_paths: invalid USD prim path")
        self.assertEqual(load_config(environ={}, overrides={'scene': {'shadow_excluded_paths': []}}).scene.shadow_excluded_paths, ())
        with tempfile.TemporaryDirectory() as tmp:          # overrides merge mappings, so remove the key in a copy
            shutil.copytree(ROOT / 'config', Path(tmp) / 'config')
            scene = load_config(tmp, environ={}).files['scene']
            text = scene.read_text(encoding='utf-8')
            scene.write_text('\n'.join(l for l in text.splitlines() if not l.strip().startswith('acoustic:')), encoding='utf-8')
            with self.assertRaisesRegex(ConfigError, r"scene\.display_colors\.sensor: missing colours for \['acoustic'\]"):
                load_config(tmp, environ={})


class CartSourceTests(unittest.TestCase):
    """Drift signature of the frozen cart (review finding 3) and its component path (finding 2)."""

    def setUp(self):
        self.app = load_config(environ={})
        self.cfg = self.app.as_dict()

    def hashes(self, cfg):
        return frozen_asset.cart_source_hashes(ROOT, self.app.files['cart_model'], cfg)

    def test_signature_covers_every_cart_input(self):
        base = self.hashes(self.cfg)
        self.assertEqual(set(base), {'cart_model.yaml', 'cart_inputs', 'cart_refinement.py', 'scene/cart.py',
                                     'usd_geom.py', 'geometry.py'})
        red = load_config(environ={}, overrides={'scene': {'display_colors': {'red': [0.6, 0.1, 0.1]}}}).as_dict()
        derived = copy.deepcopy(self.cfg)
        derived['cart_model']['wheel']['center_y'] += 0.001          # portal.rail.gauge feeds the wheel position
        splat = copy.deepcopy(self.cfg)
        sidecar = json.loads((ROOT / 'assets/lab/projectroom_gs_cart_only.json').read_text(encoding='utf-8'))
        sidecar['hollow_cart'][0]['max'][2] += 0.01                  # different cart splat selection -> other bake
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'cart_only.usdc'
            out.with_suffix('.json').write_text(json.dumps(sidecar), encoding='utf-8')
            splat['lab_room']['cart_display']['output'] = str(out)
            changed = {name: self.hashes(cfg) for name, cfg in (('red', red), ('derived', derived), ('splat', splat))}
        for name, h in changed.items():
            with self.subTest(change=name):
                self.assertNotEqual(h['cart_inputs'], base['cart_inputs'])
                self.assertEqual({k: v for k, v in h.items() if k != 'cart_inputs'},
                                 {k: v for k, v in base.items() if k != 'cart_inputs'})
        lights = load_config(environ={}, overrides={'scene': {'dome_light_intensity': 700.0}}).as_dict()
        self.assertEqual(self.hashes(lights), base)                  # unrelated scene settings do not mark the cart stale

    def test_signature_is_independent_of_asset_roots(self):
        with tempfile.TemporaryDirectory() as tmp:
            shutil.copytree(ROOT / 'assets/lab', Path(tmp) / 'lab', ignore=shutil.ignore_patterns('*.usdc'))
            moved = load_config(environ={'PORTAL_SIM_LAB_ASSETS_ROOT': str(Path(tmp) / 'lab')}).as_dict()
            self.assertEqual(self.hashes(moved), self.hashes(self.cfg))

    def test_frozen_reference_target(self):
        prims = {'/World/Cart/test'}
        target = frozen_asset.frozen_reference_target
        self.assertEqual(target('a.usd', None, '/World/Cart/test', prims.__contains__), '/World/Cart/test')   # legacy asset
        self.assertEqual(target('a.usd', '/World/Cart/test', '/World/Cart/mesh', prims.__contains__), '/World/Cart/test')
        with self.assertRaisesRegex(frozen_asset.CartAssetError, r"no cart component prim '/World/Cart/mesh'.*--rebuild-cart"):
            target('a.usd', None, '/World/Cart/mesh', prims.__contains__)


def _load_pxr():
    """Import pxr without starting Kit (uses Isaac Sim's bundled omni.usd.libs when present)."""
    try:
        from pxr import Sdf, Usd, UsdGeom, UsdLux
        return Sdf, Usd, UsdGeom, UsdLux
    except ModuleNotFoundError:
        extscache = Path(sys.executable).resolve().parents[2] / 'extscache'
        libs = sorted(extscache.glob('omni.usd.libs-*')) if extscache.is_dir() else []
        if not libs:
            return None
        lib = libs[0]
        if hasattr(os, 'add_dll_directory') and (lib / 'bin').is_dir():
            os.add_dll_directory(str(lib / 'bin'))
        if str(lib) not in sys.path:
            sys.path.insert(0, str(lib))
        from pxr import Sdf, Usd, UsdGeom, UsdLux
        return Sdf, Usd, UsdGeom, UsdLux


class ShadowLinkTests(unittest.TestCase):
    """Layered-USD regression: session-layer overrides of scene.shadow_excluded_paths must replace baked exclusions."""

    def test_session_layer_override_replaces_and_clears_baked_exclusions(self):
        pxr = _load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr
        from sim.scene_builder.visibility import exclude_from_light_shadows

        defaults = list(load_config(environ={}).scene.shadow_excluded_paths)
        self.assertGreaterEqual(len(defaults), 2)

        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, '/World')
        UsdGeom.Scope.Define(stage, '/World/Lights')
        dome = UsdLux.DomeLight.Define(stage, '/World/Lights/dome').GetPrim()
        sun = UsdLux.DistantLight.Define(stage, '/World/Lights/sun').GetPrim()
        for p in defaults:
            UsdGeom.Xform.Define(stage, p)

        def targets_and_included(prim):
            coll = UsdLux.LightAPI(prim).GetShadowLinkCollectionAPI()
            q = coll.ComputeMembershipQuery()
            return [str(t) for t in coll.GetExcludesRel().GetTargets()], {p: q.IsPathIncluded(Sdf.Path(p)) for p in defaults}

        # Root layer: bake default exclusions.
        self.assertEqual(exclude_from_light_shadows(stage, '/World/Lights', defaults), 2)
        for light in (dome, sun):
            tgts, inc = targets_and_included(light)
            self.assertEqual(tgts, defaults)
            self.assertTrue(all(not v for v in inc.values()), inc)

        # Session layer: narrow to a single excluded path (must remove the other baked targets).
        narrow = [defaults[0]]
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            self.assertEqual(exclude_from_light_shadows(stage, '/World/Lights', narrow), 2)
        for light in (dome, sun):
            tgts, inc = targets_and_included(light)
            self.assertEqual(tgts, narrow)
            self.assertFalse(inc[defaults[0]])
            self.assertTrue(all(inc[p] for p in defaults[1:]), inc)

        # Session layer: empty list must clear all baked exclusions.
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            self.assertEqual(exclude_from_light_shadows(stage, '/World/Lights', []), 2)
        for light in (dome, sun):
            tgts, inc = targets_and_included(light)
            self.assertEqual(tgts, [])
            self.assertTrue(all(inc.values()), inc)


if __name__ == '__main__':
    unittest.main()


class PortableTrackedAssets(unittest.TestCase):
    """Review M2-R2 N1: tracked assets and config carry no machine-specific absolute paths."""

    # Drive letter (C:/, C:\\), UNC share at a string start (raw or JSON-escaped), common POSIX home/temp roots.
    DRIVE = __import__('re').compile(rb'(?<![A-Za-z0-9])[A-Za-z]:[\\/]|(?:^|(?<=["\'\s=]))(?:\\\\){1,2}[A-Za-z0-9]'
                                     rb'|(?<![\w.])/(?:home|Users|mnt|tmp|var)/')

    def tracked(self):
        import subprocess
        try:
            out = subprocess.run(['git', 'ls-files', 'config', 'assets'], cwd=ROOT, capture_output=True, text=True,
                                 timeout=30, check=True).stdout.split()
        except (OSError, subprocess.SubprocessError):
            out = [str(p.relative_to(ROOT)) for d in ('config', 'assets') for p in (ROOT / d).rglob('*') if p.is_file()]
        return [ROOT / f for f in out if Path(f).suffix.lower() in ('.json', '.yaml', '.yml', '.usda', '.usd', '.txt')]

    def test_no_absolute_or_drive_letter_paths(self):
        files = self.tracked()
        self.assertIn(ROOT / 'assets' / 'portal_scene.usd', files)
        offenders = []
        for path in files:
            data = path.read_bytes()
            for m in self.DRIVE.finditer(data):
                offenders.append(f'{path.relative_to(ROOT).as_posix()}@{m.start()}: {data[max(0, m.start() - 30):m.end() + 30]!r}')
        self.assertEqual(offenders, [])

    def test_scene_sidecar_references_and_roots_are_repository_relative(self):
        info = json.loads((ROOT / 'assets' / 'portal_scene.json').read_text(encoding='utf-8'))
        refs = info['asset_references']
        self.assertTrue(refs)
        self.assertTrue(all(r.startswith('./') for r in refs), refs)
        self.assertIn('./source/projectroom/cameras.usda', refs)
        runtime = info['resolved_config']['runtime']
        for key in ('runs_root', 'output_root', 'lab_assets_root', 'source_scan_root'):
            self.assertFalse(Path(runtime[key]).is_absolute() or Path(runtime[key]).anchor, (key, runtime[key]))
        self.assertEqual(info['resolved_config']['lab_room']['source']['dir'], 'assets/source/projectroom')
        self.assertIn('max_consecutive_bad_frames', info['resolved_config']['capture']['rgb_io'])

    def test_builder_writes_logical_paths_when_roots_point_elsewhere(self):
        from sim.scene_builder.context import make_context
        elsewhere = Path(self.enterContext(tempfile.TemporaryDirectory()))
        (elsewhere / 'src').mkdir()
        (elsewhere / 'lab').mkdir()
        cfg = load_config(ROOT, environ={}, overrides={'runtime': {
            'source_scan_root': str(elsewhere / 'src'), 'lab_assets_root': str(elsewhere / 'lab')}})
        ctx = make_context(ROOT, cfg)
        self.assertTrue(ctx.in_repo)
        self.assertEqual(ctx.rel(elsewhere / 'src' / 'projectroom' / 'cameras.usda'), './source/projectroom/cameras.usda')
        self.assertEqual(ctx.rel(elsewhere / 'lab' / 'room_lidar_proxy.usdc'), './lab/room_lidar_proxy.usdc')
        self.assertEqual(ctx.rel(ROOT / 'assets' / 'cart' / 'rail_cart.usd'), './cart/rail_cart.usd')
        portable = ctx.portable_cfg()
        self.assertEqual(portable['runtime']['source_scan_root'], 'assets/source')
        self.assertEqual(portable['runtime']['lab_assets_root'], 'assets/lab')
        self.assertEqual(portable['lab_room']['source']['dir'], 'assets/source/projectroom')
        self.assertNotIn(elsewhere.as_posix(), json.dumps(portable))
        self.assertIn(elsewhere.as_posix(), json.dumps(ctx.cfg))       # the build itself still reads the real roots
