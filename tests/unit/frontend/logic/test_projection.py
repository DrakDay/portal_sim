"""frontend/logic/projection.js under Node: the same camera model as portal_core/calibration."""
from __future__ import annotations

import json
import unittest

import numpy as np

from portal_core.calibration.pinhole import project_point
from portal_core.calibration.presentation import all_presentation_presets_calibration, presentation_camera_calibration
from portal_core.config import load_config
from portal_core.sensors import thermal as th
from tests.fixtures.node import run_node
from tests.fixtures.repository import CFG, ROOT


class ViewerProjectionJsTests(unittest.TestCase):
    def test_js_projection_matches_python_across_all_presets(self):
        pc = CFG.as_dict()['presentation']
        cams = all_presentation_presets_calibration(pc)
        test_pts = [[0.0, 0.0, 0.15], [0.35, 0.42, 0.26], [-0.30, -0.40, 0.05], [0.0, 0.833, 1.084]]
        expected = {}
        for name, cam in cams.items():
            expected[name] = [project_point(pt, cam) for pt in test_pts]
        script = r"""
const P = require(process.argv[1]);
const payload = JSON.parse(process.argv[2]);
const out = {};
for (const [name, cam] of Object.entries(payload.cams)) {
  out[name] = payload.pts.map(pt => {
    const h = P.projectPoint(pt, cam);
    return h ? [h.u, h.v, h.depth] : null;
  });
}
const rect = P.fitAspectRect(1600, 900, 1280, 720);
const behind = P.projectPoint([10, 0, 0], {
  intrinsics: { width: 1280, height: 720, fx: 700, fy: 700, cx: 640, cy: 360 },
  pose: P.lookAtPose([2, 0, 0], [0, 0, 0]),
});
const corners = P.sensorFrustumCorners([0, 0.79, 0.34], [0, 0, -90], 90, 60, 0.7);
console.log(JSON.stringify({ out, rect, behind, cornersLen: corners.length }));
"""
        res = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'), json.dumps(dict(cams=cams, pts=test_pts)))
        for name, exp_list in expected.items():
            for exp, got in zip(exp_list, res['out'][name]):
                if exp is None:
                    self.assertIsNone(got)
                else:
                    np.testing.assert_allclose(got, exp, atol=1e-9)
        self.assertEqual(res['rect'], dict(x=0, y=0, w=1600, h=900))
        self.assertIsNone(res['behind'])
        self.assertEqual(res['cornersLen'], 4)

    def test_js_orbit_from_pose_matches_presentation_presets_and_handedness(self):
        pc = CFG.as_dict()['presentation']
        ov = presentation_camera_calibration(pc, 'overview')
        script = r"""
const P = require(process.argv[1]);
const ov = JSON.parse(process.argv[2]);
const orb = P.orbitFromPose(ov.pose.eye, ov.pose.target);
const cam3d = P.makeOrbitCamera(orb, 1280, 720);
const pts = {
  cartStart: [-0.8, 0.0, 0.15],
  cartEnd:   [+0.8, 0.0, 0.15],
  lidarLeft: [0.0, +0.79, 0.37],
  lidarRight:[0.0, -0.84, 0.33],
};
const projOv = {}, proj3d = {};
for (const [k, pt] of Object.entries(pts)) {
  projOv[k] = P.projectPoint(pt, ov);
  proj3d[k] = P.projectPoint(pt, cam3d);
}
const p = cam3d.pose;
const det = (
  p.right[0] * (p.up[1] * (-p.forward[2]) - p.up[2] * (-p.forward[1])) -
  p.right[1] * (p.up[0] * (-p.forward[2]) - p.up[2] * (-p.forward[0])) +
  p.right[2] * (p.up[0] * (-p.forward[1]) - p.up[1] * (-p.forward[0]))
);
console.log(JSON.stringify({ orb, eye3d: p.eye, target3d: p.target, right3d: p.right, det, projOv, proj3d }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'), json.dumps(ov))
        np.testing.assert_allclose(r['eye3d'], ov['pose']['eye'], atol=1e-9)
        np.testing.assert_allclose(r['target3d'], ov['pose']['target'], atol=1e-9)
        np.testing.assert_allclose(r['right3d'], ov['pose']['right'], atol=1e-9)
        self.assertAlmostEqual(r['det'], 1.0, places=9)
        # Same screen side ordering in both presentation overview and Pure 3D
        self.assertEqual(r['projOv']['cartStart']['u'] > r['projOv']['cartEnd']['u'],
                         r['proj3d']['cartStart']['u'] > r['proj3d']['cartEnd']['u'])
        self.assertEqual(r['projOv']['lidarLeft']['u'] > r['projOv']['lidarRight']['u'],
                         r['proj3d']['lidarLeft']['u'] > r['proj3d']['lidarRight']['u'])

    def test_js_blind_zone_footprint_radius_and_coverage_layer_default_off(self):
        script = r"""
const P = require(process.argv[1]);
const L = require(process.argv[2]);
// Horizontal LiDAR at height h = 1.0 m above floorZ = -0.3 m with +-45 deg vertical FOV -> footprint radius == h == 1.0 m
const g45 = P.lidarBlindZoneGeometry({
  origin: [0.0, 0.8, 0.7], rpyDeg: [0, 0, -90],
  elMinDeg: -45.0, elMaxDeg: 45.0, floorZ: -0.3, upperHeightM: 0.9, segments: 48,
});
const rads45 = g45.lowerRing.map(p => Math.hypot(p[0] - 0.0, p[1] - 0.8));
const zs45 = g45.lowerRing.map(p => p[2]);
// Arbitrary mount height h = 0.65 m with -30 deg lower elevation -> radius == 0.65 / tan(30 deg)
const g30 = P.lidarBlindZoneGeometry({
  origin: [0.1, -0.8, 0.35], rpyDeg: [0, 0, 90],
  elMinDeg: -30.0, elMaxDeg: 30.0, floorZ: -0.30, upperHeightM: 0.60, segments: 36,
});
const layers = L.createLayerState();
console.log(JSON.stringify({
  h45: g45.mountHeightAboveFloorM,
  rLow45: g45.lowerRadiusM,
  rUp45: g45.upperRadiusM,
  rLow45Min: Math.min(...rads45),
  rLow45Max: Math.max(...rads45),
  z45Min: Math.min(...zs45),
  z45Max: Math.max(...zs45),
  rLow30: g30.lowerRadiusM,
  coverageDefaultOn: layers.coverage.on,
}));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'), str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertAlmostEqual(r['h45'], 1.0, places=9)
        self.assertAlmostEqual(r['rLow45'], 1.0, places=9)
        self.assertAlmostEqual(r['rLow45Min'], 1.0, places=9)
        self.assertAlmostEqual(r['rLow45Max'], 1.0, places=9)
        self.assertAlmostEqual(r['z45Min'], -0.3, places=9)
        self.assertAlmostEqual(r['z45Max'], -0.3, places=9)
        self.assertAlmostEqual(r['rUp45'], 0.9, places=9)
        self.assertAlmostEqual(r['rLow30'], 0.65 / np.tan(np.radians(30.0)), places=9)
        self.assertFalse(r['coverageDefaultOn'])

    def test_js_rgb_image_plane_grid_matches_python_pixel_ray_and_distortion(self):
        from portal_core.calibration.pinhole import instrument_camera_calibration, pixel_ray
        from portal_core.sensors.instruments import rgb_acquisition_parameters
        from sim.scene_builder.authoring.geometry import rotmat_rpy_deg

        cdict = CFG.as_dict()
        inst = next(i for i in cdict['sensors']['instances'] if i['id'] == 'rgb_left')
        profile = rgb_acquisition_parameters(cdict['sensors'], inst, 'live')
        origin = [0.16, 0.684, 0.133]
        rpy = [0.0, 0.0, -90.0]
        T = np.eye(4)
        T[:3, :3] = rotmat_rpy_deg(*rpy)
        T[:3, 3] = origin
        cam_zero = instrument_camera_calibration(profile, cdict['sensors']['camera_defaults'], T, inst['frame'])

        profile_dist = dict(profile, distortion=dict(model='opencv_pinhole', k1=-0.08, k2=0.015, p1=0.001, p2=-0.0015, k3=0.002))
        cam_dist = instrument_camera_calibration(profile_dist, cdict['sensors']['camera_defaults'], T, inst['frame'])

        depth_m = 0.18
        subdiv = 4
        script = r"""
const P = require(process.argv[1]);
const inp = JSON.parse(process.argv[2]);
const rebuilt = P.cameraFromOriginRpy(inp.origin, inp.rpy, inp.camZero.intrinsics);
const gZero = P.cameraImagePlaneGrid(inp.camZero, inp.depthM, inp.subdiv);
const gDist = P.cameraImagePlaneGrid(inp.camDist, inp.depthM, inp.subdiv);
const roundZero = gZero.vertices.map(v => P.projectPoint(v.world, inp.camZero));
const roundDist = gDist.vertices.map(v => P.projectPoint(v.world, inp.camDist));
const raysDist = gDist.vertices.map(v => P.pixelRay(v.u, v.v, inp.camDist));
const mat = P.solveAffineTriangle([0, 0], [100, 0], [0, 80], [20, 30], [70, 55], [10, 90]);
const degen = P.solveAffineTriangle([0, 0], [10, 0], [20, 0], [0, 0], [5, 5], [10, 10]);
console.log(JSON.stringify({ rebuiltPose: rebuilt.pose, gZero, gDist, roundZero, roundDist, raysDist, mat, degen }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'),
                     json.dumps(dict(origin=origin, rpy=rpy, camZero=cam_zero, camDist=cam_dist,
                                     depthM=depth_m, subdiv=subdiv)))
        for k in ('eye', 'forward', 'right', 'up'):
            np.testing.assert_allclose(r['rebuiltPose'][k], cam_zero['pose'][k], atol=1e-9)
        self.assertEqual(len(r['gZero']['vertices']), (subdiv + 1) ** 2)
        for v, proj in zip(r['gZero']['vertices'], r['roundZero']):
            self.assertIsNotNone(proj)
            self.assertAlmostEqual(proj['u'], v['u'], places=8)
            self.assertAlmostEqual(proj['v'], v['v'], places=8)
            self.assertAlmostEqual(proj['depth'], depth_m, places=9)
        for v, proj, js_ray in zip(r['gDist']['vertices'], r['roundDist'], r['raysDist']):
            py_ray = pixel_ray(v['u'], v['v'], cam_dist)
            np.testing.assert_allclose(js_ray, py_ray, atol=1e-9)
            self.assertIsNotNone(proj)
            self.assertAlmostEqual(proj['u'], v['u'], places=6)
            self.assertAlmostEqual(proj['v'], v['v'], places=6)
            self.assertAlmostEqual(proj['depth'], depth_m, places=9)
        # Verify exact affine triangle mapping and degenerate rejection
        a, b, c, d, e, f = r['mat']
        for (su, sv), (dx, dy) in (([0, 0], [20, 30]), ([100, 0], [70, 55]), ([0, 80], [10, 90])):
            self.assertAlmostEqual(a * su + c * sv + e, dx, places=9)
            self.assertAlmostEqual(b * su + d * sv + f, dy, places=9)
        self.assertIsNone(r['degen'])


class IronPalette(unittest.TestCase):
    """The iron palette of the browser matches the Python one."""

    def test_iron_palette_monotonic_luminance_clamping_and_nan_rejection(self):
        stops = load_config(environ={}).as_dict()['sensors']['thermal']['palettes']['iron']
        script = r"""
const P = require(process.argv[1]);
const none = P.temperatureToRgb(40, 15, 80, 'iron');          // before the config palette is set: null
P.setPalette('iron', JSON.parse(process.argv[2]));
const temps = [0, 15, 25, 40, 55, 70, 80, 120];
const rgbs = temps.map(t => P.temperatureToRgb(t, 15, 80, 'iron'));
const lums = rgbs.map(([r, g, b]) => 0.2126 * r + 0.7152 * g + 0.0722 * b);
const nanRes = P.temperatureToRgb(NaN, 15, 80, 'iron');
const infRes = P.temperatureToRgb(Infinity, 15, 80, 'iron');
const badRange = P.temperatureToRgb(40, 80, 15, 'iron');
const badPal = P.temperatureToRgb(40, 15, 80, 'rainbow');
const css = P.colorByTemperature(50, 15, 80, 'iron');
const cssNan = P.colorByTemperature(NaN, 15, 80, 'iron');
const grad = P.ironPaletteGradientCss();
console.log(JSON.stringify({ none, rgbs, lums, nanRes, infRes, badRange, badPal, css, cssNan, grad }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'), json.dumps(stops))
        self.assertIsNone(r['none'])
        # Same table as the preview JPEG (Python colourise): one config source, compared value by value
        temps = np.array([[0, 15, 25, 40, 55, 70, 80, 120]], float)
        self.assertEqual(r['rgbs'], th.colourise(temps, (15.0, 80.0), stops)[0].tolist())
        # Clamping at edges
        self.assertEqual(r['rgbs'][0], r['rgbs'][1])   # 0 C == 15 C
        self.assertEqual(r['rgbs'][6], r['rgbs'][7])   # 80 C == 120 C
        # Strictly increasing luminance from 15 C to 80 C
        for a, b in zip(r['lums'][1:6], r['lums'][2:7]):
            self.assertLess(a, b)
        # NaN / Inf / bad range / unknown palette return null (never colour unobserved points)
        self.assertIsNone(r['nanRes'])
        self.assertIsNone(r['infRes'])
        self.assertIsNone(r['badRange'])
        self.assertIsNone(r['badPal'])
        self.assertIsNone(r['cssNan'])
        self.assertRegex(r['css'], r'^rgb\(\d+,\d+,\d+\)$')
        self.assertTrue(r['grad'].startswith('linear-gradient(90deg,'))


class ColourRampPairsJsTests(unittest.TestCase):
    """rangeToRgb / intensityToRgb and the CSS wrappers over them.

    The array form was added in Commit 5.1 (2026-12-20) because the per-point renderers had no way to
    ask for numbers: frontend/render/stage3d.js built the CSS string with colorByRange and then parsed
    it back with a digit regular expression for every point of every scan, and
    frontend/pages/sensors_page.js did the same filling its colour buffer.
    """

    def test_the_css_form_is_exactly_the_array_form(self):
        script = r"""
const P = require(process.argv[1]);
const out = { range: [], intensity: [] };
for (const v of [-5, 0, 0.2, 0.9, 1.75, 2.44, 3.5, 7]) {
  out.range.push([P.rangeToRgb(v, 0.2, 3.5), P.colorByRange(v, 0.2, 3.5)]);
}
for (const v of [-1, 0, 0.11, 0.25, 0.4, 0.5, 2]) {
  out.intensity.push([P.intensityToRgb(v, 0, 0.5), P.colorByIntensity(v, 0, 0.5)]);
}
// Not a number is not a colour, in either form -- the same answer temperatureToRgb already gave.
out.nonFinite = [NaN, Infinity, -Infinity, null, undefined].flatMap(v => [
  P.rangeToRgb(v, 0.2, 3.5), P.colorByRange(v, 0.2, 3.5),
  P.intensityToRgb(v, 0, 0.5), P.colorByIntensity(v, 0, 0.5),
]);
out.defaults = [P.rangeToRgb(1.0), P.colorByRange(1.0), P.intensityToRgb(0.2), P.colorByIntensity(0.2)];
out.css = P.rgbCss([1, 22, 255]);
console.log(JSON.stringify(out));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'))
        for key in ('range', 'intensity'):
            for rgb, css in r[key]:
                self.assertEqual(len(rgb), 3, (key, rgb))
                self.assertTrue(all(isinstance(c, int) and 0 <= c <= 255 for c in rgb), (key, rgb))
                self.assertEqual(css, f'rgb({rgb[0]},{rgb[1]},{rgb[2]})', (key, rgb, css))
        self.assertEqual(r['defaults'][1], f'rgb({",".join(str(c) for c in r["defaults"][0])})')
        self.assertEqual(r['defaults'][3], f'rgb({",".join(str(c) for c in r["defaults"][2])})')
        self.assertEqual(r['css'], 'rgb(1,22,255)')
        self.assertEqual(r['nonFinite'], [None] * 20,
                         'a NaN range used to become rgb(NaN,NaN,NaN), which a canvas silently ignores')

    def test_both_ramps_are_clamped_and_monotonic(self):
        """A value outside the configured window takes the end colour; it is never extrapolated."""
        script = r"""
const P = require(process.argv[1]);
const steps = [];
for (let i = 0; i <= 40; i++) steps.push(0.2 + (3.5 - 0.2) * i / 40);
console.log(JSON.stringify({
  range: steps.map(v => P.rangeToRgb(v, 0.2, 3.5)),
  belowRange: P.rangeToRgb(-99, 0.2, 3.5), atMinRange: P.rangeToRgb(0.2, 0.2, 3.5),
  aboveRange: P.rangeToRgb(99, 0.2, 3.5), atMaxRange: P.rangeToRgb(3.5, 0.2, 3.5),
  intensity: steps.map((_, i) => P.intensityToRgb(i / 40 * 0.5, 0, 0.5)),
  belowInt: P.intensityToRgb(-99, 0, 0.5), atMinInt: P.intensityToRgb(0, 0, 0.5),
  aboveInt: P.intensityToRgb(99, 0, 0.5), atMaxInt: P.intensityToRgb(0.5, 0, 0.5),
  degenerate: P.rangeToRgb(1.0, 2.0, 2.0),
}));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'))
        self.assertEqual(r['belowRange'], r['atMinRange'])
        self.assertEqual(r['aboveRange'], r['atMaxRange'])
        self.assertEqual(r['belowInt'], r['atMinInt'])
        self.assertEqual(r['aboveInt'], r['atMaxInt'])
        # Intensity is a luminance ramp, so every channel rises with the value.
        for a, b in zip(r['intensity'], r['intensity'][1:]):
            self.assertTrue(all(x <= y for x, y in zip(a, b)), (a, b))
        self.assertNotEqual(r['range'][0], r['range'][-1], 'the range ramp must actually vary')
        self.assertEqual(len(r['degenerate']), 3, 'a zero-width window must not divide by zero')


class ImageCursorFitJsTests(unittest.TestCase):
    """imageCursorToNorm letterboxes with Projection.fitAspectRect rather than its own copy of it."""

    def test_the_cursor_rect_is_the_fit_rect(self):
        script = r"""
const P = require(process.argv[1]), L = require(process.argv[2]);
const cases = [[1600, 900, 1920, 1080], [800, 900, 640, 512], [400, 400, 1920, 1080], [300, 100, 640, 480]];
const out = cases.map(([bw, bh, iw, ih]) => {
  const fit = P.fitAspectRect(bw, bh, iw, ih);
  const centre = L.imageCursorToNorm(bw / 2, bh / 2, bw, bh, iw, ih);
  return { fit, rect: centre && centre.rect, centre: centre && [centre.normX, centre.normY, centre.pxX, centre.pxY] };
});
out.push({ outside: L.imageCursorToNorm(1, 1, 400, 400, 1920, 1080) });
out.push({ corner: L.imageCursorToNorm(0, 0, 1600, 900, 1920, 1080) });  // 16:9 in 16:9: no bars
out.push({ degenerate: L.imageCursorToNorm(5, 5, 0, 100, 10, 10) });
console.log(JSON.stringify(out));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'projection.js'),
                     str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        for case in r[:4]:
            self.assertEqual(case['rect'], case['fit'], 'the cursor rect must BE the fit rect')
            self.assertAlmostEqual(case['centre'][0], 0.5, places=9)
            self.assertAlmostEqual(case['centre'][1], 0.5, places=9)
        self.assertIsNone(r[4]['outside'], 'a cursor in the letterbox bar is outside the image')
        corner = r[5]['corner']                          # 16:9 shown in a 16:9 box: no bars, so (0,0) is in
        self.assertEqual((corner['pxX'], corner['pxY'], corner['normX'], corner['normY']), (0, 0, 0, 0))
        self.assertEqual(corner['rect'], dict(x=0, y=0, w=1600, h=900))
        self.assertIsNone(r[6]['degenerate'], 'a zero-width box has no image rect to be inside')
