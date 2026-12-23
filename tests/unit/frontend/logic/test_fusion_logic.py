"""frontend/logic/fusion_logic.js under Node: display configuration, layers, the fused cloud and temperatures."""
from __future__ import annotations

import base64
import json
import unittest

import numpy as np

from portal_core.sensors import thermal as th
from tests.fixtures.node import run_node
from tests.fixtures.repository import CFG, ROOT
from tests.fixtures.thermal_stream import make_synthetic_hotspot


class ViewerFusionLogicJsTests(unittest.TestCase):
    def test_validate_display_config_fails_visibly_when_missing(self):
        from backend.client_config import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        script = r"""
const L = require(process.argv[1]);
const validCfg = JSON.parse(process.argv[2]);
const okRes = L.validateDisplayConfig(validCfg);
const noDisp = L.validateDisplayConfig({ source: 'live' });
const partial = JSON.parse(JSON.stringify(validCfg));
delete partial.display.intensity_color_range;
delete partial.display.sensor_fov;
delete partial.display.rgb_frustum;
delete partial.display.overlays;
delete partial.display.uncoloured;
const partialRes = L.validateDisplayConfig(partial);
const badOv = JSON.parse(JSON.stringify(validCfg));
badOv.display.overlays.lidar_fov = 'off';
badOv.display.uncoloured.opacity = 1.5;
const badOvRes = L.validateDisplayConfig(badOv);
console.log(JSON.stringify({ okRes: okRes.ok, noDisp, partialRes, badOvRes }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'), json.dumps(cc))
        self.assertTrue(r['okRes'])
        self.assertFalse(r['noDisp']['ok'])
        self.assertIn('display', r['noDisp']['missing'])
        self.assertTrue(r['noDisp']['error'])
        self.assertFalse(r['partialRes']['ok'])
        self.assertIn('display.intensity_color_range', r['partialRes']['missing'])
        self.assertIn('display.sensor_fov', r['partialRes']['missing'])
        self.assertIn('display.rgb_frustum', r['partialRes']['missing'])
        self.assertIn('display.overlays', r['partialRes']['missing'])
        self.assertIn('display.uncoloured', r['partialRes']['missing'])
        self.assertFalse(r['badOvRes']['ok'])
        self.assertIn('display.overlays.lidar_fov', r['badOvRes']['missing'])
        self.assertIn('display.uncoloured.opacity', r['badOvRes']['missing'])

    def test_only_ends_the_alert_calls_abnormal_are_marked(self):
        script = r"""
const L = require(process.argv[1]);
const levels = [{ name: 'axle_1_left', level_db: 80 }, { name: 'axle_2_right', level_db: 52 }];
const alert = { defects: [{ type: 'abnormal_sound', location: 'axle_1_left' }, { type: 'bearing_overheat', location: 'axle_2_right' }] };
console.log(JSON.stringify([L.soundAlerts({ alert, acoustic_levels: levels }).map(v => v.name), L.soundAlerts(null), L.soundAlerts({ alert })]));
"""
        self.assertEqual(run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js')), [['axle_1_left'], [], []])

    def test_layers_start_from_the_configuration_and_ignore_what_they_cannot_do(self):
        script = r"""
const L = require(process.argv[1]);
const on = layers => ['lidar_fov', 'rgb_frustum_outlines', 'coverage', 'sensor_markers'].map(k => layers[k].on);
const layers = L.createLayerState({ lidar_fov: true, rgb_frustum_outlines: false, coverage: true, sensor_markers: false });
const configured = on(layers);
L.setLayerEnabled(layers, 'removed_bg', true);
L.setLayerEnabled(layers, 'thermal', true);        // no thermal data yet: stays off
L.setLidarColorMode(layers, 'range');
L.setLidarColorMode(layers, 'invalid_mode');       // ignored
L.syncRgbLayers(layers, ['rgb_top', 'rgb_left'], 0.85);
L.setRgbLayerEnabled(layers, 'rgb_top', true);
L.setRgbLayerEnabled(layers, 'rgb_none', true);    // ignored
L.syncRgbLayers(layers, ['rgb_top'], 0.5);         // keeps what is set, drops a camera that is gone
console.log(JSON.stringify({ configured, bare: on(L.createLayerState()), removed_bg: layers.removed_bg.on, thermal: layers.thermal.on,
  mode: layers.lidar_scan.colorMode, rgb: layers.rgb_cameras }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual(r['configured'], [True, False, True, False])
        self.assertEqual(r['bare'], [False, False, False, True])
        self.assertEqual((r['removed_bg'], r['thermal'], r['mode']), (True, False, 'range'))
        self.assertEqual(r['rgb'], dict(rgb_top=dict(on=True, opacity=0.85)))

    def test_uncoloured_point_style_uses_config_and_stays_distinct(self):
        from backend.client_config import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        script = r"""
const L = require(process.argv[1]);
const disp = JSON.parse(process.argv[2]);
const colSt = L.resolveFusedPointStyle(disp, 0.90, true);
const uncSt = L.resolveFusedPointStyle(disp, 0.90, false);
const customDisp = Object.assign({}, disp, { uncoloured: { color: '#1e293b', opacity: 0.2, point_size_px: 1.5 } });
const customUnc = L.resolveFusedPointStyle(customDisp, 0.80, false);
console.log(JSON.stringify({ colSt, uncSt, customUnc }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'), json.dumps(cc['display']))
        self.assertAlmostEqual(r['colSt']['alpha'], 0.90, places=6)
        self.assertIsNone(r['colSt']['color'])
        self.assertEqual(r['uncSt']['color'], cc['display']['uncoloured']['color'])
        self.assertAlmostEqual(r['uncSt']['alpha'], 0.90 * cc['display']['uncoloured']['opacity'], places=6)
        self.assertEqual(r['uncSt']['sizePx'], cc['display']['uncoloured']['point_size_px'])
        self.assertLess(r['uncSt']['alpha'], r['colSt']['alpha'])
        self.assertLess(r['uncSt']['sizePx'], r['colSt']['sizePx'])
        self.assertEqual(r['customUnc']['color'], '#1e293b')
        self.assertAlmostEqual(r['customUnc']['alpha'], 0.16, places=6)
        self.assertEqual(r['customUnc']['sizePx'], 1.5)

class ThermalViewerJsTests(unittest.TestCase):
    def test_radiometric_float16_grid_round_trip_and_cursor_readout(self):
        # Build a 640x480 synthetic temperature image with distinct quadrants + hot spot + NaN block
        img = np.full((480, 640), 22.5, dtype=np.float64)
        img[0:240, 0:320] = 18.25
        img[200:280, 280:360] = 75.5
        img[400:480, 560:640] = np.nan
        grid = th.radiometric_grid(img, (160, 120))
        py_decoded = th.decode_grid(grid)

        # Also test float16 corner bit patterns (negative, zero, subnormal, inf, nan)
        special_vals = np.array([0.0, -12.5, 1e-5, 20.0, 75.5, np.inf, np.nan], dtype='<f2')
        special_b64 = base64.b64encode(special_vals.tobytes()).decode('ascii')

        script = r"""
const fs = require('fs');
const L = require(process.argv[1]);
const payload = JSON.parse(fs.readFileSync(0, 'utf8'));
const grid = payload.grid;
const spB64 = payload.spB64;
const dec = L.decodeRadiometricGrid(grid);
// Sample center hot bearing (normX=0.5, normY=0.5), top-left cool (0.1, 0.1), bottom-right NaN (0.95, 0.95)
const sHot = L.sampleRadiometricGrid(dec, 0.5, 0.5);
const sCool = L.sampleRadiometricGrid(dec, 0.1, 0.1);
const sNan = L.sampleRadiometricGrid(dec, 0.95, 0.95);
const sOob = L.sampleRadiometricGrid(dec, 1.2, 0.5);
// Letterbox test: 800x450 (16:9) box holding 640x480 (4:3) image -> image rect is x=[100..700], y=[0..450]
const barLeft = L.imageCursorToNorm(50, 225, 800, 450, 640, 480);
const centerHit = L.imageCursorToNorm(400, 225, 800, 450, 640, 480);
const badUnit = L.decodeRadiometricGrid(Object.assign({}, grid, { unit: 'K' }));
const badDtype = L.decodeRadiometricGrid(Object.assign({}, grid, { dtype: '<f4' }));
const spDec = L.decodeRadiometricGrid({ width: 7, height: 1, dtype: '<f2', unit: 'C', b64: spB64 });
console.log(JSON.stringify({
  w: dec.width, h: dec.height,
  sHot, sCool, sNan, sOob, barLeft, centerHit, badUnit, badDtype,
  spVals: Array.from(spDec.data).map(v => Number.isNaN(v) ? 'NaN' : (v === Infinity ? 'Inf' : v)),
}));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'),
                     stdin_data=json.dumps(dict(grid=grid, spB64=special_b64)))
        self.assertEqual((r['w'], r['h']), (160, 120))
        self.assertTrue(r['sHot']['valid'])
        self.assertAlmostEqual(r['sHot']['tempC'], float(py_decoded[60, 80]), delta=0.05)
        self.assertAlmostEqual(r['sHot']['tempC'], 75.5, delta=0.1)
        self.assertTrue(r['sCool']['valid'])
        self.assertAlmostEqual(r['sCool']['tempC'], 18.25, delta=0.05)
        self.assertFalse(r['sNan']['valid'])
        self.assertIsNone(r['sNan']['tempC'])
        self.assertIsNone(r['sOob'])
        self.assertIsNone(r['barLeft'])
        self.assertAlmostEqual(r['centerHit']['normX'], 0.5, places=6)
        self.assertAlmostEqual(r['centerHit']['normY'], 0.5, places=6)
        self.assertEqual((r['centerHit']['pxX'], r['centerHit']['pxY']), (320, 240))
        self.assertIsNone(r['badUnit'])
        self.assertIsNone(r['badDtype'])
        self.assertEqual(r['spVals'][0], 0.0)
        self.assertAlmostEqual(r['spVals'][1], -12.5, places=3)
        self.assertAlmostEqual(r['spVals'][3], 20.0, places=3)
        self.assertAlmostEqual(r['spVals'][4], 75.5, places=3)
        self.assertEqual(r['spVals'][5], 'Inf')
        self.assertEqual(r['spVals'][6], 'NaN')

    def test_thermal_layer_starts_with_data_and_follows_the_configuration(self):
        from backend.client_config import build_client_config

        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        n = 10
        temps = np.array([20.0, 25.0, np.nan, 40.0, 75.5, np.nan, 30.0, 32.0, 60.0, np.nan], dtype=np.float32)
        obs = np.isfinite(temps).astype(np.uint8)
        hs_assigned = make_synthetic_hotspot(part='bearing_1_left', part_distance_m=0.0)
        hs_unassigned = make_synthetic_hotspot(id=1, side='right', part=None, part_distance_m=None,
                                               t_peak_c=64.0, t_stat_c=58.5, delta_c=32.0)
        layer = th.encode_thermal_layer(temps, temps + 1.0, obs, np.full(n, 4, np.uint16),
                                        range_c=(15.0, 80.0), hotspots=[hs_assigned, hs_unassigned],
                                        streams=['thermal_left', 'thermal_right'])
        th.validate_thermal_layer(layer, n)
        cloud = dict(points=n, shown=n, thermal=layer)

        script = r"""
const L = require(process.argv[1]);
const cfg = JSON.parse(process.argv[2]);
const cloud = JSON.parse(process.argv[3]);

// 1. Display config validation (valid + missing display.thermal)
const validOk = L.validateDisplayConfig(cfg).ok;
const badCfg = JSON.parse(JSON.stringify(cfg));
delete badCfg.display.thermal.hotspot_color;
const badRes = L.validateDisplayConfig(badCfg);

// 2. Planned card starts disabled, promotes to live once thermal streams exist
const layers = L.createLayerState(cfg.display.overlays, cfg.display.thermal);
const plannedBefore = { planned: layers.thermal.planned, on: layers.thermal.on };
const hasBefore = L.hasThermalData({ healthDevices: { thermal_left: { kind: 'thermal', state: 'not captured' } } });
const hasAfter = L.hasThermalData({ healthDevices: { thermal_left: { kind: 'thermal', state: 'ok', received: 2 } } });
L.syncThermalLayerAvailability(layers, hasAfter, cfg.display.thermal);
const promoted = { planned: layers.thermal.planned, on: layers.thermal.on, opacity: layers.thermal.opacity, mode: layers.lidar_accum.colorMode };

// 3. Config-driven defaults override (cloud_layer_default: true)
const customTh = Object.assign({}, cfg.display.thermal, { cloud_layer_default: true, hotspots_default: false, frustum_outlines_default: true });
const layersCustom = L.createLayerState(cfg.display.overlays, customTh);
L.syncThermalLayerAvailability(layersCustom, true, customTh);
const customState = {
  thermalOn: layersCustom.thermal.on,
  colorMode: layersCustom.lidar_accum.colorMode,
  hotspotsOn: layersCustom.thermal_hotspots.on,
  frustumsOn: layersCustom.thermal_frustum_outlines.on,
};

// 4. Placeholder badge detection (config flag OR device synthesis metadata)
const phDefault = L.isThermalPlaceholder(cfg, null);
const cfgNotPh = JSON.parse(JSON.stringify(cfg));
cfgNotPh.display.thermal.placeholder_temperatures = false;
const phCleared = L.isThermalPlaceholder(cfgNotPh, null);
const phFromMeta = L.isThermalPlaceholder(cfgNotPh, { devices: { thermal_left: { kind: 'thermal', synthesis: { note: 'synthetic placeholder values' } } } });

// 5. Thermal point style (measured vs not measured) and summary counts
const stMeasured = L.resolveThermalPointStyle(cfg.display, 0.90, true);
const stUnobs = L.resolveThermalPointStyle(cfg.display, 0.90, false);
const tempBytes = Buffer.from(cloud.thermal.temperature_b64, 'base64');
const obsBytes = Buffer.from(cloud.thermal.observed_b64, 'base64');
const tempF32 = new Float32Array(tempBytes.buffer, tempBytes.byteOffset, tempBytes.byteLength / 4);
const obsU8 = new Uint8Array(obsBytes.buffer, obsBytes.byteOffset, obsBytes.byteLength);
const thInfo = L.fusedCloudThermalInfo(cloud, { temperature: tempF32, observed: obsU8 });

// 6. Hotspots are relayed
const hsList = L.activeThermalHotspots(null, cloud);

console.log(JSON.stringify({
  validOk, badMissing: badRes.missing, plannedBefore, hasBefore, hasAfter, promoted,
  customState, phDefault, phCleared, phFromMeta,
  stMeasured, stUnobs, thInfo, parts: hsList.map(h => h.part),
}));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'), json.dumps(cc), json.dumps(cloud))
        self.assertTrue(r['validOk'])
        self.assertIn('display.thermal.hotspot_color', r['badMissing'])
        self.assertEqual(r['plannedBefore'], dict(planned=True, on=False))
        self.assertFalse(r['hasBefore'])
        self.assertTrue(r['hasAfter'])
        self.assertEqual(r['promoted'], dict(planned=False, on=False, opacity=0.9, mode='rgb'))
        self.assertEqual(r['customState'], dict(thermalOn=True, colorMode='thermal', hotspotsOn=False, frustumsOn=True))
        self.assertTrue(r['phDefault'])
        self.assertFalse(r['phCleared'])
        self.assertTrue(r['phFromMeta'])
        self.assertLess(r['stUnobs']['alpha'], r['stMeasured']['alpha'])
        self.assertEqual(r['stUnobs']['color'], cc['display']['thermal']['unobserved_color'])
        self.assertEqual((r['thInfo']['state'], r['thInfo']['observed'], r['thInfo']['unobserved']), ('ok', 7, 3))
        self.assertEqual(r['parts'], ['bearing_1_left', None])


class FusedCloudLayer(unittest.TestCase):
    """Defaults of the fused cloud layer and its colour modes."""

    def test_viewer_defaults_coloured_cloud_and_frusta_off(self):
        script = r"""
const L = require(process.argv[1]);
const layers = L.createLayerState();
L.syncRgbLayers(layers, ['rgb_top', 'rgb_left'], 0.85);
const def = JSON.parse(JSON.stringify({ accum: layers.lidar_accum, scan: layers.lidar_scan.on, rgb: layers.rgb_cameras }));
L.setFusedColorMode(layers, 'range'); const range = layers.lidar_accum.colorMode;
L.setFusedColorMode(layers, 'intensity'); const kept = layers.lidar_accum.colorMode;
const infos = {
  empty: L.fusedCloudColourInfo(null),
  noColour: L.fusedCloudColourInfo({ points: 5 }),
  noRgb: L.fusedCloudColourInfo({ points: 5, rgb_b64: 'AA', colour: { voxels: 5, coloured: 0, coverage: 0, cameras: [] } }),
  ok: L.fusedCloudColourInfo({ points: 4, rgb_b64: 'AA', colour: { voxels: 4, coloured: 3, coverage: 0.75, cameras: ['rgb_top'], selection: 'nearest' } }),
};
console.log(JSON.stringify({ def, range, kept, modes: L.FUSED_COLOR_MODES, infos }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual((r['def']['accum']['on'], r['def']['accum']['colorMode'], r['def']['scan']), (True, 'rgb', False))
        self.assertEqual(r['def']['rgb'], {'rgb_top': dict(on=False, opacity=0.85), 'rgb_left': dict(on=False, opacity=0.85)})
        self.assertEqual((r['range'], r['kept'], r['modes']), ('range', 'range', ['rgb', 'thermal', 'device', 'range']))
        self.assertEqual([r['infos'][k]['state'] for k in ('empty', 'noColour', 'noRgb', 'ok')],
                         ['empty', 'no_colour', 'no_rgb', 'ok'])
        self.assertEqual((r['infos']['ok']['coverage'], r['infos']['ok']['uncoloured']), (0.75, 1))
