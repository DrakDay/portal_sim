"""frontend/logic/fusion_logic.js under Node: view modes, layers, time alignment and stream subscriptions."""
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
    def test_time_alignment_and_stale_logic(self):
        script = r"""
const L = require(process.argv[1]);
const scans = {
  lidar_left: { t_start: 2.80, t_end: 2.90, received_wall: 100.0 },
  lidar_right: { t_start: 2.80, t_end: 2.90, received_wall: 100.02 },
};
const ok = L.computeTimeAlignment({
  simState: 'running', source: 'live', viewMode: 'sim',
  frame: { sim_t: 2.867, received_wall: 100.05 }, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const warn = L.computeTimeAlignment({
  simState: 'running', source: 'live', viewMode: 'sim',
  frame: { sim_t: 3.20, received_wall: 100.05 }, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const stale = L.computeTimeAlignment({
  simState: 'running', source: 'live', viewMode: 'sim',
  frame: { sim_t: 2.867, received_wall: 100.05 }, scans, nowWall: 103.50, staleAfterS: 2.0, alignWarnS: 0.15,
});
const pausedStale = L.computeTimeAlignment({
  simState: 'paused', source: 'live', viewMode: 'sim',
  frame: { sim_t: 2.867, received_wall: 100.05 }, scans, nowWall: 105.00, staleAfterS: 2.0, alignWarnS: 0.15,
});
const missFrame = L.computeTimeAlignment({
  simState: 'running', source: 'replay', viewMode: 'sim',
  frame: null, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const fusionOk = L.computeTimeAlignment({
  simState: 'running', source: 'replay', viewMode: 'fusion',
  frame: null, scans, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const fusionMissScans = L.computeTimeAlignment({
  simState: 'running', source: 'live', viewMode: 'fusion',
  frame: null, scans: {}, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
const idle = L.computeTimeAlignment({
  simState: 'idle', source: 'live', viewMode: 'sim',
  frame: { sim_t: null, received_wall: 100.05 }, scans: {}, nowWall: 100.10, staleAfterS: 2.0, alignWarnS: 0.15,
});
console.log(JSON.stringify({ ok, warn, stale, pausedStale, missFrame, fusionOk, fusionMissScans, idle }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual((r['ok']['status'], r['ok']['offsetMs']), ('ok', 17))
        self.assertEqual(r['warn']['status'], 'warn')
        self.assertEqual(r['stale']['status'], 'stale')
        self.assertGreater(r['stale']['maxAgeS'], 2.0)
        self.assertEqual(r['pausedStale']['status'], 'paused_stale')
        self.assertEqual((r['missFrame']['status'], r['missFrame']['frameMissing']), ('missing', True))
        self.assertEqual((r['fusionOk']['status'], r['fusionOk']['frameMissing']), ('ok', False))
        self.assertEqual((r['fusionMissScans']['status'], r['fusionMissScans']['reason']), ('missing', 'scans_missing'))
        self.assertEqual((r['idle']['status'], r['idle']['scansMissing']), ('idle', True))

    def test_two_mode_state_machine_replay_default_and_pip(self):
        script = r"""
const L = require(process.argv[1]);
const replayAuto = L.resolveViewMode({ currentMode: 'sim', userChoseMode: false, source: 'replay', metaKnown: true, hasPresentationStream: false });
const replayUserOverride = L.resolveViewMode({ currentMode: 'sim', userChoseMode: true, source: 'replay', metaKnown: true, hasPresentationStream: false });
const replayWithPres = L.resolveViewMode({ currentMode: 'sim', userChoseMode: false, source: 'replay', metaKnown: true, hasPresentationStream: true });
const liveMode = L.resolveViewMode({ currentMode: 'sim', userChoseMode: false, source: 'live', metaKnown: true, hasPresentationStream: false });
const liveUserFusion = L.resolveViewMode({ currentMode: 'fusion', userChoseMode: true, source: 'live', metaKnown: true, hasPresentationStream: true });
// RGB cameras and legacy base names are no longer valid view modes
const invalidRgb = L.resolveViewMode({ currentMode: 'rgb_top', userChoseMode: true, source: 'live', metaKnown: true, hasPresentationStream: true });
const invalidPure = L.resolveViewMode({ currentMode: 'pure3d', userChoseMode: true, source: 'live', metaKnown: true, hasPresentationStream: true });
const pip = {
  sim: L.shouldShowPiP('sim'),
  fusion: L.shouldShowPiP('fusion'),
};
console.log(JSON.stringify({ modes: L.VIEW_MODES, replayAuto, replayUserOverride, replayWithPres, liveMode, liveUserFusion, invalidRgb, invalidPure, pip }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual(r['modes'], ['sim', 'fusion'])
        self.assertEqual((r['replayAuto']['mode'], r['replayAuto']['autoSwitched']), ('fusion', True))
        self.assertIsNotNone(r['replayAuto']['notice'])
        self.assertEqual((r['replayUserOverride']['mode'], r['replayUserOverride']['autoSwitched']), ('sim', False))
        self.assertIsNotNone(r['replayUserOverride']['notice'])
        self.assertEqual((r['replayWithPres']['mode'], r['replayWithPres']['notice']), ('sim', None))
        self.assertEqual((r['liveMode']['mode'], r['liveMode']['autoSwitched']), ('sim', False))
        self.assertEqual((r['liveUserFusion']['mode'], r['liveUserFusion']['autoSwitched']), ('fusion', False))
        self.assertEqual(r['invalidRgb']['mode'], 'sim')
        self.assertEqual(r['invalidPure']['mode'], 'sim')
        self.assertEqual(r['pip'], dict(sim=True, fusion=False))

    def test_replay_mode_before_meta_to_after_meta_sequence(self):
        script = r"""
const L = require(process.argv[1]);
// Case A: replay recording WITHOUT presentation stream -> auto-switches to Fusion view
const aBefore = L.resolveViewMode({ currentMode: 'sim', userChoseMode: false, source: 'replay', metaKnown: false, hasPresentationStream: false });
const aAfter = L.resolveViewMode({ currentMode: aBefore.mode, userChoseMode: false, source: 'replay', metaKnown: true, hasPresentationStream: false });

// Case B: replay recording WITH presentation stream -> stays in Sim view
const bBefore = L.resolveViewMode({ currentMode: 'sim', userChoseMode: false, source: 'replay', metaKnown: false, hasPresentationStream: false });
const bAfter = L.resolveViewMode({ currentMode: bBefore.mode, userChoseMode: false, source: 'replay', metaKnown: true, hasPresentationStream: true });

// Case C: replay recording WITH presentation stream even if currentMode started as fusion (no user choice)
const cAfter = L.resolveViewMode({ currentMode: 'fusion', userChoseMode: false, source: 'replay', metaKnown: true, hasPresentationStream: true });

console.log(JSON.stringify({ aBefore, aAfter, bBefore, bAfter, cAfter }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual((r['aBefore']['mode'], r['aBefore']['autoSwitched'], r['aBefore']['notice']), ('sim', False, None))
        self.assertEqual((r['aAfter']['mode'], r['aAfter']['autoSwitched']), ('fusion', True))
        self.assertIsNotNone(r['aAfter']['notice'])
        self.assertEqual((r['bBefore']['mode'], r['bBefore']['autoSwitched'], r['bBefore']['notice']), ('sim', False, None))
        self.assertEqual((r['bAfter']['mode'], r['bAfter']['autoSwitched'], r['bAfter']['notice']), ('sim', False, None))
        self.assertEqual((r['cAfter']['mode'], r['cAfter']['notice']), ('sim', None))

    def test_rgb_camera_layers_state_and_missing_frame_handling(self):
        script = r"""
const L = require(process.argv[1]);
const layers = L.createLayerState();
L.syncRgbLayers(layers, ['rgb_top', 'rgb_left', 'rgb_right'], 0.85);
L.setRgbLayerEnabled(layers, 'rgb_left', false);
L.setRgbLayerOpacity(layers, 'rgb_right', 1.4);
L.setRgbLayerOpacity(layers, 'rgb_top', -0.2);
// Subsequent sync preserves existing toggles/opacities and prunes removed IDs
L.syncRgbLayers(layers, ['rgb_top', 'rgb_left'], 0.5);

const cal = { intrinsics: { width: 2448, height: 2048, fx: 1277, fy: 1277, cx: 1224, cy: 1024 }, pose: { eye: [0, 0, 1], forward: [0, 0, -1], right: [0, -1, 0], up: [1, 0, 0] } };
const ok = L.evaluateRgbLayerStatus({
  camId: 'rgb_top', frame: { seq: 12, sim_t: 2.5, received_wall: 100.0 }, isCurrentAcq: true,
  health: { state: 'ok' }, simState: 'running', nowWall: 100.2, staleAfterS: 2.0, calibration: cal,
});
const missingNoFrame = L.evaluateRgbLayerStatus({
  camId: 'rgb_left', frame: null, isCurrentAcq: false,
  health: { state: 'no data' }, simState: 'running', nowWall: 100.2, staleAfterS: 2.0, calibration: cal,
});
const missingStaleEpoch = L.evaluateRgbLayerStatus({
  camId: 'rgb_right', frame: { seq: 5, sim_t: 1.0, received_wall: 100.0 }, isCurrentAcq: false,
  health: { state: 'ok' }, simState: 'running', nowWall: 100.2, staleAfterS: 2.0, calibration: cal,
});
const notCaptured = L.evaluateRgbLayerStatus({
  camId: 'rgb_top', frame: null, isCurrentAcq: false,
  health: { state: 'not captured', reason: 'M1 recording' }, simState: 'running', nowWall: 100.2, staleAfterS: 2.0, calibration: null,
});
const staleFrame = L.evaluateRgbLayerStatus({
  camId: 'rgb_top', frame: { seq: 12, sim_t: 2.5, received_wall: 100.0 }, isCurrentAcq: true,
  health: { state: 'stale' }, simState: 'running', nowWall: 104.0, staleAfterS: 2.0, calibration: cal,
});
const pausedOldFrame = L.evaluateRgbLayerStatus({
  camId: 'rgb_top', frame: { seq: 12, sim_t: 2.5, received_wall: 100.0 }, isCurrentAcq: true,
  health: { state: 'paused' }, simState: 'paused', nowWall: 104.0, staleAfterS: 2.0, calibration: cal,
});
console.log(JSON.stringify({ rgbLayers: layers.rgb_cameras, ok, missingNoFrame, missingStaleEpoch, notCaptured, staleFrame, pausedOldFrame }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual(set(r['rgbLayers'].keys()), {'rgb_top', 'rgb_left'})
        self.assertEqual(r['rgbLayers']['rgb_top'], dict(on=False, opacity=0.0))   # frustum textures default OFF (2026-12-14)
        self.assertEqual(r['rgbLayers']['rgb_left'], dict(on=False, opacity=0.85))
        self.assertEqual((r['ok']['state'], r['ok']['hasFrame'], r['ok']['seq']), ('ok', True, 12))
        self.assertEqual((r['missingNoFrame']['state'], r['missingNoFrame']['hasFrame'], r['missingNoFrame']['hasCalibration']), ('missing', False, True))
        self.assertEqual((r['missingStaleEpoch']['state'], r['missingStaleEpoch']['hasFrame']), ('missing', False))
        self.assertEqual((r['notCaptured']['state'], r['notCaptured']['hasFrame'], r['notCaptured']['hasCalibration']), ('not_captured', False, False))
        self.assertEqual((r['staleFrame']['state'], r['staleFrame']['hasFrame'], r['staleFrame']['stale']), ('stale', True, True))
        self.assertEqual((r['pausedOldFrame']['state'], r['pausedOldFrame']['hasFrame']), ('paused_stale', True))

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

    def test_layer_state_and_planned_group_collapse(self):
        script = r"""
const L = require(process.argv[1]);
const layers = L.createLayerState();
L.setLayerEnabled(layers, 'removed_bg', true);
L.setLayerEnabled(layers, 'thermal', true);        // planned: stays disabled
L.setLayerOpacity(layers, 'lidar_scan', 1.5);      // clamped to 1
L.setLayerOpacity(layers, 'lidar_accum', -0.2);    // clamped to 0
L.setLidarColorMode(layers, 'range');
L.setLidarColorMode(layers, 'invalid_mode');       // ignored
const healthNotCap = {
  thermal_left: { kind: 'thermal', state: 'not captured', received: 0 },
  acoustic_left: { kind: 'acoustic', state: 'not captured', received: 0 },
};
const healthWithThermal = {
  thermal_left: { kind: 'thermal', state: 'ok', received: 3 },
  acoustic_left: { kind: 'acoustic', state: 'not captured', received: 0 },
};
console.log(JSON.stringify({
  removed_bg_on: layers.removed_bg.on,
  thermal_on: layers.thermal.on,
  scan_opacity: layers.lidar_scan.opacity,
  accum_opacity: layers.lidar_accum.opacity,
  colorMode: layers.lidar_scan.colorMode,
  plannedCollapsedDefault: L.isPlannedGroupCollapsed(healthNotCap, null),
  plannedUserExpanded: L.isPlannedGroupCollapsed(healthNotCap, true),
  plannedAutoExpandedOnData: L.isPlannedGroupCollapsed(healthWithThermal, false),
}));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertTrue(r['removed_bg_on'])
        self.assertFalse(r['thermal_on'])
        self.assertEqual(r['scan_opacity'], 1.0)
        self.assertEqual(r['accum_opacity'], 0.0)
        self.assertEqual(r['colorMode'], 'range')
        self.assertTrue(r['plannedCollapsedDefault'])
        self.assertFalse(r['plannedUserExpanded'])
        self.assertFalse(r['plannedAutoExpandedOnData'])

    def test_wireframe_overlay_toggles_defaults_per_device_and_sim_vs_fusion(self):
        from backend.client_config import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        script = r"""
const L = require(process.argv[1]);
const cfgOverlays = JSON.parse(process.argv[2]);
const defLayers = L.createLayerState();
L.applyDisplayOverlayDefaults(defLayers, cfgOverlays);
const defaults = {
  lidar_fov: defLayers.lidar_fov.on,
  rgb_frustum_outlines: defLayers.rgb_frustum_outlines.on,
  coverage: defLayers.coverage.on,
  sensor_markers: defLayers.sensor_markers.on,
};
// Config override flips all four defaults.
const custom = L.createLayerState();
L.applyDisplayOverlayDefaults(custom, { lidar_fov: true, rgb_frustum_outlines: true, coverage: true, sensor_markers: false });
const flipped = {
  lidar_fov: custom.lidar_fov.on,
  rgb_frustum_outlines: custom.rgb_frustum_outlines.on,
  coverage: custom.coverage.on,
  sensor_markers: custom.sensor_markers.on,
};
// Per-device disable within a group only hides that device in that group.
L.setLayerEnabled(defLayers, 'lidar_fov', true);
L.setLayerDeviceEnabled(defLayers, 'lidar_fov', 'lidar_left', false);
L.setLayerDeviceEnabled(defLayers, 'sensor_markers', 'rgb_top', false);
const perDevice = {
  lidarFovLeft: L.isLayerDeviceVisible(defLayers, 'lidar_fov', 'lidar_left'),
  lidarFovRight: L.isLayerDeviceVisible(defLayers, 'lidar_fov', 'lidar_right'),
  markerTop: L.isLayerDeviceVisible(defLayers, 'sensor_markers', 'rgb_top'),
  markerLeft: L.isLayerDeviceVisible(defLayers, 'sensor_markers', 'lidar_left'),
  coverageLeftOff: L.isLayerDeviceVisible(defLayers, 'coverage', 'lidar_left'),
};
// RGB frustum outlines vs RGB texture layers in Sim view and Fusion view.
L.syncRgbLayers(defLayers, ['rgb_top', 'rgb_left'], 0.85);
const rgbOffBoth = {
  simTop: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_top', 'sim'),
  fusionTop: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_top', 'fusion'),
};
L.setLayerEnabled(defLayers, 'rgb_frustum_outlines', true);
L.setRgbLayerEnabled(defLayers, 'rgb_top', true);        // texture layer ON for rgb_top only
L.setLayerDeviceEnabled(defLayers, 'rgb_frustum_outlines', 'rgb_left', false);
const rgbMixed = {
  simTopOutlineWithTexOn: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_top', 'sim'),
  fusionTopOutlineWithTexOn: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_top', 'fusion'),
  fusionLeftHidden: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_left', 'fusion'),
  simLeftHidden: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_left', 'sim'),
};
L.setLayerDeviceEnabled(defLayers, 'rgb_frustum_outlines', 'rgb_left', true);
const rgbLeftReenabled = {
  fusionLeft: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_left', 'fusion'),
  simLeft: L.shouldDrawRgbFrustumOutline(defLayers, 'rgb_left', 'sim'),
};
console.log(JSON.stringify({ defaults, flipped, perDevice, rgbOffBoth, rgbMixed, rgbLeftReenabled }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'), json.dumps(cc['display']['overlays']))
        self.assertEqual(r['defaults'], dict(lidar_fov=False, rgb_frustum_outlines=False, coverage=False, sensor_markers=True))
        self.assertEqual(r['flipped'], dict(lidar_fov=True, rgb_frustum_outlines=True, coverage=True, sensor_markers=False))
        self.assertEqual(r['perDevice'], dict(lidarFovLeft=False, lidarFovRight=True, markerTop=False, markerLeft=True, coverageLeftOff=False))
        self.assertEqual(r['rgbOffBoth'], dict(simTop=False, fusionTop=False))
        # When rgb_top texture layer is ON in Fusion view, standalone outline yields to texture layer; in Sim view it still follows rgb_frustum_outlines.
        self.assertEqual(r['rgbMixed'], dict(simTopOutlineWithTexOn=True, fusionTopOutlineWithTexOn=False, fusionLeftHidden=False, simLeftHidden=False))
        self.assertEqual(r['rgbLeftReenabled'], dict(fusionLeft=True, simLeft=True))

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

    def test_js_page_subscriptions(self):
        """What each page asks the gateway for, one entry per tab the viewer actually has.

        This replaces `computeStreamSubscriptions`, which nothing in the application called: it spoke of
        a page named 'overview' that the 2026-12-15 redesign had already renamed to 'fusion', and had no
        robot key at all. The live decision in shell/state.js, which the browser really used, sent the
        robot page down the sensors branch -- so it subscribed to all nine instruments' pictures and
        every scan while drawing nothing but the two payload tiles (fixed 2026-12-20).
        """
        script = r"""
const L = require(process.argv[1]);
const RGB = ['rgb_top', 'rgb_left', 'rgb_right'], TH = ['thermal_left', 'thermal_right'];
const layers = L.createLayerState();
L.syncRgbLayers(layers, RGB, 0.85);
const call = o => L.pageSubscriptions(Object.assign({ layers, rgbIds: RGB, thermalIds: TH }, o));
const out = {
  keys: Object.keys(call({ page: 'fusion', viewMode: 'fusion' })).sort(),
  simView: call({ page: 'fusion', viewMode: 'sim' }),
  fusionView: call({ page: 'fusion', viewMode: 'fusion' }),
  fusionPip: call({ page: 'fusion', viewMode: 'fusion', pipOn: true }),
  fusionPipReplay: call({ page: 'fusion', viewMode: 'fusion', pipOn: true, isReplay: true }),
  robot: call({ page: 'robot' }),
  sensors: call({ page: 'sensors' }),
  sensorsPres: call({ page: 'sensors', selectedDevice: 'presentation' }),
  unknownPage: call({ page: 'nonsense', viewMode: 'sim' }),
  noPage: call({ viewMode: 'sim' }),
};
L.setLayerEnabled(layers, 'lidar_scan', true);
L.setRgbLayerEnabled(layers, 'rgb_top', true);
out.fusionOneRgb = call({ page: 'fusion', viewMode: 'fusion' });
out.simWithRgbOn = call({ page: 'fusion', viewMode: 'sim' });
out.perfMatchesFusion = JSON.stringify(call({ page: 'perf', viewMode: 'fusion' }))
                     === JSON.stringify(call({ page: 'fusion', viewMode: 'fusion' }));
out.robotWithEverythingOn = call({ page: 'robot', viewMode: 'sim', pipOn: true });
console.log(JSON.stringify(out));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual(r['keys'], ['presentation', 'rgb_streams', 'robot', 'scans', 'thermal_streams'],
                         'every request carries every key, so a page cannot leave one at the gateway default')

        def subs(presentation=False, scans=False, rgb=(), thermal=(), robot=False):
            return dict(presentation=presentation, scans=scans, rgb_streams=list(rgb),
                        thermal_streams=list(thermal), robot=robot)

        # The robot page: the payload frames and nothing else. The defect, pinned.
        self.assertEqual(r['robot'], subs(robot=True))
        self.assertEqual(r['robotWithEverythingOn'], subs(robot=True),
                         'the robot page asks for the same streams whatever the fusion view was left on')
        # No other page asks for the robot's frames: they are two per mission and only that page shows them.
        for page in ('simView', 'fusionView', 'sensors', 'sensorsPres', 'unknownPage'):
            self.assertFalse(r[page]['robot'], page)
        # The fusion stage: the presentation picture in sim view, the layers that are switched on.
        self.assertEqual(r['simView'], subs(presentation=True))
        self.assertEqual(r['fusionView'], subs())
        self.assertEqual(r['fusionPip'], subs(presentation=True), 'the picture-in-picture needs the frames')
        self.assertEqual(r['fusionPipReplay'], subs(), 'a recorded pass has no presentation frames')
        self.assertEqual(r['fusionOneRgb'], subs(scans=True, rgb=['rgb_top']))
        self.assertEqual(r['simWithRgbOn'], subs(presentation=True, scans=True),
                         'sim view draws no camera planes, so their frames are not asked for')
        self.assertTrue(r['perfMatchesFusion'], '性能 measures the fusion page, so it subscribes alike')
        # The sensors grid shows all nine at once.
        self.assertEqual(r['sensors'], subs(scans=True, rgb=['rgb_left', 'rgb_right', 'rgb_top'],
                                            thermal=['thermal_left', 'thermal_right']))
        self.assertEqual(r['sensorsPres']['presentation'], True)
        # An unknown or absent page falls back to the fusion page rather than subscribing to nothing.
        self.assertEqual(r['unknownPage'], r['simView'])
        self.assertEqual(r['noPage'], r['simView'])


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

    def test_thermal_layer_promotion_config_defaults_placeholder_hotspots_and_subscriptions(self):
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

// Toggling thermal cloud on/off syncs fused cloud colourMode and restores fallback mode
L.setThermalCloudEnabled(layers, true, 'rgb');
const afterEnable = { on: layers.thermal.on, mode: layers.lidar_accum.colorMode };
L.setThermalCloudEnabled(layers, false, 'device');
const afterDisable = { on: layers.thermal.on, mode: layers.lidar_accum.colorMode };

// 3. Config-driven defaults override (cloud_layer_default: true)
const customTh = Object.assign({}, cfg.display.thermal, { cloud_layer_default: true, hotspots_default: false, preview_in_sim_default: false, frustum_outlines_default: true });
const layersCustom = L.createLayerState(cfg.display.overlays, customTh);
L.syncThermalLayerAvailability(layersCustom, true, customTh);
const customState = {
  thermalOn: layersCustom.thermal.on,
  colorMode: layersCustom.lidar_accum.colorMode,
  hotspotsOn: layersCustom.thermal_hotspots.on,
  previewOn: layersCustom.thermal_preview.on,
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

// 6. Hotspots relay and formatting (part assigned, unassigned, and optional t_mean_c)
const hsList = L.activeThermalHotspots(null, cloud);
const lbl0 = L.formatHotspotLabel(hsList[0]);
const lbl1 = L.formatHotspotLabel(hsList[1]);
const lblMean = L.formatHotspotLabel(Object.assign({}, hsList[0], { t_mean_c: 68.4 }));

// 7. Which pages ask for the thermal cameras' frames
const TH = ['thermal_left', 'thermal_right'];
const subSim = L.pageSubscriptions({ page: 'fusion', viewMode: 'sim', layers, thermalIds: TH });
const subFus = L.pageSubscriptions({ page: 'fusion', viewMode: 'fusion', layers, thermalIds: TH });
const subSens = L.pageSubscriptions({ page: 'sensors', layers, thermalIds: TH });
const subRobot = L.pageSubscriptions({ page: 'robot', layers, thermalIds: TH });

console.log(JSON.stringify({
  validOk, badMissing: badRes.missing, plannedBefore, hasBefore, hasAfter, promoted,
  afterEnable, afterDisable, customState, phDefault, phCleared, phFromMeta,
  stMeasured, stUnobs, thInfo, lbl0, lbl1, lblMean, subSim, subFus, subSens, subRobot,
}));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'), json.dumps(cc), json.dumps(cloud))
        self.assertTrue(r['validOk'])
        self.assertIn('display.thermal.hotspot_color', r['badMissing'])
        self.assertEqual(r['plannedBefore'], dict(planned=True, on=False))
        self.assertFalse(r['hasBefore'])
        self.assertTrue(r['hasAfter'])
        self.assertEqual(r['promoted'], dict(planned=False, on=False, opacity=0.9, mode='rgb'))
        self.assertEqual(r['afterEnable'], dict(on=True, mode='thermal'))
        self.assertEqual(r['afterDisable'], dict(on=False, mode='device'))
        self.assertEqual(r['customState'], dict(thermalOn=True, colorMode='thermal', hotspotsOn=False, previewOn=False, frustumsOn=True))
        self.assertTrue(r['phDefault'])
        self.assertFalse(r['phCleared'])
        self.assertTrue(r['phFromMeta'])
        self.assertLess(r['stUnobs']['alpha'], r['stMeasured']['alpha'])
        self.assertEqual(r['stUnobs']['color'], cc['display']['thermal']['unobserved_color'])
        self.assertEqual((r['thInfo']['state'], r['thInfo']['observed'], r['thInfo']['unobserved']), ('ok', 7, 3))
        self.assertIn('bearing_1_left', r['lbl0']['title'])
        self.assertIn('max 76.2°C', r['lbl0']['statsLine'])
        self.assertIn('stat 71.8°C', r['lbl0']['statsLine'])
        self.assertIn('unassigned (right)', r['lbl1']['title'])
        self.assertIn('mean 68.4°C', r['lblMean']['statsLine'])
        # Only the sensors grid shows the thermal cameras' pictures, so only it asks for their frames.
        # The thermal LAYER of the fused cloud is not a camera subscription: the temperatures travel in
        # the fusion cloud, which every browser receives (backend/fusion_worker.py relays it per scan).
        self.assertEqual(r['subSens']['thermal_streams'], ['thermal_left', 'thermal_right'])
        self.assertEqual(r['subSim']['thermal_streams'], [])
        self.assertEqual(r['subFus']['thermal_streams'], [])
        self.assertEqual(r['subRobot']['thermal_streams'], [],
                         'the robot page asked for both gantry thermal heads until 2026-12-20')


class ViewerCandidates(unittest.TestCase):
    def test_label_lists_candidates(self):
        script = r"""
const L = require(process.argv[1]);
const h = {id: 0, part: 'bearing_1_left', side: 'left', t_peak_c: 70, t_stat_c: 69, delta_c: 42, n_voxels: 80,
           t_reference_c: 27, state: 'candidate', part_candidates: [{name: 'wheel_1_left', distance_m: 0, centre_distance_m: 0.06}]};
const a = L.formatHotspotLabel(h);
const b = L.formatHotspotLabel(Object.assign({}, h, {part_candidates: undefined}));
console.log(JSON.stringify({a, b}));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js'))
        self.assertEqual(r['a']['candidates'], ['wheel_1_left'])
        self.assertIn('alt: wheel_1_left', r['a']['detailLine'])
        self.assertEqual(r['b']['candidates'], [])
        self.assertNotIn('alt:', r['b']['detailLine'])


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
