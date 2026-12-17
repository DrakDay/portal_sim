"""M3 T5: deterministic unit tests for viewer thermal layers, iron palette, radiometric cursor readout,
hotspots, placeholder badge, config-driven defaults, and gateway thermal relay/subscriptions.
Uses synthetic contract messages only (no Isaac Sim, no thermal recordings required).
"""
from __future__ import annotations

import base64
import json
import shutil
import subprocess
import unittest
from pathlib import Path

import numpy as np

from portal_core.sensors import thermal as th
from portal_core.config import ConfigError, load_config

ROOT = Path(__file__).resolve().parents[1]
CFG = load_config(environ={})


def run_node(script: str, *args: str, stdin_data: str | None = None):
    node = shutil.which('node')
    if node is None:
        raise unittest.SkipTest('node not on PATH (optional test dependency for viewer JS unit tests)')
    proc = subprocess.run([node, '-e', script, *args], input=stdin_data, capture_output=True, text=True,
                          encoding='utf-8', errors='strict', check=False)
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout or '').strip()
        raise AssertionError(f'node exited with code {proc.returncode}: {detail}')
    return json.loads(proc.stdout)


def make_synthetic_thermal_frame_entry(*, stream='thermal_left', seq=1, sim_t=1.2, temp_img=None):
    if temp_img is None:
        temp_img = np.full((480, 640), 24.0, dtype=np.float64)
        temp_img[200:280, 280:360] = 75.5
    grid = th.radiometric_grid(temp_img, (160, 120))
    entry = dict(
        generation='g-m3', epoch=1, pass_id='pass_m3_synth', stream=stream, instrument=True, kind='thermal',
        seq=seq, sim_t=sim_t, raw_sim_t=sim_t,
        reference_time=dict(referenceTimeNumerator=int(round(sim_t * 30)), referenceTimeDenominator=30),
        width=640, height=480, encoding='png16_kelvin', kelvin_per_lsb=0.01,
        camera={}, palette='iron', range_c=[15.0, 80.0], radiometric=grid, rendered_wall=100.0,
    )
    th.validate_frame_entry(entry, live=True)
    return entry


def make_synthetic_hotspot(**kw):
    h = dict(
        id=0, side='left',
        centroid_cart_m=[-0.266, 0.4655, 0.114],
        bbox_cart_m=dict(min=[-0.31, 0.42, 0.08], max=[-0.22, 0.50, 0.15]),
        centroid_rel_m=[-0.266, 0.4655, 0.114],
        n_voxels=18, t_peak_c=76.2, t_stat_c=71.8, t_reference_c=26.5, delta_c=45.3,
        part='bearing_1_left', part_distance_m=0.0,
        evidence=dict(streams=['thermal_left', 'lidar_left'], frame_seqs=[12, 14, 16], t_first=2.1, t_last=2.5),
        state='candidate',
    )
    h.update(kw)
    th.validate_hotspot(h)
    return h


class ThermalViewerConfigAndGatewayTests(unittest.TestCase):
    def test_viewer_thermal_display_config_defaults_and_validation(self):
        from backend.client_config import build_client_config

        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        td = cc['display']['thermal']
        self.assertEqual(td['palette'], CFG.sensors.thermal.preview.palette)
        self.assertEqual(td['range_c'], list(CFG.sensors.thermal.preview.range_c))
        self.assertEqual(td['preview_rate_hz'], CFG.sensors.thermal.preview.rate_hz)
        self.assertEqual(td['preview_grid'], list(CFG.sensors.thermal.preview.grid))
        self.assertFalse(td['cloud_layer_default'])
        self.assertTrue(td['hotspots_default'])
        self.assertTrue(td['preview_in_sim_default'])
        self.assertFalse(td['frustum_outlines_default'])
        self.assertTrue(td['placeholder_temperatures'])

        # Live thermal instruments carry distorted intrinsics from portal_core.sensors.thermal.thermal_intrinsics
        th_insts = [i for i in cc['instruments'] if i['type'] == 'thermal']
        self.assertEqual(len(th_insts), 2)
        for ti in th_insts:
            self.assertIsNotNone(ti['intrinsics'])
            self.assertAlmostEqual(ti['intrinsics']['fx'], 341.515, places=2)
            self.assertAlmostEqual(ti['intrinsics']['distortion']['k1'], -0.118725, places=6)

        # Validation rejects invalid overrides with full dotted key paths
        bad = [
            ({'viewer': {'display': {'thermal': {'unobserved_color': 'grey'}}}}, 'hex colour'),
            ({'viewer': {'display': {'thermal': {'hotspot_color': '#123'}}}}, 'hex colour'),
            ({'viewer': {'display': {'thermal': {'default_opacity': 1.5}}}}, 'default_opacity'),
            ({'viewer': {'display': {'thermal': {'unobserved_opacity': -0.1}}}}, 'unobserved_opacity'),
            ({'viewer': {'display': {'thermal': {'unobserved_point_size_px': 0.0}}}}, 'unobserved_point_size_px'),
            ({'viewer': {'display': {'thermal': {'hotspots_default': 'yes'}}}}, 'hotspots_default'),
            ({'viewer': {'display': {'thermal': {'bogus_flag': True}}}}, 'unknown key'),
        ]
        for ov, pat in bad:
            with self.subTest(ov=ov), self.assertRaisesRegex(ConfigError, pat):
                load_config(environ={}, overrides=ov)

        # Config overrides propagate cleanly into client config
        custom = load_config(environ={}, overrides={'viewer': {'display': {'thermal': {
            'cloud_layer_default': True, 'hotspots_default': False,
            'preview_in_sim_default': False, 'frustum_outlines_default': True,
            'placeholder_temperatures': False,
        }}}})
        cc_custom = build_client_config(custom, source_kind='live', bg_pass=None, replay_pass=None)
        self.assertTrue(cc_custom['display']['thermal']['cloud_layer_default'])
        self.assertFalse(cc_custom['display']['thermal']['hotspots_default'])
        self.assertFalse(cc_custom['display']['thermal']['preview_in_sim_default'])
        self.assertTrue(cc_custom['display']['thermal']['frustum_outlines_default'])
        self.assertFalse(cc_custom['display']['thermal']['placeholder_temperatures'])

    def test_replay_client_config_reads_thermal_manifest_fields(self):
        from backend.client_config import build_client_config

        manifest = {
            'pass_id': 'pass_th_replay',
            'devices': {
                'thermal_left': {
                    'kind': 'thermal',
                    'model': 'FLIR A70 95 deg',
                    'effective': {'resolution': [640, 480], 'fps': 30.0, 'hfov_deg': 95.0, 'vfov_deg': 74.0},
                    'synthesis': {'model': 'instance seg', 'note': 'synthetic, placeholder'},
                },
            },
            'calibration': {
                'thermal_left': {
                    'frame_id': 'portal/thermal_left',
                    'origin': [0.0, 0.713, 0.173],
                    'rpy_deg': [0.0, 0.0, -90.0],
                    'intrinsics': {'width': 640, 'height': 480, 'fx': 341.5, 'fy': 341.5, 'cx': 320.0, 'cy': 240.0},
                },
            },
            'streams': {},
        }
        cc = build_client_config(CFG, source_kind='replay', bg_pass=None, replay_pass='pass_th_replay',
                                 replay_manifest=manifest)
        by_id = {i['id']: i for i in cc['instruments']}
        tl = by_id['thermal_left']
        self.assertEqual(tl['calibration_source'], 'manifest')
        self.assertEqual(tl['resolution'], [640, 480])
        self.assertEqual(tl['nominal_hz'], 30.0)
        self.assertEqual(tl['fov_deg'], [95.0, 74.0])
        self.assertEqual(tl['synthesis']['note'], 'synthetic, placeholder')
        self.assertEqual(by_id['thermal_right']['calibration_source'], 'not_recorded')

    def test_gateway_thermal_frames_subscriptions_backfill_and_fusion_layer_relay(self):
        from backend.app import Gateway

        gw = Gateway('live', viewer_cfg=CFG.viewer, presets={}, instruments=[
            dict(id=i.id, type=i.type, frame=i.frame) for i in CFG.sensors.instances
        ])
        acq = dict(generation='g-m3', epoch=1)
        meta = dict(
            pass_id='pass_m3_synth',
            devices=dict(
                lidar_left=dict(kind='lidar', scan_period_ns=100_000_000),
                thermal_left=dict(kind='thermal', model='FLIR A70',
                                  effective=dict(resolution=[640, 480], fps=30.0),
                                  synthesis=dict(note='synthetic, placeholder')),
                thermal_right=dict(kind='thermal', model='FLIR A70',
                                   effective=dict(resolution=[640, 480], fps=30.0)),
            ),
            streams=dict(thermal_left=dict(kind='thermal', preview_hz=15.0)),
            calibration={},
        )
        gw.on_message(dict(type='meta', meta=meta, generation='g-m3', epoch=1, acq=acq))

        snap_a, client_a = gw.subscribe()
        snap_b, client_b = gw.subscribe()

        # Validation rejects malformed thermal_streams
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'thermal_streams': 'left'}})[0], 400)
        self.assertEqual(gw.set_display_options({'client_id': snap_a['client_id'], 'subscriptions': {'thermal_streams': [123]}})[0], 400)

        # Client A unsubscribes from thermal_streams (e.g. Fusion view); Client B subscribes only to thermal_left
        code_a, body_a = gw.set_display_options({
            'client_id': snap_a['client_id'],
            'subscriptions': {'presentation': False, 'scans': False, 'rgb_streams': [], 'thermal_streams': []},
        })
        self.assertEqual((code_a, body_a['subscriptions']['thermal_streams']), (200, []))
        code_b, body_b = gw.set_display_options({
            'client_id': snap_b['client_id'],
            'subscriptions': {'presentation': False, 'scans': False, 'rgb_streams': [], 'thermal_streams': ['thermal_left']},
        })
        self.assertEqual((code_b, body_b['subscriptions']['thermal_streams']), (200, ['thermal_left']))

        e_left = make_synthetic_thermal_frame_entry(stream='thermal_left', seq=1, sim_t=1.2)
        e_right = make_synthetic_thermal_frame_entry(stream='thermal_right', seq=1, sim_t=1.2)
        gw.on_message(dict(type='frame', acq=acq, entry=e_left, jpeg=b'\xff\xd8L\xff\xd9', received_wall=100.05))
        gw.on_message(dict(type='frame', acq=acq, entry=e_right, jpeg=b'\xff\xd8R\xff\xd9', received_wall=100.06))

        def drain(c):
            out = []
            while (item := c.get(0.0)) is not None:
                out.append(item)
            return out

        self.assertEqual(drain(client_a), [])
        ev_b = drain(client_b)
        self.assertEqual([(e, p['stream'], p['kind']) for e, p in ev_b], [('frame', 'thermal_left', 'thermal')])
        self.assertEqual(ev_b[0][1]['palette'], 'iron')
        self.assertEqual(ev_b[0][1]['radiometric']['width'], 160)
        self.assertEqual(gw.state.devices['thermal_left'].received, 1)
        self.assertEqual(gw.state.devices['thermal_right'].received, 1)

        # Client A enables thermal_right -> immediate backfill of cached thermal_right frame!
        code_a2, _ = gw.set_display_options({
            'client_id': snap_a['client_id'],
            'subscriptions': {'thermal_streams': ['thermal_right']},
        })
        self.assertEqual(code_a2, 200)
        bf = drain(client_a)
        self.assertEqual([(e, p['stream'], p['seq']) for e, p in bf], [('frame', 'thermal_right', 1)])

        # Relay fusion_cloud with thermal layer + fusion with thermal_hotspots verbatim
        n = 12
        temps = np.linspace(22.0, 76.0, n).astype(np.float32)
        temps[::4] = np.nan
        hs = make_synthetic_hotspot()
        layer = th.encode_thermal_layer(temps, temps + 1.0, np.isfinite(temps), np.full(n, 5, np.uint16),
                                        range_c=(15.0, 80.0), hotspots=[hs], streams=['thermal_left'])
        th.validate_thermal_layer(layer, n)
        cloud = dict(points=n, shown=n, frame='cart', xyz_b64='', source_b64='', sources=['lidar_left'],
                     displacement=0.5, t_end=2.5, thermal=layer)
        res = dict(stream='lidar_left', t_start=2.4, t_end=2.5, points=100, foreground=50,
                   v_scan=0.25, v_est=0.25, displacement=0.5, accumulated=n, alerts=[],
                   thermal_hotspots=[hs], proc_ms=5.0, latency_ms=8.0, budget_ms=100.0, processed=1, backlog=0, background=False)
        gw._on_fusion(res, cloud, acq)

        ev_a_fus = drain(client_a)
        self.assertEqual([e for e, _ in ev_a_fus], ['fusion', 'fusion_cloud'])
        self.assertEqual(ev_a_fus[0][1]['thermal_hotspots'][0]['part'], 'bearing_1_left')
        self.assertEqual(ev_a_fus[1][1]['thermal']['unit'], 'C')
        self.assertEqual(len(ev_a_fus[1][1]['thermal']['hotspots']), 1)

        # Obsolete epoch fusion thermal result is rejected
        gw._on_fusion(res, cloud, dict(generation='g-old', epoch=0))
        self.assertEqual(drain(client_a), [])
        self.assertEqual(gw.state.rejected['fusion'], 1)


class ThermalViewerJsTests(unittest.TestCase):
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

// 7. Thermal stream subscriptions in Sim view, Fusion view, and Sensors page
const subSim = L.computeStreamSubscriptions({
  page: 'overview', viewMode: 'sim', layers, thermalIds: ['thermal_left', 'thermal_right'],
  thermalLive: true, activeThermalPreviewStream: 'thermal_left',
});
const subFus = L.computeStreamSubscriptions({
  page: 'overview', viewMode: 'fusion', layers, thermalIds: ['thermal_left', 'thermal_right'],
  thermalLive: true, activeThermalPreviewStream: 'thermal_left',
});
const subSens = L.computeStreamSubscriptions({
  page: 'sensors', viewMode: 'fusion', selectedDevice: 'thermal_right', selectedKind: 'thermal',
  layers, thermalIds: ['thermal_left', 'thermal_right'], thermalLive: true,
});

console.log(JSON.stringify({
  validOk, badMissing: badRes.missing, plannedBefore, hasBefore, hasAfter, promoted,
  afterEnable, afterDisable, customState, phDefault, phCleared, phFromMeta,
  stMeasured, stUnobs, thInfo, lbl0, lbl1, lblMean, subSim, subFus, subSens,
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
        self.assertEqual(r['subSim']['thermal_streams'], ['thermal_left'])
        self.assertEqual(r['subFus']['thermal_streams'], [])
        self.assertEqual(r['subSens']['thermal_streams'], ['thermal_right'])


if __name__ == '__main__':
    unittest.main()
