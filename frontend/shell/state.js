// Shared state of the viewer (S), labels, configuration helpers, render scheduling, decoded payload caches,
// stream subscriptions and control requests. Loaded first: every other script reads S and calls schedule().
'use strict';
const $ = id => document.getElementById(id);
const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const fmt = (v, d = 2, u = '') => (v === null || v === undefined || Number.isNaN(+v)) ? '—' : `${(+v).toFixed(d)}${u}`;
const fmtInt = v => (v === null || v === undefined) ? '—' : Number(v).toLocaleString();

// Display labels of contract enum values (unknown values are shown as they are).
const KIND_LABEL = { lidar: 'LiDAR', rgb: 'RGB 相机', thermal: '热像仪', acoustic: '声学相机', presentation: '演示相机' };
const DEFECT_LABEL = { bearing_overheat: '轴承过热', wheel_overheat: '车轮过热', abnormal_sound: '异响' };
const COMPONENT_LABEL = { bearing: '轴承', wheel: '车轮', axle: '车轴', body: '车体' };
const SIM_STATE_LABEL = { idle: '空闲', running: '运行中', paused: '已暂停', completed: '已完成', stopped: '已停止' };
const DEV_STATE = {
  ok: ['ok', '正常'], completed: ['ok', '已完成'], paused: ['idle', '已暂停'], idle: ['idle', '空闲'],
  stale: ['warn', '过期'], 'no data': ['err', '无数据'], 'not captured': ['off', '未采集'],
};
const sideLabel = s => (s === 'left' ? '左侧' : s === 'right' ? '右侧' : s);
function locationLabel(loc) {
  const m = /^axle_(\d+)_(left|right)$/.exec(loc || '');
  return m ? `第 ${m[1]} 轴 · ${sideLabel(m[2])}` : (loc || '—');
}
function partLabel(part) {
  const m = /^([a-z]+)_(\d+)_(left|right)$/.exec(part || '');
  return m ? `${COMPONENT_LABEL[m[1]] || m[1]} · 第 ${m[2]} 轴 · ${sideLabel(m[3])}` : (part || '未关联部件');
}

const S = {
  cfg: null, disp: null, clientId: null, lastSubSig: null,
  acqKey: null, epoch: null, generation: null, pass_id: null,
  status: null, meta: null, health: null, fusion: null, cloud: null, frame: null,
  acoustic: {},                                                   // array id -> fusion's latest sound map
  instrumentFrames: {}, scans: {}, removedBg: {}, browser: null,
  // Latest payload frame per robot camera (ptz_rgb / ptz_thermal). Kept apart from
  // instrumentFrames: the robot is an actuator, not one of the nine.
  robotFrames: {},
  conn: false, pending: false,
  page: 'fusion', viewMode: 'fusion',
  layers: FusionLogic.createLayerState(),
  thermalLive: false,
  orbit: null, followCart: true, preset: null, pipOn: true, runs: null,
  sensorFocus: false, focusScanMode: 'device', scanPointBudget: null, sim: null, simPanelOpen: false, simDraft: null,
  hits: [], focus: null,
  alertOnsets: {},
  selected: null, cursor: null,
  dec: { scans: {}, bg: {}, cloud: null, grids: {} },
  images: {},
  profile: null, profileAt: 0,                                    // 性能 page: last 'profile' event, as received
  perfMode: 'live',                                               // 性能 page: 实时 | 历史记录
  hist: { list: null, loading: false, error: null, sel: null, detail: null, range: null, compare: null, compareKey: '' },
};

// ---------------------------------------------------------------- config helpers
const instruments = type => ((S.cfg && S.cfg.instruments) || []).filter(i => !type || i.type === type);
const instrument = id => instruments().find(i => i.id === id) || null;
function lidarIds() {
  const ids = new Set(instruments('lidar').map(i => i.id));
  for (const [k, d] of Object.entries((S.meta && S.meta.devices) || {})) if (d.kind === 'lidar') ids.add(k);
  return [...ids].sort();
}
function lidarHex(id) {
  const pal = S.disp ? S.disp.colors.lidar_palette : ['#38bdf8'];
  return pal[Math.max(0, lidarIds().indexOf(id)) % pal.length];
}
function deviceHex(id) {
  const inst = instrument(id);
  const kind = inst ? inst.type : (S.health && S.health.devices[id] && S.health.devices[id].kind);
  if (!S.disp) return '#94a3b8';
  if (kind === 'lidar') return lidarHex(id);
  return S.disp.colors[kind] || S.disp.colors.presentation;
}
const health = id => (S.health && S.health.devices && S.health.devices[id]) || null;
function devState(id) {
  const h = health(id);
  if (!h) return ['off', '无状态'];
  return DEV_STATE[h.state] || ['idle', h.state];
}
// One instrument's state as the viewer shows it: [css class, Chinese label]. A disconnected simulator
// and a stream this source never captured are distinguished from a device that IS reporting, because
// "no data" and "not captured" mean different things to whoever is looking (docs/DEVELOPER_GUIDE.md).
function sensorStateText(id) {
  const h = health(id);
  if (!isReplay() && !S.conn) return ['off', '仿真未连接'];
  if (h && h.state === 'not captured') return ['off', '未采集'];
  return devState(id);
}
// The latest frame of one instrument, or null when it belongs to an earlier acquisition. A frame of a
// finished pass is never shown under a new one.
function currentSound(id) {
  const a = S.acoustic[id];
  return a && Acq.isCurrent(S, a) ? a : null;
}
function currentFrame(id) {
  const f = S.instrumentFrames[id];
  return f && Acq.isCurrent(S, f) ? f : null;
}
// viewer.profile_panel as /api/config carries it, or null from a gateway that predates it. Read by the
// 性能 page and by render/stack_chart.js, so it is shell state rather than one page's helper.
const pp = () => (S.cfg && S.cfg.profile_panel) || null;
const hasPresentation = () => Boolean(S.meta && S.meta.streams && S.meta.streams.presentation);
const isReplay = () => Boolean(S.cfg && S.cfg.source === 'replay');
const simState = () => (S.status && S.status.state) || 'idle';
const seeking = () => S.status && S.status.seeking !== null && S.status.seeking !== undefined;

// ---------------------------------------------------------------- render scheduling
const dirty = new Set();
let raf = 0;
function schedule(...parts) {
  for (const p of parts) dirty.add(p);
  if (!raf) raf = requestAnimationFrame(flush);
}
function flush() {
  raf = 0;
  const d = new Set(dirty); dirty.clear();
  if (d.has('top')) renderTop();
  if (d.has('timeline')) renderTimeline();
  if (S.page === 'fusion') {
    if (d.has('side')) renderSide();
    if (d.has('stage')) renderStage();
  } else if (S.page === 'perf') {
    if (d.has('perf')) renderPerf();
  } else if (S.page === 'robot') {
    if (d.has('robot')) renderRobot();
  } else if (d.has('sensors')) {
    renderSensors();
  }
}
const scheduleAll = () => schedule('top', 'timeline', 'side', 'stage', 'sensors', 'perf', 'robot');

// ---------------------------------------------------------------- decoded payload caches
function b64ToU8(b64) {
  if (!b64) return new Uint8Array(0);
  const bin = atob(b64), u8 = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  return u8;
}
function b64ToF32(b64) {
  if (!b64) return new Float32Array(0);
  const bin = atob(b64), buf = new ArrayBuffer(bin.length), u8 = new Uint8Array(buf);
  for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
  return new Float32Array(buf);
}
function decodedScan(stream, s) {
  const key = `${s.t_start}:${s.shown}`;
  const c = S.dec.scans[stream];
  if (c && c.key === key) return c;
  return (S.dec.scans[stream] = { key, xyz: b64ToF32(s.xyz_b64), range: s.range_b64 ? b64ToF32(s.range_b64) : null,
                                   intensity: s.intensity_b64 ? b64ToF32(s.intensity_b64) : null });
}
function decodedBg(stream, b) {
  const key = `${b.t_end}:${b.shown}`;
  const c = S.dec.bg[stream];
  if (c && c.key === key) return c;
  return (S.dec.bg[stream] = { key, xyz: b64ToF32(b.xyz_b64) });
}
function decodedCloud(c) {
  if (!c || !c.xyz_b64) return null;
  if (S.dec.cloud && S.dec.cloud.ref === c) return S.dec.cloud;
  const th = c.thermal && c.thermal.temperature_b64 ? c.thermal : null;
  S.dec.cloud = {
    ref: c, key: `${c.t_end}:${c.shown}:${(c.rgb_b64 || '').slice(0, 12)}:${th ? th.temperature_b64.slice(0, 12) : ''}`,
    xyz: b64ToF32(c.xyz_b64), src: b64ToF32(c.source_b64),
    rgb: c.rgb_b64 ? b64ToU8(c.rgb_b64) : null, coloured: c.coloured_b64 ? b64ToU8(c.coloured_b64) : null,
    range: c.range_b64 ? b64ToF32(c.range_b64) : null,
    thermal: th ? { temperature: b64ToF32(th.temperature_b64), observed: th.observed_b64 ? b64ToU8(th.observed_b64) : null } : null,
  };
  return S.dec.cloud;
}
function decodedGrid(stream, f) {
  if (!f || !f.radiometric) return null;
  const c = S.dec.grids[stream];
  if (c && c.ref === f) return c.grid;
  const grid = FusionLogic.decodeRadiometricGrid(f.radiometric);
  S.dec.grids[stream] = { ref: f, grid };
  return grid;
}
// How far the cart has travelled since the accumulated cloud's frame, so a point of that cloud can be
// drawn where the cart is NOW. Fusion's own number (fusion/lidar/motion.py, relayed per scan); the
// cloud's own value is used when a result has not arrived yet, and 0 when neither has.
const displacement = () => (S.fusion && S.fusion.displacement !== null && S.fusion.displacement !== undefined)
  ? S.fusion.displacement : ((S.cloud && S.cloud.displacement) ?? 0);

// ---- the 3D stage's orbit camera, and what it looks at -----------------------------------------------
// State, not a page: render/stage3d.js reads S.orbit every frame and calls applyOrbitPreset when there
// is none yet, and the fusion page's preset buttons set it. It lived in pages/fusion_page.js until
// Commit 5.2 (2026-12-20), so the renderer depended on a page having been parsed first.
function applyOrbitPreset(name) {
  const p = (S.disp && S.disp.orbit_presets || []).find(o => o.name === name);
  if (!p) return;
  const d2r = Math.PI / 180;
  S.orbit = { yaw: p.yaw_deg * d2r, pitch: p.pitch_deg * d2r, dist: p.dist_m, target: cartCentre() };
  S.preset = name; S.followCart = true; S.focus = null;
  schedule('stage', 'side');
}
// Where the cart is, from fusion's bounding box; without one, the middle of the rig at cart height.
// Measured geometry only -- no fallback invents a position the configuration has not got.
function cartCentre() {
  const b = S.fusion && S.fusion.bbox_portal;
  const railZ = (S.cfg && S.cfg.portal && S.cfg.portal.rail_top_z) || 0;
  const h = (S.cfg && S.cfg.portal && S.cfg.portal.cart_height) || 0;
  return b && b.center ? [...b.center] : [0, 0, railZ + h / 2];
}
// Point the orbit camera at a point of the cart frame. Sets the same S.orbit as applyOrbitPreset, so it belongs
// beside it: the alert panel calls it from a click on a defect, and the stage's hotspot overlay
// registers it as the action of the marker it draws.
function focusCartPoint(p, key, part) {
  if (!Array.isArray(p)) return;
  const c = [p[0] + displacement(), p[1], p[2]];
  const side = c[1] >= 0 ? 1 : -1;
  S.orbit = { yaw: side * 1.25, pitch: 0.32, dist: 1.25, target: c };
  S.followCart = false; S.preset = null; S.focus = { key, part };
  schedule('stage', 'side');
}
function focusHotspot(h, key) { if (h) focusCartPoint(h.centroid_cart_m, key, h.part); }
// The abnormal sounds of the current alert with the level fusion measured at each axle end.
function soundAlertsNow() { return FusionLogic.soundAlerts(S.fusion); }
function focusSound(v) { focusCartPoint(v.nominal_cart_m, `abnormal_sound@${v.name}`, v.name); }
// The hotspots of the current result, relayed from fusion/. Both the alert panel and the stage's
// hotspot overlay draw them.
function hotspotsNow() { return FusionLogic.activeThermalHotspots(S.fusion, S.cloud); }

// Per-point colours of a decoded scan for a colour mode, or null when the mode has no per-point field
// to read (the caller then draws the layer in its stream colour). The arithmetic is logic/layers.js;
// this binds in the display limits and the stream palette, which are state rather than logic.
//
// Here because BOTH the sensors page's tiles and the fusion page's 3D stage draw scans. It lived in
// pages/sensors_page.js until Commit 5.2 (2026-12-20) and render/stage_overlays.js called across into
// it -- a renderer depending on a page, and on that page having been parsed first.
function scanColours(dec, mode, id) {
  const limits = mode === 'range' ? S.disp.range_color_m : S.disp.intensity_color_range;
  return Layers.scanPointColours(dec, mode, limits, Projection.hexToRgb(lidarHex(id)), Projection);
}

// A frame of the inspection robot's payload, and which head it came from. Written once here because the
// test is subtle and was spelled out at four call sites: a payload frame carries robot: true, and on the
// replay path instrument: true as well, so `robot` has to be checked FIRST (the same order the gateway
// uses in backend/subscriptions.py). `entry` is the live channel's own nesting, kept for a frame relayed
// before the gateway flattened it.
const isRobotFrame = f => Boolean(f && (f.robot || (f.entry && f.entry.robot)));
const robotStreamOf = f => (f && (f.stream || (f.entry && f.entry.stream))) || null;

function frameImage(stream) {
  const f = S.instrumentFrames[stream];
  if (!f || !Acq.isCurrent(S, f) || !f.jpeg_b64) return null;
  const c = S.images[stream];
  if (c && c.frame === f) return c.img.complete && c.img.naturalWidth ? c.img : null;
  const img = new Image();
  img.onload = () => { if (S.images[stream] && S.images[stream].img === img) schedule('stage', 'sensors'); };
  img.src = 'data:image/jpeg;base64,' + f.jpeg_b64;
  S.images[stream] = { frame: f, img };
  return null;
}

// ---------------------------------------------------------------- per-browser stream subscriptions
// What THIS browser asks the gateway to send it, decided per page by FusionLogic.pageSubscriptions
// (pure, and unit-tested under Node). Display only: fusion, recording and device health are computed
// from every sample whatever a browser subscribes to (backend/subscriptions.py).
//
// The decision used to be made here, with `fusionPage = page === 'fusion' || page === 'perf'` and
// everything else taking the `!fusionPage` branch -- so the robot page, which draws nothing but the
// payload tiles, subscribed to all nine instruments' pictures and every scan, and the gateway encoded a
// JPEG per gantry camera per frame for a browser that showed none of them (2026-12-20).
function subscriptions() {
  return FusionLogic.pageSubscriptions({
    page: S.page, viewMode: S.viewMode, pipOn: S.pipOn, isReplay: isReplay(),
    selectedDevice: S.selected, layers: S.layers,
    rgbIds: instruments('rgb').map(i => i.id),
    thermalIds: instruments('thermal').map(i => i.id),
  });
}
async function postDisplay(patch) {
  try {
    const r = await fetch('/api/display', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(patch) });
    const d = await r.json();
    if (d && !d.ok) showAck(`显示设置被拒绝：${d.error}`, true);
  } catch (_) { /* display hints are best effort; fusion is unaffected */ }
}
function syncSubscriptions(force = false) {
  if (!S.clientId) return;
  const subs = subscriptions();
  const sig = JSON.stringify(subs);
  if (!force && sig === S.lastSubSig) return;
  S.lastSubSig = sig;
  postDisplay({ client_id: S.clientId, subscriptions: subs }).then(refreshLatest);
}
// After a subscription change the gateway sends newer samples only; the latest ones (e.g. while paused) come from a
// snapshot, merged for the current acquisition only.
async function refreshLatest() {
  try {
    const s = await (await fetch('/api/snapshot')).json();
    if (!Acq.isCurrent(S, s)) return;
    for (const f of Object.values(s.frames || {})) {
      if (!Acq.isCurrent(S, f)) continue;
      // `robot` first, as the gateway's own classifier tests it (backend/subscriptions.py classify_frame):
      // a payload frame carries instrument: true on the replay path, so an instrument-first test would
      // file it under instrumentFrames and the robot page would still find nothing. It was not merged
      // here at all until 2026-12-20, so switching to the robot page mid-dispatch showed empty tiles
      // until the NEXT inspection point published a frame.
      if (isRobotFrame(f)) {
        const stream = robotStreamOf(f);
        if (stream && f.jpeg_b64) S.robotFrames[stream] = f;
        continue;
      }
      const cur = S.instrumentFrames[f.stream];
      if (f.instrument && (!cur || !cur.jpeg_b64 || (f.seq ?? 0) >= (cur.seq ?? 0))) S.instrumentFrames[f.stream] = f;
    }
    if (s.frame && Acq.isCurrent(S, s.frame) && s.frame.jpeg_b64) S.frame = s.frame;
    for (const [k, sc] of Object.entries(s.scans || {})) if (Acq.isCurrent(S, sc) && !S.scans[k]) S.scans[k] = sc;
    scheduleAll();
  } catch (_) { /* best effort */ }
}

// ---------------------------------------------------------------- controls
let ackTimer = 0;
function showAck(text, isErr = false) {
  const el = $('ack');
  el.hidden = false; el.textContent = text; el.className = 'ack' + (isErr ? ' err' : '');
  clearTimeout(ackTimer);
  ackTimer = setTimeout(() => { el.hidden = true; }, isErr ? 8000 : 2500);
}
async function send(cmd, args = {}) {
  if (S.pending) return;
  S.pending = true; schedule('top');
  try {
    const r = await fetch('/api/control', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ cmd, args }) });
    const a = await r.json();
    if (a.ok) { if (a.state && S.status) S.status.state = a.state; showAck('✓ 已确认'); }
    else showAck(`✗ ${a.error || '被拒绝'}`, true);
  } catch (e) {
    showAck(`✗ ${e}`, true);
  } finally {
    S.pending = false; schedule('top', 'timeline');
  }
}
function playAction() {
  const st = simState();
  if (seeking()) return null;
  if (st === 'running') return ['pause', '⏸ 暂停'];
  if (st === 'paused') return ['resume', '▶ 继续'];
  if (st === 'idle' || st === 'completed') return ['start', st === 'completed' ? '▶ 重新开始' : '▶ 开始'];
  return null;
}
// Saving is decided before the pass starts, because a pass writes incrementally (a .npy per scan, a
// PNG per frame). Only 'start' carries it; pause/resume take no arguments.
$('btn-play').addEventListener('click', () => {
  const a = playAction();
  if (!a) return;
  const save = a[0] === 'start' && !!($('save-pass') && $('save-pass').checked);
  send(a[0], a[0] === 'start' ? { save } : {});
});
$('btn-reset').addEventListener('click', () => send('reset'));
$('speed').addEventListener('change', e => send('speed', { rate: e.target.value === 'max' ? null : +e.target.value }));
$('sim-presets').addEventListener('change', e => send('view', { preset: e.target.value }));
