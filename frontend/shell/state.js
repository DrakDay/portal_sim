// Shared state of the viewer (S), configuration helpers, render scheduling, decoded payload caches, stream subscriptions
// and control requests. Loaded before every page: the other scripts read S and call schedule().
'use strict';
const $ = id => document.getElementById(id);
const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const known = v => v !== null && v !== undefined && !Number.isNaN(+v);
// A value that rounds to zero has no sign: "-0.00" would read as moving backwards.
const fmt = (v, d = 2, u = '') => (known(v) ? `${(+v).toFixed(d).replace(/^-(0(\.0*)?)$/, '$1')}${u}` : '—');
const fmtInt = v => (known(v) ? Number(v).toLocaleString() : '—');
const seconds = (t, d = 1) => (known(t) ? `${(+t).toFixed(d)} s` : '—');
// Write HTML only when it changed: pages render on every event, and rewriting equal HTML would drop focus and scroll.
function put(el, html) { if (el.shownHtml !== html) { el.shownHtml = html; el.innerHTML = html; } }

const S = {
  cfg: null, disp: null, clientId: null, lastSubSig: null,
  acqKey: null, epoch: null, generation: null, pass_id: null,
  status: null, meta: null, health: null, fusion: null, cloud: null, frame: null, phases: [],
  acoustic: {},                                                   // array id -> fusion's latest sound map
  instrumentFrames: {}, scans: {}, removedBg: {}, browser: null,
  // Latest payload frame per robot camera. Apart from instrumentFrames: the robot is not one of the nine.
  robotFrames: {},
  conn: false, pending: false,
  page: 'live', mains: { live: 'sim', robot: 'sim' }, sensor: null, dataOpen: true,
  layers: FusionLogic.createLayerState(),
  simLayers: new Set(['marks']),                                  // what is drawn over the simulator picture
  thermalLive: false,
  orbit: null, followCart: true, preset: null, runs: null,
  scanMode: 'device', scanPointBudget: null, sim: null,
  hits: [], focus: null, cursor: null,
  // Kept for the pass that is open (samples.js): a replay that is played again or moved keeps them.
  passKey: null, alertOnsets: {}, series: Series.create(), track: [],
  inspection: null,                                               // the running inspection, as the gateway reports it
  inspections: null, details: {}, resultId: null, finding: 0, evidence: 0,
  dec: { scans: {}, bg: {}, cloud: null, grids: {} },
  images: {},
  profile: null, profileAt: 0,                                    // last 'profile' event, as received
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
  const pal = S.disp.colors.lidar_palette;
  return pal[Math.max(0, lidarIds().indexOf(id)) % pal.length];
}
function deviceHex(id) {
  const inst = instrument(id);
  const kind = inst ? inst.type : (S.health && S.health.devices[id] && S.health.devices[id].kind);
  if (kind === 'lidar') return lidarHex(id);
  return S.disp.colors[kind] || S.disp.colors.presentation;
}
const health = id => (S.health && S.health.devices && S.health.devices[id]) || null;
// One instrument's state: [class, name]. "Simulator not connected", "Not recorded" and "No data" are different things to whoever is looking.
function sensorStateText(id) {
  const h = health(id);
  if (!isReplay() && !S.conn) return ['off', 'Simulator not connected'];
  if (!h) return ['off', 'No state'];
  if (h.state === 'not captured') return ['off', isReplay() ? 'Not recorded' : 'Not captured'];
  return Labels.DEVICE_STATE[h.state] || ['idle', h.state];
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
// perf page and by render/stack_chart.js.
const pp = () => (S.cfg && S.cfg.profile_panel) || null;
const isReplay = () => Boolean(S.cfg && S.cfg.source === 'replay');
const simState = () => (S.status && S.status.state) || 'idle';
const seeking = () => Boolean(S.status && known(S.status.seeking));
const simT = () => (S.status && known(S.status.sim_t) ? S.status.sim_t : null);
// The last time known on the pass clock: the pass, and the robot's part once it is under way.
const passEnd = () => Math.max(0, (S.status && S.status.pass_sim_s) || 0, simT() || 0, ...S.phases.map(p => p.t));
const waypointOrder = () => ((S.cfg && S.cfg.robot && S.cfg.robot.waypoints) || []).map(w => w.id);
// Whether there is a pass to look at: a replay always has one, a live source while a simulator is connected.
const hasPass = () => isReplay() || S.conn;
// What the large picture shows: 'sim', 'cloud', 'map', an instrument id or one of the robot's camera streams.
function mainKey() {
  if (S.page === 'fusion') return 'cloud';
  if (S.page === 'sensors') return S.sensor;
  return S.mains[S.page] || null;
}

// ---------------------------------------------------------------- render scheduling
// Parts: 'rail', 'time' (the time bar), 'stage' (the large picture), 'feeds' (the small pictures), 'page' (the rest).
const dirty = new Set();
let raf = 0;
function schedule(...parts) {
  for (const p of parts) dirty.add(p);
  if (!raf) raf = requestAnimationFrame(flush);
}
const PAGES = {
  live: () => renderLive(), robot: () => renderRobot(), result: () => renderResult(), fusion: () => renderFusion(),
  sensors: () => renderSensors(), history: () => renderHistory(), perf: () => renderPerf(), new: () => renderNew(),
};
function flush() {
  raf = 0;
  const d = new Set(dirty); dirty.clear();
  if (d.has('rail')) renderRail();
  if (d.has('page')) PAGES[S.page]();
  if (d.has('time')) renderTimebar();
  if (d.has('stage') && mainKey()) renderStage();
  if (d.has('feeds')) paintFeeds();
}
const scheduleAll = () => schedule('rail', 'time', 'stage', 'feeds', 'page');

// Clicks: an element with data-act="name:argument" calls ACTIONS.name(argument, element).
const ACTIONS = {};
document.addEventListener('click', e => {
  const el = e.target.closest('[data-act]');
  if (!el || el.disabled) return;
  const [, name, arg] = /^([^:]*):?(.*)$/.exec(el.dataset.act);
  ACTIONS[name](arg, el);
});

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
// render/stage3d.js reads S.orbit every frame; the fusion page's buttons and a click on a finding set it.
function applyOrbitPreset(name) {
  const p = (S.disp && S.disp.orbit_presets || []).find(o => o.name === name);
  if (!p) return;
  const d2r = Math.PI / 180;
  S.orbit = { yaw: p.yaw_deg * d2r, pitch: p.pitch_deg * d2r, dist: p.dist_m, target: cartCentre() };
  S.preset = name; S.followCart = true; S.focus = null;
  schedule('stage', 'page');
}
// Where the cart is, from fusion's bounding box; without one, the middle of the rig at cart height.
// Measured geometry only: when the configuration has no position, none is invented.
function cartCentre() {
  const b = S.fusion && S.fusion.bbox_portal;
  const railZ = (S.cfg && S.cfg.portal && S.cfg.portal.rail_top_z) || 0;
  const h = (S.cfg && S.cfg.portal && S.cfg.portal.cart_height) || 0;
  return b && b.center ? [...b.center] : [0, 0, railZ + h / 2];
}
// Point the orbit camera at a finding, named by its part (bearing_1_left) or axle end (axle_2_right). The side of the
// track it is on decides which side it is seen from.
function focusFinding(part) {
  const f = Findings.fromFusion(S.fusion).find(x => x.part === part || x.location === part), p = f && findingPoint(f);
  if (!p) { showAck('This finding is not in the current cloud yet'); return; }
  const side = p[1] >= 0 ? 1 : -1;
  S.orbit = { yaw: side * 1.25, pitch: 0.32, dist: 1.25, target: p };
  S.followCart = false; S.preset = null; S.focus = { key: f.key, part: f.part };
  schedule('stage', 'page');
}
// The abnormal sounds of the current alert with the level fusion measured at each axle end.
function soundAlertsNow() { return FusionLogic.soundAlerts(S.fusion); }
// The hotspots of the current result, relayed from fusion/.
function hotspotsNow() { return FusionLogic.activeThermalHotspots(S.fusion, S.cloud); }

// Per-point colours of a decoded scan for a colour mode, or null when the mode has no per-point field
// to read (the caller then draws the layer in its stream colour). The arithmetic is logic/layers.js;
// this adds the display limits and the stream palette, which are state. The sensors page's tiles and the
// fusion page's 3D stage both use it.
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
  img.onload = () => { if (S.images[stream] && S.images[stream].img === img) schedule('stage'); };
  img.src = 'data:image/jpeg;base64,' + f.jpeg_b64;
  S.images[stream] = { frame: f, img };
  return null;
}

// ---------------------------------------------------------------- per-browser stream subscriptions
function subscriptions() {
  return Subscriptions.forPage({
    page: S.page, main: mainKey(), scanLayer: S.layers.lidar_scan.on, simScans: S.simLayers.has('lidar_scan'),
    rgbPlanes: Object.entries(S.layers.rgb_cameras).filter(([, l]) => l.on).map(([id]) => id),
    lidarIds: lidarIds(), rgbIds: instruments('rgb').map(i => i.id), thermalIds: instruments('thermal').map(i => i.id),
  });
}
async function postDisplay(patch) {
  try {
    const r = await fetch('/api/display', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(patch) });
    const d = await r.json();
    if (d && !d.ok) showAck(`Display setting refused: ${d.error}`, true);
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
      // `robot` first: a payload frame carries instrument: true as well on the replay path.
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
async function post(path, body) {
  const r = await fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
  return r.json();
}
async function send(cmd, args = {}) {
  if (S.pending) return false;
  S.pending = true; schedule('rail', 'time', 'page');
  try {
    const a = await post('/api/control', { cmd, args });
    if (a.ok) { if (a.state && S.status) S.status.state = a.state; return true; }
    showAck(a.error || 'Command refused', true);
  } catch (e) {
    showAck(String(e), true);
  } finally {
    S.pending = false; schedule('rail', 'time', 'page');
  }
  return false;
}
