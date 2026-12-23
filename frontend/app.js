// The viewer's start: configuration, the event stream of the gateway, the keyboard. It talks only to the gateway on the
// same origin. Everything shown comes from the gateway: results of fusion are relayed, never computed here, and data that
// is missing, old or not recorded says so.
'use strict';

// ---------------------------------------------------------------- data events
function newAcquisition(ev) {
  Acq.begin(S, ev);
  openPass(ev);
  S.dec = { scans: {}, bg: {}, cloud: null, grids: {} };
  S.images = {}; S.focus = null; S.cursor = null;
  S.phases = ev.phases || [];
  glCloud.key = null;
}
function syncThermal() {
  const cur = {};
  for (const [k, f] of Object.entries(S.instrumentFrames)) if (f && Acq.isCurrent(S, f)) cur[k] = f;
  const was = S.thermalLive;
  S.thermalLive = FusionLogic.hasThermalData({ healthDevices: S.health && S.health.devices, meta: S.meta, cloud: S.cloud, fusion: S.fusion, instrumentFrames: cur });
  FusionLogic.syncThermalLayerAvailability(S.layers, S.thermalLive, S.disp.thermal);
  if (was !== S.thermalLive) schedule('page', 'stage');
}
function onStatus(st) {
  const was = simState();
  S.status = st; S.conn = st.sim_connected !== false;
  sampleStatus(st);
  if (was !== simState()) schedule('feeds');                          // "no picture" says something else in another state
  schedule('rail', 'time', 'page', ...(S.page === 'robot' || mainKey() === 'map' ? ['stage', 'feeds'] : []));
  runNextStep();
}
function onFrame(f) {
  // `robot` before `instrument`: a payload frame carries both in a replay (shell/state.js isRobotFrame).
  if (isRobotFrame(f)) { S.robotFrames[robotStreamOf(f)] = f; schedule('stage', 'feeds'); return; }
  if (f.instrument) { S.instrumentFrames[f.stream] = f; if (f.kind === 'thermal') { syncThermal(); sampleFrame(f); } }
  else S.frame = f;
  schedule('stage', 'feeds', ...(S.page === 'sensors' ? ['page'] : []));
}
function onFusion(f) {
  S.fusion = f;
  if (f.removed_bg && f.removed_bg.stream) S.removedBg[f.removed_bg.stream] = f.removed_bg;
  sampleFusion(f);
  schedule('rail', 'time', 'page', 'stage');
}
function applySnapshot(s) {
  newAcquisition(s);
  if (s.client_id) { S.clientId = s.client_id; S.lastSubSig = null; }
  S.linked = true;
  S.status = s.status; S.meta = s.meta; S.health = s.health; S.conn = s.sim_connected;
  S.fusion = s.fusion; S.cloud = s.fusion_cloud; S.scans = s.scans || {}; S.removedBg = s.removed_bg || {}; S.acoustic = s.acoustic || {};
  if (s.frame && Acq.isCurrent(S, s.frame)) S.frame = s.frame;
  for (const f of Object.values(s.frames || {})) {
    // A snapshot can carry the photographs of the last dispatch; under a new pass they would claim a robot went out.
    if (!Acq.isCurrent(S, f)) continue;
    if (isRobotFrame(f)) S.robotFrames[robotStreamOf(f)] = f;
    else if (f.instrument) { S.instrumentFrames[f.stream] = f; sampleFrame(f); }
  }
  if (S.fusion) sampleFusion(S.fusion);
  if (S.status) sampleStatus(S.status);
  Object.values(S.acoustic).forEach(sampleSound);
  syncThermal();
  if (S.layers.removed_bg.on) postDisplay({ removed_bg: true });
  if (s.display_options && known(s.display_options.max_points_per_scan)) S.scanPointBudget = s.display_options.max_points_per_scan;
  syncSubscriptions(true);
  scheduleAll();
  if (!S.runs) loadRuns();
  loadInspections();
  runNextStep();
}
function connect() {
  const es = new EventSource('/api/events');
  const on = (name, fn) => es.addEventListener(name, e => fn(JSON.parse(e.data)));
  const onCurrent = (name, fn) => on(name, ev => { if (Acq.isCurrent(S, ev)) fn(ev); });
  on('snapshot', applySnapshot);
  on('meta', m => { newAcquisition(m); S.meta = m; syncThermal(); scheduleAll(); });
  on('status', onStatus);
  on('health', h => { S.health = h; syncThermal(); schedule('page', 'feeds'); });
  onCurrent('scan', sc => { S.scans[sc.stream] = sc; schedule('feeds', 'stage', ...(S.page === 'sensors' ? ['page'] : [])); });
  onCurrent('frame', onFrame);
  onCurrent('acoustic', a => { S.acoustic[a.stream] = a; sampleSound(a); schedule('feeds', 'stage', 'page'); });
  onCurrent('fusion', onFusion);
  onCurrent('fusion_cloud', c => { S.cloud = c; syncThermal(); schedule('stage', 'feeds'); });
  on('connection', c => { S.conn = c.sim_connected; scheduleAll(); runNextStep(); });
  // The gateway keeps one inspection per pass; its report is listed once it is archived.
  on('inspection', i => { S.inspection = i; if (['archived', 'aborted'].includes(i.state)) { S.inspection = null; loadInspections(); loadRuns(); } schedule('rail', 'page'); });
  on('source', () => location.reload());                                // live and replay are different configurations
  on('ack', a => { if (a.state && S.status) S.status.state = a.state; schedule('rail', 'time'); });
  on('profile', p => { S.profile = p; S.profileAt = performance.now(); sampleProfile(p); if (S.page === 'perf') schedule('page'); });
  es.onerror = () => { S.linked = false; S.conn = false; scheduleAll(); };
}

// ---------------------------------------------------------------- keyboard
window.addEventListener('keydown', e => {
  const act = e.target.closest('[data-act]');
  // A drawn button (the wheels of the cart plan) answers the keys a real one does.
  if (act && !(act instanceof HTMLButtonElement) && (e.key === 'Enter' || e.key === ' ')) { e.preventDefault(); act.dispatchEvent(new MouseEvent('click', { bubbles: true })); return; }
  if (e.target.closest('input:not([type=range]), select, textarea')) return;
  if (e.code === 'Escape') closeMenus();
  else if (e.code === 'Space' && !e.target.closest('button, summary, a')) { e.preventDefault(); ACTIONS.play(); }
  else if ((e.code === 'ArrowLeft' || e.code === 'ArrowRight') && isReplay() && !e.target.closest('input') && simT() !== null) {
    seekTo(simT() + (e.code === 'ArrowRight' ? 1 : -1));
  }
  // One key per page, in the order of the rail.
  else if (e.key === '1') location.hash = '#live';
  else if (e.key === '2') location.hash = '#robot';
  else if (e.key === '3') location.hash = '#result';
  else if (e.key === '4') location.hash = '#fusion';
  else if (e.key === '5') location.hash = '#sensors';
  else if (e.key === '6') location.hash = '#history';
  else if (e.key === '7') location.hash = '#perf';
});

// ---------------------------------------------------------------- start
const SIM_POLL_MS = 1500, REFRESH_MS = 1000;
async function init() {
  initTheme();
  S.cfg = await getJson('/api/config');
  const chk = FusionLogic.validateDisplayConfig(S.cfg);
  if (!chk.ok) { showAck(`Invalid display configuration: ${chk.error}`, true); return; }
  S.disp = chk.display;
  S.layers = FusionLogic.createLayerState(S.disp.overlays, S.disp.thermal);
  Projection.setPalette(S.disp.thermal.palette, S.disp.thermal.palette_stops);
  FusionLogic.syncRgbLayers(S.layers, instruments('rgb').map(i => i.id), S.disp.rgb_frustum.default_opacity);
  for (const id of Object.keys(S.layers.rgb_cameras)) FusionLogic.setRgbLayerEnabled(S.layers, id, false);
  S.sensor = instruments()[0].id;
  showPage();
  connect();
  loadSim();
  setInterval(() => schedule('page', 'rail'), REFRESH_MS);               // ages and rates change between events
  setInterval(loadSim, SIM_POLL_MS);
}
init();
