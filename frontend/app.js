// Rail Cart Inspection Portal viewer (redesign 2026-12-15). Talks only to the gateway on the same origin.
// Everything shown comes from the gateway: fusion results are relayed, never computed here; missing, stale and
// not-captured data is labelled, never filled in.
'use strict';

// ---------------------------------------------------------------- data events
function newAcquisition(ev) {
  Acq.begin(S, ev);
  S.dec = { scans: {}, bg: {}, cloud: null, grids: {} };
  S.images = {}; S.alertOnsets = {}; S.focus = null; S.cursor = null;   // Acq.begin clears robotFrames
  glCloud.key = null;
}
function syncThermal() {
  const cur = {};
  for (const [k, f] of Object.entries(S.instrumentFrames)) if (f && Acq.isCurrent(S, f)) cur[k] = f;
  const was = S.thermalLive;
  S.thermalLive = FusionLogic.hasThermalData({ healthDevices: S.health && S.health.devices, meta: S.meta, cloud: S.cloud, fusion: S.fusion, instrumentFrames: cur });
  FusionLogic.syncThermalLayerAvailability(S.layers, S.thermalLive, S.disp && S.disp.thermal);
  if (was !== S.thermalLive) schedule('side', 'stage');
}
function recordAlertOnsets(f) {
  for (const d of (f.alert && f.alert.defects) || []) {
    const k = `${DEFECT_LABEL[d.type] || d.type} ${locationLabel(d.location)}`;
    if (!(k in S.alertOnsets)) S.alertOnsets[k] = f.t_end;
  }
}
function applySnapshot(s) {
  newAcquisition(s);
  if (s.client_id) { S.clientId = s.client_id; S.lastSubSig = null; }
  S.status = s.status; S.meta = s.meta; S.health = s.health; S.conn = s.sim_connected;
  S.fusion = s.fusion; S.cloud = s.fusion_cloud; S.scans = s.scans || {}; S.removedBg = s.removed_bg || {};
  S.acoustic = s.acoustic || {};
  if (s.frame && Acq.isCurrent(S, s.frame)) S.frame = s.frame;
  for (const f of Object.values(s.frames || {})) {
    if (!Acq.isCurrent(S, f)) continue;
    // Robot frames get the same acquisition test as the instruments': a snapshot can carry the last
    // dispatch's photographs, and showing them under a new pass claims a robot went out when it did not.
    // Tested before `instrument`, which a payload frame also carries on the replay path.
    if (isRobotFrame(f)) S.robotFrames[robotStreamOf(f)] = f;
    else if (f.instrument) S.instrumentFrames[f.stream] = f;
  }
  if (S.fusion) recordAlertOnsets(S.fusion);
  syncThermal();
  if (S.layers.removed_bg.on) postDisplay({ removed_bg: true });
  if (s.display_options && typeof s.display_options.max_points_per_scan === 'number') S.scanPointBudget = s.display_options.max_points_per_scan;
  syncSubscriptions(true);
  scheduleAll();
}
function connect() {
  const es = new EventSource('/api/events');
  const on = (name, fn) => es.addEventListener(name, e => fn(JSON.parse(e.data)));
  on('snapshot', applySnapshot);
  on('meta', m => { newAcquisition(m); S.meta = m; syncThermal(); scheduleAll(); });
  on('status', st => { S.status = st; S.conn = st.sim_connected !== false; schedule('top', 'timeline'); });
  on('health', hl => { S.health = hl; syncThermal(); schedule('side', 'sensors'); });
  on('scan', sc => {
    if (!Acq.isCurrent(S, sc)) return;
    S.scans[sc.stream] = sc;
    schedule(S.layers.lidar_scan.on ? 'stage' : 'side', 'sensors');
  });
  on('frame', f => {
    if (!Acq.isCurrent(S, f)) return;
    // `robot` before `instrument`: a payload frame carries both on the replay path, and an
    // instrument-first test would file it under instrumentFrames (shell/state.js isRobotFrame).
    if (isRobotFrame(f)) { S.robotFrames[robotStreamOf(f)] = f; schedule('robot'); return; }
    if (f.instrument) { S.instrumentFrames[f.stream] = f; if (f.kind === 'thermal') syncThermal(); }
    else { S.frame = f; if (S.viewMode === 'fusion') { renderPip(); return; } }
    schedule(S.viewMode === 'sim' || (S.layers.rgb_cameras[f.stream] || {}).on ? 'stage' : 'side', 'sensors');
  });
  on('acoustic', a => { if (!Acq.isCurrent(S, a)) return; S.acoustic[a.stream] = a; schedule('sensors'); });
  on('fusion', f => {
    if (!Acq.isCurrent(S, f)) return;
    S.fusion = f;
    if (f.removed_bg && f.removed_bg.stream) S.removedBg[f.removed_bg.stream] = f.removed_bg;
    recordAlertOnsets(f);
    schedule('stage', 'side', 'timeline');
  });
  on('fusion_cloud', c => { if (!Acq.isCurrent(S, c)) return; S.cloud = c; syncThermal(); schedule('stage', 'side'); });
  on('connection', c => { S.conn = c.sim_connected; schedule('top', 'stage'); });
  on('source', () => location.reload());             // the gateway switched live <-> replay: new configuration
  on('ack', a => { if (a.state && S.status) S.status.state = a.state; schedule('top'); });
  on('profile', p => { S.profile = p; S.profileAt = performance.now(); schedule('perf'); });
  es.onerror = () => { S.conn = false; schedule('top'); };
}

// ---------------------------------------------------------------- keyboard
window.addEventListener('keydown', e => {
  if (e.target.closest('input, select, textarea')) return;
  if (e.code === 'Escape') { if (S.sensorFocus) unfocusSensor(); else if (S.simPanelOpen) { S.simPanelOpen = false; renderSimPanel(); } }
  else if (e.code === 'Space') { e.preventDefault(); $('btn-play').click(); }
  else if ((e.code === 'ArrowLeft' || e.code === 'ArrowRight') && isReplay() && S.status && S.status.pass_sim_s) {
    const t = (S.status.sim_t || 0) + (e.code === 'ArrowRight' ? 1 : -1);
    send('seek', { t: Math.max(0, Math.min(S.status.pass_sim_s, Math.round(t * 1000) / 1000)) });
  }
  // One key per tab, in the order the tabs appear. The robot page had no shortcut at all until
  // 2026-12-20; it sits third in the tab bar, so it takes 3 and 性能 moves to 4 ([USER 2026-12-20]:
  // the keys follow the visible order rather than keeping 3 on 性能).
  else if (e.key === '1') location.hash = '#fusion';
  else if (e.key === '2') location.hash = '#sensors';
  else if (e.key === '3') location.hash = '#robot';
  else if (e.key === '4') location.hash = '#perf';
});

// ---------------------------------------------------------------- start
async function init() {
  S.cfg = await (await fetch('/api/config')).json();
  const chk = FusionLogic.validateDisplayConfig(S.cfg);
  S.disp = chk.ok ? chk.display : null;
  if (!S.disp) { $('stage-empty').hidden = false; $('stage-empty').textContent = `显示配置无效：${chk.error}`; }
  if (S.disp) {
    S.layers = FusionLogic.createLayerState(S.disp.overlays, S.disp.thermal);
    if (S.disp.thermal) Projection.setPalette(S.disp.thermal.palette, S.disp.thermal.palette_stops);
    FusionLogic.syncRgbLayers(S.layers, instruments('rgb').map(i => i.id), S.disp.rgb_frustum.default_opacity);
    for (const id of Object.keys(S.layers.rgb_cameras)) FusionLogic.setRgbLayerEnabled(S.layers, id, false);
    $('cam-presets').innerHTML = (S.disp.orbit_presets || []).map(o => `<button data-orbit="${esc(o.name)}">${esc(o.label)}</button>`).join('');
  }
  $('speed').innerHTML = S.cfg.speed.choices.map(c => `<option value="${c}">${c}×</option>`).join('')
    + (S.cfg.speed.allow_unthrottled ? '<option value="max">尽快</option>' : '');
  $('sim-presets').innerHTML = Object.entries(S.cfg.presets || {}).map(([k, p]) => `<option value="${esc(k)}">${esc(p.label)}</option>`).join('')
    + '<option value="free" disabled>自由视角（鼠标拖动）</option>';
  showPage();
  loadRuns();
  connect();
  setInterval(() => schedule('side', 'sensors', 'perf'), 1000);   // ages and rates keep moving between events
  loadSim();                                               // polled whenever the source is live (also after a switch)
  setInterval(() => { if (!isReplay()) loadSim(); }, 1500);
}
init();
