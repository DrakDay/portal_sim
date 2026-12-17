// Rail Cart Inspection Portal viewer (redesign 2026-12-15). Talks only to the gateway on the same origin.
// Everything shown comes from the gateway: fusion results are relayed, never computed here; missing, stale and
// not-captured data is labelled, never filled in.
'use strict';
const $ = id => document.getElementById(id);
const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const fmt = (v, d = 2, u = '') => (v === null || v === undefined || Number.isNaN(+v)) ? '—' : `${(+v).toFixed(d)}${u}`;
const fmtInt = v => (v === null || v === undefined) ? '—' : Number(v).toLocaleString();

// Display labels of contract enum values (unknown values are shown as they are).
const KIND_LABEL = { lidar: 'LiDAR', rgb: 'RGB 相机', thermal: '热像仪', acoustic: '声学相机', presentation: '演示相机' };
const DEFECT_LABEL = { bearing_overheat: '轴承过热', wheel_overheat: '车轮过热' };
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
  instrumentFrames: {}, scans: {}, removedBg: {}, browser: null,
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
  } else if (d.has('sensors')) {
    renderSensors();
  }
}
const scheduleAll = () => schedule('top', 'timeline', 'side', 'stage', 'sensors', 'perf');

// ---------------------------------------------------------------- decoded payload caches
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
function subscriptions() {
  // 性能 page: the fusion page's streams, so the measured browser delivery matches normal use
  const fusionPage = S.page === 'fusion' || S.page === 'perf';
  const rgb = new Set(), th = new Set();
  if (fusionPage && S.viewMode === 'fusion') {
    for (const [id, l] of Object.entries(S.layers.rgb_cameras || {})) if (l && l.on) rgb.add(id);
  }
  if (!fusionPage) {
    for (const i of instruments('rgb')) rgb.add(i.id);
    for (const i of instruments('thermal')) th.add(i.id);
  }
  return {
    presentation: (fusionPage && (S.viewMode === 'sim' || (S.pipOn && !isReplay()))) || (!fusionPage && S.selected === 'presentation'),
    scans: fusionPage ? Boolean(S.layers.lidar_scan.on) : true,
    rgb_streams: [...rgb].sort(), thermal_streams: [...th].sort(),
  };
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
      const cur = S.instrumentFrames[f.stream];
      if (f.instrument && Acq.isCurrent(S, f) && (!cur || !cur.jpeg_b64 || (f.seq ?? 0) >= (cur.seq ?? 0))) S.instrumentFrames[f.stream] = f;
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
$('btn-play').addEventListener('click', () => { const a = playAction(); if (a) send(a[0]); });
$('btn-reset').addEventListener('click', () => send('reset'));
$('speed').addEventListener('change', e => send('speed', { rate: e.target.value === 'max' ? null : +e.target.value }));
$('sim-presets').addEventListener('change', e => send('view', { preset: e.target.value }));

// ---------------------------------------------------------------- top bar
function renderTop() {
  const src = S.cfg ? S.cfg.source : null;
  const st = simState();
  const badge = $('src-badge');
  badge.textContent = src === 'live' ? '实时' : src === 'replay' ? '回放' : '—';
  badge.className = `src-badge ${src || ''} ${st}`;
  badge.title = src === 'live' ? 'Isaac Sim 实时仿真（仿真可慢于墙钟，见实测 RTF）' : '回放已录制的过车，不是实时数据';
  $('pass-label').textContent = S.pass_id || (S.cfg && S.cfg.replay_pass) || '无过车';

  const a = playAction();
  const play = $('btn-play');
  play.textContent = seeking() ? '跳转中…' : (a ? a[1] : '▶ 开始');
  play.disabled = !a || S.pending || !S.conn;
  $('btn-reset').disabled = S.pending || !S.conn || !['idle', 'running', 'paused', 'completed'].includes(st);
  const sp = $('speed');
  sp.disabled = S.pending || !S.conn;
  const rate = S.status ? S.status.requested_rate : undefined;
  if (rate !== undefined && document.activeElement !== sp) sp.value = rate === null ? 'max' : String(rate);

  const s = S.status || {};
  const dur = s.pass_sim_s;
  $('clock-t').textContent = `${s.sim_t === null || s.sim_t === undefined ? '—' : s.sim_t.toFixed(2)} / ${dur ? (+dur).toFixed(2) : '—'} s`;
  const rtf = s.rtf_measured === null || s.rtf_measured === undefined ? '' : ` · 实测 ${s.rtf_measured.toFixed(2)}× 实时`;
  $('clock-sub').textContent = (seeking() ? '跳转中' : (SIM_STATE_LABEL[st] || st)) + rtf;

  const conn = $('conn');
  const dot = conn.querySelector('.dot');
  if (!S.conn) { dot.className = 'dot err'; $('conn-text').textContent = src === 'live' ? '仿真未连接' : '网关断开'; }
  else { dot.className = 'dot ok'; $('conn-text').textContent = src === 'live' ? '仿真已连接' : '回放就绪'; }

  // live presentation presets (sim view only)
  const simSel = $('sim-presets');
  simSel.hidden = src !== 'live';
  if (S.status && S.status.preset && document.activeElement !== simSel) simSel.value = S.status.preset;
  if (S.status && S.status.preset && S.status.preset !== 'free') {
    S.lastPreset = S.status.preset;                      // double click returns here
    if (!drag && !FC.inFlight && !FC.wanted) S.freeCam = null;   // a preset was chosen: next drag starts from it
  }
  $('view-mode').hidden = !(src === 'live' || hasPresentation());
  renderSourceSelect();
  document.querySelectorAll('#view-mode button').forEach(b => b.classList.toggle('active', b.dataset.mode === S.viewMode));
}

// ---------------------------------------------------------------- data source (live simulation or a recorded pass)
async function loadRuns() {
  try { S.runs = await (await fetch('/api/runs')).json(); } catch (_) { S.runs = null; }
  renderSourceSelect(true);
}
function runLabel(r) {
  const k = r.streams || {};
  const parts = [['lidar', 'LiDAR'], ['rgb', 'RGB'], ['thermal', '热像'], ['acoustic', '声学']].filter(([key]) => k[key]).map(([key, n]) => `${k[key]}${n}`);
  const bg = S.cfg && S.cfg.fusion && S.cfg.fusion.background_pass === r.pass_id ? ' · 空轨基准' : '';
  return `回放 ${r.pass_id} · ${parts.join(' ')}${r.completed ? '' : ' · 不完整'}${bg}`;
}
function renderSourceSelect(force = false) {
  const sel = $('source-select');
  if (!S.runs || (!force && document.activeElement === sel)) return;
  const cur = isReplay() ? `replay:${S.cfg.replay_pass}` : 'live';
  const sig = JSON.stringify([S.runs.runs.map(r => r.pass_id + r.completed), cur]);
  if (sel.dataset.sig !== sig) {
    sel.dataset.sig = sig;
    sel.innerHTML = '<option value="live">实时仿真（Isaac Sim）</option>' +
      S.runs.runs.map(r => `<option value="replay:${esc(r.pass_id)}">${esc(runLabel(r))}</option>`).join('');
  }
  sel.value = cur;
  sel.disabled = !S.runs.switchable || S.pending;
}
$('source-select').addEventListener('focus', loadRuns);
$('source-select').addEventListener('change', async e => {
  const v = e.target.value;
  const body = v === 'live' ? { kind: 'live' } : { kind: 'replay', pass: v.slice('replay:'.length) };
  S.pending = true; schedule('top');
  try {
    const r = await (await fetch('/api/source', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) })).json();
    if (r.ok) { location.reload(); return; }
    showAck(`✗ 切换失败：${r.error}`, true);
  } catch (err) { showAck(`✗ ${err}`, true); }
  S.pending = false; renderSourceSelect(true); schedule('top');
});

// ---------------------------------------------------------------- live simulator process: options, start, stop
const FAULT_LABEL = { hot_bearing: '轴承过热', hot_wheel: '车轮过热' };
const PROC_LABEL = { stopped: '未运行', starting: '启动中（加载场景）…', running: '运行中', stopping: '正在停止…', exited: '已退出' };
async function loadSim() {
  try { S.sim = await (await fetch('/api/sim')).json(); } catch (_) { return; }
  if (S.sim.enabled && !S.simDraft) {
    const sc = S.sim.schema;
    S.simDraft = { empty: sc.empty.default, speed_mps: sc.speed_mps.default, rgb: sc.rgb.default,
                   profile: Boolean(sc.profile && sc.profile.default), defects: sc.defects.default.map(d => ({ ...d })) };
    renderSimForm();
  }
  if (procState() !== S.simFormState) { S.simFormState = procState(); renderSimForm(); }   // rebuild only on change
  renderSimPanel();
}
function procState() { return (S.sim && S.sim.process && S.sim.process.state) || 'stopped'; }
const procActive = () => ['starting', 'running', 'stopping'].includes(procState());
function simOptions() {
  const d = S.simDraft;
  return { empty: d.empty, speed_mps: d.speed_mps, rgb: d.rgb, profile: d.profile, defects: d.empty ? [] : d.defects };
}
function simCommandPreview() {
  const o = simOptions(), f = [];
  if (o.empty) f.push('--empty');
  f.push('--speed', String(o.speed_mps), '--rgb', o.rgb ? 'on' : 'off');
  if (o.profile) f.push('--profile');
  for (const d of o.defects) f.push('--defect', `${d.type}:${d.axle}:${d.side}:${d.delta_c}`);
  return `& "$env:ISAAC_SIM_DIR\\python.bat" sim\\live.py ${f.join(' ')}`;
}
function renderSimForm() {
  if (!S.simDraft || !S.sim || !S.sim.schema) return;
  const d = S.simDraft, sc = S.sim.schema.defects, dis = procActive();
  document.querySelectorAll('#opt-cart button').forEach(b => { b.classList.toggle('active', (b.dataset.v === 'empty') === d.empty); b.disabled = dis; });
  document.querySelectorAll('#opt-rgb button').forEach(b => { b.classList.toggle('active', (b.dataset.v === 'on') === d.rgb); b.disabled = dis; });
  document.querySelectorAll('#opt-profile button').forEach(b => { b.classList.toggle('active', (b.dataset.v === 'on') === d.profile); b.disabled = dis; });
  const pr = S.sim.profiling;
  $('opt-profile-hint').textContent = pr && pr.recording ? `网关正在记录：${pr.session}` : '记录写入 wip/data/profiles/';
  const sp = $('opt-speed');
  if (document.activeElement !== sp) sp.value = d.speed_mps;
  sp.disabled = dis;
  $('opt-speed-hint').textContent = `配置默认 ${S.sim.schema.speed_mps.default} m/s`;
  const types = Object.keys(sc.types);
  $('opt-defects').innerHTML = d.empty ? '<div class="hint">空轨时不注入故障。</div>' : (d.defects.length ? d.defects.map((x, i) => {
    const rng = (sc.types[x.type] || {}).delta_c || [0, 0];
    return `<div class="defect-row" data-i="${i}">` +
      `<select data-f="type" ${dis ? 'disabled' : ''}>${types.map(t => `<option value="${t}" ${t === x.type ? 'selected' : ''}>${FAULT_LABEL[t] || t}</option>`).join('')}</select>` +
      `第<select data-f="axle" ${dis ? 'disabled' : ''}>${sc.axles.map(a => `<option value="${a}" ${a === x.axle ? 'selected' : ''}>${a}</option>`).join('')}</select>轴` +
      `<select data-f="side" ${dis ? 'disabled' : ''}>${sc.sides.map(v => `<option value="${v}" ${v === x.side ? 'selected' : ''}>${sideLabel(v)}</option>`).join('')}</select>` +
      `温升 <input type="number" data-f="delta_c" value="${x.delta_c}" min="${rng[0]}" max="${rng[1]}" step="1" ${dis ? 'disabled' : ''}> °C` +
      `<span class="hint">${rng[0]}–${rng[1]}</span>` +
      `<button class="del" data-del="${i}" title="删除" ${dis ? 'disabled' : ''}>×</button></div>`;
  }).join('') : '<div class="hint">无故障（健康过车）。</div>');
  $('opt-add-defect').disabled = dis || d.empty;
  $('opt-cmd').textContent = simCommandPreview();
}
function renderSimPanel() {
  const live = Boolean(S.cfg) && !isReplay();
  const sim = S.sim;
  const btn = $('btn-sim');
  btn.hidden = !live;
  const st = procState();
  $('sim-dot').className = `dot ${S.conn ? 'ok' : st === 'starting' ? 'warn' : st === 'exited' && sim.process.exit_code ? 'err' : 'off'}`;
  $('sim-btn-text').textContent = S.conn ? '仿真 · 已连接' : `仿真 · ${PROC_LABEL[st] || st}`;
  const stopBtn = $('btn-sim-stop');                     // always reachable in the top bar, not only in the panel
  stopBtn.hidden = !live || !sim || !sim.enabled || !['starting', 'running'].includes(st);
  const auto = live && !S.conn;
  const panel = $('sim-panel');
  panel.hidden = S.page !== 'fusion' || !(S.simPanelOpen || (auto && !S.simPanelDismissed));
  if (panel.hidden || !sim) return;
  if (!sim.enabled) {
    $('sim-state').textContent = '查看器启动已关闭（viewer.sim_launch.enabled）';
    $('opt-cmd').textContent = '& "$env:ISAAC_SIM_DIR\\python.bat" sim\\live.py';
    $('sim-start').hidden = true; $('sim-stop').hidden = true;
    return;
  }
  const proc = sim.process || {};
  $('sim-state').textContent = S.conn && !procActive() ? '已连接到在别处启动的仿真' : (PROC_LABEL[st] || st) +
    (st === 'exited' ? `（退出码 ${proc.exit_code}）` : '') + (S.conn ? ' · 已连接' : '');
  $('sim-start').hidden = procActive() || S.conn;
  $('sim-start').textContent = st === 'exited' ? '重新启动实时仿真' : '启动实时仿真';
  $('sim-stop').hidden = !procActive();
  const log = $('sim-log');
  log.hidden = !(proc.log_tail && proc.log_tail.length);
  if (!log.hidden) {
    const atEnd = log.scrollTop + log.clientHeight >= log.scrollHeight - 4;
    log.textContent = proc.log_tail.join('\n');
    if (atEnd) log.scrollTop = log.scrollHeight;
  }
  $('sim-foot-hint').textContent = S.conn ? '仿真已就绪：关闭此面板，按「▶ 开始」跑一遍过车。'
    : st === 'starting' ? `日志：${proc.log || '—'}` : '场景加载约 1–2 分钟；每次「▶ 开始」跑一遍过车并写入 runs/。';
}
function simError(msg) { const e = $('sim-error'); e.hidden = !msg; e.textContent = msg || ''; }
$('btn-sim').addEventListener('click', () => {
  const open = $('sim-panel').hidden;
  S.simPanelOpen = open; S.simPanelDismissed = !open;
  if (open && S.page !== 'fusion') location.hash = '#fusion';
  loadSim(); renderSimPanel();
});
$('sim-panel-close').addEventListener('click', () => { S.simPanelOpen = false; S.simPanelDismissed = true; renderSimPanel(); });
$('opt-cart').addEventListener('click', e => { const b = e.target.closest('[data-v]'); if (!b || b.disabled) return; S.simDraft.empty = b.dataset.v === 'empty'; renderSimForm(); });
$('opt-rgb').addEventListener('click', e => { const b = e.target.closest('[data-v]'); if (!b || b.disabled) return; S.simDraft.rgb = b.dataset.v === 'on'; renderSimForm(); });
$('opt-profile').addEventListener('click', e => { const b = e.target.closest('[data-v]'); if (!b || b.disabled) return; S.simDraft.profile = b.dataset.v === 'on'; renderSimForm(); });
$('opt-speed').addEventListener('change', e => { const v = +e.target.value; if (v > 0) S.simDraft.speed_mps = v; renderSimForm(); });
$('opt-add-defect').addEventListener('click', () => {
  const sc = S.sim.schema.defects, used = new Set(S.simDraft.defects.map(d => `${d.type}:${d.axle}:${d.side}`));
  let pick = null;                                        // first (type, axle, side) not injected yet
  for (const t of Object.keys(sc.types)) for (const a of sc.axles) for (const v of sc.sides) if (!pick && !used.has(`${t}:${a}:${v}`)) pick = [t, a, v];
  if (!pick) return;
  const r = sc.types[pick[0]].delta_c;
  S.simDraft.defects.push({ type: pick[0], axle: pick[1], side: pick[2], delta_c: Math.round((r[0] + r[1]) / 2) });
  renderSimForm();
});
$('opt-defects').addEventListener('change', e => {
  const row = e.target.closest('[data-i]'); if (!row) return;
  const x = S.simDraft.defects[+row.dataset.i], f = e.target.dataset.f;
  x[f] = f === 'axle' ? +e.target.value : f === 'delta_c' ? +e.target.value : e.target.value;
  if (f === 'type') { const r = S.sim.schema.defects.types[x.type].delta_c; x.delta_c = Math.min(r[1], Math.max(r[0], x.delta_c)); }
  renderSimForm();
});
$('opt-defects').addEventListener('click', e => {
  const b = e.target.closest('[data-del]'); if (!b) return;
  S.simDraft.defects.splice(+b.dataset.del, 1); renderSimForm();
});
async function simPost(body) {
  simError(null);
  try {
    const r = await (await fetch('/api/sim', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) })).json();
    if (!r.ok) simError(r.error);
    else S.sim.process = r.process;
  } catch (err) { simError(String(err)); }
  renderSimForm(); renderSimPanel();
}
$('sim-start').addEventListener('click', () => simPost({ action: 'start', options: simOptions() }));
$('sim-stop').addEventListener('click', () => simPost({ action: 'stop' }));
$('btn-sim-stop').addEventListener('click', () => {
  if (!confirm('停止 Isaac 仿真进程？正在进行的一遍会结束并写入 runs/。')) return;
  S.simPanelDismissed = false;                           // panel reopens with the options and「启动」once disconnected
  simPost({ action: 'stop' });
});

// ---------------------------------------------------------------- timeline (replay: click / drag to seek)
const tlTrack = $('tl-track');
let tlDrag = null;
function tlTime(clientX) {
  const r = tlTrack.getBoundingClientRect();
  const dur = S.status && S.status.pass_sim_s;
  if (!dur) return null;
  return Math.max(0, Math.min(dur, ((clientX - r.left) / r.width) * dur));
}
tlTrack.addEventListener('mousedown', e => {
  if (!isReplay() || !S.conn) return;
  tlDrag = tlTime(e.clientX);
  e.preventDefault();
});
window.addEventListener('mousemove', e => {
  const hov = $('tl-hover');
  const inside = e.target === tlTrack || tlTrack.contains(e.target);
  if ((inside || tlDrag !== null) && isReplay()) {
    const t = tlTime(e.clientX);
    if (t === null) return;
    if (tlDrag !== null) tlDrag = t;
    const r = tlTrack.getBoundingClientRect();
    hov.hidden = false; hov.textContent = `${t.toFixed(2)} s`;
    hov.style.left = `${Math.max(0, Math.min(r.width, e.clientX - r.left))}px`;
  } else hov.hidden = true;
});
window.addEventListener('mouseup', () => {
  if (tlDrag === null) return;
  const t = tlDrag; tlDrag = null;
  $('tl-hover').hidden = true;
  send('seek', { t: Math.round(t * 1000) / 1000 });
});

function renderTimeline() {
  const s = S.status || {};
  const dur = s.pass_sim_s || null;
  const t = s.sim_t;
  const pct = dur && t !== null && t !== undefined ? Math.max(0, Math.min(100, (t / dur) * 100)) : 0;
  $('tl-fill').style.width = `${pct}%`;
  $('tl-head').style.left = `${pct}%`;
  $('tl-end').textContent = dur ? `${(+dur).toFixed(2)} s` : '—';
  tlTrack.classList.toggle('seekable', isReplay());
  tlTrack.title = isReplay() ? '点击或拖动跳转（融合从过车起点重算到该时刻）' : '实时仿真不能跳转';
  const marks = Object.entries(S.alertOnsets);
  $('tl-marks').innerHTML = dur ? marks.map(([k, ts]) =>
    `<span class="tl-mark" style="left:${Math.min(100, (ts / dur) * 100)}%" title="${esc(k)} 首次告警 @ ${ts.toFixed(2)} s"></span>`).join('') : '';
  const f = S.fusion;
  $('tl-note').textContent = seeking() ? `跳转到 ${(+s.seeking).toFixed(2)} s…`
    : (f ? `已融合 ${f.processed} 圈${f.backlog ? ` · 积压 ${f.backlog}` : ''}` : (S.cfg && S.cfg.fusion && !S.cfg.fusion.enabled ? '融合未启用' : '等待数据'));
}

// ---------------------------------------------------------------- page switching
function showPage() {
  const hash = (location.hash || '#fusion').slice(1);
  S.page = hash === 'sensors' ? 'sensors' : hash === 'perf' ? 'perf' : 'fusion';
  $('page-fusion').hidden = S.page !== 'fusion';
  $('page-sensors').hidden = S.page !== 'sensors';
  $('page-perf').hidden = S.page !== 'perf';
  document.querySelectorAll('.tab').forEach(a => a.classList.toggle('active', a.dataset.page === S.page));
  syncSubscriptions();
  scheduleAll();
}
window.addEventListener('hashchange', showPage);
function openSensor(id) { focusSensor(id); }

// ---------------------------------------------------------------- toolbar, presets and layer menu
$('pip-expand').addEventListener('click', () => { S.viewMode = 'sim'; syncSubscriptions(); schedule('top', 'stage', 'side'); });
$('pip-close').addEventListener('click', () => { S.pipOn = false; syncSubscriptions(); schedule('stage'); });
document.querySelector('.pip-body').addEventListener('click', () => $('pip-expand').click());
$('view-mode').addEventListener('click', e => {
  const b = e.target.closest('[data-mode]'); if (!b) return;
  S.viewMode = b.dataset.mode;
  syncSubscriptions();
  schedule('top', 'stage', 'side');
});
$('colour-mode').addEventListener('click', e => {
  const b = e.target.closest('[data-cmode]'); if (!b || b.disabled) return;
  FusionLogic.setFusedColorMode(S.layers, b.dataset.cmode);
  schedule('stage', 'side');
});
function applyOrbitPreset(name) {
  const p = (S.disp && S.disp.orbit_presets || []).find(o => o.name === name);
  if (!p) return;
  const d2r = Math.PI / 180;
  S.orbit = { yaw: p.yaw_deg * d2r, pitch: p.pitch_deg * d2r, dist: p.dist_m, target: cartCentre() };
  S.preset = name; S.followCart = true; S.focus = null;
  schedule('stage', 'side');
}
function cartCentre() {
  const b = S.fusion && S.fusion.bbox_portal;
  const railZ = (S.cfg && S.cfg.portal && S.cfg.portal.rail_top_z) || 0;
  const h = (S.cfg && S.cfg.portal && S.cfg.portal.cart_height) || 0;
  return b && b.center ? [...b.center] : [0, 0, railZ + h / 2];
}
$('cam-presets').addEventListener('click', e => { const b = e.target.closest('[data-orbit]'); if (b) applyOrbitPreset(b.dataset.orbit); });

const LAYER_ITEMS = [
  ['lidar_accum', '融合点云', 'fusion_accum'],
  ['lidar_scan', '当前扫描（原始）', null],
  ['fusion_bbox', '跟踪框与速度', 'fusion_bbox'],
  ['thermal_hotspots', '热点标记', 'alerts'],
  ['sensor_markers', '传感器位置', null],
  ['removed_bg', '被去除的静态背景', 'removed_bg'],
];
const GEOM_ITEMS = [
  ['lidar_fov', 'LiDAR 视场'], ['rgb_frustum_outlines', 'RGB 视场'], ['thermal_frustum_outlines', '热像视场'], ['coverage', 'LiDAR 垂直盲区'],
];
$('btn-layers').addEventListener('click', e => {
  e.stopPropagation();
  const m = $('layer-menu');
  m.hidden = !m.hidden;
  if (!m.hidden) renderLayerMenu();
});
document.addEventListener('click', e => { if (!e.target.closest('.menu-wrap')) $('layer-menu').hidden = true; });
function layerAvailable(k) {
  if (k === 'thermal_hotspots' || k === 'thermal_frustum_outlines') return S.thermalLive ? null : '本过车无热像';
  if (k === 'removed_bg') return S.cfg && S.cfg.fusion && S.cfg.fusion.background_pass ? null : '未配置空轨基准';
  return null;
}
function renderLayerMenu() {
  const L = S.layers;
  const row = (k, label, colour, on, why) =>
    `<label class="${why ? 'disabled' : ''}" title="${esc(why || '')}"><input type="checkbox" data-layer="${k}" ${on ? 'checked' : ''} ${why ? 'disabled' : ''}>` +
    `${colour ? `<span class="swatch" style="background:${colour}"></span>` : ''}${esc(label)}${why ? `<span class="hint">${esc(why)}</span>` : ''}</label>`;
  let html = '<h3>显示内容</h3>';
  for (const [k, label, ck] of LAYER_ITEMS) {
    const why = layerAvailable(k);
    html += row(k, label, ck && S.disp ? S.disp.colors[ck] : null, !why && L[k] && L[k].on, why);
    if (k === 'lidar_scan' && L.lidar_scan.on) {
      const m = L.lidar_scan.colorMode;
      html += `<div class="sub-seg"><div class="seg">${[['device', '按设备'], ['range', '按距离'], ['intensity', '按强度']]
        .map(([v, l]) => `<button data-scanmode="${v}" class="${m === v ? 'active' : ''}">${l}</button>`).join('')}</div></div>`;
      const b = budgetCfg();
      if (b) {
        const cur = S.scanPointBudget ?? b.default;
        html += `<div class="budget">每圈 <input type="range" data-budget min="${b.min}" max="${b.max}" step="${b.step}" value="${cur}"><span class="mono" data-budget-val>${fmtInt(cur)}</span> 点</div>`;
      }
    }
  }
  const rgb = instruments('rgb');
  if (rgb.length) {
    html += '<h3>相机画面贴到视锥（仅 3D 融合）</h3>';
    for (const i of rgb) html += `<label><input type="checkbox" data-rgbcam="${esc(i.id)}" ${L.rgb_cameras[i.id] && L.rgb_cameras[i.id].on ? 'checked' : ''}>` +
      `<span class="mono">${esc(i.id)}</span></label>`;
  }
  if (!isReplay()) html += '<h3>实时仿真</h3>' + `<label><input type="checkbox" data-pip ${S.pipOn ? 'checked' : ''}>Isaac 演示画面小窗</label>`;
  html += '<h3>视场与盲区</h3>';
  for (const [k, label] of GEOM_ITEMS) html += row(k, label, null, L[k] && L[k].on, layerAvailable(k));
  html += '<p class="hint" style="padding:6px">图层只改变显示，不改变融合计算。</p>';
  $('layer-menu').innerHTML = html;
  bindBudgetControl($('layer-menu'));
  $('layer-menu').querySelectorAll('[data-scanmode]').forEach(b => b.addEventListener('click', e => {
    e.stopPropagation();
    FusionLogic.setLidarColorMode(S.layers, b.dataset.scanmode);
    renderLayerMenu(); schedule('stage');
  }));
}
$('layer-menu').addEventListener('change', e => {
  const t = e.target;
  if (t.dataset.layer) {
    FusionLogic.setLayerEnabled(S.layers, t.dataset.layer, t.checked);
    if (t.dataset.layer === 'lidar_scan') renderLayerMenu();
    if (t.dataset.layer === 'removed_bg') {
      if (!t.checked) { S.removedBg = {}; S.dec.bg = {}; }
      postDisplay({ removed_bg: t.checked });
    }
    syncSubscriptions();
  } else if (t.dataset.pip !== undefined) {
    S.pipOn = t.checked;
    syncSubscriptions();
  } else if (t.dataset.rgbcam) {
    FusionLogic.setRgbLayerEnabled(S.layers, t.dataset.rgbcam, t.checked);
    syncSubscriptions();
  }
  schedule('stage', 'side');
});

// ---------------------------------------------------------------- side panel (alerts, sensors, pass info)
function thermalInfo() {
  const dec = S.cloud && S.cloud.xyz_b64 ? decodedCloud(S.cloud) : null;
  return FusionLogic.fusedCloudThermalInfo(S.cloud, dec && dec.thermal);
}
function hotspotsNow() { return FusionLogic.activeThermalHotspots(S.fusion, S.cloud); }
function hotspotForDefect(d) {
  const m = /^axle_(\d+)_(left|right)$/.exec(d.location || '');
  const part = m ? `${d.component}_${m[1]}_${m[2]}` : null;
  return hotspotsNow().filter(h => h.part === part).sort((a, b) => b.t_peak_c - a.t_peak_c)[0] || null;
}
function focusHotspot(h, key) {
  if (!h || !Array.isArray(h.centroid_cart_m)) return;
  const dx = displacement();
  const c = [h.centroid_cart_m[0] + dx, h.centroid_cart_m[1], h.centroid_cart_m[2]];
  const side = c[1] >= 0 ? 1 : -1;
  S.orbit = { yaw: side * 1.25, pitch: 0.32, dist: 1.25, target: c };
  S.followCart = false; S.preset = null; S.focus = { key, part: h.part };
  schedule('stage', 'side');
}
function renderSide() {
  const f = S.fusion;
  const alert = f && f.alert;
  const defects = (alert && alert.defects) || [];
  const cnt = $('alert-count');
  cnt.textContent = String(defects.length);
  cnt.className = 'count' + (defects.length ? ' hot' : '');
  $('placeholder-tag').hidden = !FusionLogic.isThermalPlaceholder(S.cfg, S.meta);
  const list = $('alert-list');
  if (!S.cfg || (S.cfg.fusion && !S.cfg.fusion.enabled)) {
    list.innerHTML = '<div class="alert-empty">网关未运行融合，无法给出告警。</div>';
  } else if (!f) {
    list.innerHTML = `<div class="alert-empty">${simState() === 'idle' ? '尚未开始过车。' : '等待融合结果…'}</div>`;
  } else if (!alert) {
    list.innerHTML = '<div class="alert-empty">融合决策层未启用（config/fusion.yaml decision.enabled）。</div>';
  } else if (!defects.length) {
    const ti = thermalInfo();
    list.innerHTML = S.thermalLive
      ? `<div class="alert-empty ok">✓ 未发现异常${ti.state === 'ok' ? `（已测温 ${(100 * ti.coverage).toFixed(0)}% 体素）` : ''}</div>`
      : '<div class="alert-empty">无告警。本过车没有热像数据，无法判断过热；声学尚未接入。</div>';
  } else {
    list.innerHTML = defects.map((d, i) => {
      const h = hotspotForDefect(d);
      const key = `${d.type}@${d.location}`;
      const pct = Math.round(100 * Math.max(0, Math.min(1, d.confidence)));
      const temp = h ? `峰值 ${fmt(h.t_peak_c, 1)} °C · 比车体参考高 ${fmt(h.delta_c, 1)} °C · ${h.n_voxels} 体素` : '对应热点不在当前显示中';
      return `<button class="alert-card ${S.focus && S.focus.key === key ? 'focus' : ''}" data-alert="${i}">` +
        `<div class="alert-title"><span>${esc(DEFECT_LABEL[d.type] || d.type)}</span><span class="alert-loc">${esc(locationLabel(d.location))}</span></div>` +
        `<div class="alert-meta">${esc(temp)}</div>` +
        `<div class="score" title="分数 = 簇温度超出阈值的幅度 / 满分温差，截断到 0–1。不是概率。"><span>分数</span><span class="track"><span class="fill" style="width:${pct}%"></span></span><span class="mono">${d.confidence.toFixed(2)}</span></div>` +
        `<div class="chips">${d.evidence.map(s => `<span class="chip">${esc(s)}</span>`).join('')}</div></button>`;
    }).join('');
    list.querySelectorAll('[data-alert]').forEach(b => b.addEventListener('click', () => {
      const d = defects[+b.dataset.alert];
      focusHotspot(hotspotForDefect(d), `${d.type}@${d.location}`);
    }));
  }
  const hs = hotspotsNow();
  $('hotspot-box').hidden = !hs.length;
  $('hotspot-count').textContent = String(hs.length);
  $('hotspot-list').innerHTML = hs.map(h =>
    `<div class="hotspot-row">#${h.id} ${esc(partLabel(h.part))} · ${fmt(h.t_peak_c, 1)} °C · Δ${fmt(h.delta_c, 1)} · ${h.n_voxels} 体素` +
    `${(h.part_candidates || []).length ? `<br>&nbsp;&nbsp;也可能：${esc(h.part_candidates.map(c => c.name).join(', '))}` : ''}</div>`).join('');

  // sensor mini grid
  const insts = instruments();
  const okCount = insts.filter(i => ['ok', 'idle'].includes(devState(i.id)[0])).length;
  $('sensor-summary').textContent = `${okCount} / ${insts.length} 路有数据`;
  $('sensor-mini').innerHTML = insts.map(i => {
    const [cls, label] = devState(i.id);
    const h = health(i.id);
    const extra = h && h.state === 'ok' && h.rate_hz ? ` · ${h.rate_hz.toFixed(1)} Hz` : '';
    return `<button class="mini" data-dev="${esc(i.id)}" title="${esc(h && h.reason || i.model || '')}">` +
      `<span class="mini-top"><span class="dot ${cls}"></span><span class="mini-id">${esc(i.id)}</span></span>` +
      `<span class="mini-state">${esc(label + extra)}</span></button>`;
  }).join('');
  $('sensor-mini').querySelectorAll('[data-dev]').forEach(b => b.addEventListener('click', () => openSensor(b.dataset.dev)));

  // pass info
  const ci = FusionLogic.fusedCloudColourInfo(S.cloud);
  const ti = thermalInfo();
  // replay: measured value in the manifest time_base; live: meta goes out before the warm-up probe, status carries it
  const rlMeta = S.meta && S.meta.time_base && S.meta.time_base.render_latency;
  const rl = rlMeta && rlMeta.writer_s !== undefined ? rlMeta : (S.status && S.status.render_latency);
  const rows = [
    ['过车', S.pass_id || '—'],
    ['数据来源', isReplay() ? `回放录制 ${S.cfg.replay_pass || ''}` : '实时仿真'],
    ['小车编号', alert ? alert.cart_id : '—'],
    ['空轨背景基准', (S.cfg && S.cfg.fusion && S.cfg.fusion.background_pass) || '未配置（不去背景）'],
    ['RGB 着色覆盖', ci.state === 'ok' ? `${(100 * ci.coverage).toFixed(1)}%（${fmtInt(ci.coloured)} / ${fmtInt(ci.voxels)}）` : (ci.state === 'no_rgb' ? '无 RGB 数据' : '—')],
    ['热像测温覆盖', ti.state === 'ok' ? `${(100 * ti.coverage).toFixed(1)}%` : (S.thermalLive ? '等待' : '无热像数据')],
    ['渲染延迟（实测）', rl && rl.writer_s !== undefined ? `${fmt(rl.writer_s * 1000, 1)} ms` : '—'],
    ['融合延迟', f ? `${fmt(f.latency_ms, 0)} ms` : '—'],
  ];
  $('pass-info').innerHTML = rows.map(([k, v]) => `<tr><td>${esc(k)}</td><td>${esc(v)}</td></tr>`).join('');

  // colour mode buttons
  document.querySelectorAll('#colour-mode button').forEach(b => {
    b.classList.toggle('active', b.dataset.cmode === S.layers.lidar_accum.colorMode);
    b.disabled = b.dataset.cmode === 'thermal' && !S.thermalLive;
    b.title = b.disabled ? '本过车无热像数据' : '';
  });
  document.querySelectorAll('#cam-presets button').forEach(b => b.classList.toggle('active', b.dataset.orbit === S.preset));
  renderKpis();
}

function renderKpis() {
  const f = S.fusion;
  const d = (f && f.bbox_portal) || (S.cloud && S.cloud.dimensions);
  const set = (id, txt, na) => { const el = $(id); el.textContent = txt; el.className = 'mono' + (na ? ' na' : ''); };
  set('kpi-v', f && f.v_est !== null && f.v_est !== undefined ? `${f.v_est.toFixed(3)} m/s` : '—', !(f && f.v_est !== null));
  set('kpi-dims', d && d.length_m ? `${fmt(d.length_m, 2)}×${fmt(d.width_m, 2)}×${fmt(d.height_m, 2)} m` : '—', !(d && d.length_m));
  set('kpi-vox', f ? fmtInt(f.accumulated) : '—', !f);
  const thermalMode = S.layers.lidar_accum.colorMode === 'thermal';
  $('kpi-cov-label').textContent = thermalMode ? '测温覆盖' : '着色覆盖';
  const info = thermalMode ? thermalInfo() : FusionLogic.fusedCloudColourInfo(S.cloud);
  set('kpi-cov', info.state === 'ok' ? `${(100 * info.coverage).toFixed(1)}%` : '—', info.state !== 'ok');
  set('kpi-proc', f ? `${fmt(f.proc_ms, 0)} / ${fmt(f.budget_ms, 0)} ms` : '—', !f);
}

// ---------------------------------------------------------------- 3D stage
const stage = $('stage'), canvas = $('stage-canvas'), tooltip = $('tooltip');
const displacement = () => (S.fusion && S.fusion.displacement !== null && S.fusion.displacement !== undefined)
  ? S.fusion.displacement : ((S.cloud && S.cloud.displacement) ?? 0);

class GlCloud {
  // Fused cloud on an offscreen WebGL canvas with persistent buffers; pinhole cameras only (2D fallback otherwise).
  constructor() {
    this.canvas = document.createElement('canvas');
    this.ready = false; this.capacity = 0; this.key = null; this.nTotal = 0; this.nDim = 0;
    try {
      const gl = this.canvas.getContext('webgl', { alpha: true, antialias: false, depth: false, premultipliedAlpha: true });
      if (!gl) return;
      const vs = `attribute vec3 aPos; attribute vec3 aCol; uniform vec3 uEye, uRight, uUp, uForward; uniform vec4 uIntr, uRect;
        uniform vec2 uImg, uCanvas; uniform float uDx, uSize; varying vec3 vCol;
        void main() { vec3 p = vec3(aPos.x + uDx, aPos.y, aPos.z) - uEye; float d = dot(p, uForward);
          if (d < 0.05) { gl_Position = vec4(2.0, 2.0, 2.0, 1.0); gl_PointSize = 0.0; } else {
          float u = uIntr.z + uIntr.x * dot(p, uRight) / d; float v = uIntr.w - uIntr.y * dot(p, uUp) / d;
          float sx = uRect.x + u / uImg.x * uRect.z; float sy = uRect.y + v / uImg.y * uRect.w;
          gl_Position = vec4(sx / uCanvas.x * 2.0 - 1.0, 1.0 - sy / uCanvas.y * 2.0, 0.0, 1.0); gl_PointSize = uSize; }
          vCol = aCol; }`;
      const fs = `precision mediump float; uniform float uAlpha; varying vec3 vCol; void main() { gl_FragColor = vec4(vCol * uAlpha, uAlpha); }`;
      const sh = (t, src) => { const s = gl.createShader(t); gl.shaderSource(s, src); gl.compileShader(s); return gl.getShaderParameter(s, gl.COMPILE_STATUS) ? s : null; };
      const v = sh(gl.VERTEX_SHADER, vs), f = sh(gl.FRAGMENT_SHADER, fs);
      if (!v || !f) return;
      const prog = gl.createProgram(); gl.attachShader(prog, v); gl.attachShader(prog, f); gl.linkProgram(prog);
      if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) return;
      this.gl = gl; this.prog = prog;
      this.aPos = gl.getAttribLocation(prog, 'aPos'); this.aCol = gl.getAttribLocation(prog, 'aCol');
      this.u = {};
      for (const n of ['uEye', 'uRight', 'uUp', 'uForward', 'uIntr', 'uRect', 'uImg', 'uCanvas', 'uDx', 'uSize', 'uAlpha']) this.u[n] = gl.getUniformLocation(prog, n);
      this.posBuf = gl.createBuffer(); this.colBuf = gl.createBuffer();
      this.ready = true;
    } catch (_) { this.ready = false; }
  }
  upload(dec, cloud, mode) {
    const n = dec.xyz.length / 3;
    const key = `${dec.key}|${mode}`;
    if (this.key === key) return;
    this.key = key; this.nTotal = n;
    const gl = this.gl;
    if (n > this.capacity) {
      this.capacity = Math.max(4096, 2 ** Math.ceil(Math.log2(n)));
      this.pos = new Float32Array(this.capacity * 3); this.col = new Uint8Array(this.capacity * 3);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.posBuf); gl.bufferData(gl.ARRAY_BUFFER, this.pos.byteLength, gl.DYNAMIC_DRAW);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.colBuf); gl.bufferData(gl.ARRAY_BUFFER, this.col.byteLength, gl.DYNAMIC_DRAW);
    }
    const c = pointColours(dec, cloud, mode);
    // measured points (coloured / temperature) are drawn after the dim ones
    let nDim = 0;
    for (let i = 0; i < n; i++) if (!c.measured(i)) nDim++;
    let wd = 0, wm = nDim;
    for (let i = 0; i < n; i++) {
      const o = (c.measured(i) ? wm++ : wd++) * 3;
      this.pos[o] = dec.xyz[3 * i]; this.pos[o + 1] = dec.xyz[3 * i + 1]; this.pos[o + 2] = dec.xyz[3 * i + 2];
      const rgb = c.rgb(i);
      this.col[o] = rgb[0]; this.col[o + 1] = rgb[1]; this.col[o + 2] = rgb[2];
    }
    this.nDim = nDim;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.posBuf); gl.bufferSubData(gl.ARRAY_BUFFER, 0, this.pos.subarray(0, n * 3));
    gl.bindBuffer(gl.ARRAY_BUFFER, this.colBuf); gl.bufferSubData(gl.ARRAY_BUFFER, 0, this.col.subarray(0, n * 3));
  }
  draw(cam, rect, W, H, dpr, dx, measured, dim) {
    if (!this.ready || !this.nTotal || !Projection.distortionIsZero(cam.intrinsics.distortion)) return false;
    const pw = Math.round(W * dpr), ph = Math.round(H * dpr);
    if (this.canvas.width !== pw || this.canvas.height !== ph) { this.canvas.width = pw; this.canvas.height = ph; }
    const gl = this.gl, u = this.u, p = cam.pose, k = cam.intrinsics;
    gl.viewport(0, 0, pw, ph); gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT);
    gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA); gl.useProgram(this.prog);
    gl.uniform3f(u.uEye, ...p.eye); gl.uniform3f(u.uRight, ...p.right); gl.uniform3f(u.uUp, ...p.up); gl.uniform3f(u.uForward, ...p.forward);
    gl.uniform4f(u.uIntr, k.fx, k.fy, k.cx, k.cy); gl.uniform4f(u.uRect, rect.x, rect.y, rect.w, rect.h);
    gl.uniform2f(u.uImg, k.width, k.height); gl.uniform2f(u.uCanvas, W, H); gl.uniform1f(u.uDx, dx);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.posBuf); gl.enableVertexAttribArray(this.aPos); gl.vertexAttribPointer(this.aPos, 3, gl.FLOAT, false, 0, 0);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.colBuf); gl.enableVertexAttribArray(this.aCol); gl.vertexAttribPointer(this.aCol, 3, gl.UNSIGNED_BYTE, true, 0, 0);
    if (this.nDim && dim.alpha > 0) { gl.uniform1f(u.uAlpha, dim.alpha); gl.uniform1f(u.uSize, dim.sizePx * dpr); gl.drawArrays(gl.POINTS, 0, this.nDim); }
    const nm = this.nTotal - this.nDim;
    if (nm && measured.alpha > 0) { gl.uniform1f(u.uAlpha, measured.alpha); gl.uniform1f(u.uSize, measured.sizePx * dpr); gl.drawArrays(gl.POINTS, this.nDim, nm); }
    return true;
  }
}
const glCloud = new GlCloud();

// Per-point colours of the fused cloud for a colour mode. Colours, observed flags and ranges come from fusion/.
function pointColours(dec, cloud, mode) {
  const disp = S.disp;
  const dimRgb = Projection.hexToRgb(mode === 'thermal' ? disp.thermal.unobserved_color : disp.uncoloured.color);
  if (mode === 'device') {
    const pal = (cloud.sources || []).map(s => Projection.hexToRgb(lidarHex(s)));
    return { measured: () => true, rgb: i => pal[dec.src[i]] || dimRgb };
  }
  if (mode === 'thermal') {
    const th = dec.thermal, rng = FusionLogic.resolveThermalRange(cloud, null, disp);
    if (!th || !th.observed || !rng) return { measured: () => false, rgb: () => dimRgb };
    const ok = i => th.observed[i] === 1 && Number.isFinite(th.temperature[i]);
    return { measured: ok, rgb: i => (ok(i) && Projection.temperatureToRgb(th.temperature[i], rng[0], rng[1], disp.thermal.palette)) || dimRgb };
  }
  if (mode === 'range') {
    const [lo, hi] = disp.range_color_m;
    const ok = i => Boolean(dec.range && Number.isFinite(dec.range[i]));
    return { measured: ok, rgb: i => ok(i) ? Projection.colorByRange(dec.range[i], lo, hi).match(/\d+/g).map(Number) : dimRgb };
  }
  if (!dec.rgb || !dec.coloured) return { measured: () => false, rgb: () => dimRgb };
  return { measured: i => dec.coloured[i] === 1, rgb: i => dec.coloured[i] === 1 ? [dec.rgb[3 * i], dec.rgb[3 * i + 1], dec.rgb[3 * i + 2]] : dimRgb };
}

function presentationCamera() {
  if (S.frame && Acq.isCurrent(S, S.frame) && S.frame.camera) return S.frame.camera;
  if (S.status && S.status.camera) return S.status.camera;
  const name = (S.status && S.status.preset) || (S.cfg && S.cfg.default_preset);
  const cams = S.cfg && S.cfg.presentation && S.cfg.presentation.preset_cameras;
  return (cams && name && cams[name]) || null;
}
function rgbCalibration(id) {
  const f = S.instrumentFrames[id];
  if (f && Acq.isCurrent(S, f) && f.camera && f.camera.intrinsics && f.camera.pose) return f.camera;
  const dm = S.meta && S.meta.devices && S.meta.devices[id];
  const inst = instrument(id);
  for (const src of [dm, inst]) {
    if (!src || !src.intrinsics) continue;
    if (src.pose) return { intrinsics: src.intrinsics, pose: src.pose };
    if (src.origin && src.rpy_deg) return Projection.cameraFromOriginRpy(src.origin, src.rpy_deg, src.intrinsics);
  }
  return null;
}
function mountPose(id) {
  const dm = (S.meta && S.meta.devices && S.meta.devices[id]) || {};
  const inst = instrument(id) || {};
  return { origin: dm.origin || inst.origin, rpy: dm.rpy_deg || inst.rpy_deg, vfov: dm.vfov_bounds_deg || inst.vfov_bounds_deg };
}

function label(ctx, x, y, text, { fg = '#e2e8f0', bg = 'rgba(11,14,19,.86)', border = 'rgba(65,82,108,.8)', bold = false } = {}) {
  ctx.font = `${bold ? 700 : 600} 11px "JetBrains Mono", Consolas, monospace`;
  const w = ctx.measureText(text).width + 10;
  ctx.fillStyle = bg; ctx.strokeStyle = border; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.roundRect(x, y - 9, w, 18, 4); ctx.fill(); ctx.stroke();
  ctx.fillStyle = fg; ctx.fillText(text, x + 5, y + 4);
  return w;
}

function renderStage() {
  const W = stage.clientWidth, H = stage.clientHeight;
  if (!W || !H) return;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) { canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr); }
  const ctx = canvas.getContext('2d');
  ctx.save(); ctx.scale(dpr, dpr);
  ctx.fillStyle = '#07090d'; ctx.fillRect(0, 0, W, H);
  S.hits = [];
  const disp = S.disp;
  let cam = null, rect = { x: 0, y: 0, w: W, h: H };
  const empty = $('stage-empty'), note = $('stage-note');
  empty.hidden = true; note.hidden = true;

  if (S.viewMode === 'sim') {
    const img = simFrameImage();
    if (img) {
      rect = Projection.fitAspectRect(W, H, img.naturalWidth, img.naturalHeight);
      ctx.drawImage(img, rect.x, rect.y, rect.w, rect.h);
      cam = simFrameCache.camera || presentationCamera();     // the pose this very frame was rendered with
      note.hidden = false;
      note.textContent = '仿真演示画面（不是仪器数据）· 叠加层按演示相机投影' + (canFreeCam()
        ? ` · 拖动旋转 · 右键 / Shift 拖动平移 · 滚轮缩放 · 双击回到预设${FC.inFlight ? ' · Isaac 渲染新视角…' : ''}` : '');
    } else {
      empty.hidden = false;
      empty.textContent = isReplay() ? '本录制不含演示画面，请切换到「3D 融合」。' : '尚未收到仿真演示画面。';
    }
  } else {
    if (!S.orbit) applyOrbitPreset(disp && disp.orbit_presets[0] && disp.orbit_presets[0].name);
    if (S.orbit) {
      if (S.followCart) S.orbit.target = cartCentre();
      cam = Projection.makeOrbitCamera(S.orbit, W, H);
      drawGround(ctx, cam, rect);
    }
    if (!S.cloud || !S.cloud.xyz_b64) {
      empty.hidden = false;
      const st = simState();
      if (!isReplay() && !S.conn) {
        empty.hidden = true;                          // the simulator panel explains and launches
      } else {
        empty.textContent = st === 'idle' ? `按「▶ 开始」${isReplay() ? `回放 ${S.cfg.replay_pass || ''}` : '开始一次实时过车'}`
          : (S.cfg && S.cfg.fusion && !S.cfg.fusion.enabled ? '网关未运行融合。' : '等待小车进入门架，融合点云会在这里逐步出现…');
      }
    }
  }

  if (cam && disp) {
    const project = (x, y, z) => Projection.projectToCanvas([x, y, z], cam, rect);
    const L = S.layers, dx = displacement();
    if (L.removed_bg.on) {
      ctx.save(); ctx.globalAlpha = 0.4; ctx.fillStyle = disp.colors.removed_bg;
      for (const [stream, bg] of Object.entries(S.removedBg)) {
        if (!bg || !bg.xyz_b64) continue;
        const p = decodedBg(stream, bg).xyz;
        for (let i = 0; i < p.length; i += 3) { const q = project(p[i], p[i + 1], p[i + 2]); if (q) ctx.fillRect(q[0] - 1, q[1] - 1, 2, 2); }
      }
      ctx.restore();
    }
    if (L.lidar_fov.on) for (const i of instruments('lidar')) drawFrustum(ctx, project, i, 0.55);
    if (L.rgb_frustum_outlines.on) for (const i of instruments('rgb')) drawFrustum(ctx, project, i, 0.6);
    if (S.thermalLive && L.thermal_frustum_outlines.on) for (const i of instruments('thermal')) drawFrustum(ctx, project, i, 0.6);
    if (L.coverage.on) drawCoverage(ctx, project);
    if (S.viewMode === 'fusion') drawRgbPlanes(ctx, cam, rect);
    if (L.lidar_accum.on && S.cloud && S.cloud.xyz_b64) drawCloud(ctx, cam, rect, W, H, dpr, dx, project);
    if (L.lidar_scan.on) drawScans(ctx, project);
    if (L.fusion_bbox.on && S.fusion && S.fusion.bbox_portal) drawBBox(ctx, project, S.fusion.bbox_portal);
    if (L.sensor_markers.on) drawMarkers(ctx, project);
    if (S.thermalLive && L.thermal_hotspots.on) drawHotspots(ctx, project, dx);
  }
  ctx.restore();
  renderLegend();
  renderPip();
}

// Live presentation render as a small window over the rotatable 3D view (demo render, not instrument data).
function renderPip() {
  const show = S.page === 'fusion' && S.viewMode === 'fusion' && !isReplay() && S.pipOn;
  $('pip').hidden = !show;
  if (!show) return;
  const src = Acq.frameSrc(S), img = $('pip-img');
  if (src) { if (img.src !== src) img.src = src; }
  img.hidden = !src;
  $('pip-msg').hidden = Boolean(src);
  $('pip-msg').textContent = !S.conn ? '仿真未连接' : '等待演示画面…';
}

function drawGround(ctx, cam, rect) {
  const project = (x, y, z) => Projection.projectToCanvas([x, y, z], cam, rect);
  const pg = S.cfg && S.cfg.portal;
  const z0 = (pg && pg.rail_top_z) || 0;
  const [gr, gg, gb] = S.disp ? Projection.hexToRgb(S.disp.colors.ref_grid) : [148, 163, 184];
  const line = (a, b, style, w = 1) => { if (a && b) { ctx.strokeStyle = style; ctx.lineWidth = w; ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); } };
  ctx.save();
  for (let i = -6; i <= 6; i++) {
    const v = i * 0.25, style = `rgba(${gr},${gg},${gb},${i === 0 ? 0.22 : 0.08})`;
    line(project(-1.5, v, z0), project(1.5, v, z0), style);
    line(project(v, -1.5, z0), project(v, 1.5, z0), style);
  }
  if (pg) {
    const [x0, x1] = pg.usable_rail_x;
    for (const y of [pg.rail_gauge / 2, -pg.rail_gauge / 2]) line(project(x0, y, z0), project(x1, y, z0), 'rgba(148,163,184,.55)', 2);
    const yl = pg.post_inner_y.left, yr = pg.post_inner_y.right, zb = pg.beam_underside_z, zg = pg.ground_z;
    const pts = [project(0, yl, zg), project(0, yl, zb), project(0, yr, zb), project(0, yr, zg)];
    if (pts.every(Boolean)) {
      ctx.strokeStyle = 'rgba(203,213,225,.45)'; ctx.lineWidth = 2.2; ctx.beginPath();
      ctx.moveTo(...pts[0]); for (const p of pts.slice(1)) ctx.lineTo(...p); ctx.stroke();
    }
  }
  const o = project(0, 0, z0);
  for (const [v, c] of [[[0.3, 0, 0], '#ef4444'], [[0, 0.3, 0], '#22c55e'], [[0, 0, 0.3], '#3b82f6']]) line(o, project(v[0], v[1], z0 + v[2]), c, 2);
  const tip = project(0.62, 0, z0);
  if (o && tip) label(ctx, tip[0] + 4, tip[1], '+X', { fg: '#fca5a5' });
  ctx.restore();
}

function drawFrustum(ctx, project, inst, opacity) {
  const sf = S.disp.sensor_fov;
  const { origin, rpy } = mountPose(inst.id);
  if (!origin || !rpy) return;
  const hfov = inst.fov_deg ? Math.min(inst.fov_deg[0], sf.max_hfov_deg) : sf.default_hfov_deg;
  const vfov = inst.fov_deg ? Math.min(inst.fov_deg[1], sf.max_vfov_deg) : sf.default_vfov_deg;
  const corners = Projection.sensorFrustumCorners(origin, rpy, hfov, vfov, inst.type === 'rgb' ? sf.rgb_depth_m : sf.side_depth_m);
  const o = project(...origin), ps = corners && corners.map(c => project(...c));
  if (!o || !ps || ps.some(p => !p)) return;
  const notCap = devState(inst.id)[0] === 'off';
  ctx.save();
  ctx.strokeStyle = deviceHex(inst.id); ctx.lineWidth = 1.1; ctx.setLineDash(notCap ? [4, 4] : []);
  ctx.globalAlpha = opacity * (notCap ? 0.5 : 0.8);
  for (const p of ps) { ctx.beginPath(); ctx.moveTo(...o); ctx.lineTo(...p); ctx.stroke(); }
  ctx.beginPath(); ctx.moveTo(...ps[0]); for (const p of ps.slice(1)) ctx.lineTo(...p); ctx.closePath(); ctx.stroke();
  ctx.restore();
}

function drawCoverage(ctx, project) {
  const pg = S.cfg && S.cfg.portal, cov = S.disp.coverage;
  if (!pg) return;
  const [cr, cg, cb] = Projection.hexToRgb(S.disp.colors.coverage);
  ctx.save();
  for (const inst of instruments('lidar')) {
    const { origin, rpy, vfov } = mountPose(inst.id);
    if (!origin || !rpy || !vfov) continue;
    const g = Projection.lidarBlindZoneGeometry({ origin, rpyDeg: rpy, elMinDeg: vfov[0], elMaxDeg: vfov[1], floorZ: pg.ground_z,
      upperHeightM: cov.upper_cone_height_m, segments: cov.circle_segments });
    if (!g || g.lowerRing.length < 3) continue;
    const ring = g.lowerRing.map(p => project(...p));
    if (!ring.every(Boolean)) continue;
    ctx.beginPath(); ctx.moveTo(...ring[0]); for (const p of ring.slice(1)) ctx.lineTo(...p); ctx.closePath();
    ctx.fillStyle = `rgba(${cr},${cg},${cb},${cov.fill_alpha})`; ctx.fill();
    ctx.strokeStyle = `rgba(${cr},${cg},${cb},.85)`; ctx.setLineDash([5, 4]); ctx.stroke(); ctx.setLineDash([]);
    const c = project(origin[0], origin[1], pg.ground_z);
    if (c && g.lowerRadiusM !== null) label(ctx, c[0] - 60, c[1], `${inst.id} 盲区 r=${g.lowerRadiusM.toFixed(2)} m`, { fg: S.disp.colors.coverage });
  }
  ctx.restore();
}

function drawRgbPlanes(ctx, cam, rect) {
  const disp = S.disp, items = [];
  for (const inst of instruments('rgb')) {
    const layer = S.layers.rgb_cameras[inst.id];
    if (!layer || !layer.on) continue;
    const cal = rgbCalibration(inst.id);
    if (!cal) continue;
    const depth = inst.mount === 'beam_center' ? disp.rgb_frustum.top_plane_depth_m : disp.rgb_frustum.side_plane_depth_m;
    const grid = Projection.cameraImagePlaneGrid(cal, depth, disp.rgb_frustum.grid_subdivisions);
    if (!grid) continue;
    const e = cam.pose.eye, c = grid.center;
    items.push({ inst, layer, cal, grid, d: (c[0] - e[0]) ** 2 + (c[1] - e[1]) ** 2 + (c[2] - e[2]) ** 2 });
  }
  items.sort((a, b) => b.d - a.d);
  const project = p => Projection.projectToCanvas(p, cam, rect);
  for (const { inst, layer, cal, grid } of items) {
    const n = grid.cols - 1, cols = grid.cols;
    const pv = grid.vertices.map(v => project(v.world));
    const perim = [];
    for (let i = 0; i <= n; i++) perim.push(pv[i]);
    for (let j = 1; j <= n; j++) perim.push(pv[j * cols + n]);
    for (let i = n - 1; i >= 0; i--) perim.push(pv[n * cols + i]);
    for (let j = n - 1; j >= 1; j--) perim.push(pv[j * cols]);
    if (perim.some(p => !p)) continue;
    const img = frameImage(inst.id);
    const eye = project(grid.eye);
    ctx.save();
    ctx.globalAlpha = layer.opacity;
    if (img) {
      const sx = img.naturalWidth / cal.intrinsics.width, sy = img.naturalHeight / cal.intrinsics.height;
      for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
        const a = j * cols + i, b = a + 1, c = a + cols, d = c + 1;
        for (const [ia, ib, ic] of [[a, b, d], [a, d, c]]) {
          const [pa, pb, pc] = [pv[ia], pv[ib], pv[ic]];
          if (!pa || !pb || !pc) continue;
          const [va, vb, vc] = [grid.vertices[ia], grid.vertices[ib], grid.vertices[ic]];
          const m = Projection.solveAffineTriangle([va.u * sx, va.v * sy], [vb.u * sx, vb.v * sy], [vc.u * sx, vc.v * sy], pa, pb, pc);
          if (!m) continue;
          const cx = (pa[0] + pb[0] + pc[0]) / 3, cy = (pa[1] + pb[1] + pc[1]) / 3;
          const grow = p => { const vx = p[0] - cx, vy = p[1] - cy, l = Math.hypot(vx, vy) || 1; return [p[0] + vx / l * 0.6, p[1] + vy / l * 0.6]; };
          ctx.save(); ctx.beginPath(); ctx.moveTo(...grow(pa)); ctx.lineTo(...grow(pb)); ctx.lineTo(...grow(pc)); ctx.closePath(); ctx.clip();
          ctx.transform(...m); ctx.drawImage(img, 0, 0); ctx.restore();
        }
      }
    }
    ctx.globalAlpha = 1;
    ctx.strokeStyle = img ? disp.colors.rgb : 'rgba(248,113,113,.8)'; ctx.lineWidth = 1.4; ctx.setLineDash(img ? [] : [5, 4]);
    ctx.beginPath(); ctx.moveTo(...perim[0]); for (const p of perim.slice(1)) ctx.lineTo(...p); ctx.closePath(); ctx.stroke();
    if (eye) for (const k of [0, n, n * cols + n, n * cols]) { ctx.beginPath(); ctx.moveTo(...eye); ctx.lineTo(...pv[k]); ctx.stroke(); }
    ctx.setLineDash([]);
    const top = pv[Math.floor(n / 2)];
    if (top) label(ctx, top[0] - 40, top[1] - 12, img ? inst.id : `${inst.id} 无画面`, { fg: img ? '#e0e7ff' : '#fca5a5' });
    ctx.restore();
  }
}

function drawCloud(ctx, cam, rect, W, H, dpr, dx, project) {
  const dec = decodedCloud(S.cloud);
  if (!dec) return;
  const mode = S.layers.lidar_accum.colorMode;
  const thermal = mode === 'thermal';
  const op = thermal ? (S.layers.thermal.opacity || S.disp.thermal.default_opacity) : S.layers.lidar_accum.opacity;
  const meas = thermal ? FusionLogic.resolveThermalPointStyle(S.disp, op, true) : FusionLogic.resolveFusedPointStyle(S.disp, op, true);
  const dim = thermal ? FusionLogic.resolveThermalPointStyle(S.disp, op, false) : FusionLogic.resolveFusedPointStyle(S.disp, op, false);
  if (glCloud.ready) {
    glCloud.upload(dec, S.cloud, mode);
    if (glCloud.draw(cam, rect, W, H, dpr, dx, meas, dim)) { ctx.drawImage(glCloud.canvas, 0, 0, W, H); return; }
  }
  const c = pointColours(dec, S.cloud, mode), p = dec.xyz;
  ctx.save();
  for (const pass of [false, true]) {
    const st = pass ? meas : dim;
    ctx.globalAlpha = st.alpha;
    for (let i = 0, n = p.length / 3; i < n; i++) {
      if (c.measured(i) !== pass) continue;
      const q = project(p[3 * i] + dx, p[3 * i + 1], p[3 * i + 2]);
      if (!q) continue;
      const rgb = c.rgb(i); ctx.fillStyle = `rgb(${rgb[0]},${rgb[1]},${rgb[2]})`;
      ctx.fillRect(q[0] - st.sizePx / 2, q[1] - st.sizePx / 2, st.sizePx, st.sizePx);
    }
  }
  ctx.restore();
}

function drawScans(ctx, project) {
  const mode = S.layers.lidar_scan.colorMode;
  ctx.save(); ctx.globalAlpha = 0.85;
  for (const [stream, sc] of Object.entries(S.scans)) {
    if (!sc || !sc.xyz_b64) continue;
    const dec = decodedScan(stream, sc), p = dec.xyz;
    const cols = scanColours(dec, mode, stream);
    ctx.fillStyle = lidarHex(stream);
    for (let i = 0, k = 0; i < p.length; i += 3, k++) {
      const q = project(p[i], p[i + 1], p[i + 2]);
      if (!q) continue;
      if (cols) ctx.fillStyle = `rgb(${cols[3 * k]},${cols[3 * k + 1]},${cols[3 * k + 2]})`;
      ctx.fillRect(q[0] - 1.2, q[1] - 1.2, 2.4, 2.4);
    }
  }
  ctx.restore();
}

function drawBBox(ctx, project, b) {
  const [x0, y0, z0] = b.min, [x1, y1, z1] = b.max;
  const p = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]].map(c => project(...c));
  if (p.some(q => !q)) return;
  const col = S.disp.colors.fusion_bbox;
  ctx.save(); ctx.strokeStyle = col; ctx.lineWidth = 1.6; ctx.globalAlpha = 0.9;
  for (const [a, c] of [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]]) {
    ctx.beginPath(); ctx.moveTo(...p[a]); ctx.lineTo(...p[c]); ctx.stroke();
  }
  if (b.v_est !== null && b.v_est !== undefined && Math.abs(b.v_est) > 0.01) {
    const dir = b.v_est > 0 ? 1 : -1, cy = (y0 + y1) / 2, cz = (z0 + z1) / 2, fx = dir > 0 ? x1 : x0;
    const s = project(fx, cy, cz), e = project(fx + dir * 0.3, cy, cz);
    if (s && e) {
      ctx.lineWidth = 2.4; ctx.beginPath(); ctx.moveTo(...s); ctx.lineTo(...e); ctx.stroke();
      const a = Math.atan2(e[1] - s[1], e[0] - s[0]);
      ctx.fillStyle = col; ctx.beginPath(); ctx.moveTo(...e);
      ctx.lineTo(e[0] - 9 * Math.cos(a - 0.4), e[1] - 9 * Math.sin(a - 0.4)); ctx.lineTo(e[0] - 9 * Math.cos(a + 0.4), e[1] - 9 * Math.sin(a + 0.4));
      ctx.closePath(); ctx.fill();
    }
  }
  const top = project(b.center[0], b.center[1], z1 + 0.06);
  if (top) label(ctx, top[0] - 50, top[1] - 8, `${fmt(b.v_est, 3)} m/s`, { fg: col, border: col, bold: true });
  ctx.restore();
}

function drawMarkers(ctx, project) {
  ctx.save();
  for (const inst of instruments()) {
    const { origin } = mountPose(inst.id);
    if (!origin) continue;
    const p = project(...origin);
    if (!p) continue;
    const [cls, stLabel] = devState(inst.id);
    const col = deviceHex(inst.id);
    ctx.beginPath(); ctx.arc(p[0], p[1], 4.5, 0, Math.PI * 2);
    ctx.fillStyle = cls === 'off' ? '#10151d' : col; ctx.fill();
    ctx.strokeStyle = col; ctx.lineWidth = 1.6; ctx.stroke();
    S.hits.push({ x: p[0], y: p[1], r: 12, tip: `${inst.id} · ${KIND_LABEL[inst.type] || inst.type}\n${inst.model || ''}\n状态：${stLabel}\n点击查看传感器详情`, act: () => openSensor(inst.id) });
  }
  ctx.restore();
}

function drawHotspots(ctx, project, dx) {
  const col = (S.disp.thermal && S.disp.thermal.hotspot_color) || S.disp.colors.alerts;
  ctx.save();
  for (const h of hotspotsNow()) {
    if (!Array.isArray(h.centroid_cart_m)) continue;
    const q = project(h.centroid_cart_m[0] + dx, h.centroid_cart_m[1], h.centroid_cart_m[2]);
    if (!q) continue;
    const focused = S.focus && S.focus.part === h.part;
    ctx.beginPath(); ctx.arc(q[0], q[1], focused ? 15 : 10, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(244,63,94,.18)'; ctx.fill(); ctx.strokeStyle = col; ctx.lineWidth = focused ? 3 : 2; ctx.stroke();
    ctx.beginPath(); ctx.arc(q[0], q[1], 3, 0, Math.PI * 2); ctx.fillStyle = '#fff'; ctx.fill();
    label(ctx, q[0] + 16, q[1] - 14, `${partLabel(h.part)} ${fmt(h.t_peak_c, 1)}°C`, { fg: '#fecdd3', bg: 'rgba(30,10,16,.92)', border: col, bold: true });
    S.hits.push({ x: q[0], y: q[1], r: 18, tip: `热点 #${h.id} · ${partLabel(h.part)}\n峰值 ${fmt(h.t_peak_c, 1)} °C，比车体参考高 ${fmt(h.delta_c, 1)} °C\n${h.n_voxels} 体素 · 证据 ${(h.evidence && h.evidence.streams || []).join(', ')}`,
      act: () => focusHotspot(h, null) });
  }
  ctx.restore();
}

function renderLegend() {
  const el = $('legend');
  if (S.page !== 'fusion' || S.viewMode !== 'fusion' || !S.disp || !S.cloud) { el.hidden = true; return; }
  const mode = S.layers.lidar_accum.colorMode, d = S.disp;
  const sw = (c, o = 1) => `<span class="swatch" style="background:${c};opacity:${o}"></span>`;
  let html;
  if (mode === 'thermal') {
    const rng = FusionLogic.resolveThermalRange(S.cloud, null, d);
    const ticks = rng ? [0, 0.5, 1].map(u => `<span>${(rng[0] + u * (rng[1] - rng[0])).toFixed(0)} °C</span>`).join('') : '';
    html = `表观温度（${esc(d.thermal.palette)}）<div class="bar" style="background:${Projection.ironPaletteGradientCss(d.thermal.palette)}"></div><div class="ticks">${ticks}</div>` +
      `<div style="margin-top:6px">${sw(d.thermal.unobserved_color, 0.8)} 热像未看到（未测温）</div>` +
      (FusionLogic.isThermalPlaceholder(S.cfg, S.meta) ? '<div style="color:#fbbf24;margin-top:4px">温度表为占位值，数值仅供演示</div>' : '');
  } else if (mode === 'device') {
    html = (S.cloud.sources || []).map(s => `<div>${sw(lidarHex(s))} <span class="mono">${esc(s)}</span> 首次看到</div>`).join('');
  } else if (mode === 'range') {
    html = `按 LiDAR 观测距离着色 ${d.range_color_m[0]}–${d.range_color_m[1]} m`;
  } else {
    const ci = FusionLogic.fusedCloudColourInfo(S.cloud);
    html = `RGB 相机颜色投到 LiDAR 体素<div style="margin-top:4px">${sw(d.uncoloured.color, 0.8)} 灰色 = 没有相机看到（未着色）</div>` +
      (ci.state === 'no_rgb' ? '<div style="color:#fbbf24">本过车无 RGB 数据</div>' : '');
  }
  el.innerHTML = html; el.hidden = false;
}

// Live presentation frames are decoded off-screen and drawn only once decoded: drawing an <img> whose src was just
// replaced blanked the canvas until the decode finished (flicker on every frame, 2026-12-15).
const simFrameCache = { img: null, src: null, camera: null, pendingSrc: null, req: 0, shown: 0 };
function simFrameImage() {
  const src = Acq.frameSrc(S);
  if (!src) { Object.assign(simFrameCache, { img: null, src: null, camera: null, pendingSrc: null }); return null; }
  if (src !== simFrameCache.src && src !== simFrameCache.pendingSrc) {
    const n = ++simFrameCache.req, im = new Image(), camera = S.frame && S.frame.camera;
    simFrameCache.pendingSrc = src;
    im.onload = () => {
      if (n <= simFrameCache.shown) return;                  // an even newer frame is already on screen
      Object.assign(simFrameCache, { shown: n, img: im, src, camera });
      schedule('stage');
    };
    im.src = src;
  }
  return simFrameCache.img;
}

// Free presentation view (live, 「仿真画面全屏」): the simulator renders the Isaac camera where the mouse puts it.
// Drag = orbit around the target, right / middle / Shift drag = pan, wheel = zoom, double click = back to the preset.
// One camera command in flight; newer poses replace the queued one (latest wins). settle=true on release renders a
// fully converged still while time stands.
const FC = { inFlight: false, wanted: null, wheelTimer: null };
const freeCamLimits = () => S.cfg && S.cfg.presentation && S.cfg.presentation.free_camera;
const canFreeCam = () => S.viewMode === 'sim' && !isReplay() && S.conn && Boolean(freeCamLimits());
const clampTo = (v, [lo, hi]) => Math.max(lo, Math.min(hi, v));
function ensureFreeCam() {
  if (S.freeCam) return S.freeCam;
  const c = simFrameCache.camera || presentationCamera();
  if (!c || !c.pose || !c.intrinsics) return null;
  const e = c.pose.eye, t = c.pose.target, d = [e[0] - t[0], e[1] - t[1], e[2] - t[2]], dist = Math.hypot(...d);
  if (!(dist > 0)) return null;
  S.freeCam = { target: [...t], dist, yaw: Math.atan2(d[1], d[0]), pitch: Math.asin(d[2] / dist), focal: c.intrinsics.focal_mm };
  return S.freeCam;
}
function freeCamEye(f) {
  const cp = Math.cos(f.pitch);
  return [f.target[0] + f.dist * cp * Math.cos(f.yaw), f.target[1] + f.dist * cp * Math.sin(f.yaw), f.target[2] + f.dist * Math.sin(f.pitch)];
}
function pushFreeCam(settle) {
  const f = S.freeCam, L = freeCamLimits();
  f.dist = clampTo(f.dist, L.distance_m_range);
  f.pitch = clampTo(f.pitch, [-1.5, 1.5]);
  f.target = f.target.map((v, i) => clampTo(v, [L.bounds_min_m[i], L.bounds_max_m[i]]));
  FC.wanted = { eye: freeCamEye(f), target: [...f.target], focal_mm: f.focal, settle };
  if (!FC.inFlight) flushFreeCam();
}
async function flushFreeCam() {
  const args = FC.wanted;
  if (!args) return;
  FC.wanted = null; FC.inFlight = true; schedule('stage');
  try {
    const a = await (await fetch('/api/control', { method: 'POST', headers: { 'Content-Type': 'application/json' },
                                                     body: JSON.stringify({ cmd: 'camera', args }) })).json();
    if (!a.ok) showAck(`✗ 视角：${a.error || '被拒绝'}`, true);
  } catch (err) { showAck(`✗ 视角：${err}`, true); }
  FC.inFlight = false;
  if (FC.wanted) flushFreeCam(); else schedule('stage');
}

// orbit / pan / zoom and click targets
let drag = null;
canvas.addEventListener('mousedown', e => {
  if (S.viewMode === 'sim') {
    if (!canFreeCam() || !ensureFreeCam()) return;
    e.preventDefault();
    drag = { x: e.clientX, y: e.clientY, pan: e.button !== 0 || e.shiftKey, moved: false, sim: true };
    canvas.classList.add('dragging');
    return;
  }
  if (S.viewMode !== 'fusion' || !S.orbit) return;
  drag = { x: e.clientX, y: e.clientY, pan: e.button !== 0 || e.shiftKey, moved: false };
  canvas.classList.add('dragging');
});
canvas.addEventListener('contextmenu', e => e.preventDefault());
window.addEventListener('mouseup', () => {
  if (drag && drag.sim && drag.moved && S.freeCam) pushFreeCam(true);
  drag = null; canvas.classList.remove('dragging');
});
canvas.addEventListener('dblclick', () => {
  if (S.viewMode !== 'sim' || !canFreeCam()) return;
  S.freeCam = null;
  send('view', { preset: S.lastPreset || S.cfg.default_preset });
});
canvas.addEventListener('mousemove', e => {
  const r = canvas.getBoundingClientRect(), mx = e.clientX - r.left, my = e.clientY - r.top;
  if (drag && drag.sim) {
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y, f = S.freeCam;
    if (Math.abs(dx) + Math.abs(dy) > 2) drag.moved = true;
    drag.x = e.clientX; drag.y = e.clientY;
    if (drag.pan) {
      const s = f.dist * 0.0015, cy = Math.cos(f.yaw), sy = Math.sin(f.yaw);
      f.target[0] -= -sy * dx * s; f.target[1] -= cy * dx * s; f.target[2] += dy * s;   // same grab feel as 3D 融合
    } else {
      f.yaw -= dx * 0.006; f.pitch += dy * 0.006;
    }
    pushFreeCam(false);
    return;
  }
  if (drag) {
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    if (Math.abs(dx) + Math.abs(dy) > 2) drag.moved = true;
    drag.x = e.clientX; drag.y = e.clientY;
    const o = S.orbit;
    if (drag.pan) {
      const s = o.dist * 0.0015, cy = Math.cos(o.yaw), sy = Math.sin(o.yaw);
      o.target[0] -= -sy * dx * s; o.target[1] -= cy * dx * s; o.target[2] += dy * s;
      S.followCart = false;
    } else {
      o.yaw -= dx * 0.008; o.pitch = Math.max(-1.45, Math.min(1.45, o.pitch + dy * 0.008));
    }
    S.preset = null;
    schedule('stage', 'side');
    return;
  }
  const hit = S.hits.find(t => Math.hypot(mx - t.x, my - t.y) <= t.r);
  tooltip.hidden = !hit;
  if (hit) {
    tooltip.textContent = hit.tip;
    tooltip.style.left = `${Math.min(r.width - 330, mx + 14)}px`; tooltip.style.top = `${Math.max(8, my - 10)}px`;
  }
  canvas.style.cursor = hit ? 'pointer' : '';
});
canvas.addEventListener('mouseleave', () => { tooltip.hidden = true; });
canvas.addEventListener('click', e => {
  if (drag && drag.moved) return;
  const r = canvas.getBoundingClientRect();
  const hit = S.hits.find(t => Math.hypot(e.clientX - r.left - t.x, e.clientY - r.top - t.y) <= t.r);
  if (hit) hit.act();
});
canvas.addEventListener('wheel', e => {
  if (S.viewMode === 'sim') {
    if (!canFreeCam() || !ensureFreeCam()) return;
    e.preventDefault();
    S.freeCam.dist *= Math.exp(e.deltaY * 0.001);
    pushFreeCam(false);
    clearTimeout(FC.wheelTimer);                           // converged still once the wheel stops
    FC.wheelTimer = setTimeout(() => { if (S.freeCam) pushFreeCam(true); }, 300);
    return;
  }
  if (S.viewMode !== 'fusion' || !S.orbit) return;
  e.preventDefault();
  S.orbit.dist = Math.max(0.5, Math.min(12, S.orbit.dist * Math.exp(e.deltaY * 0.001)));
  S.preset = null;
  schedule('stage', 'side');
}, { passive: false });
window.addEventListener('resize', () => schedule('stage', 'sensors'));

// ---------------------------------------------------------------- sensors page (grid + overview, or one sensor in focus)
const REASON_LABEL = [
  [/not on the live channel/i, '实时通道里没有这一路（这一模态还没有采集代码）'],
  [/not recorded/i, '本录制不包含这一路'],
  [/no capture code/i, '这一模态还没有采集代码'],
];
function reasonLabel(r) {
  if (!r) return '';
  for (const [re, zh] of REASON_LABEL) if (re.test(r)) return zh;
  return r;
}
function sensorStateText(id) {
  const h = health(id);
  if (!isReplay() && !S.conn) return ['off', '仿真未连接'];
  if (h && h.state === 'not captured') return ['off', '未采集'];
  return devState(id);
}
const pcViews = {};
function pcView(key, canvasEl, opts) {
  let v = pcViews[key];
  if (!v || v.c !== canvasEl) v = pcViews[key] = new PointCloudView(canvasEl, opts || { yaw: -2.3, pitch: 0.55, dist: 3.4, target: [0, 0, 0.15], gridExtent: 1.5, gridStep: 0.5 });
  const w = canvasEl.clientWidth, h = canvasEl.clientHeight;
  if (w && h && (canvasEl.width !== w || canvasEl.height !== h)) { canvasEl.width = w; canvasEl.height = h; }
  return v;
}
// Per-point colours of a raw scan for a colour mode (display only; ranges / intensities are the gateway's values).
function scanColours(dec, mode, id) {
  const n = dec.xyz.length / 3;
  if (mode === 'device' || (!dec.range && mode === 'range') || (!dec.intensity && mode === 'intensity')) return null;
  const out = new Uint8Array(n * 3);
  const [lo, hi] = mode === 'range' ? S.disp.range_color_m : S.disp.intensity_color_range;
  for (let i = 0; i < n; i++) {
    const css = mode === 'range' ? Projection.colorByRange(dec.range[i], lo, hi) : Projection.colorByIntensity(dec.intensity[i], lo, hi);
    const m = css.match(/\d+/g);
    out[3 * i] = +m[0]; out[3 * i + 1] = +m[1]; out[3 * i + 2] = +m[2];
  }
  return out;
}
function drawLidarInto(view, id, mode = 'device') {
  view.layers.clear();
  const s = S.scans[id];
  if (s && s.xyz_b64) {
    const dec = decodedScan(id, s);
    view.setLayer(id, dec.xyz, Projection.hexToRgb(lidarHex(id)), S.disp ? scanColours(dec, mode, id) : null);
  }
  view.draw();
}
function currentFrame(id) {
  const f = S.instrumentFrames[id];
  return f && Acq.isCurrent(S, f) ? f : null;
}
function sampleLine(id) {
  const inst = instrument(id) || {};
  if (inst.type === 'lidar') {
    const s = S.scans[id];
    return s ? `${s.t_start.toFixed(2)}–${s.t_end.toFixed(2)} s · ${fmtInt(s.points)} 点（显示 ${fmtInt(s.shown)}）` : '无扫描';
  }
  const f = currentFrame(id);
  return f ? `#${f.seq} · ${fmt(f.sim_t, 3)} s · ${f.width}×${f.height}` : '无画面';
}
function setImage(img, id) {
  const f = currentFrame(id);
  const ok = Boolean(f && f.jpeg_b64);
  if (ok) { const src = 'data:image/jpeg;base64,' + f.jpeg_b64; if (img.src !== src) img.src = src; }
  img.hidden = !ok;
  return ok;
}

// grid mode ------------------------------------------------------------------------------------------------
function tileBodyHtml(id) {
  const inst = instrument(id) || {};
  const [cls] = sensorStateText(id);
  if (cls === 'off') return `<div class="tile-msg" data-msg="${esc(id)}"></div>`;
  if (inst.type === 'lidar') return `<canvas data-pc="${esc(id)}"></canvas>`;
  return `<img data-img="${esc(id)}" alt=""><div class="tile-msg" data-msg="${esc(id)}">等待画面…</div>`;
}
function renderSensors() {
  if (S.page !== 'sensors') return;
  const insts = instruments();
  const focus = S.selected && instrument(S.selected) && S.sensorFocus;
  $('sensor-grid').hidden = Boolean(focus);
  $('focus-view').hidden = !focus;
  $('focus-bar').hidden = !focus;
  if (focus) { renderFocus(); return; }
  const grid = $('sensor-grid');
  const sig = insts.map(i => `${i.id}:${sensorStateText(i.id)[0] === 'off'}`).join(',');
  if (grid.dataset.sig !== sig) {
    grid.dataset.sig = sig;
    grid.innerHTML = insts.map(i => `<div class="tile" data-tile="${esc(i.id)}" title="点击放大">` +
      `<div class="tile-head"><span class="dot" data-dot="${esc(i.id)}"></span><span class="tile-id">${esc(i.id)}</span>` +
      `<span class="tile-model">${esc(i.model || KIND_LABEL[i.type] || i.type)}</span><span class="tile-rate" data-rate="${esc(i.id)}"></span>` +
      `<span class="tile-expand">⤢</span></div>` +
      `<div class="tile-body">${tileBodyHtml(i.id)}</div><div class="tile-foot" data-foot="${esc(i.id)}"></div></div>`).join('');
    grid.querySelectorAll('[data-tile]').forEach(t => t.addEventListener('click', () => focusSensor(t.dataset.tile)));
  }
  for (const i of insts) {
    const [cls, stLabel] = sensorStateText(i.id);
    const h = health(i.id);
    grid.querySelector(`[data-dot="${i.id}"]`).className = `dot ${cls}`;
    grid.querySelector(`[data-rate="${i.id}"]`).textContent = h && h.state === 'ok' && h.rate_hz ? `${h.rate_hz.toFixed(1)} Hz` : stLabel;
    grid.querySelector(`[data-foot="${i.id}"]`).textContent = cls === 'off' ? (reasonLabel(h && h.reason) || stLabel) : sampleLine(i.id);
    const pc = grid.querySelector(`[data-pc="${i.id}"]`);
    if (pc) drawLidarInto(pcView(`tile:${i.id}`, pc), i.id);
    const img = grid.querySelector(`[data-img="${i.id}"]`);
    const msg = grid.querySelector(`[data-msg="${i.id}"]`);
    const ok = img ? setImage(img, i.id) : false;
    if (msg) { msg.hidden = ok; msg.textContent = cls === 'off' ? stLabel : '等待画面…'; }
  }
  renderOverviewPanel();
}
function renderOverviewPanel() {
  const insts = instruments();
  const rows = insts.map(i => {
    const [cls, stLabel] = sensorStateText(i.id);
    const h = health(i.id) || {};
    return `<tr class="row" data-row="${esc(i.id)}"><td><span class="dot ${cls}" style="display:inline-block;margin-right:6px"></span>${esc(i.id)}</td>` +
      `<td>${esc(stLabel)}</td><td>${h.state === 'ok' && h.rate_hz ? h.rate_hz.toFixed(1) : '—'}</td>` +
      `<td>${h.received ?? '—'} / ${h.missing ?? '—'}</td></tr>`;
  }).join('');
  const n = insts.filter(i => ['ok', 'idle'].includes(sensorStateText(i.id)[0])).length;
  $('prop-panel').innerHTML = `<div class="prop-title"><h2>传感器总览</h2></div>` +
    `<div class="prop-sub">${n} / ${insts.length} 路有数据 · 点击任一传感器放大查看</div>` +
    `<details class="prop" open><summary>状态</summary><div class="prop-body"><table class="overview">` +
    `<tr><th>传感器</th><th>状态</th><th>Hz</th><th>收到 / 缺失</th></tr>${rows}</table></div></details>` +
    `<details class="prop" open><summary>说明</summary><div class="prop-body hint" style="line-height:1.7">` +
    `Hz 为墙钟实测速率（仿真慢于实时时低于标称值）。缺失为序号间断，缺失数据不插值、不填充。` +
    `${FusionLogic.isThermalPlaceholder(S.cfg, S.meta) ? '<br>热像为合成数据，部件温度为占位值。' : ''}</div></details>`;
  $('prop-panel').querySelectorAll('[data-row]').forEach(r => r.addEventListener('click', () => focusSensor(r.dataset.row)));
}

// focus mode -----------------------------------------------------------------------------------------------
function focusSensor(id) {
  S.selected = id; S.sensorFocus = true; S.cursor = null;
  if (location.hash !== '#sensors') location.hash = '#sensors';
  syncSubscriptions(); schedule('sensors');
}
function unfocusSensor() { S.sensorFocus = false; S.cursor = null; schedule('sensors'); }
$('focus-back').addEventListener('click', unfocusSensor);
function renderFocus() {
  const id = S.selected, inst = instrument(id);
  const chips = $('focus-chips');
  const sig = instruments().map(i => i.id).join(',');
  if (chips.dataset.sig !== sig) {
    chips.dataset.sig = sig;
    chips.innerHTML = instruments().map(i => `<button class="focus-chip" data-chip="${esc(i.id)}"><span class="dot" data-cdot="${esc(i.id)}"></span>${esc(i.id)}</button>`).join('');
    chips.querySelectorAll('[data-chip]').forEach(c => c.addEventListener('click', () => focusSensor(c.dataset.chip)));
  }
  chips.querySelectorAll('[data-chip]').forEach(c => {
    c.classList.toggle('active', c.dataset.chip === id);
    c.querySelector('.dot').className = `dot ${sensorStateText(c.dataset.chip)[0]}`;
  });
  const view = $('focus-view'), pc = $('focus-pc'), img = $('focus-img'), msg = $('focus-msg');
  const [cls, stLabel] = sensorStateText(id);
  const h = health(id);
  view.classList.toggle('thermal', inst.type === 'thermal');
  const isLidar = inst.type === 'lidar';
  pc.hidden = !isLidar || cls === 'off';
  img.hidden = true;
  msg.hidden = true;
  if (cls === 'off') {
    msg.hidden = false; msg.textContent = `${stLabel}${h && h.reason ? `：${reasonLabel(h.reason)}` : ''}`;
  } else if (isLidar) {
    const v = pcView('focus', pc, { yaw: -2.3, pitch: 0.45, dist: 3.0, target: [0, 0, 0.15], gridExtent: 2.0, gridStep: 0.25 });
    drawLidarInto(v, id, S.focusScanMode || 'device');
    if (!S.scans[id]) { msg.hidden = false; msg.textContent = '本次采集还没有扫描'; }
  } else if (!setImage(img, id)) {
    msg.hidden = false; msg.textContent = '还没有画面';
  }
  // tools
  const tools = $('focus-tools');
  if (isLidar && cls !== 'off') {
    const m = S.focusScanMode || 'device';
    const seg = [['device', '按设备'], ['range', '按距离'], ['intensity', '按强度']]
      .map(([k, l]) => `<button data-fmode="${k}" class="${m === k ? 'active' : ''}">${l}</button>`).join('');
    tools.innerHTML = `<div class="seg">${seg}</div><span class="hint">拖动旋转 · 右键平移 · 滚轮缩放（传感器坐标系转到门架坐标）</span>`;
    tools.querySelectorAll('[data-fmode]').forEach(b => b.addEventListener('click', () => { S.focusScanMode = b.dataset.fmode; schedule('sensors'); }));
  } else if (inst.type === 'thermal' && cls !== 'off') {
    tools.innerHTML = '<span class="hint">移动鼠标读取表观温度（°C，辐射测温网格）</span>';
  } else {
    tools.innerHTML = '';
  }
  renderFocusLegend(inst);
  renderReadout();
  renderPropertyPanel(id);
}
function renderFocusLegend(inst) {
  const el = $('focus-legend');
  const f = currentFrame(inst.id);
  if (inst.type === 'thermal' && f && S.disp) {
    const rng = Array.isArray(f.range_c) ? f.range_c : S.disp.thermal.range_c;
    el.hidden = false;
    el.innerHTML = `预览色标（${esc(f.palette || S.disp.thermal.palette)}，固定范围）<div class="bar" style="background:${Projection.ironPaletteGradientCss(f.palette || S.disp.thermal.palette)}"></div>` +
      `<div class="ticks"><span>${(+rng[0]).toFixed(0)} °C</span><span>${(+rng[1]).toFixed(0)} °C</span></div>`;
  } else if (inst.type === 'lidar' && S.disp && (S.focusScanMode === 'range' || S.focusScanMode === 'intensity')) {
    const r = S.focusScanMode === 'range' ? S.disp.range_color_m : S.disp.intensity_color_range;
    el.hidden = false;
    el.innerHTML = `${S.focusScanMode === 'range' ? '距离' : '强度'}：${r[0]} – ${r[1]}${S.focusScanMode === 'range' ? ' m' : ''}`;
  } else el.hidden = true;
}
$('focus-view').addEventListener('mousemove', e => {
  const id = S.selected, img = $('focus-img'), f = currentFrame(id);
  if (!S.sensorFocus || !f || f.kind !== 'thermal' || !img.naturalWidth) return;
  const r = $('focus-view').getBoundingClientRect();
  const hit = FusionLogic.imageCursorToNorm(e.clientX - r.left, e.clientY - r.top, r.width, r.height, img.naturalWidth, img.naturalHeight);
  S.cursor = hit ? { id, ...hit, x: e.clientX - r.left, y: e.clientY - r.top } : null;
  renderReadout();
});
$('focus-view').addEventListener('mouseleave', () => { S.cursor = null; renderReadout(); });
function thermalStats(id) {
  const g = decodedGrid(id, currentFrame(id));
  if (!g) return null;
  let lo = Infinity, hi = -Infinity, n = 0, sum = 0;
  for (const v of g.data) if (Number.isFinite(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); sum += v; n++; }
  return n ? { lo, hi, mean: sum / n, valid: n / g.data.length, w: g.width, h: g.height } : null;
}
function renderReadout() {
  const el = $('focus-readout'), cross = $('focus-cross');
  const id = S.selected, f = currentFrame(id);
  if (!S.sensorFocus || !f || f.kind !== 'thermal') { el.hidden = true; cross.hidden = true; return; }
  el.hidden = false;
  if (!S.cursor || S.cursor.id !== id) { el.textContent = '移动鼠标读取温度'; cross.hidden = true; return; }
  const g = decodedGrid(id, f);
  const smp = g ? FusionLogic.sampleRadiometricGrid(g, S.cursor.normX, S.cursor.normY) : null;
  cross.hidden = false; cross.style.left = `${S.cursor.x}px`; cross.style.top = `${S.cursor.y}px`;
  el.textContent = !smp ? '无辐射测温网格' : !smp.valid ? `此处未测温 · 像素 (${S.cursor.pxX}, ${S.cursor.pxY})`
    : `${smp.tempC.toFixed(1)} °C（表观）· 像素 (${S.cursor.pxX}, ${S.cursor.pxY})`;
}

// property panel -------------------------------------------------------------------------------------------
function propSection(title, rows, open = true, extra = '') {
  const body = rows.length ? `<table class="kv mono">${rows.map(([k, v, c]) => `<tr><td>${esc(k)}</td><td class="${c || ''}">${esc(v)}</td></tr>`).join('')}</table>` : '';
  return `<details class="prop" ${open ? 'open' : ''} data-sec="${esc(title)}"><summary>${esc(title)}</summary><div class="prop-body">${body}${extra}</div></details>`;
}
function renderPropertyPanel(id) {
  const panel = $('prop-panel');
  const keepOpen = {};
  panel.querySelectorAll('details.prop').forEach(d => { keepOpen[d.dataset.sec] = d.open; });
  const inst = instrument(id) || {};
  const h = health(id) || {};
  const meta = (S.meta && S.meta.devices && S.meta.devices[id]) || {};
  const [cls, stLabel] = sensorStateText(id);
  const status = [
    ['状态', stLabel, cls === 'ok' ? 'ok' : cls === 'warn' ? 'warn' : cls === 'err' ? 'err' : ''],
    ...(h.reason ? [['原因', reasonLabel(h.reason)]] : []),
    ['实测速率（墙钟）', h.rate_hz !== undefined && h.rate_hz !== null ? `${fmt(h.rate_hz, 2)} Hz` : '—'],
    ['标称速率（仿真时间）', fmt(h.nominal_hz ?? inst.nominal_hz, 1, ' Hz')],
    ['已收到 / 缺失', `${h.received ?? '—'} / ${h.missing ?? '—'}`],
    ['最后样本时间', fmt(h.last_sim_t, 3, ' s')],
    ['数据龄', fmt(h.age_s, 1, ' s'), h.age_s > ((S.cfg && S.cfg.stale_after_s) || 2) && h.state === 'ok' ? 'warn' : ''],
    ['传输延迟', h.latency_s === null || h.latency_s === undefined ? '—' : `${fmt(h.latency_s * 1000, 1)} ms`],
  ];
  const sample = [];
  let extra = '';
  if (inst.type === 'lidar') {
    const s = S.scans[id];
    if (s) sample.push(['扫描时间窗', `${s.t_start.toFixed(3)} – ${s.t_end.toFixed(3)} s`],
      ['点数（原始 / 显示）', `${fmtInt(s.points)} / ${fmtInt(s.shown)}（1:${s.stride}）`],
      ['距离范围', s.range_m ? `${s.range_m[0].toFixed(2)} – ${s.range_m[1].toFixed(2)} m` : '—'],
      ['强度范围', s.intensity ? `${s.intensity[0].toFixed(3)} – ${s.intensity[1].toFixed(3)}` : '—'],
      ['有回波的线数', String(s.rings ?? '—')], ['坐标系', s.frame || '—']);
    extra = budgetControlHtml();
  } else {
    const f = currentFrame(id);
    if (f) {
      sample.push(['帧号', `#${f.seq}`], ['采集时间（渲染状态）', fmt(f.sim_t, 4, ' s')], ['分辨率', `${f.width} × ${f.height}`]);
      if (f.render_latency_s !== undefined) sample.push(['渲染延迟（实测）', `${fmt(f.render_latency_s * 1000, 1)} ms`]);
      if (inst.type === 'rgb') sample.push(['曝光', f.exposure_s ? `${fmt(f.exposure_s * 1000, 2)} ms` : '0（理想）'], ['预览 JPEG', `${fmt((f.jpeg_bytes || 0) / 1024, 0)} KB`]);
      if (inst.type === 'thermal') {
        const st = thermalStats(id);
        sample.push(['编码', `${f.encoding || '—'} · ${fmt(f.kelvin_per_lsb, 3)} K/LSB`]);
        if (st) sample.push(['当前帧最低 / 平均 / 最高', `${st.lo.toFixed(1)} / ${st.mean.toFixed(1)} / ${st.hi.toFixed(1)} °C`],
          ['测温网格', `${st.w} × ${st.h} · 有效 ${(100 * st.valid).toFixed(0)}%`]);
      }
    }
  }
  const { origin, rpy } = mountPose(id);
  const calibSrc = { manifest: '录制 manifest', not_recorded: '未记录', config_baseline: '场景标定基线' }[inst.calibration_source] || inst.calibration_source || '—';
  const calib = [
    ['坐标系 frame_id', meta.frame_id || inst.frame || '—'], ['标定来源', calibSrc],
    ['安装位置 [x, y, z]', origin ? `[${origin.map(v => (+v).toFixed(3)).join(', ')}] m` : '—'],
    ['姿态 RPY', rpy ? `[${rpy.map(v => (+v).toFixed(1)).join(', ')}] °` : '—'],
  ];
  if (inst.bracket_offset_xyz) calib.push(['支架偏移', `[${inst.bracket_offset_xyz.join(', ')}] m`]);
  const spec = [['型号', inst.model || '—'], ['类型', KIND_LABEL[inst.type] || inst.type], ['安装位', `${inst.mount || '—'}${inst.side ? ' · ' + sideLabel(inst.side) : ''}`]];
  if (inst.fov_deg) spec.push(['视场', `${(+inst.fov_deg[0]).toFixed(1)}° × ${(+inst.fov_deg[1]).toFixed(1)}°`]);
  if (inst.resolution) spec.push(['分辨率', `${inst.resolution[0]} × ${inst.resolution[1]}`]);
  if (inst.type === 'lidar') spec.push(['线数 / 最近距离', `${meta.channels || inst.channels || '—'} 线 · ${fmt(meta.min_range_m ?? inst.min_range_m, 2, ' m')}`]);
  if (inst.purpose) spec.push(['用途', inst.purpose]);
  const intr = meta.intrinsics || inst.intrinsics;
  if (intr && intr.fx) spec.push(['内参 fx / fy', `${(+intr.fx).toFixed(1)} / ${(+intr.fy).toFixed(1)} px`]);
  const isPh = inst.type === 'thermal' && FusionLogic.isThermalPlaceholder(S.cfg, S.meta);
  panel.innerHTML = `<div class="prop-title"><span class="dot ${cls}"></span><h2>${esc(id)}</h2><span class="state-pill ${cls === 'ok' ? 'ok' : cls === 'warn' ? 'warn' : cls === 'err' ? 'err' : ''}">${esc(stLabel)}</span></div>` +
    `<div class="prop-sub">${esc(inst.model || KIND_LABEL[inst.type] || '')}</div>` +
    (isPh ? '<div class="banner">合成热像：部件温度来自 config/temperatures.yaml 的占位值，待确认。</div>' : '') +
    propSection('状态与时序', status) + propSection('当前样本', sample.length ? sample : [['样本', sampleLine(id)]], true, extra) +
    propSection('标定与安装', calib) + propSection('型号规格', spec, false);
  panel.querySelectorAll('details.prop').forEach(d => { if (d.dataset.sec in keepOpen) d.open = keepOpen[d.dataset.sec]; });
  bindBudgetControl(panel);
}

// raw-scan display point budget (shared by the layer menu and the LiDAR property panel; display only) --------
function budgetCfg() { return S.disp && S.disp.scan_point_budget; }
function budgetControlHtml() {
  const b = budgetCfg();
  if (!b) return '';
  const cur = S.scanPointBudget ?? b.default;
  return `<div class="ctl">每圈显示点数 <input type="range" data-budget min="${b.min}" max="${b.max}" step="${b.step}" value="${cur}">` +
    `<span class="mono" data-budget-val>${fmtInt(cur)}</span></div>` +
    `<div class="hint">只影响发给浏览器的抽稀显示；融合与录制始终用全部点。</div>`;
}
function bindBudgetControl(root) {
  root.querySelectorAll('[data-budget]').forEach(el => {
    el.addEventListener('input', e => {
      root.querySelectorAll('[data-budget-val]').forEach(v => { v.textContent = fmtInt(+e.target.value); });
    });
    el.addEventListener('change', e => {
      S.scanPointBudget = Math.round(+e.target.value);
      postDisplay({ max_points_per_scan: S.scanPointBudget });
    });
  });
}

// ---------------------------------------------------------------- 性能 page (statistics computed by sim / gateway)
const STACK_LABEL = {
  render: '渲染与引擎', 'lidar.callback': 'LiDAR 回调', 'rgb.callback': 'RGB 回调', 'thermal.callback': '热像回调',
  capture_check: '采集检查', pose: '设置位姿', 'presentation.grab': '演示画面抓取', other: '其他（无 span）',
};
const SPAN_LABEL = {
  'lidar.returns': 'LiDAR 回波处理', 'lidar.queue_wait': 'LiDAR 排队', 'lidar.publish': 'LiDAR 发布',
  'thermal.synth': '热像合成', 'thermal.write': '热像写盘', 'thermal.preview': '热像预览编码', 'thermal.backpressure': '热像队列等待',
  'rgb.jpeg_encode': 'RGB 预览编码', 'rgb.png_backpressure': 'RGB 写盘等待', 'presentation.jpeg': '演示画面编码',
  'status.publish': '状态发布', control: '控制命令', pace_wait: '限速等待', still_render: '静帧渲染', 'pass.write': '写出一遍',
  'fusion.process': '融合 · 每圈', 'fusion.cloud': '融合 · 点云', 'fusion.add_frame': '融合 · RGB 帧入队',
  'fusion.new_epoch': '融合 · 新一遍', 'fusion.queue_wait.scan': '融合 · 扫描排队', 'fusion.queue_wait.frame': '融合 · 帧排队',
  'gw.lock_wait': '网关 · 锁等待', 'replay.prepare_wait': '回放 · 等待预取',
};
const LATENCY_LABEL = {
  'scan.publish_to_gateway': '扫描：仿真发布 → 网关', 'scan.publish_to_fusion_result': '扫描：仿真发布 → 融合结果',
  'fusion.scan_publish_to_sse': '融合结果：扫描发布 → 推送浏览器', 'scan.publish_to_sse': '扫描预览：仿真发布 → 推送浏览器',
  'frame.presentation.render_to_gateway': '演示画面：渲染 → 网关', 'frame.presentation.render_to_sse': '演示画面：渲染 → 推送浏览器',
  'frame.rgb.render_to_gateway': 'RGB：渲染 → 网关', 'frame.rgb.render_to_sse': 'RGB：渲染 → 推送浏览器',
  'frame.thermal.render_to_gateway': '热像：合成完成 → 网关', 'frame.thermal.render_to_sse': '热像：合成完成 → 推送浏览器',
  'status.publish_to_gateway': '状态：发布 → 网关', 'status.publish_to_sse': '状态：发布 → 推送浏览器',
};
const spanLabel = n => SPAN_LABEL[n] || n.replace(/^gw\.message\./, '网关 · 处理 ').replace(/^sse\.write\./, '推送 · 写出 ').replace(/^sse\.queue\./, '推送 · 排队 ');
const latencyLabel = n => LATENCY_LABEL[n] || n;
const pp = () => (S.cfg && S.cfg.profile_panel) || null;

Object.assign(LATENCY_LABEL, {
  'frame.presentation.publish_to_gateway': '演示画面：编码后发布 → 网关', 'frame.rgb.publish_to_gateway': 'RGB：编码后发布 → 网关',
  'frame.thermal.publish_to_gateway': '热像：编码后发布 → 网关', 'fusion.scan_publish_to_sse.fusion_cloud': '融合点云：扫描发布 → 推送浏览器',
  'scan.publish_to_sse.fusion_cloud': '融合点云：扫描发布 → 推送浏览器',
});
const PROC_NAME = { sim: '仿真', gateway: '网关' };

function perfAge() { return S.profile ? (performance.now() - S.profileAt) / 1000 : Infinity; }
function statCells(st, warnAt) {
  if (!st || !st.count) return '<td>—</td><td>—</td><td>—</td><td>—</td>';
  const lv = PerfLogic.level(st.p95, warnAt);
  return `<td>${st.count}</td><td>${fmt(st.p50, 1)}</td><td class="${lv}">${fmt(st.p95, 1)}</td><td>${fmt(st.max, 1)}</td>`;
}
const perfKpi = (label, value, cls = '', title = '') =>
  `<div class="kpi ${cls}" title="${esc(title)}"><span>${label}</span><b class="mono">${value}</b></div>`;

// ---- shared tables (inputs are the statistics computed by sim / gateway / profile_analysis)
function stackTableHtml(stackMean) {
  const cfg = pp(), rows = PerfLogic.shares(stackMean, cfg.stack_keys);
  return '<tr><th>组成</th><th>平均 ms</th><th>占比</th></tr>' + rows.map(r =>
    `<tr><td><i class="sw" style="background:${esc(cfg.stack_colors[r.key])}"></i>${esc(STACK_LABEL[r.key] || r.key)}</td>` +
    `<td>${fmt(r.ms, 1)}</td><td><span class="bar" style="width:${Math.min(100, r.pct).toFixed(1)}%"></span>${fmt(r.pct, 0)} %</td></tr>`).join('');
}
function latencyTableHtml(lat, emptyText) {
  const rows = Object.entries(lat || {}).filter(([n]) => !n.startsWith('seg.')).sort(([a], [b]) => a.localeCompare(b));
  return rows.length
    ? '<tr><th>路径</th><th>测量次数</th><th>p50</th><th>p95</th><th>最大</th></tr>' + rows.map(([n, st]) =>
      `<tr title="${esc(n)}"><td>${esc(latencyLabel(n))}</td>${statCells(st, pp().latency_warn_p95_ms)}</tr>`).join('')
    : `<tr><td class="na">${emptyText}</td></tr>`;
}
// 端到端延迟（分段）: rows computed by the gateway / profile_analysis (profile_live.latency_segments); drawn only
const PATH_INFO = {
  presentation: ['演示画面', '渲染 → 推给浏览器'], rgb: ['RGB 相机', '渲染 → 推给浏览器'], thermal: ['热像', '合成完成 → 推给浏览器'],
  fusion: ['融合结果', '扫描发布 → 推给浏览器'], fusion_cloud: ['融合点云', '扫描发布 → 推给浏览器'],
  scan: ['扫描预览', '扫描发布 → 推给浏览器'], status: ['状态', '发布 → 推给浏览器'],
};
const SEG_GATEWAY_LABEL = { fusion: '排队 + 融合', fusion_cloud: '融合 + 生成点云', scan: '抽稀与编码' };
function segLabel(row, key) {
  if (key === 'sim') return row.path === 'thermal' ? '预览编码' : '编码';
  if (key === 'transport') return '传输';
  if (key === 'gateway') return SEG_GATEWAY_LABEL[row.path] || '网关处理';
  return row.estimated && !row.segments.some(s => s.key === 'gateway') ? '网关 + 推送' : '推送';
}
function segmentsHtml(rows, raw, emptyText) {
  const cfg = pp();
  if (!rows || !rows.length) return `<div class="na hint">${emptyText}</div>`;
  const max = Math.max(...rows.map(r => r.segments.reduce((s, g) => s + g.p50, 0)), 1e-6);
  const legend = cfg.segment_keys.map(k => `<span><i style="background:${esc(cfg.segment_colors[k])}"></i>${
    { sim: '仿真内（编码 / 预览）', transport: '传输（仿真 → 网关）', gateway: '网关内（排队、融合、处理）', push: '推送（网关 → 浏览器连接）' }[k]}</span>`).join('');
  const body = rows.map(r => {
    const [name, small] = PATH_INFO[r.path] || [r.path, ''];
    const bar = r.segments.map(g => {
      const w = (g.p50 / max) * 100, label = segLabel(r, g.key);
      return `<div class="seg" style="width:${w}%;background:${esc(cfg.segment_colors[g.key])}" title="${esc(label)} p50 ${fmt(g.p50, 1)} · p95 ${fmt(g.p95, 1)} ms">` +
        `${w > 11 ? `${esc(label)} ${fmt(g.p50, 1)}` : w > 4 ? fmt(g.p50, 0) : ''}</div>`;
    }).join('');
    const parts = r.segments.map(g => `${esc(segLabel(r, g.key))} <b>${fmt(g.p50, 1)}</b>`).join(' · ');
    const lv = PerfLogic.level(r.total.p95, cfg.latency_warn_p95_ms);
    return `<tr title="基于 ${r.count} 条消息${r.estimated ? '；分段由累计计时相减估算（旧记录）' : '；每段逐条计时'}">` +
      `<td class="seg-name">${name}${r.estimated ? ' <span class="est">估算</span>' : ''}<small>${small}</small></td>` +
      `<td><div class="seg-bar">${bar}</div><div class="seg-parts">${parts}</div></td>` +
      `<td class="num">${fmt(r.total.p50, 1)}</td><td class="num ${lv}">${fmt(r.total.p95, 1)}</td></tr>`;
  }).join('');
  return `<div class="perf-legend seg-legend">${legend}</div>` +
    '<table class="perf-table seg-table"><tr><th>数据</th><th>各段 p50（柱长按最长一行缩放）</th><th class="r">合计 p50</th><th class="r">合计 p95</th></tr>' +
    body + '</table>' +
    `<details class="raw-lat"><summary>原始累计计时（“测量次数”是样本数，不是时间）</summary><table class="perf-table mono">${latencyTableHtml(raw, '—')}</table></details>`;
}
// rows: [[process label, span name, stats]]; spans already shown in the composition are left out
function spansTableHtml(rows) {
  const cfg = pp();
  const keep = rows.filter(([proc, n]) => !(proc === '仿真' && (cfg.stack_keys.includes(n) || n === 'app_update' || n === 'step'))
    && !/^sse\.(write|queue)\.(health|ack|meta|profile)$/.test(n));
  keep.sort((a, b) => (b[2].mean || 0) * (b[2].count || 0) - (a[2].mean || 0) * (a[2].count || 0));
  return keep.length
    ? '<tr><th>进程</th><th>环节</th><th>n</th><th>p50</th><th>p95</th><th>最大</th></tr>' + keep.map(([proc, n, st]) =>
      `<tr title="${esc(n)}"><td>${proc}</td><td>${esc(spanLabel(n))}</td>${statCells(st)}</tr>`).join('')
    : '<tr><td class="na">—</td></tr>';
}
function legendHtml() {
  const cfg = pp();
  return cfg.stack_keys.map(key => `<span><i style="background:${esc(cfg.stack_colors[key])}"></i>${esc(STACK_LABEL[key] || key)}</span>`).join('');
}

// ---- shared chart: series.t_s = update end times (s) on the axis [x0, x1]
const perfCharts = { live: { bars: [], hover: -1, series: null }, hist: { bars: [], hover: -1, series: null } };
function drawStackChart(name, series, x0, x1, opts) {
  const cfg = pp(), ch = perfCharts[name];
  const canvas = $(opts.canvas), wrap = $(opts.wrap), msg = $(opts.msg);
  const r = wrap.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(r.width * dpr) || canvas.height !== Math.round(r.height * dpr)) {
    canvas.width = Math.round(r.width * dpr); canvas.height = Math.round(r.height * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, r.width, r.height);
  ch.series = series;
  msg.hidden = Boolean(series && series.ms.length);
  if (!msg.hidden) { msg.textContent = opts.emptyText; ch.bars = []; return; }
  const padL = 44, padB = 22, padT = 10, w = r.width - padL - 8, h = r.height - padB - padT;
  const visible = series.ms.filter((_, i) => series.t_s[i] >= x0 && series.t_s[i] - series.ms[i] / 1e3 <= x1);
  const yMax = PerfLogic.niceCeil(Math.max(cfg.step_warn_p95_ms, ...(visible.length ? visible : [1])) * 1.05);
  const bars = PerfLogic.stackBarsRange(series, cfg.stack_keys, { x0, x1, width: w, height: h, yMax });
  ch.bars = bars.map(b => ({ ...b, x: b.x + padL }));
  ch.layout = { padL, w, x0, x1 };
  ctx.font = '11px ' + getComputedStyle(document.body).fontFamily;
  ctx.fillStyle = '#6b7686'; ctx.strokeStyle = '#232a36'; ctx.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const y = padT + h - (h * i) / 4;
    ctx.beginPath(); ctx.moveTo(padL, y + 0.5); ctx.lineTo(padL + w, y + 0.5); ctx.stroke();
    ctx.fillText(`${Math.round((yMax * i) / 4)}`, 6, y + 4);
  }
  for (const t of PerfLogic.ticks(x0, x1, opts.ticks || 8)) {
    const x = padL + ((t - x0) / (x1 - x0)) * w;
    ctx.fillText(opts.tickLabel(t), Math.min(padL + w - 28, Math.max(padL, x - 12)), padT + h + 16);
  }
  ctx.globalAlpha = opts.dim ? 0.45 : 1;
  for (const b of bars) {
    for (const sgm of b.segs) {
      ctx.fillStyle = cfg.stack_colors[sgm.key] || '#64748b';
      ctx.fillRect(padL + b.x, padT + sgm.y, Math.max(1, b.w - (b.w > 3 ? 1 : 0)), sgm.h);
    }
    if (b.i === ch.hover) {
      ctx.strokeStyle = '#e6eaf0'; ctx.strokeRect(padL + b.x + 0.5, padT + h - b.h + 0.5, Math.max(1, b.w - 1), b.h);
    }
  }
  ctx.globalAlpha = 1;
  const yw = padT + h - (cfg.step_warn_p95_ms / yMax) * h;
  ctx.setLineDash([4, 4]); ctx.strokeStyle = '#f59e0b';
  ctx.beginPath(); ctx.moveTo(padL, yw + 0.5); ctx.lineTo(padL + w, yw + 0.5); ctx.stroke();
  ctx.setLineDash([]);
}
function chartTip(name, tipId, e, rerender) {
  const ch = perfCharts[name], r = e.target.getBoundingClientRect();
  const i = PerfLogic.hitBar(ch.bars, e.clientX - r.left), tip = $(tipId), s = ch.series, cfg = pp();
  if (i < 0 || !s) { tip.hidden = true; if (ch.hover !== -1) { ch.hover = -1; rerender(); } return; }
  tip.hidden = false;
  tip.innerHTML = `<b>仿真 t = ${fmt(s.sim_t[i], 3)} s · ${fmt(s.ms[i], 1)} ms</b>` + cfg.stack_keys.filter(k => s.stack[k][i] > 0.05)
    .map(k => `<div><i style="background:${esc(cfg.stack_colors[k])}"></i>${esc(STACK_LABEL[k] || k)}<span>${fmt(s.stack[k][i], 1)}</span></div>`).join('');
  // viewport-positioned (the chart wrapper clips its overflow): flip left / up near the window edges
  const tw = tip.offsetWidth, th = tip.offsetHeight;
  const x = e.clientX + 14 + tw > window.innerWidth - 8 ? e.clientX - 14 - tw : e.clientX + 14;
  const y = e.clientY + 12 + th > window.innerHeight - 8 ? e.clientY - 12 - th : e.clientY + 12;
  tip.style.left = `${Math.max(8, x)}px`;
  tip.style.top = `${Math.max(8, y)}px`;
  if (ch.hover !== i) { ch.hover = i; rerender(); }
}

// ---- page frame: 实时 / 历史记录
function renderPerf() {
  if (S.page !== 'perf' || !S.cfg) return;
  const cfg = pp();
  if (!cfg) {                                              // gateway without viewer.profile_panel (older version)
    $('perf-body').hidden = true; $('perf-history').hidden = true; $('perf-empty').hidden = false;
    $('perf-empty').textContent = '网关未提供性能页配置（viewer.profile_panel）：请用当前版本重启网关。';
    return;
  }
  document.querySelectorAll('#perf-mode button').forEach(b => b.classList.toggle('active', b.dataset.m === S.perfMode));
  const p = S.profile, age = perfAge(), fresh = PerfLogic.freshness(p, age, cfg.stale_after_s);
  const prc = S.sim && S.sim.profiling;
  const state = $('perf-state');
  state.className = `perf-state ${fresh === 'live' ? 'ok' : fresh === 'stale' ? 'warn' : 'off'}`;
  state.textContent = fresh === 'live' ? `● 记录中${p.session ? ` · ${p.session}` : ''}` : fresh === 'stale' ? '● 数据已停止更新' : '○ 未在记录';
  $('perf-age').textContent = S.perfMode !== 'live' || fresh === 'none' ? '' : `数据更新于 ${fmt(age, 1)} s 前 · 统计最近 ${fmt(cfg.window_s, 0)} s`;
  const cmd = $('perf-cmd');
  const session = (p && p.session) || (prc && prc.recording && prc.session);
  cmd.hidden = !session || S.perfMode !== 'live';
  if (session) cmd.textContent = `记录保存在 wip/data/profiles/${session}（「历史记录」里可回看）`;
  $('perf-history').hidden = S.perfMode !== 'history';
  if (S.perfMode === 'history') {
    $('perf-body').hidden = true; $('perf-empty').hidden = true;
    renderHistory();
    return;
  }
  renderLive(fresh, age);
}

function renderLive(fresh, age) {
  const cfg = pp(), p = S.profile;
  const empty = $('perf-empty');
  empty.hidden = fresh !== 'none';
  $('perf-body').hidden = fresh === 'none';
  if (fresh === 'none') {
    empty.innerHTML = isReplay()
      ? '回放模式下只有网关自身的数据：用 <code>python -m gateway --replay … --profile</code> 启动网关。以前保存的记录在「历史记录」里。'
      : '还没有性能数据。在「融合视图」打开「实时仿真」面板，把<b>性能记录</b>设为「开」再启动仿真；' +
        '或用 <code>python -m gateway --live --profile</code> 启动网关。统计只在开启记录时计算，默认关闭。以前保存的记录在「历史记录」里。';
    return;
  }
  const sim = p.sim, gw = p.gateway, steps = sim && sim.steps;
  const lat = (gw && gw.latency) || {};
  const gpu = (sim && sim.counters && sim.counters.gpu0) || (gw && gw.counters && gw.counters.gpu0);
  const fl = lat['scan.publish_to_fusion_result'], pr = lat['frame.presentation.render_to_sse'];
  $('perf-kpis').innerHTML =
    perfKpi('实时因子 RTF', steps && steps.rtf !== null ? fmt(steps.rtf, 3) : '—', '', '窗口内仿真时间增量 / 墙钟') +
    perfKpi('每次更新 p50 / p95', steps ? `${fmt(steps.ms.p50, 0)} / ${fmt(steps.ms.p95, 0)} ms` : '—',
            steps ? PerfLogic.level(steps.ms.p95, cfg.step_warn_p95_ms) : '', `p95 超过 ${cfg.step_warn_p95_ms} ms 高亮`) +
    perfKpi('最慢一次', steps ? `${fmt(steps.ms.max, 0)} ms` : '—') +
    perfKpi('扫描 → 融合结果 p95', fl ? `${fmt(fl.p95, 0)} ms` : '—', fl ? PerfLogic.level(fl.p95, cfg.latency_warn_p95_ms) : '') +
    perfKpi('演示画面 → 浏览器 p95', pr ? `${fmt(pr.p95, 0)} ms` : '—', pr ? PerfLogic.level(pr.p95, cfg.latency_warn_p95_ms) : '') +
    perfKpi('GPU 显存 / 占用', gpu ? `${fmtInt(Math.round(gpu.last.memory_used_mib))} MiB / ${fmt(gpu.last.util_pct, 0)} %` : '—');
  $('perf-chart-title').textContent = `最近 ${fmt(cfg.window_s, 0)} 秒每次仿真更新耗时（ms，按组成堆叠，宽度 = 墙钟时长）`;
  $('perf-chart-sub').textContent = steps ? `${steps.count} 次更新 · 虚线 = ${cfg.step_warn_p95_ms} ms` : '';
  const series = steps ? { ...steps.series, t_s: steps.series.age_s.map(a => -a) } : null;
  drawStackChart('live', series, -cfg.window_s, 0, {
    canvas: 'perf-chart', wrap: 'perf-chart-wrap', msg: 'perf-chart-msg', emptyText: '窗口内没有仿真更新',
    dim: fresh !== 'live', ticks: cfg.window_s, tickLabel: t => (Math.abs(t) < 1e-9 ? '现在' : `−${fmt(-t, 0)} s`),
  });
  $('perf-legend').innerHTML = legendHtml();
  if (steps) {
    $('perf-stack-sub').textContent = `平均每次 ${fmt(steps.ms.mean, 1)} ms`;
    $('perf-stack').innerHTML = stackTableHtml(steps.stack_mean_ms);
    const sl = steps.slowest;
    $('perf-slowest').innerHTML = `<div class="hint">最慢一次：${fmt(sl.ms, 1)} ms，仿真 t = ${fmt(sl.sim_t, 3)} s，${fmt(sl.age_s, 1)} s 前</div>` +
      `<div class="perf-parts">${Object.entries(sl.parts).slice(0, 6).map(([n, v]) => `<span>${esc(n)} <b>${fmt(v, 1)}</b></span>`).join('')}</div>`;
  } else {
    $('perf-stack-sub').textContent = '';
    $('perf-stack').innerHTML = `<tr><td class="na">${sim ? '窗口内没有仿真更新（空闲、暂停或已完成）' : '没有仿真端数据（仿真未开启记录，或回放）'}</td></tr>`;
    $('perf-slowest').innerHTML = '';
  }
  $('perf-latency').innerHTML = segmentsHtml(gw && gw.segments, lat, '网关未在记录，没有延迟数据');
  const rows = [];
  for (const [proc, src] of [['仿真', sim], ['网关', gw]]) for (const [n, st] of Object.entries((src && src.spans) || {})) rows.push([proc, n, st]);
  $('perf-spans').innerHTML = spansTableHtml(rows);
}

// ---- 历史记录 (gateway/profile_history.py over wip/data/profiles; statistics computed by profile_analysis)
async function histFetch(path) {
  const r = await fetch(path);
  const j = await r.json();
  if (!r.ok) throw new Error(j.error || r.statusText);
  return j;
}
async function loadHistoryList() {
  S.hist.error = null; S.hist.loading = true; schedule('perf');
  try { S.hist.list = await histFetch('/api/profiles'); } catch (err) { S.hist.error = String(err.message || err); }
  S.hist.loading = false; schedule('perf');
}
const histKey = (session, pass) => `${session}|${pass || ''}`;
async function openHistory(session, pass) {
  S.hist.sel = { session, pass: pass || null }; S.hist.detail = null; S.hist.compare = null; S.hist.compareKey = '';
  S.hist.error = null; schedule('perf');
  try {
    const d = await histFetch(`/api/profiles/detail?session=${encodeURIComponent(session)}${pass ? `&pass=${encodeURIComponent(pass)}` : ''}`);
    if (!S.hist.sel || histKey(S.hist.sel.session, S.hist.sel.pass) !== histKey(session, pass)) return;   // another one was chosen
    S.hist.detail = d; S.hist.range = [0, Math.max(d.duration_s, 0.001)];
  } catch (err) { S.hist.error = String(err.message || err); }
  schedule('perf');
}
async function loadCompare(key) {
  S.hist.compareKey = key; S.hist.compare = null; schedule('perf');
  if (!key || !S.hist.sel) return;
  const [b, bPass] = key.split('|');
  const a = S.hist.sel;
  try {
    S.hist.compare = await histFetch(`/api/profiles/compare?a=${encodeURIComponent(a.session)}&a_pass=${encodeURIComponent(a.pass || '')}` +
                                     `&b=${encodeURIComponent(b)}&b_pass=${encodeURIComponent(bPass || '')}`);
  } catch (err) { S.hist.error = String(err.message || err); }
  schedule('perf');
}
// Session label: its first recorded event (Unix µs) as local MM-DD HH:MM, whatever the session is named.
function sessionTime(s) {
  if (!s || !(s.start_us > 0)) return (s && s.session) || '—';
  const d = new Date(s.start_us / 1000), p = v => String(v).padStart(2, '0');
  return `${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
}
function renderHistory() {
  const H = S.hist, L = H.list;
  if (!L && !H.loading && !H.error) { loadHistoryList(); return; }
  $('hist-root').textContent = L ? L.root : (H.loading ? '读取中…' : '');
  const list = $('hist-list');
  if (L) {
    list.innerHTML = L.sessions.length ? L.sessions.map(s => {
      const passes = s.passes.length ? s.passes : [];
      const pa = passes.map(p => {
        const on = H.sel && H.sel.session === s.session && H.sel.pass === p.pass_id;
        return `<button class="hist-pass ${on ? 'active' : ''}" data-s="${esc(s.session)}" data-p="${esc(p.pass_id)}">` +
          `${esc(p.pass_id)}<span>${p.duration_s === null ? '未结束' : `${fmt(p.duration_s, 1)} s`}</span></button>`;
      }).join('');
      const whole = H.sel && H.sel.session === s.session && !H.sel.pass;
      const gwOnly = !(s.processes || []).includes('sim');
      return `<div class="hist-session ${gwOnly ? 'gw-only' : ''}"><div class="hist-s-head"><b>${esc(sessionTime(s))}</b>` +
        `<span class="hint">${esc(s.session)} · ${esc((s.processes || []).map(p => PROC_NAME[p] || p).join(' + ') || '—')}` +
        `${gwOnly ? ' · 无仿真数据' : ''}${s.recording ? ' · <span class="rec">记录中</span>' : ''}</span></div>` +
        (s.error ? `<div class="hint">读取失败：${esc(s.error)}</div>` : '') +
        `<div class="hist-passes">${pa}<button class="hist-pass whole ${whole ? 'active' : ''}" data-s="${esc(s.session)}" data-p="">` +
        `整段记录<span>${s.duration_s === null ? '—' : `${fmt(s.duration_s, 0)} s`}</span></button></div></div>`;
    }).join('') : '<div class="hint">还没有保存的记录（wip/data/profiles 为空）。</div>';
  } else if (H.error) list.innerHTML = `<div class="sim-error">${esc(H.error)}</div>`;
  const d = H.detail, has = Boolean(d);
  $('hist-empty').hidden = has;
  $('hist-body').hidden = !has;
  if (!has) {
    $('hist-empty').textContent = H.error ? `读取失败：${H.error}` : H.sel ? '读取中…' : '在左侧选一遍过车（或整段记录）查看。';
    return;
  }
  const cfg = pp(), sm = d.summary, sim = sm.sim;
  $('hist-title').textContent = `${d.pass_id || '整段记录'} · ${d.session}`;
  $('hist-sub').textContent = `${fmt(d.duration_s, 1)} s 墙钟 · ${sm.events} 个事件`;
  const tr = $('hist-trace');
  tr.href = `/api/profiles/trace?session=${encodeURIComponent(d.session)}${d.pass_id ? `&pass=${encodeURIComponent(d.pass_id)}` : ''}`;
  // compare choices: every other pass of every session
  const sel = $('hist-compare'), own = histKey(d.session, d.pass_id);
  const opts = ['<option value="">— 不对比 —</option>'];
  for (const s of (L && L.sessions) || []) for (const p of s.passes) {
    const k = histKey(s.session, p.pass_id);
    if (k !== own) opts.push(`<option value="${esc(k)}" ${k === H.compareKey ? 'selected' : ''}>${esc(p.pass_id)} · ${esc(sessionTime(s))}</option>`);
  }
  if (sel.innerHTML !== opts.join('')) sel.innerHTML = opts.join('');
  const lat = sm.latency.gateway || {};
  const fl = lat['scan.publish_to_fusion_result'], pr = lat['frame.presentation.render_to_sse'];
  const gpuPeak = Math.max(...Object.values(sm.counters).map(c => (c.gpu0 && c.gpu0.memory_used_mib && c.gpu0.memory_used_mib.max) || 0), 0);
  $('hist-kpis').innerHTML =
    perfKpi('实时因子 RTF', sim ? fmt(sim.rtf_wall, 3) : '—', '', '本遍仿真时间 / 墙钟（含限速与控制）') +
    perfKpi('更新次数', sim ? fmtInt(sim.steps) : '—') +
    perfKpi('每次更新 p50 / p95', sim ? `${fmt(sim.step_ms.p50, 0)} / ${fmt(sim.step_ms.p95, 0)} ms` : '—',
            sim ? PerfLogic.level(sim.step_ms.p95, cfg.step_warn_p95_ms) : '') +
    perfKpi('最慢一次', sim ? `${fmt(sim.step_ms.max, 0)} ms` : '—') +
    perfKpi('扫描 → 融合结果 p95', fl ? `${fmt(fl.p95, 0)} ms` : '—', fl ? PerfLogic.level(fl.p95, cfg.latency_warn_p95_ms) : '') +
    perfKpi('演示画面 → 浏览器 p95', pr ? `${fmt(pr.p95, 0)} ms` : '—', pr ? PerfLogic.level(pr.p95, cfg.latency_warn_p95_ms) : '') +
    perfKpi('GPU 显存峰值', gpuPeak ? `${fmtInt(Math.round(gpuPeak))} MiB` : '—');
  const rg = H.range;
  $('hist-chart-sub').textContent = `显示 ${fmt(rg[0], 1)}–${fmt(rg[1], 1)} s · 滚轮缩放 · 拖动平移 · 双击复位`;
  drawStackChart('hist', d.series, rg[0], rg[1], {
    canvas: 'hist-chart', wrap: 'hist-chart-wrap', msg: 'hist-chart-msg', emptyText: '这段记录里没有仿真更新（只有网关数据）',
    tickLabel: t => `${fmt(t, rg[1] - rg[0] < 3 ? 1 : 0)} s`,
  });
  $('hist-legend').innerHTML = legendHtml();
  $('hist-stack-sub').textContent = sim ? `平均每次 ${fmt(sim.step_ms.mean, 1)} ms` : '';
  $('hist-stack').innerHTML = d.series.ms.length ? stackTableHtml(d.series.stack_mean_ms) : '<tr><td class="na">没有仿真更新</td></tr>';
  $('hist-slowest').innerHTML = sim ? '<tr><th>仿真 t (s)</th><th>ms</th><th>最大的几项</th></tr>' + sim.slowest.map((r, i) =>
    `<tr data-ts="${r.ts}" data-i="${i}"><td>${fmt(r.sim_t, 3)}</td><td>${fmt(r.dur_ms, 1)}</td><td class="parts">` +
    `${Object.entries(r.children).slice(0, 3).map(([n, v]) => `${esc(n)} ${fmt(v, 0)}`).join(' · ')}</td></tr>`).join('')
    : '<tr><td class="na">—</td></tr>';
  const merged = {};
  for (const src of Object.values(sm.latency)) Object.assign(merged, src);
  $('hist-latency').innerHTML = segmentsHtml(d.segments, merged, '这段记录里没有延迟数据（网关未记录）');
  const rows = [];
  for (const [proc, src] of Object.entries(sm.spans)) for (const [n, st] of Object.entries(src)) rows.push([PROC_NAME[proc] || proc, n, st]);
  $('hist-spans').innerHTML = spansTableHtml(rows);
  renderCompare();
}
function renderCompare() {
  const c = S.hist.compare, box = $('hist-compare-box');
  box.hidden = !S.hist.compareKey;
  if (box.hidden) return;
  if (!c) { $('hist-compare-table').innerHTML = '<tr><td class="na">读取中…</td></tr>'; return; }
  $('hist-compare-sub').textContent = `A = ${c.a.pass_id || '整段'}（${c.a.session}）· B = ${c.b.pass_id || '整段'}（${c.b.session}）· Δ = B − A · 只比同条件的过车`;
  // worse = red, better = green: larger is worse for times and memory, better for RTF
  const delta = (a, b, higherIsBetter = false) => {
    if (a === null || a === undefined || b === null || b === undefined) return '<td>—</td>';
    const d = b - a, rel = a ? ` (${d >= 0 ? '+' : ''}${((d / a) * 100).toFixed(0)} %)` : '';
    const worse = higherIsBetter ? d < 0 : d > 0, better = higherIsBetter ? d > 0 : d < 0;
    return `<td class="${worse ? 'up' : better ? 'down' : ''}">${d >= 0 ? '+' : ''}${fmt(d, 2)}${rel}</td>`;
  };
  const simLabel = { rtf_wall: 'RTF（含限速与控制）', rtf_steps: 'RTF（仅循环工作）', step_ms_p50: '每次更新 p50 ms', step_ms_p95: '每次更新 p95 ms' };
  let html = '<tr><th>指标</th><th>A</th><th>B</th><th>Δ</th></tr>';
  for (const [k, [a, b]] of Object.entries(c.sim)) html += `<tr><td>${simLabel[k] || k}</td><td>${fmt(a, 3)}</td><td>${fmt(b, 3)}</td>${delta(a, b, k.startsWith('rtf'))}</tr>`;
  for (const [n, v] of Object.entries(c.gpu_memory_peak_mib)) html += `<tr><td>${esc(n)} 显存峰值 MiB</td><td>${fmt(v.a, 0)}</td><td>${fmt(v.b, 0)}</td>${delta(v.a, v.b)}</tr>`;
  html += '<tr><th>环节（p95 ms）</th><th>A</th><th>B</th><th>Δ</th></tr>';
  const all = c.rows.filter(r => r.a_count && r.b_count && !/^sse\.(write|queue)\.(health|ack|meta|profile)$/.test(r.name))
    .sort((x, y) => Math.abs((y.b_p95 || 0) - (y.a_p95 || 0)) - Math.abs((x.b_p95 || 0) - (x.a_p95 || 0)));
  const rows = S.hist.compareAll ? all : all.slice(0, 20);            // largest differences first
  for (const r of rows) {
    const label = r.kind === 'latency' ? latencyLabel(r.name) : `${PROC_NAME[r.process] || r.process} · ${spanLabel(r.name)}`;
    html += `<tr title="${esc(r.name)}"><td>${esc(label)}</td><td>${fmt(r.a_p95, 1)}</td><td>${fmt(r.b_p95, 1)}</td>${delta(r.a_p95, r.b_p95)}</tr>`;
  }
  $('hist-compare-table').innerHTML = html;
  const more = $('hist-compare-more');
  more.hidden = all.length <= 20;
  more.textContent = S.hist.compareAll ? '只显示差异最大的 20 项' : `另有 ${all.length - 20} 项差异较小，点击显示全部`;
}

// ---- events
$('perf-mode').addEventListener('click', e => {
  const b = e.target.closest('[data-m]'); if (!b) return;
  S.perfMode = b.dataset.m;
  if (S.perfMode === 'history') loadHistoryList();
  schedule('perf');
});
$('hist-refresh').addEventListener('click', loadHistoryList);
$('hist-list').addEventListener('click', e => {
  const b = e.target.closest('[data-s]'); if (!b) return;
  openHistory(b.dataset.s, b.dataset.p || null);
});
$('hist-compare').addEventListener('change', e => loadCompare(e.target.value));
$('hist-compare-more').addEventListener('click', () => { S.hist.compareAll = !S.hist.compareAll; renderCompare(); });
$('hist-slowest').addEventListener('click', e => {
  const tr = e.target.closest('[data-ts]'); const d = S.hist.detail; if (!tr || !d) return;
  const t = (+tr.dataset.ts - d.t0_us) / 1e6;                 // update start, s after the pass start
  S.hist.range = PerfLogic.zoomRange([t - 1, t + 1], 0.5, 1, 0, Math.max(d.duration_s, 0.001), 0.2);
  renderPerf();
});
$('perf-chart').addEventListener('mousemove', e => chartTip('live', 'perf-tip', e, renderPerf));
$('perf-chart').addEventListener('mouseleave', () => { $('perf-tip').hidden = true; perfCharts.live.hover = -1; renderPerf(); });
const histChart = $('hist-chart');
let histDrag = null;
histChart.addEventListener('mousemove', e => {
  const d = S.hist.detail, L = perfCharts.hist.layout;
  if (histDrag && d && L) {
    const ds = -((e.clientX - histDrag.x) / L.w) * (histDrag.r[1] - histDrag.r[0]);
    S.hist.range = PerfLogic.panRange(histDrag.r, ds, 0, Math.max(d.duration_s, 0.001));
    $('hist-tip').hidden = true;
    renderPerf();
    return;
  }
  chartTip('hist', 'hist-tip', e, renderPerf);
});
histChart.addEventListener('mousedown', e => { if (S.hist.range) histDrag = { x: e.clientX, r: [...S.hist.range] }; e.preventDefault(); });
window.addEventListener('mouseup', () => { histDrag = null; });
histChart.addEventListener('mouseleave', () => { $('hist-tip').hidden = true; perfCharts.hist.hover = -1; renderPerf(); });
histChart.addEventListener('wheel', e => {
  const d = S.hist.detail, L = perfCharts.hist.layout;
  if (!d || !L) return;
  e.preventDefault();
  const r = histChart.getBoundingClientRect();
  const at = Math.max(0, Math.min(1, (e.clientX - r.left - L.padL) / L.w));
  S.hist.range = PerfLogic.zoomRange(S.hist.range, at, Math.exp(e.deltaY * 0.0015), 0, Math.max(d.duration_s, 0.001), 0.2);
  renderPerf();
}, { passive: false });
histChart.addEventListener('dblclick', () => { const d = S.hist.detail; if (d) { S.hist.range = [0, Math.max(d.duration_s, 0.001)]; renderPerf(); } });
window.addEventListener('resize', () => schedule('perf'));

// ---------------------------------------------------------------- data events
function newAcquisition(ev) {
  Acq.begin(S, ev);
  S.dec = { scans: {}, bg: {}, cloud: null, grids: {} };
  S.images = {}; S.alertOnsets = {}; S.focus = null; S.cursor = null;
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
  if (s.frame && Acq.isCurrent(S, s.frame)) S.frame = s.frame;
  for (const f of Object.values(s.frames || {})) if (f.instrument && Acq.isCurrent(S, f)) S.instrumentFrames[f.stream] = f;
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
    if (f.instrument) { S.instrumentFrames[f.stream] = f; if (f.kind === 'thermal') syncThermal(); }
    else { S.frame = f; if (S.viewMode === 'fusion') { renderPip(); return; } }
    schedule(S.viewMode === 'sim' || (S.layers.rgb_cameras[f.stream] || {}).on ? 'stage' : 'side', 'sensors');
  });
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
  } else if (e.key === '1') location.hash = '#fusion';
  else if (e.key === '2') location.hash = '#sensors';
  else if (e.key === '3') location.hash = '#perf';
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
