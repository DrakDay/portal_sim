// Unified Fusion View + Sensors Viewer over the gateway's /api/events SSE stream (same origin, loopback only).
// Missing or stale data is shown honestly: never interpolated, never filled from neighbours, never faked.
'use strict';
const $ = id => document.getElementById(id);
const fmt = (v, d = 2, unit = '') => (v === null || v === undefined || Number.isNaN(v)) ? '—' : `${(+v).toFixed(d)}${unit}`;

const S = {
  cfg: null, acqKey: null, epoch: null, generation: null, pass_id: null,
  status: null, meta: null, health: null, fusion: null, cloud: null,
  frame: null, instrumentFrames: {}, scans: {}, removedBg: {}, conn: false, pending: false,
  page: 'overview', selected: null,
  baseMode: 'presentation', userChoseBase: false, autoReplayNotice: null,
  layers: FusionLogic.createLayerState(),
  scanPointBudget: null,
  layerPanelCollapsed: false,
  plannedUserExpanded: null,
  inspectorOpen: false,
  inspectedDevice: null,
  pure3dCam: null,
  userOrbitedPure3d: false,
  hitTargets: [],
  decodedScans: {},      // stream -> {key, xyz, range, intensity}
  decodedBg: {},         // stream -> {key, xyz}
  decodedCloud: null,    // {key, xyz, src}
  browser: { frames: [], lastSeq: null, missingSeq: 0, e2e: [] },
};

const pipPc = new PointCloudView($('pip-canvas'), { yaw: -2.42, pitch: 0.48, dist: 1.55, target: [0, 0, 0.14], gridExtent: 1.0, gridStep: 0.25 });
const devpc = new PointCloudView($('dev-pc'));

// ---------------------------------------------------------------- config-driven palette & discovery
function displayConfigCheck() {
  return FusionLogic.validateDisplayConfig(S.cfg);
}

function displayCfg() {
  const res = displayConfigCheck();
  return res.ok ? res.display : null;
}

function lidarStreamIds() {
  const fromInst = (S.cfg && S.cfg.instruments || []).filter(i => i.type === 'lidar').map(i => i.id);
  const fromScans = Object.keys(S.scans || {});
  const fromMeta = Object.entries((S.meta && S.meta.devices) || {}).filter(([, d]) => d.kind === 'lidar').map(([k]) => k);
  return [...new Set([...fromInst, ...fromMeta, ...fromScans])].sort();
}

function hexForLidar(stream) {
  const disp = displayCfg();
  if (!disp) return null;
  const pal = disp.colors.lidar_palette;
  const ids = lidarStreamIds();
  const idx = Math.max(0, ids.indexOf(stream));
  return pal[idx % pal.length];
}

function rgbForLidar(stream) {
  const hex = hexForLidar(stream);
  return hex ? Projection.hexToRgb(hex) : null;
}

function colorForDevice(id) {
  const disp = displayCfg();
  if (!disp) return null;
  const c = disp.colors;
  const inst = (S.cfg && S.cfg.instruments || []).find(i => i.id === id);
  const kind = inst ? inst.type : (S.health && S.health.devices && S.health.devices[id] && S.health.devices[id].kind);
  if (kind === 'lidar') return hexForLidar(id);
  if (kind === 'rgb') return c.rgb;
  if (kind === 'thermal') return c.thermal;
  if (kind === 'acoustic') return c.acoustic;
  return c.presentation;
}

function applyPaletteTokens() {
  const disp = displayCfg();
  if (!disp) return;
  const c = disp.colors;
  const root = document.documentElement.style;
  root.setProperty('--accent-primary', c.lidar_palette[0]);
  root.setProperty('--accent-fusion', c.fusion_bbox);
  root.setProperty('--accent-rgb', c.rgb);
  const setBg = (id, col) => { const el = $(id); if (el) el.style.background = col; };
  const setCol = (id, col) => { const el = $(id); if (el) el.style.color = col; };
  setBg('swatch-lidar_accum', c.fusion_accum);
  setCol('swatch-fusion_bbox', c.fusion_bbox);
  setBg('swatch-alerts', c.alerts);
  setCol('swatch-sensor_fov', c.rgb);
  setBg('swatch-removed_bg', c.removed_bg);
  setCol('swatch-coverage', c.coverage);
  setBg('leg-obs-dot', c.lidar_palette[0]);
  setCol('leg-blind-dot', c.coverage);
  setCol('leg-grid-dot', c.ref_grid);
  setBg('swatch-thermal', c.thermal);
  setBg('swatch-acoustic', c.acoustic);
  const pair = $('swatch-lidar-pair');
  if (pair) {
    pair.innerHTML = lidarStreamIds().map(id =>
      `<span class="swatch circle" style="background:${hexForLidar(id)};" title="${id}"></span>`
    ).join('');
  }
}

// ---------------------------------------------------------------- base mode & presentation camera
function hasPresentationStream() {
  return Boolean(S.meta && S.meta.streams && S.meta.streams.presentation);
}

function rgbInstruments() { return ((S.cfg && S.cfg.instruments) || []).filter(i => i.type === 'rgb'); }
function isRgbBase() { return rgbInstruments().some(i => i.id === S.baseMode); }
function syncBaseModeResolution() {
  for (const inst of rgbInstruments()) {
    let button = document.querySelector(`#base-switch [data-base="${inst.id}"]`);
    if (!button) {
      button = document.createElement('button');
      button.className = 'seg-btn'; button.dataset.base = inst.id;
      button.textContent = inst.id + ' ';
      const tag = document.createElement('span'); tag.className = 'mini-tag'; button.appendChild(tag);
      $('base-switch').insertBefore(button, document.querySelector('[data-base="pure3d"]'));
    }
    const health = S.health && S.health.devices && S.health.devices[inst.id];
    const frame = (S.instrumentFrames || {})[inst.id];
    button.querySelector('span').textContent = frame && Acq.isCurrent(S, frame)
      ? (health && health.state === 'ok' ? 'Calibrated' : (health ? health.state : 'Retained')) : 'Missing';
  }
  const metaKnown = S.meta !== null;
  const hasPres = hasPresentationStream();
  const res = FusionLogic.resolveBaseMode({
    currentBase: S.baseMode,
    rgbIds: rgbInstruments().map(i => i.id),
    userChoseBase: S.userChoseBase,
    source: S.cfg ? S.cfg.source : 'live',
    metaKnown,
    hasPresentationStream: hasPres,
  });
  S.baseMode = res.base;
  S.autoReplayNotice = res.notice;
  document.querySelectorAll('#base-switch .seg-btn').forEach(b => {
    b.classList.toggle('active', b.dataset.base === S.baseMode);
  });
  const presTag = $('base-pres-tag');
  if (S.cfg && S.cfg.source === 'replay' && metaKnown && !hasPres) {
    presTag.textContent = '未录制'; presTag.className = 'mini-tag miss';
  } else {
    presTag.textContent = '非仪器'; presTag.className = 'mini-tag';
  }

}

function activePresentationCamera() {
  if (S.frame && Acq.isCurrent(S, S.frame) && S.frame.camera) return S.frame.camera;
  if (S.status && S.status.camera) return S.status.camera;
  const pres = S.meta && S.meta.streams && S.meta.streams.presentation;
  const presetName = (S.status && S.status.preset) || (S.cfg && S.cfg.default_preset);
  if (pres && pres.preset_cameras && presetName && pres.preset_cameras[presetName]) return pres.preset_cameras[presetName];
  if (pres && pres.camera) return pres.camera;
  const cfgCams = S.cfg && S.cfg.presentation && S.cfg.presentation.preset_cameras;
  return (cfgCams && presetName && cfgCams[presetName]) || null;
}

function syncPure3dOrbitFromPreset() {
  if (S.userOrbitedPure3d) return;
  const cam = activePresentationCamera();
  if (cam && cam.pose && cam.pose.eye && cam.pose.target) {
    const orb = Projection.orbitFromPose(cam.pose.eye, cam.pose.target);
    if (orb) { S.pure3dCam = orb; return; }
  }
  const presets = S.cfg && S.cfg.presets;
  const presetName = (S.status && S.status.preset) || (S.cfg && S.cfg.default_preset);
  const p = presets && presetName && presets[presetName];
  if (p && p.eye && p.target) {
    const orb = Projection.orbitFromPose(p.eye, p.target);
    if (orb) S.pure3dCam = orb;
  }
}

// ---------------------------------------------------------------- pages
function showPage() {
  const hash = (location.hash || '#overview').slice(1);
  S.page = (hash === 'sensors') ? 'sensors' : 'overview';
  $('page-overview').hidden = S.page !== 'overview';
  $('page-sensors').hidden = S.page !== 'sensors';
  document.querySelectorAll('nav a[data-page]').forEach(a => a.classList.toggle('active', a.dataset.page === S.page));
  syncImages();
  if (S.page === 'sensors') renderSensors();
  else { renderStage(); renderPiP(); }
}
window.addEventListener('hashchange', showPage);

// ---------------------------------------------------------------- controls
async function send(cmd, args = {}) {
  if (S.pending) return;
  S.pending = true; renderControls();
  const btn = document.querySelector(`[data-cmd="${cmd}"]`); if (btn) btn.classList.add('busy');
  $('ack').className = 'ack-pill mono'; $('ack').textContent = `${cmd} … 等待仿真确认`;
  const t0 = performance.now();
  try {
    const r = await fetch('/api/control', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ cmd, args }) });
    const a = await r.json();
    const ms = (performance.now() - t0).toFixed(0);
    $('ack').className = 'ack-pill mono ' + (a.ok ? 'ok' : 'err');
    $('ack').textContent = a.ok ? `✓ ${cmd} 已确认 → ${a.state} (${ms} ms)` : `✗ ${cmd}: ${a.error}`;
  } catch (e) {
    $('ack').className = 'ack-pill mono err'; $('ack').textContent = `✗ ${cmd}: ${e}`;
  } finally {
    S.pending = false; if (btn) btn.classList.remove('busy'); renderControls();
  }
}

document.querySelectorAll('[data-cmd]').forEach(b => b.addEventListener('click', () => send(b.dataset.cmd)));
$('speed').addEventListener('change', e => send('speed', { rate: e.target.value === 'max' ? null : +e.target.value }));
$('dev-select').addEventListener('change', e => { S.selected = e.target.value; renderSensors(); });

$('base-switch').addEventListener('click', e => {
  const b = e.target.closest('[data-base]');
  if (!b) return;
  S.baseMode = b.dataset.base; S.userChoseBase = true;
  renderControls(); renderFusionChrome(); renderStage(); renderPiP();
});

function renderControls() {
  syncBaseModeResolution();
  const st = S.status ? S.status.state : null;
  const live = S.cfg && S.cfg.source === 'live';
  const allowed = { start: ['idle', 'completed'], pause: ['running'], resume: ['paused'], reset: ['idle', 'running', 'paused', 'completed'] };
  document.querySelectorAll('[data-cmd]').forEach(b => {
    const cmd = b.dataset.cmd;
    b.disabled = S.pending || !S.conn || !allowed[cmd].includes(st);
    b.classList.toggle('primary', (cmd === 'start' && st === 'idle') || (cmd === 'resume' && st === 'paused'));
  });
  $('speed').disabled = S.pending || !S.conn;
  const presetsEnabled = !S.pending && S.conn && live && st !== 'stopped' && S.baseMode === 'presentation';
  document.querySelectorAll('#views button').forEach(b => {
    b.disabled = !presetsEnabled;
    b.classList.toggle('active', S.status && S.status.preset === b.dataset.preset);
    b.title = !live ? '回放：已录制视角不可实时切换'
      : (S.baseMode !== 'presentation' ? '仅在演示渲染底图下可切换预设视角' : `切换演示相机至 ${b.textContent}（不影响仪器外参）`);
  });
  const rate = S.status ? S.status.requested_rate : undefined;
  if (rate !== undefined && document.activeElement !== $('speed')) $('speed').value = rate === null ? 'max' : String(rate);
}

// ---------------------------------------------------------------- header & timeline
function renderHeader() {
  const src = S.cfg ? S.cfg.source : null;
  const st = (S.status && S.status.state) || 'idle';
  const b = $('source-badge');
  b.className = 'mode-badge ' + (src || '') + (src === 'live' && st === 'running' ? ' pulsing' : '');
  $('source-badge-text').textContent = src === 'live' ? 'LIVE' : src === 'replay' ? 'REPLAY' : '—';
  b.title = src === 'live' ? 'Isaac Sim 实时仿真（仿真可慢于墙钟，见运行时实测 RTF）' : '回放已录制 pass，不是实时数据';

  const s = S.status || {};
  $('h-pass').textContent = S.pass_id || '—（空闲）';
  $('h-epoch').textContent = S.epoch !== null && S.epoch !== undefined ? `Ep ${S.epoch}` : '—';
  $('h-simt').innerHTML = s.sim_t === null || s.sim_t === undefined
    ? '—' + (s.pass_sim_s ? ` <span class="h-val-sub">/ ${(+s.pass_sim_s).toFixed(2)} s</span>` : '')
    : `${s.sim_t.toFixed(3)} s` + (s.pass_sim_s ? ` <span class="h-val-sub">/ ${(+s.pass_sim_s).toFixed(2)} s</span>` : '');
  $('h-rtf').textContent = s.rtf_measured === null || s.rtf_measured === undefined ? '—（未运行）' : `${s.rtf_measured.toFixed(3)}×`;
  $('h-rtf-tag').textContent = src === 'replay' ? '回放实测' : '运行时实测·慢动作正常';
  $('h-req').textContent = s.requested_rate === undefined ? '' : (s.requested_rate === null ? '上限 max' : `上限 ≤${s.requested_rate}×`);

  const stEl = $('h-state');
  stEl.className = 'state-pill ' + (s.state || 'idle');
  $('h-state-text').textContent = s.state || '—';

  const conn = $('h-conn');
  if (S.conn) {
    conn.className = 'conn-chip ' + (src === 'replay' ? 'replay' : 'ok');
    $('h-conn-text').textContent = src === 'replay' ? '回放就绪' : '仿真已连接';
  } else {
    conn.className = 'conn-chip err';
    $('h-conn-text').textContent = '连接断开';
  }

  // Timeline
  const dur = s.pass_sim_s || null;
  const pct = (s.sim_t !== null && s.sim_t !== undefined && dur) ? Math.max(0, Math.min(100, (s.sim_t / dur) * 100))
    : (s.progress !== null && s.progress !== undefined ? Math.max(0, Math.min(100, s.progress * 100)) : 0);
  $('tl-time').innerHTML = `${s.sim_t === null || s.sim_t === undefined ? '0.000 s' : s.sim_t.toFixed(3) + ' s'} <span>/ ${dur ? (+dur).toFixed(3) + ' s' : '—'}</span>`;
  const prog = $('tl-progress');
  prog.style.width = pct.toFixed(2) + '%';
  prog.className = 'tl-progress' + (src === 'replay' ? ' replay' : '');
  $('tl-playhead').style.left = pct.toFixed(2) + '%';
  $('tl-right-meta').textContent = S.fusion ? `已融合 ${S.fusion.processed} 圈` : `${lidarStreamIds().length} 路 LiDAR`;
  $('tl-mode-note').textContent = src === 'replay'
    ? 'REPLAY 录制回放'
    : (st === 'idle' ? 'LIVE 空闲 · 点击启动开始过车' : 'LIVE 实时写入 runs/');
}

// ---------------------------------------------------------------- presentation image sync
function rgbFrame() {
  const f = (S.instrumentFrames || {})[S.baseMode];
  return f && Acq.isCurrent(S, f) ? f : null;
}
function baseFrame() { return isRgbBase() ? rgbFrame() : S.frame; }
const rgbImages = {};
function onFrame(f) {
  if (f.instrument) {
    S.instrumentFrames[f.stream] = f;
    const image = new Image();
    image.addEventListener('load', () => {
      if (S.instrumentFrames[f.stream] === f) { rgbImages[f.stream] = { image, frame: f }; renderStage(); }
    });
    image.src = 'data:image/jpeg;base64,' + f.jpeg_b64;
    syncImages();
    return;
  }
  S.frame = f;
  const now = Date.now() / 1000;
  const win = (S.cfg && S.cfg.rate_window_s) || 5.0;
  S.browser.frames.push(now);
  while (S.browser.frames.length > 2 && now - S.browser.frames[0] > win) S.browser.frames.shift();
  if (S.browser.lastSeq !== null && f.seq > S.browser.lastSeq + 1) S.browser.missingSeq += f.seq - S.browser.lastSeq - 1;
  S.browser.lastSeq = f.seq;
  if (f.rendered_wall) {
    S.browser.e2e.push(now - f.rendered_wall);
    if (S.browser.e2e.length > 100) S.browser.e2e.shift();
  }
  syncImages();
}

function syncImages() {
  const src = Acq.syncImages(
    S,
    { frame: $('frame'), devFrame: $('dev-frame'), devWrap: $('dev-frame-wrap') },
    S.page === 'sensors' && S.selected === 'presentation'
  );
  const f = (S.instrumentFrames || {})[S.selected];
  if (S.page === 'sensors' && f && Acq.isCurrent(S, f)) {
    $('dev-frame').src = 'data:image/jpeg;base64,' + f.jpeg_b64;
    $('dev-frame-wrap').hidden = false;
  }
  return src;
}
$('frame').addEventListener('load', () => { if (S.page === 'overview') renderStage(); });

// ---------------------------------------------------------------- decoded point cache
function getDecodedScan(stream, s) {
  const key = `${s.t_start}:${s.shown}`;
  const cached = S.decodedScans[stream];
  if (cached && cached.key === key) return cached;
  const dec = {
    key,
    xyz: b64ToF32(s.xyz_b64),
    range: s.range_b64 ? b64ToF32(s.range_b64) : null,
    intensity: s.intensity_b64 ? b64ToF32(s.intensity_b64) : null,
  };
  S.decodedScans[stream] = dec;
  return dec;
}

function getDecodedBg(stream, b) {
  const key = `${b.t_end}:${b.shown}`;
  const cached = S.decodedBg[stream];
  if (cached && cached.key === key) return cached;
  const dec = { key, xyz: b64ToF32(b.xyz_b64) };
  S.decodedBg[stream] = dec;
  return dec;
}

function getDecodedCloud(c) {
  if (!c || !c.xyz_b64) return null;
  const key = `${c.t_end}:${c.shown}`;
  if (S.decodedCloud && S.decodedCloud.key === key) return S.decodedCloud;
  S.decodedCloud = { key, xyz: b64ToF32(c.xyz_b64), src: b64ToF32(c.source_b64) };
  return S.decodedCloud;
}

// ---------------------------------------------------------------- Fusion View Chrome (HUDs, Layers, KPI)
function renderLayerPanel() {
  $('layer-panel').classList.toggle('collapsed', S.layerPanelCollapsed);
  const L = S.layers;
  const dispCheck = displayConfigCheck();
  const disp = dispCheck.ok ? dispCheck.display : null;
  const dispMissing = S.cfg !== null && !dispCheck.ok;
  const ACTIVE_LAYERS = ['lidar_scan', 'lidar_accum', 'fusion_bbox', 'alerts', 'sensor_fov', 'removed_bg', 'coverage'];
  let onCount = 0;
  for (const k of ACTIVE_LAYERS) {
    const active = !dispMissing && L[k].on;
    if (active) onCount++;
    const chk = $('chk-' + k);
    if (chk) { chk.checked = active; chk.disabled = dispMissing; }
    const card = document.querySelector(`[data-layer-card="${k}"]`); if (card) card.classList.toggle('active', active);
    const sl = document.querySelector(`[data-opacity="${k}"]`);
    if (sl) { sl.value = Math.round(L[k].opacity * 100); sl.disabled = dispMissing; }
    const val = document.querySelector(`[data-opacity-val="${k}"]`); if (val) val.textContent = Math.round(L[k].opacity * 100) + '%';
  }
  $('active-layer-count').textContent = dispMissing ? '配置缺失' : `${onCount}/${ACTIVE_LAYERS.length}`;

  // Point budget control (config-driven bounds; live sampling ratio from received scans)
  const budEl = $('scan-budget'), budVal = $('scan-budget-val'), sampEl = $('scan-sampling-info');
  if (budEl) {
    if (disp && disp.scan_point_budget) {
      const b = disp.scan_point_budget;
      budEl.min = String(b.min); budEl.max = String(b.max); budEl.step = String(b.step);
      const cur = S.scanPointBudget ?? b.default;
      budEl.value = String(cur);
      budEl.disabled = false;
      budVal.textContent = cur >= 1000 ? `${(cur / 1000).toFixed(cur % 1000 === 0 ? 0 : 1)}k` : String(cur);
    } else {
      budEl.disabled = true;
      budVal.textContent = '—';
    }
    const scanEntries = Object.values(S.scans || {}).filter(s => s && s.points > 0);
    if (scanEntries.length > 0) {
      const s0 = scanEntries[0];
      const shownTot = scanEntries.reduce((a, s) => a + (s.shown || 0), 0);
      const rawTot = scanEntries.reduce((a, s) => a + (s.points || 0), 0);
      sampEl.textContent = `实抽 1:${s0.stride} · ${s0.shown.toLocaleString()}/${s0.points.toLocaleString()}/圈 (合 ${shownTot.toLocaleString()}/${rawTot.toLocaleString()})`;
    } else {
      sampEl.textContent = '待接收扫描 · 按线无偏抽稀（仅显示）';
    }
  }

  // Dynamic LiDAR stream toggles (no hardcoded sensor IDs)
  const ids = lidarStreamIds();
  const sideRow = $('lidar-side-row');
  const cm = L.lidar_scan.colorMode;
  document.querySelectorAll('#lidar-color-mode button').forEach(b => {
    b.classList.toggle('active', b.dataset.cmode === cm);
    b.disabled = dispMissing;
  });
  sideRow.hidden = cm !== 'device' || !disp;
  const curSig = disp ? ids.join(',') : '';
  if (disp && sideRow.dataset.sig !== curSig) {
    sideRow.dataset.sig = curSig;
    sideRow.innerHTML = ids.map(id =>
      `<label><input type="checkbox" data-lidar-stream="${id}" ${L.lidar_scan.hiddenStreams[id] ? '' : 'checked'}>` +
      `<span class="swatch circle" style="background:${hexForLidar(id)};"></span>${id}</label>`
    ).join('');
    sideRow.querySelectorAll('[data-lidar-stream]').forEach(cb => {
      cb.addEventListener('change', e => {
        L.lidar_scan.hiddenStreams[e.target.dataset.lidarStream] = !e.target.checked;
        renderStage();
      });
    });
  }

  // Range / Intensity colour ramp bar strictly from viewer.display config
  const ramp = $('lidar-ramp');
  ramp.hidden = cm === 'device' || !disp;
  if (disp && cm === 'range') {
    const rng = disp.range_color_m;
    $('lidar-ramp-bar').className = 'ramp-bar';
    $('ramp-min').textContent = `${rng[0].toFixed(1)} m`;
    $('ramp-mid').textContent = '测距 Range';
    $('ramp-max').textContent = `${rng[1].toFixed(1)} m`;
  } else if (disp && cm === 'intensity') {
    const irng = disp.intensity_color_range;
    $('lidar-ramp-bar').className = 'ramp-bar intensity';
    $('ramp-min').textContent = irng[0].toFixed(2);
    $('ramp-mid').textContent = '强度 Intensity';
    $('ramp-max').textContent = irng[1].toFixed(2);
  }

  // Status chips per layer
  const st = (S.status && S.status.state) || 'idle';
  const hasScans = Object.keys(S.scans).length > 0;
  const chipScan = $('chip-lidar_scan');
  chipScan.className = 'status-chip ' + (hasScans ? 'ok' : 'empty');
  chipScan.textContent = hasScans ? 'OK' : (st === 'idle' ? '空闲' : '无数据');

  const vox = (S.fusion && S.fusion.accumulated) || (S.cloud && S.cloud.points) || 0;
  const chipAccum = $('chip-lidar_accum');
  chipAccum.className = 'status-chip ' + (vox > 0 ? 'ok' : 'empty');
  chipAccum.textContent = vox >= 1000 ? `${(vox / 1000).toFixed(1)}k` : String(vox);

  const hasBbox = Boolean(S.fusion && S.fusion.bbox_portal);
  const chipBbox = $('chip-fusion_bbox');
  chipBbox.className = 'status-chip ' + (hasBbox ? 'ok' : 'empty');
  chipBbox.textContent = hasBbox ? 'TRACK' : '无追踪';

  const alerts = (S.fusion && S.fusion.alerts) || [];
  $('chip-alerts').className = 'status-chip ' + (alerts.length ? 'err' : 'empty');
  $('chip-alerts').textContent = `${alerts.length} 条`;
  $('sub-alerts').textContent = alerts.length ? `${alerts.length} 条异常告警` : '0 条告警 · defects: [] (M4 接入)';

  $('chip-sensor_fov').textContent = `${(S.cfg && S.cfg.instruments || []).length} 台`;

  const hasBg = Boolean(S.cfg && S.cfg.fusion && S.cfg.fusion.background_pass);
  $('sub-removed_bg').textContent = hasBg ? `基准 ${S.cfg.fusion.background_pass}` : '未配置空轨 pass';
  $('chip-removed_bg').className = 'status-chip ' + (L.removed_bg.on && hasBg ? 'ok' : 'empty');
  $('chip-removed_bg').textContent = !hasBg ? '无基准' : (L.removed_bg.on ? 'ON' : 'OFF');

  const pg = S.cfg && S.cfg.portal;
  $('chip-coverage').className = 'status-chip ' + (L.coverage.on ? 'ok' : 'empty');
  $('chip-coverage').textContent = L.coverage.on ? 'ON' : 'OFF';
  if (pg && pg.ground_z !== undefined) {
    $('leg-blind-txt').innerHTML = `<strong>垂直盲区</strong> FOV 盲锥 · 地面 z=${(+pg.ground_z).toFixed(3)} m`;
    $('leg-grid-txt').innerHTML = `<strong>参考网格</strong> 轨面高度 z=${(+pg.rail_top_z || 0).toFixed(2)} m（非观测地面）`;
  }

  // Decision #3: Planned M3/M4 group collapsed by default until data exists
  const plannedEl = $('planned-group');
  const collapsed = FusionLogic.isPlannedGroupCollapsed(S.health && S.health.devices, S.plannedUserExpanded);
  plannedEl.open = !collapsed;
}

function renderFusionChrome() {
  syncBaseModeResolution();
  renderLayerPanel();

  // Decision #2: PiP auto-hides in Pure 3D base
  $('hud-pip').hidden = !FusionLogic.shouldShowPiP(S.baseMode);

  const dispCheck = displayConfigCheck();
  const disp = dispCheck.ok ? dispCheck.display : null;
  const now = Date.now() / 1000;
  const st = (S.status && S.status.state) || null;
  const currentFrame = baseFrame();
  const hasCurFrame = Boolean(currentFrame && Acq.isCurrent(S, currentFrame));
  const align = FusionLogic.computeTimeAlignment({
    simState: st,
    source: S.cfg ? S.cfg.source : 'live',
    baseMode: S.baseMode,
    frame: hasCurFrame ? currentFrame : null,
    scans: S.scans,
    nowWall: now,
    staleAfterS: (S.cfg && S.cfg.stale_after_s) || 2.0,
    alignWarnS: disp ? disp.alignment_warn_s : undefined,
  });

  // Base provenance banner + empty/not-captured card
  const hb = $('hud-base'), hbt = $('hud-base-tag'), hbTitle = $('hud-base-title'), hbSub = $('hud-base-sub');
  const card = $('stage-empty-card');
  const alertEl = $('hud-stage-alert');
  card.hidden = true;
  alertEl.hidden = true;

  if (S.baseMode === 'presentation') {
    if (!hasCurFrame) {
      hb.className = 'hud hud-base-banner missing';
      hbt.className = 'base-tag missing'; hbt.textContent = S.cfg && S.cfg.source === 'replay' ? '未录制演示画面' : '无画面 · 非仪器';
      hbTitle.textContent = S.cfg && S.cfg.source === 'replay'
        ? `REPLAY ${S.pass_id || S.cfg.replay_pass || ''} · 无演示帧 (Not Recorded)`
        : 'Isaac Sim Presentation · 尚未收到画面';
      hbSub.textContent = '演示相机不计入配置的仪器 · 缺失画面绝不填充静态图';
      card.hidden = false;
      card.className = 'missing-frame-card';
      $('empty-card-title').textContent = S.cfg && S.cfg.source === 'replay'
        ? '本录制不含演示画面 · NOT RECORDED'
        : '无演示画面 · No Presentation Frame';
      $('empty-card-body').textContent = S.cfg && S.cfg.source === 'replay'
        ? '当前回放录制仅含双 LiDAR 扫描，不含演示视频帧。界面不借用静态图冒充录制帧；请切换至“纯 3D”查看同步点云与融合结果。'
        : '尚未收到 Isaac Sim 演示相机渲染帧（非仪器数据）。可切换至“纯 3D”查看已接收的 LiDAR 与融合结果。';
      $('empty-card-actions').innerHTML = `<button class="btn primary" id="btn-empty-pure3d">切换至纯 3D 视图</button>`;
      $('btn-empty-pure3d').addEventListener('click', () => { S.baseMode = 'pure3d'; S.userChoseBase = true; renderControls(); renderFusionChrome(); renderStage(); renderPiP(); });
    } else {
      const f = S.frame;
      const presetInfo = S.cfg && S.cfg.presets && S.cfg.presets[f.preset];
      hb.className = 'hud hud-base-banner demo';
      hbt.className = 'base-tag demo'; hbt.textContent = '演示渲染 · 非仪器';
      hbTitle.textContent = `Isaac Sim Presentation · ${presetInfo ? presetInfo.label : f.preset} (${f.width}×${f.height})`;
      hbSub.textContent = '独立演示相机（Demo Render，非仪器数据）· 叠加层按当前演示相机外参投影';
    }
  } else if (isRgbBase()) {
    hb.className = 'hud hud-base-banner rgb';
    hbt.className = 'base-tag rgb'; hbt.textContent = 'RGB - Instrument data';
    hbTitle.textContent = currentFrame ? `${currentFrame.stream} - ${currentFrame.width}x${currentFrame.height}` : 'RGB instrument - Missing';
    hbSub.textContent = 'Instrument image - overlays use recorded intrinsics and sensor_to_portal calibration';
    if (!hasCurFrame) {
      card.hidden = false; card.className = 'missing-frame-card notcap';
      $('empty-card-title').textContent = 'RGB instrument frame missing';
      $('empty-card-body').textContent = 'No RGB frame in this acquisition. M1 recordings have no RGB; missing frames are never substituted.';
      $('empty-card-actions').innerHTML = '';
    }
  } else {
    hb.className = 'hud hud-base-banner pure3d';
    hbt.className = 'base-tag pure3d'; hbt.textContent = '纯 3D · 门架坐标系';
    hbTitle.textContent = 'Pure 3D Viewport · world = portal (+X 行进, +Y 左, +Z 上)';
    hbSub.textContent = '拖拽旋转 · Shift+拖拽平移 · 滚轮缩放（画中画已在纯 3D 下自动隐藏）';
    if (S.autoReplayNotice) {
      alertEl.hidden = false;
      alertEl.className = 'hud hud-stage-alert info';
      $('hud-stage-alert-text').textContent = S.autoReplayNotice;
    }
  }

  if (S.cfg !== null && !dispCheck.ok) {
    alertEl.hidden = false;
    alertEl.className = 'hud hud-stage-alert';
    $('hud-stage-alert-text').textContent = dispCheck.error;
  }

  // Time-Alignment HUD
  const badge = $('ta-badge');
  badge.className = 'ta-badge ' + align.status;
  const badgeLabels = {
    ok: align.offsetMs !== null ? `对齐 Δt ${align.offsetMs >= 0 ? '+' : ''}${align.offsetMs} ms` : '同步正常',
    warn: `偏移偏大 Δt ${align.offsetMs >= 0 ? '+' : ''}${align.offsetMs} ms`,
    stale: `数据过期 STALE · ${fmt(align.maxAgeS, 1, ' s')}`,
    paused_stale: `已暂停 · 龄 ${fmt(align.maxAgeS, 1, ' s')}`,
    missing: align.reason === 'rgb_not_captured' ? '底图未采集' : (align.frameMissing ? '底图缺失' : '扫描缺失'),
    idle: '空闲 · 等待启动',
  };
  badge.textContent = badgeLabels[align.status] || align.status;

  const rows = [];
  if (S.baseMode === 'presentation') {
    const fStr = hasCurFrame
      ? `#${S.frame.seq} · ${S.frame.sim_t === null || S.frame.sim_t === undefined ? '静帧' : S.frame.sim_t.toFixed(3) + ' s'}`
      : (S.cfg && S.cfg.source === 'replay' ? '未录制 · missing' : '无画面 · missing');
    rows.push(['底图帧 Frame', fStr, hasCurFrame ? '' : 'err']);
  } else if (isRgbBase()) {
    rows.push(['RGB frame', hasCurFrame ? `#${currentFrame.seq} - ${currentFrame.sim_t.toFixed(3)} s` : 'missing', hasCurFrame ? '' : 'err']);
  } else {
    rows.push(['底图模式', '纯 3D (无光学帧)', '']);
  }
  for (const id of lidarStreamIds()) {
    const sc = S.scans[id];
    rows.push([id, sc ? `${sc.t_start.toFixed(3)}–${sc.t_end.toFixed(3)} s` : '无数据 · no data', sc ? (align.status === 'stale' ? 'warn' : '') : '']);
  }
  const deltaText = align.offsetMs !== null
    ? `${align.offsetMs >= 0 ? '+' : ''}${align.offsetMs} ms · 龄 ${fmt(align.maxAgeS, 2, ' s')}`
    : (align.maxAgeS !== null ? `龄 ${fmt(align.maxAgeS, 2, ' s')}` : '—');
  rows.push(['偏移 Δt / 龄', deltaText, (align.status === 'stale' || align.status === 'warn') ? 'warn' : '']);
  $('ta-rows').innerHTML = rows.map(([k, v, cls]) => `<span class="ta-k">${k}</span><span class="ta-v ${cls}">${v}</span>`).join('');

  const note = $('ta-note');
  if (align.status === 'stale') {
    note.className = 'ta-note warn';
    note.textContent = `超过 ${fmt(S.cfg && S.cfg.stale_after_s, 1, ' s')} 未收到新数据，保留最后真实样本，不做插值`;
    if (alertEl.hidden) {
      alertEl.hidden = false;
      alertEl.className = 'hud hud-stage-alert';
      $('hud-stage-alert-text').textContent = `数据过期 STALE（${fmt(align.maxAgeS, 1, ' s')} 未更新）：画面保留最后一次真实样本，不做插值填充`;
    }
  } else if (align.status === 'missing') {
    note.className = 'ta-note err';
    note.textContent = '缺失通道明确标注为缺失/未采集，绝不从邻帧填充';
  } else {
    note.className = 'ta-note';
    note.textContent = '时间戳为 pass 相对仿真秒 (float64) · 缺失/过期绝不插值';
  }

  // Fusion KPI strip
  const f = S.fusion, d = (f && f.bbox_portal) || (S.cloud && S.cloud.dimensions);
  if (f) {
    $('kpi-vest').textContent = fmt(f.v_est, 3, ' m/s');
    $('kpi-vest').className = 'kpi-val accent mono';
    $('kpi-dims').textContent = d ? `${fmt(d.length_m, 3)} × ${fmt(d.width_m, 3)} × ${fmt(d.height_m, 3)} m` : '—';
    $('kpi-pts').textContent = `${f.foreground ?? '—'} / ${f.accumulated ?? '—'}`;
    $('kpi-proc').textContent = `${fmt(f.proc_ms, 1)} / ${fmt(f.budget_ms, 0, ' ms')}`;
    $('kpi-bg').textContent = f.background ? ((S.cfg && S.cfg.fusion && S.cfg.fusion.background_pass) || '已启用') : '无基准';
  } else {
    $('kpi-vest').textContent = '— 尚无融合结果';
    $('kpi-vest').className = 'kpi-val na mono';
    $('kpi-dims').textContent = '—';
    $('kpi-pts').textContent = '—';
    $('kpi-proc').textContent = '—';
    $('kpi-bg').textContent = (S.cfg && S.cfg.fusion && S.cfg.fusion.background_pass) || '无基准';
  }
}

// ---------------------------------------------------------------- Main Stage Canvas Renderer
function roundRect(ctx, x, y, w, h, r) {
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}

function renderStage() {
  if (S.page !== 'overview') return;
  const canvas = $('stage-canvas'), wrap = $('stage-wrap');
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const W = wrap.clientWidth, H = wrap.clientHeight;
  if (!W || !H) return;
  if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) {
    canvas.width = Math.round(W * dpr);
    canvas.height = Math.round(H * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.save();
  ctx.scale(dpr, dpr);
  S.hitTargets = [];

  ctx.fillStyle = '#07090d';
  ctx.fillRect(0, 0, W, H);

  let camera = null;
  let rect = { x: 0, y: 0, w: W, h: H };

  if (S.baseMode === 'presentation') {
    canvas.classList.remove('orbit-cursor');
    const imgEl = $('frame');
    if (Acq.frameSrc(S) && imgEl.complete && imgEl.naturalWidth > 0) {
      rect = Projection.fitAspectRect(W, H, imgEl.naturalWidth, imgEl.naturalHeight);
      ctx.drawImage(imgEl, rect.x, rect.y, rect.w, rect.h);
      camera = activePresentationCamera();
    } else {
      drawHatchedBackground(ctx, W, H, 'rgba(239, 68, 68, 0.10)', '#120a0c');
    }
  } else if (isRgbBase()) {
    canvas.classList.remove('orbit-cursor');
    const f = rgbFrame();
    const cached = rgbImages[S.baseMode];
    const rgbImage = cached && cached.frame === f ? cached.image : null;
    if (f && rgbImage && rgbImage.complete && rgbImage.naturalWidth > 0) {
      rect = Projection.fitAspectRect(W, H, rgbImage.naturalWidth, rgbImage.naturalHeight);
      ctx.drawImage(rgbImage, rect.x, rect.y, rect.w, rect.h);
      camera = f.camera;
    } else {
      drawHatchedBackground(ctx, W, H, 'rgba(143, 160, 181, 0.08)', '#0d1117');
    }
  } else {
    canvas.classList.add('orbit-cursor');
    if (!S.pure3dCam) syncPure3dOrbitFromPreset();
    if (S.pure3dCam) {
      camera = Projection.makeOrbitCamera(S.pure3dCam, W, H);
      rect = { x: 0, y: 0, w: W, h: H };
      drawPure3DGridAndPortal(ctx, camera, rect);
    }
  }

  const disp = displayCfg();
  if (camera && disp) {
    const project = (x, y, z) => Projection.projectToCanvas([x, y, z], camera, rect);
    const L = S.layers;

    // 1. Removed background points (when enabled & available)
    if (L.removed_bg.on) {
      ctx.save();
      ctx.globalAlpha = L.removed_bg.opacity * 0.85;
      ctx.fillStyle = disp.colors.removed_bg;
      for (const [stream, bg] of Object.entries(S.removedBg)) {
        if (!bg || !bg.xyz_b64) continue;
        const pts = getDecodedBg(stream, bg).xyz;
        for (let i = 0; i < pts.length; i += 3) {
          const q = project(pts[i], pts[i + 1], pts[i + 2]);
          if (q) ctx.fillRect(q[0] - 1, q[1] - 1, 2, 2);
        }
      }
      ctx.restore();
    }

    // 2. Sensor FOV frusta (from config/sensors.yaml + scene_calibration.json or replay manifest)
    if (L.sensor_fov.on) {
      drawConfiguredSensorFOVs(ctx, project, L.sensor_fov.opacity, disp);
    }

    // 2b. Coverage & Vertical-FOV Blind Zone annotations (off by default; config/manifest only, never fakes points)
    if (L.coverage.on) {
      drawCoverageAnnotations(ctx, project, L.coverage.opacity, disp);
    }

    // 3. LiDAR Fused Accumulation (cart-frame voxels shifted into portal frame by fusion displacement)
    if (L.lidar_accum.on && S.cloud && S.cloud.xyz_b64) {
      const dx = (S.fusion && S.fusion.displacement !== null && S.fusion.displacement !== undefined)
        ? S.fusion.displacement : (S.cloud.displacement ?? 0);
      const dec = getDecodedCloud(S.cloud);
      if (dec) {
        ctx.save();
        ctx.globalAlpha = L.lidar_accum.opacity * 0.85;
        ctx.fillStyle = disp.colors.fusion_accum;
        const pts = dec.xyz;
        for (let i = 0; i < pts.length; i += 3) {
          const q = project(pts[i] + dx, pts[i + 1], pts[i + 2]);
          if (q) ctx.fillRect(q[0] - 1.1, q[1] - 1.1, 2.2, 2.2);
        }
        ctx.restore();
      }
    }

    // 4. LiDAR Current Scan (colour by device / range / intensity)
    if (L.lidar_scan.on) {
      const cm = L.lidar_scan.colorMode;
      const rng = disp.range_color_m;
      const irng = disp.intensity_color_range;
      ctx.save();
      ctx.globalAlpha = L.lidar_scan.opacity;
      for (const [stream, sc] of Object.entries(S.scans)) {
        if (L.lidar_scan.hiddenStreams[stream] || !sc || !sc.xyz_b64) continue;
        const dec = getDecodedScan(stream, sc);
        const pts = dec.xyz, rArr = dec.range, iArr = dec.intensity;
        const devHex = hexForLidar(stream);
        const n = pts.length / 3;
        if (cm === 'device') ctx.fillStyle = devHex;
        for (let idx = 0; idx < n; idx++) {
          const q = project(pts[3 * idx], pts[3 * idx + 1], pts[3 * idx + 2]);
          if (!q) continue;
          if (cm === 'range') ctx.fillStyle = Projection.colorByRange(rArr ? rArr[idx] : q[2], rng[0], rng[1]);
          else if (cm === 'intensity') ctx.fillStyle = Projection.colorByIntensity(iArr ? iArr[idx] : irng[0], irng[0], irng[1]);
          ctx.fillRect(q[0] - 1.3, q[1] - 1.3, 2.6, 2.6);
        }
      }
      ctx.restore();
    }

    // 5. Fusion Cart 3D Bounding Box (strictly from fusion estimate!)
    if (L.fusion_bbox.on && S.fusion && S.fusion.bbox_portal) {
      drawFusionBBox(ctx, project, S.fusion.bbox_portal, L.fusion_bbox.opacity, disp.colors.fusion_bbox, disp.fusion_bbox_fill_alpha);
    }

    // 6. Clickable Sensor Mount Nodes
    if (L.sensor_fov.on || S.inspectorOpen) {
      drawSensorNodes(ctx, project);
    }
  }

  ctx.restore();
}

function drawHatchedBackground(ctx, W, H, stroke, fill) {
  ctx.save();
  ctx.fillStyle = fill;
  ctx.fillRect(0, 0, W, H);
  ctx.strokeStyle = stroke;
  ctx.lineWidth = 10;
  for (let x = -H; x < W + H; x += 28) {
    ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x + H, H); ctx.stroke();
  }
  ctx.restore();
}

function drawPure3DGridAndPortal(ctx, camera, rect) {
  const project = (x, y, z) => Projection.projectToCanvas([x, y, z], camera, rect);
  const disp = displayCfg();
  const [gr, gg, gb] = disp ? Projection.hexToRgb(disp.colors.ref_grid) : [148, 163, 184];
  const pg = S.cfg && S.cfg.portal;
  const railZ = (pg && pg.rail_top_z !== undefined) ? pg.rail_top_z : 0.0;
  ctx.save();
  ctx.lineWidth = 1;
  for (let i = -3; i <= 3; i++) {
    const v = i * 0.5;
    ctx.strokeStyle = i === 0 ? `rgba(${gr}, ${gg}, ${gb}, 0.32)` : `rgba(${gr}, ${gg}, ${gb}, 0.16)`;
    let a = project(-1.5, v, railZ), b = project(1.5, v, railZ);
    if (a && b) { ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
    a = project(v, -1.5, railZ); b = project(v, 1.5, railZ);
    if (a && b) { ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
  }
  const gridTagPt = project(-1.45, -1.45, railZ);
  if (gridTagPt) {
    const label = S.layers.coverage.on
      ? `参考网格 z=${railZ.toFixed(2)} m · 轨面高度（非观测地面）`
      : `参考网格 z=${railZ.toFixed(2)} m · 轨面基准`;
    ctx.font = '600 10px "JetBrains Mono", Consolas, monospace';
    const tw = ctx.measureText(label).width + 10;
    ctx.fillStyle = 'rgba(11, 14, 19, 0.82)';
    ctx.strokeStyle = `rgba(${gr}, ${gg}, ${gb}, 0.55)`;
    ctx.lineWidth = 1;
    roundRect(ctx, gridTagPt[0] - 4, gridTagPt[1] - 14, tw, 17, 3);
    ctx.fill(); ctx.stroke();
    ctx.fillStyle = disp ? disp.colors.ref_grid : '#94a3b8';
    ctx.fillText(label, gridTagPt[0] + 1, gridTagPt[1] - 2);
  }
  if (pg) {
    // Measured rails from config/portal.yaml
    const hy = pg.rail_gauge / 2;
    const [rx0, rx1] = pg.usable_rail_x || [-1.2, 1.2];
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.55)'; ctx.lineWidth = 2;
    for (const ry of [hy, -hy]) {
      const a = project(rx0, ry, railZ), b = project(rx1, ry, railZ);
      if (a && b) { ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke(); }
    }
    // Measured portal arch (posts descend to configured ground_z)
    const yl = pg.post_inner_y.left, yr = pg.post_inner_y.right, zb = pg.beam_underside_z;
    if (pg.ground_z !== undefined) {
      const p1 = project(0, yl, pg.ground_z), p2 = project(0, yl, zb), p3 = project(0, yr, zb), p4 = project(0, yr, pg.ground_z);
      if (p1 && p2 && p3 && p4) {
        ctx.strokeStyle = 'rgba(203, 213, 225, 0.55)'; ctx.lineWidth = 2.4;
        ctx.beginPath(); ctx.moveTo(p1[0], p1[1]); ctx.lineTo(p2[0], p2[1]); ctx.lineTo(p3[0], p3[1]); ctx.lineTo(p4[0], p4[1]); ctx.stroke();
      }
    }
  }
  // Portal XYZ axes
  const o = project(0, 0, railZ), ax = project(0.35, 0, railZ), ay = project(0, 0.35, railZ), az = project(0, 0, railZ + 0.35);
  if (o && ax && ay && az) {
    ctx.lineWidth = 2;
    ctx.strokeStyle = '#ef4444'; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(ax[0], ax[1]); ctx.stroke();
    ctx.strokeStyle = '#22c55e'; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(ay[0], ay[1]); ctx.stroke();
    ctx.strokeStyle = '#3b82f6'; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(az[0], az[1]); ctx.stroke();
  }
  ctx.restore();
}

function drawCoverageAnnotations(ctx, project, opacity, disp) {
  const pg = S.cfg && S.cfg.portal;
  if (!pg || pg.ground_z === undefined) return;
  const insts = (S.cfg && S.cfg.instruments || []).filter(i => i.type === 'lidar');
  const cov = disp.coverage;
  const colHex = disp.colors.coverage;
  const [cr, cg, cb] = Projection.hexToRgb(colHex);

  ctx.save();
  for (const inst of insts) {
    const devMeta = S.meta && S.meta.devices && S.meta.devices[inst.id];
    const origin = (devMeta && devMeta.origin) || inst.origin;
    const rpy = (devMeta && devMeta.rpy_deg) || inst.rpy_deg;
    const vbounds = (devMeta && devMeta.vfov_bounds_deg) || inst.vfov_bounds_deg;
    if (!origin || !rpy || !vbounds || vbounds.length < 2) continue;

    const geom = Projection.lidarBlindZoneGeometry({
      origin,
      rpyDeg: rpy,
      elMinDeg: vbounds[0],
      elMaxDeg: vbounds[1],
      floorZ: pg.ground_z,
      upperHeightM: cov.upper_cone_height_m,
      segments: cov.circle_segments,
    });
    if (!geom) continue;
    const oPx = project(origin[0], origin[1], origin[2]);

    // Lower blind cone + ground-plane footprint on z = portal.ground_z
    if (geom.lowerRing.length >= 3) {
      const pts2d = geom.lowerRing.map(p => project(p[0], p[1], p[2]));
      if (pts2d.every(Boolean)) {
        ctx.beginPath();
        ctx.moveTo(pts2d[0][0], pts2d[0][1]);
        for (let i = 1; i < pts2d.length; i++) ctx.lineTo(pts2d[i][0], pts2d[i][1]);
        ctx.closePath();
        ctx.fillStyle = `rgba(${cr}, ${cg}, ${cb}, ${(opacity * cov.fill_alpha).toFixed(3)})`;
        ctx.fill();
        ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, ${(opacity * 0.90).toFixed(3)})`;
        ctx.lineWidth = 1.6;
        ctx.setLineDash([5, 4]);
        ctx.stroke();

        // Cone ribs from sensor origin to ground footprint
        if (oPx) {
          ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, ${(opacity * 0.45).toFixed(3)})`;
          ctx.lineWidth = 1.0;
          ctx.setLineDash([3, 3]);
          const ribStep = Math.max(1, Math.floor(pts2d.length / 8));
          for (let i = 0; i < pts2d.length; i += ribStep) {
            ctx.beginPath(); ctx.moveTo(oPx[0], oPx[1]); ctx.lineTo(pts2d[i][0], pts2d[i][1]); ctx.stroke();
          }
        }
        ctx.setLineDash([]);

        // Footprint label at sensor ground projection
        const footCenter = project(origin[0], origin[1], pg.ground_z);
        if (footCenter && geom.lowerRadiusM !== null) {
          const txt = `${inst.id} 盲区 r=${geom.lowerRadiusM.toFixed(2)}m (el ${vbounds[0].toFixed(1)}°..+${vbounds[1].toFixed(1)}°)`;
          ctx.font = '600 10px "JetBrains Mono", Consolas, monospace';
          const tw = ctx.measureText(txt).width + 10;
          const bx = footCenter[0] - tw / 2, by = footCenter[1] - 9;
          ctx.fillStyle = 'rgba(11, 14, 19, 0.86)';
          ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, 0.80)`;
          ctx.lineWidth = 1;
          roundRect(ctx, bx, by, tw, 17, 3); ctx.fill(); ctx.stroke();
          ctx.fillStyle = colHex;
          ctx.fillText(txt, bx + 5, by + 12);
        }
      }
    }

    // Upper blind cone (above sensor)
    if (geom.upperRing.length >= 3) {
      const uPts = geom.upperRing.map(p => project(p[0], p[1], p[2]));
      if (uPts.every(Boolean)) {
        ctx.beginPath();
        ctx.moveTo(uPts[0][0], uPts[0][1]);
        for (let i = 1; i < uPts.length; i++) ctx.lineTo(uPts[i][0], uPts[i][1]);
        ctx.closePath();
        ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, ${(opacity * 0.42).toFixed(3)})`;
        ctx.lineWidth = 1.1;
        ctx.setLineDash([4, 4]);
        ctx.stroke();
        if (oPx) {
          const ribStep = Math.max(1, Math.floor(uPts.length / 8));
          for (let i = 0; i < uPts.length; i += ribStep) {
            ctx.beginPath(); ctx.moveTo(oPx[0], oPx[1]); ctx.lineTo(uPts[i][0], uPts[i][1]); ctx.stroke();
          }
        }
        ctx.setLineDash([]);
      }
    }
  }
  ctx.restore();
}

function drawConfiguredSensorFOVs(ctx, project, opacity, disp) {
  const insts = (S.cfg && S.cfg.instruments) || [];
  const sf = disp.sensor_fov;
  ctx.save();
  for (const inst of insts) {
    const devMeta = S.meta && S.meta.devices && S.meta.devices[inst.id];
    const origin = (devMeta && devMeta.origin) || inst.origin;
    const rpy = (devMeta && devMeta.rpy_deg) || inst.rpy_deg;
    if (!origin || !rpy) continue;
    const h = S.health && S.health.devices && S.health.devices[inst.id];
    const isNotCap = !h || h.state === 'not captured';
    const hfov = inst.fov_deg ? Math.min(inst.fov_deg[0], sf.max_hfov_deg) : sf.default_hfov_deg;
    const vfov = inst.fov_deg ? Math.min(inst.fov_deg[1], sf.max_vfov_deg) : sf.default_vfov_deg;
    const depth = inst.type === 'rgb' ? sf.rgb_depth_m : sf.side_depth_m;
    const corners = Projection.sensorFrustumCorners(origin, rpy, hfov, vfov, depth);
    const o = project(origin[0], origin[1], origin[2]);
    const ps = corners && corners.map(c => project(c[0], c[1], c[2]));
    if (!o || !ps || ps.some(p => !p)) continue;
    const col = colorForDevice(inst.id);
    ctx.strokeStyle = col;
    ctx.lineWidth = 1.1;
    ctx.setLineDash(isNotCap ? [4, 4] : []);
    ctx.globalAlpha = opacity * (isNotCap ? 0.45 : 0.72);
    for (const p of ps) { ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(p[0], p[1]); ctx.stroke(); }
    ctx.beginPath(); ctx.moveTo(ps[0][0], ps[0][1]);
    for (let i = 1; i < ps.length; i++) ctx.lineTo(ps[i][0], ps[i][1]);
    ctx.closePath(); ctx.stroke();
    ctx.globalAlpha = opacity * (isNotCap ? 0.04 : 0.07);
    ctx.fillStyle = col; ctx.fill();
  }
  ctx.restore();
}

function drawSensorNodes(ctx, project) {
  const insts = (S.cfg && S.cfg.instruments) || [];
  const bboxCenter = S.fusion && S.fusion.bbox_portal ? S.fusion.bbox_portal.center : [0, 0, 0.2];
  const centerPx = project(bboxCenter[0], bboxCenter[1], bboxCenter[2]);
  ctx.save();
  for (const inst of insts) {
    const devMeta = S.meta && S.meta.devices && S.meta.devices[inst.id];
    const origin = (devMeta && devMeta.origin) || inst.origin;
    if (!origin) continue;
    const p = project(origin[0], origin[1], origin[2]);
    if (!p) continue;
    const h = S.health && S.health.devices && S.health.devices[inst.id];
    const isNotCap = !h || h.state === 'not captured';
    const isSel = S.inspectorOpen && S.inspectedDevice === inst.id;
    const col = colorForDevice(inst.id);

    S.hitTargets.push({ x: p[0], y: p[1], r: 16, device: inst.id, label: `${inst.id}（${isNotCap ? '未采集 · 查看标定' : '点击检视原始观测'}）` });

    if (isSel) {
      ctx.beginPath(); ctx.arc(p[0], p[1], 13, 0, Math.PI * 2);
      ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.setLineDash([3, 2]); ctx.stroke(); ctx.setLineDash([]);
    }
    ctx.beginPath(); ctx.arc(p[0], p[1], isSel ? 6 : 4.5, 0, Math.PI * 2);
    ctx.fillStyle = isNotCap ? '#10151d' : col; ctx.fill();
    ctx.strokeStyle = col; ctx.lineWidth = 1.8; ctx.stroke();

    if (inst.type === 'lidar' || inst.type === 'rgb' || isSel) {
      const txt = inst.id + (isNotCap ? ' · 未采集' : '');
      ctx.font = '600 10px "JetBrains Mono", Consolas, monospace';
      const tw = ctx.measureText(txt).width + 10;
      const placeLeft = centerPx && (p[0] < centerPx[0] - 20) && inst.type !== 'rgb';
      const lx = placeLeft ? (p[0] - tw - 10) : (p[0] + 10);
      const ly = p[1] - 9;
      ctx.fillStyle = isSel ? 'rgba(15, 32, 52, 0.94)' : 'rgba(11, 14, 19, 0.85)';
      ctx.strokeStyle = isSel ? col : 'rgba(65, 82, 108, 0.75)';
      ctx.lineWidth = 1;
      roundRect(ctx, lx, ly, tw, 17, 3); ctx.fill(); ctx.stroke();
      ctx.fillStyle = isSel ? '#fff' : '#cbd5e1';
      ctx.fillText(txt, lx + 5, ly + 12);
    }
  }
  ctx.restore();
}

function drawFusionBBox(ctx, project, bbox, opacity, color, fillAlpha) {
  const [x0, y0, z0] = bbox.min, [x1, y1, z1] = bbox.max;
  const corners = [
    [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
    [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
  ];
  const p = corners.map(c => project(c[0], c[1], c[2]));
  if (p.some(q => !q)) return;

  const [cr, cg, cb] = Projection.hexToRgb(color);
  ctx.save();
  ctx.globalAlpha = opacity;
  ctx.fillStyle = `rgba(${cr}, ${cg}, ${cb}, ${fillAlpha})`;
  ctx.beginPath();
  ctx.moveTo(p[4][0], p[4][1]); ctx.lineTo(p[5][0], p[5][1]); ctx.lineTo(p[6][0], p[6][1]); ctx.lineTo(p[7][0], p[7][1]);
  ctx.closePath(); ctx.fill();

  ctx.strokeStyle = color; ctx.lineWidth = 2;
  for (const [a, b] of [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]]) {
    ctx.beginPath(); ctx.moveTo(p[a][0], p[a][1]); ctx.lineTo(p[b][0], p[b][1]); ctx.stroke();
  }

  // Velocity vector (+X direction from front face)
  if (bbox.v_est !== null && bbox.v_est !== undefined && Math.abs(bbox.v_est) > 0.01) {
    const dir = bbox.v_est >= 0 ? 1 : -1;
    const cy = 0.5 * (y0 + y1), cz = 0.5 * (z0 + z1);
    const fx = dir > 0 ? x1 : x0;
    const vStart = project(fx, cy, cz), vEnd = project(fx + dir * 0.32, cy, cz);
    if (vStart && vEnd) {
      ctx.strokeStyle = color; ctx.lineWidth = 2.4;
      ctx.beginPath(); ctx.moveTo(vStart[0], vStart[1]); ctx.lineTo(vEnd[0], vEnd[1]); ctx.stroke();
      const ang = Math.atan2(vEnd[1] - vStart[1], vEnd[0] - vStart[0]);
      ctx.fillStyle = color;
      ctx.beginPath(); ctx.moveTo(vEnd[0], vEnd[1]);
      ctx.lineTo(vEnd[0] - 9 * Math.cos(ang - 0.42), vEnd[1] - 9 * Math.sin(ang - 0.42));
      ctx.lineTo(vEnd[0] - 9 * Math.cos(ang + 0.42), vEnd[1] - 9 * Math.sin(ang + 0.42));
      ctx.closePath(); ctx.fill();
    }
  }

  const anchor = project(bbox.center[0], bbox.center[1], z1 + 0.14);
  if (anchor) {
    const line1 = `FUSION CART · v_est ${fmt(bbox.v_est, 3, ' m/s')}`;
    const line2 = `L ${fmt(bbox.length_m, 3)} × W ${fmt(bbox.width_m, 3)} × H ${fmt(bbox.height_m, 3)} m`;
    ctx.font = '700 11px "JetBrains Mono", Consolas, monospace';
    const w1 = ctx.measureText(line1).width;
    ctx.font = '500 10px "JetBrains Mono", Consolas, monospace';
    const w2 = ctx.measureText(line2).width;
    const bw = Math.max(w1, w2) + 18, bh = 36;
    const bx = anchor[0] - bw / 2, by = anchor[1] - bh - 10;
    ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, 0.75)`; ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.moveTo(anchor[0], anchor[1]); ctx.lineTo(anchor[0], by + bh); ctx.stroke();
    ctx.fillStyle = 'rgba(11, 14, 19, 0.90)'; ctx.strokeStyle = `rgba(${cr}, ${cg}, ${cb}, 0.85)`;
    roundRect(ctx, bx, by, bw, bh, 5); ctx.fill(); ctx.stroke();
    ctx.font = '700 11px "JetBrains Mono", Consolas, monospace'; ctx.fillStyle = color; ctx.fillText(line1, bx + 9, by + 15);
    ctx.font = '500 10px "JetBrains Mono", Consolas, monospace'; ctx.fillStyle = '#e2e8f0'; ctx.fillText(line2, bx + 9, by + 29);
    const firstLidar = lidarStreamIds()[0];
    if (firstLidar) S.hitTargets.push({ x: anchor[0], y: by + bh / 2, r: 36, device: firstLidar, label: '融合追踪框（纯融合估计）· 点击检视 LiDAR' });
  }
  ctx.restore();
}

// ---------------------------------------------------------------- PiP 3D Cart-Frame Point Cloud
function renderPiP() {
  if (S.page !== 'overview' || !FusionLogic.shouldShowPiP(S.baseMode)) return;
  pipPc.layers.clear();
  const c = S.cloud;
  const disp = displayCfg();
  const emptyEl = $('pip-empty');
  if (disp && c && c.points && c.xyz_b64) {
    emptyEl.hidden = true;
    const dec = getDecodedCloud(c);
    const cols = new Uint8Array(dec.src.length * 3);
    for (let i = 0; i < dec.src.length; i++) {
      const stream = c.sources[dec.src[i]] || '';
      cols.set(rgbForLidar(stream), 3 * i);
    }
    // Recenter cart cloud around its X center for clear framing in PiP
    const dims = c.dimensions;
    const cx = dims ? 0.5 * (dims.min[0] + dims.max[0]) : 0;
    const centered = new Float32Array(dec.xyz.length);
    for (let i = 0; i < dec.xyz.length; i += 3) {
      centered[i] = dec.xyz[i] - cx; centered[i + 1] = dec.xyz[i + 1]; centered[i + 2] = dec.xyz[i + 2];
    }
    pipPc.setLayer('cart', centered, [200, 200, 200], cols);
    pipPc.setBBox(dims ? { min: [dims.min[0] - cx, dims.min[1], dims.min[2]], max: [dims.max[0] - cx, dims.max[1], dims.max[2]], color: disp.colors.fusion_bbox } : null);
    $('pip-voxels').textContent = `${c.points.toLocaleString()} 体素 · 截至 ${fmt(c.t_end, 2, ' s')}`;
    $('pip-legend').innerHTML = c.sources.map(s =>
      `<span style="display:inline-flex;align-items:center;gap:3px;margin-left:6px;"><span class="swatch circle" style="background:${hexForLidar(s)};width:7px;height:7px;"></span>${s.replace('lidar_', '')}</span>`
    ).join('');
  } else {
    emptyEl.hidden = false;
    pipPc.setBBox(null);
    $('pip-voxels').textContent = '0 体素';
    $('pip-legend').innerHTML = '';
  }
  pipPc.draw();
}

// ---------------------------------------------------------------- Health Strip & Device Inspector
function sortedHealthDevices() {
  if (!S.health || !S.health.devices) return [];
  return Object.values(S.health.devices).sort((a, b) => (b.instrument - a.instrument) || a.stream.localeCompare(b.stream));
}

function dotClassForState(st) {
  if (st === 'ok') return 'ok';
  if (st === 'not captured') return 'notcap';
  if (st === 'no data') return 'nodata';
  if (st === 'idle') return 'idle';
  return 'stale';
}

function renderHealthStrip() {
  const rows = sortedHealthDevices();
  const strip = $('health-strip');
  const sig = rows.map(d => d.stream).join(',');
  if (strip.dataset.sig !== sig) {
    strip.dataset.sig = sig;
    let html = '<span class="health-label">设备健康 Health</span>';
    let addedSep = false;
    for (const d of rows) {
      if (!d.instrument && !addedSep) { html += '<span class="health-sep"></span>'; addedSep = true; }
      html += `<button class="dev-chip" data-inspect="${d.stream}">` +
        `<span class="dev-dot"></span><span class="dev-chip-id">${d.stream}</span>` +
        `${!d.instrument ? '<span style="font-size:9px;color:#fbbf24;">非仪器</span>' : ''}` +
        `<span class="dev-chip-meta"></span></button>`;
    }
    strip.innerHTML = html;
    strip.querySelectorAll('[data-inspect]').forEach(b => b.addEventListener('click', () => openInspector(b.dataset.inspect)));
  }
  for (const d of rows) {
    const btn = strip.querySelector(`[data-inspect="${d.stream}"]`);
    if (!btn) continue;
    const isSel = S.inspectorOpen && S.inspectedDevice === d.stream;
    const dot = dotClassForState(d.state);
    let meta = d.state, metaCls = '';
    if (d.state === 'ok') { meta = `${fmt(d.rate_hz, 1)} Hz · ${d.missing ?? 0}丢`; metaCls = 'ok'; }
    else if (d.state === 'stale') { meta = `过期 ${fmt(d.age_s, 1)}s`; metaCls = 'stale'; }
    else if (d.state === 'not captured') { meta = '未采集'; }
    else if (d.state === 'no data') { meta = '无数据'; metaCls = 'err'; }
    else if (d.state === 'paused' || d.state === 'completed') { meta = `${d.received} · ${d.state}`; metaCls = 'stale'; }
    btn.className = ['dev-chip', dot === 'notcap' ? 'notcap' : '', !d.instrument ? 'demo' : '', isSel ? 'selected' : ''].filter(Boolean).join(' ');
    btn.title = d.reason || `点击检视 ${d.stream}`;
    btn.querySelector('.dev-dot').className = `dev-dot ${dot}`;
    const mEl = btn.querySelector('.dev-chip-meta');
    mEl.className = `dev-chip-meta ${metaCls}`;
    mEl.textContent = meta;
  }
  updateDeviceSelect();
}

function openInspector(id) {
  S.inspectedDevice = id;
  S.inspectorOpen = true;
  renderHealthStrip();
  renderInspector();
  renderStage();
}

function shortTabName(id) {
  return id.replace('lidar_', 'lid_').replace('thermal_', 'thm_').replace('acoustic_', 'aco_').replace('presentation', 'demo');
}

function buildDeviceDetailRows(id) {
  const h = S.health && S.health.devices && S.health.devices[id];
  if (!h) return { raw: [], timing: [], calib: [], h: null, inst: null, meta: {} };
  const meta = (S.meta && S.meta.devices && S.meta.devices[id]) || {};
  const inst = (S.cfg && S.cfg.instruments || []).find(i => i.id === id) || null;
  const timing = [
    ['状态 State', h.state, h.state === 'ok' ? 'ok' : (h.state === 'stale' ? 'warn' : (h.state === 'no data' ? 'err' : ''))],
    ['实测速率 (墙钟)', `${fmt(h.rate_hz, 2, ' Hz')} (窗 ${fmt(S.cfg && S.cfg.rate_window_s, 0, ' s')})`],
    ['标称速率', fmt(h.nominal_hz ?? (inst && inst.nominal_hz), 1, ' Hz/sim·s')],
    ['已接收 / 缺失间隙', `${h.received} / ${h.missing ?? '—'}`],
    ['数据龄 Age', fmt(h.age_s, 2, ' s'), (h.age_s && S.cfg && h.age_s > S.cfg.stale_after_s) ? 'warn' : ''],
    ['传输延迟 Latency', h.latency_s === null || h.latency_s === undefined ? '—' : fmt(1000 * h.latency_s, 1, ' ms')],
    ['最后仿真时间 last_sim_t', fmt(h.last_sim_t, 3, ' s')],
  ];

  const raw = [];
  if (h.kind === 'lidar') {
    const s = S.scans[id];
    if (s) {
      raw.push(
        ['扫描时间窗 t_start–t_end', `${s.t_start.toFixed(3)} – ${s.t_end.toFixed(3)} s`],
        ['点数 (原始 / 显示)', `${s.points.toLocaleString()} / ${s.shown.toLocaleString()} (1:${s.stride})`],
        ['距离范围 range_m', s.range_m ? `${s.range_m[0].toFixed(3)} – ${s.range_m[1].toFixed(3)} m` : '—'],
        ['强度范围', s.intensity ? `${s.intensity[0].toFixed(3)} – ${s.intensity[1].toFixed(3)}` : '—'],
        ['有回波线数 / 坐标系', `${s.rings} · ${s.frame}`],
        ['发布 / 接收 (UTC)', `${s.published_wall ? new Date(s.published_wall * 1000).toISOString().slice(11, 23) : '—'} / ${s.received_wall ? new Date(s.received_wall * 1000).toISOString().slice(11, 23) : '—'}`]
      );
    } else {
      raw.push(['当前样本 Sample', '本 epoch 尚无扫描 · no data', '']);
    }
  } else if (h.kind === 'rgb') {
    const f = (S.instrumentFrames || {})[id];
    if (f && Acq.isCurrent(S, f)) {
      raw.push(['Source', 'RGB instrument data'],
        ['Frame / resolution', `#${f.seq} · ${f.width}×${f.height}`],
        ['Acquisition time', fmt(f.sim_t, 6, ' s')],
        ['Exposure', fmt(f.exposure_s, 6, ' s')],
        ['Profile', meta.profile ? meta.profile.name : 'recorded'],
        ['JPEG preview', fmt(f.jpeg_bytes / 1024, 1, ' KB')]);
    } else {
      raw.push(['RGB frame', 'Missing in this acquisition', 'err']);
    }
  } else if (id === 'presentation') {
    if (Acq.frameSrc(S)) {
      raw.push(
        ['当前视角 Preset', S.frame.preset],
        ['帧号 / 分辨率', `#${S.frame.seq} · ${S.frame.width}×${S.frame.height}`],
        ['仿真 t', S.frame.sim_t === null || S.frame.sim_t === undefined ? '—（时间未推进）' : fmt(S.frame.sim_t, 3, ' s')],
        ['JPEG / 编码耗时', `${(S.frame.jpeg_bytes / 1024).toFixed(0)} KB · ${fmt(S.frame.encode_ms, 1, ' ms')}`]
      );
    } else {
      raw.push(['当前帧 Frame', h.reason || '无演示画面', 'err']);
    }
  } else {
    raw.push(['采集状态 Capture', '未采集 · not captured', ''], ['缺失策略', '不生成假数据、不插值', '']);
  }

  const calibSrc = (inst && inst.calibration_source) || null;
  const calibSrcLabel = calibSrc === 'manifest' ? '录制 manifest' : (calibSrc === 'not_recorded' ? '未记录 (回放)' : (calibSrc === 'config_baseline' ? '场景标定基线' : null));
  const origin = meta.origin || (inst && inst.origin);
  const rpy = meta.rpy_deg || (inst && inst.rpy_deg);
  const calib = [
    ['frame_id', meta.frame_id || (inst && inst.frame) || '—'],
    ...(calibSrcLabel ? [['标定来源 Source', calibSrcLabel]] : []),
    ['原点 Origin [x,y,z] m', origin ? `[${origin.map(v => (+v).toFixed(4)).join(', ')}]` : '—'],
    ['姿态 RPY deg', rpy ? `[${rpy.map(v => (+v).toFixed(1) + '°').join(', ')}]` : '—'],
  ];
  if (h.kind === 'lidar') {
    calib.push(['硬件 Profile', `${meta.revision || '—'} · ${meta.channels || (inst && inst.channels) || '—'} ch · min ${fmt(meta.min_range_m ?? (inst && inst.min_range_m), 2, ' m')}`]);
  } else if (inst) {
    if (inst.fov_deg) calib.push(['视场 FOV deg', `${inst.fov_deg[0]}° × ${inst.fov_deg[1]}°`]);
    if (inst.resolution) calib.push(['分辨率', `${inst.resolution[0]}×${inst.resolution[1]}`]);
    if (inst.bracket_offset_xyz) calib.push(['外伸支架偏移 m', `[${inst.bracket_offset_xyz.join(', ')}]`]);
  }
  return { raw, timing, calib, h, inst, meta };
}

function renderInspector() {
  const drawer = $('inspector-drawer');
  drawer.classList.toggle('closed', !S.inspectorOpen);
  if (!S.inspectorOpen || !S.health) return;
  const rows = sortedHealthDevices();
  if (!S.inspectedDevice || !S.health.devices[S.inspectedDevice]) {
    S.inspectedDevice = (rows[0] && rows[0].stream) || null;
  }
  if (!S.inspectedDevice) return;

  $('insp-tabs').innerHTML = rows.map(d =>
    `<button class="insp-tab ${d.stream === S.inspectedDevice ? 'active' : ''}" data-itab="${d.stream}" title="${d.stream}">${shortTabName(d.stream)}</button>`
  ).join('');
  $('insp-tabs').querySelectorAll('[data-itab]').forEach(b => b.addEventListener('click', () => {
    S.inspectedDevice = b.dataset.itab; renderHealthStrip(); renderInspector(); renderStage();
  }));

  const id = S.inspectedDevice;
  const { raw, timing, calib, h, inst } = buildDeviceDetailRows(id);
  const badgeCls = h.state === 'ok' ? 'ok' : (h.state === 'stale' || h.state === 'paused') ? 'warn' : (h.state === 'not captured' ? 'notcap' : 'err');
  let banner = '';
  if (h.state === 'not captured') banner = `<div class="insp-banner notcap"><strong>未采集 · Not Captured</strong><br>${h.reason || '该模态尚未接入采集代码。'}</div>`;
  else if (h.state === 'stale') banner = `<div class="insp-banner stale"><strong>数据过期 · STALE</strong><br>${fmt(h.age_s, 1, ' s')} 未更新（显示最后一次真实样本，不做插值）。</div>`;
  else if (!h.instrument) banner = `<div class="insp-banner demo"><strong>演示相机 · 非仪器数据</strong><br>独立演示视角，不计入配置的仪器。</div>`;

  const mkTbl = list => `<table class="kv-table mono">${list.map(([k, v, cls]) => `<tr><td>${k}</td><td class="${cls || ''}">${v}</td></tr>`).join('')}</table>`;
  $('insp-body').innerHTML = `
    <div class="insp-hero">
      <div class="insp-hero-row">
        <div class="insp-dev-id mono"><span class="swatch circle" style="background:${colorForDevice(id) || 'transparent'};width:10px;height:10px;"></span>${id}</div>
        <div style="display:flex;gap:5px;">
          <span class="status-chip ${h.instrument ? 'empty' : 'warn'}">${h.instrument ? '仪器' : '非仪器'}</span>
          <span class="status-chip ${badgeCls}">${h.state}</span>
        </div>
      </div>
      <div class="insp-hw">${(inst && inst.model) || h.kind}</div>
      ${banner}
    </div>
    <div class="insp-section"><div class="insp-sec-title"><span>原始观测 Raw Sample</span><span class="mono">${h.kind}</span></div>${mkTbl(raw)}</div>
    <div class="insp-section"><div class="insp-sec-title"><span>时序与健康 Timing & Health</span></div>${mkTbl(timing)}</div>
    <div class="insp-section"><div class="insp-sec-title"><span>外参标定 Calibration</span></div>${mkTbl(calib)}</div>
  `;
}

// ---------------------------------------------------------------- Sensors page (kept working!)
function updateDeviceSelect() {
  if (!S.health) return;
  const sel = $('dev-select'), ids = Object.keys(S.health.devices).sort();
  if ([...sel.options].map(o => o.value).join() !== ids.join()) {
    sel.innerHTML = ids.map(i => `<option value="${i}">${i}</option>`).join('');
    if (!S.selected || !ids.includes(S.selected)) S.selected = ids.find(i => S.health.devices[i].kind === 'lidar') || ids[0];
    sel.value = S.selected;
  }
}

function renderSensors() {
  if (S.page !== 'sensors' || !S.health) return;
  const id = S.selected, h = S.health.devices[id];
  if (!h) return;
  $('dev-title').textContent = `${id} · ${h.kind}${h.instrument ? '' : '（演示相机，不计入配置的仪器）'}`;
  $('dev-badge').textContent = h.state;
  $('dev-badge').className = 'status-chip ' + (h.state === 'ok' ? 'ok' : (h.state === 'not captured' ? 'notcap' : (h.state === 'stale' ? 'warn' : 'err')));
  const isLidar = h.kind === 'lidar';
  $('dev-pc').hidden = !isLidar;
  syncImages();
  const missing = $('dev-missing');
  missing.hidden = h.state === 'ok';
  missing.textContent = h.state === 'not captured' ? `未采集：${h.reason}` : h.state === 'no data' ? '本 epoch 尚无数据 · no data'
    : h.state === 'stale' ? `数据过期：${fmt(h.age_s, 1)} s 未更新（显示的是最后一次真实样本，不做插值）`
    : `仿真 ${h.state}：${fmt(h.age_s, 1)} s 无新数据（显示最后一次真实样本）`;

  if (isLidar) {
    const s = S.scans[id];
    devpc.layers.clear();
    const rgb = rgbForLidar(id);
    if (s && s.xyz_b64 && rgb) devpc.setLayer(id, getDecodedScan(id, s).xyz, rgb);
    devpc.draw();
  }
  const { raw, timing, calib } = buildDeviceDetailRows(id);
  $('dev-table').querySelector('tbody').innerHTML = [...timing, ...raw, ...calib]
    .map(([k, v, cls]) => `<tr><td>${k}</td><td class="${cls || ''}">${v}</td></tr>`).join('');
}

// ---------------------------------------------------------------- UI bindings
$('btn-toggle-layers').addEventListener('click', () => { S.layerPanelCollapsed = !S.layerPanelCollapsed; renderLayerPanel(); renderStage(); });
$('btn-close-inspector').addEventListener('click', () => { S.inspectorOpen = false; renderHealthStrip(); renderInspector(); renderStage(); });
$('btn-pip-reset').addEventListener('click', () => pipPc.resetCamera());
$('planned-group').addEventListener('toggle', e => { S.plannedUserExpanded = e.target.open; });

async function postDisplayOptions(patch) {
  try {
    const r = await fetch('/api/display', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(patch),
    });
    const d = await r.json();
    if (d && d.ok && typeof d.max_points_per_scan === 'number') {
      S.scanPointBudget = d.max_points_per_scan;
    } else if (d && !d.ok) {
      $('ack').className = 'ack-pill mono err';
      $('ack').textContent = `✗ display: ${d.error}`;
    }
  } catch (_) {
    // Best-effort display hint; fusion itself is unaffected.
  }
}

for (const k of ['lidar_scan', 'lidar_accum', 'fusion_bbox', 'alerts', 'sensor_fov', 'removed_bg', 'coverage']) {
  const chk = $('chk-' + k);
  if (chk) chk.addEventListener('change', e => {
    FusionLogic.setLayerEnabled(S.layers, k, e.target.checked);
    if (k === 'removed_bg') {
      if (!S.layers.removed_bg.on) { S.removedBg = {}; S.decodedBg = {}; }
      postDisplayOptions({ removed_bg: Boolean(S.layers.removed_bg.on) });
    }
    renderLayerPanel(); renderStage();
  });
  const sl = document.querySelector(`[data-opacity="${k}"]`);
  if (sl) sl.addEventListener('input', e => {
    FusionLogic.setLayerOpacity(S.layers, k, (+e.target.value) / 100);
    document.querySelector(`[data-opacity-val="${k}"]`).textContent = e.target.value + '%';
    renderStage();
  });
}
const scanBudgetEl = $('scan-budget');
if (scanBudgetEl) {
  scanBudgetEl.addEventListener('input', e => {
    const v = Number(e.target.value);
    if (!Number.isFinite(v)) return;
    S.scanPointBudget = v;
    $('scan-budget-val').textContent = v >= 1000 ? `${(v / 1000).toFixed(v % 1000 === 0 ? 0 : 1)}k` : String(v);
  });
  scanBudgetEl.addEventListener('change', e => {
    const v = Math.round(Number(e.target.value));
    if (!Number.isFinite(v)) return;
    S.scanPointBudget = v;
    postDisplayOptions({ max_points_per_scan: v });
  });
}
document.querySelectorAll('#lidar-color-mode button').forEach(b => {
  b.addEventListener('click', () => { FusionLogic.setLidarColorMode(S.layers, b.dataset.cmode); renderLayerPanel(); renderStage(); });
});
document.querySelectorAll('[data-inspect-kind]').forEach(b => {
  b.addEventListener('click', () => {
    const inst = (S.cfg && S.cfg.instruments || []).find(i => i.type === b.dataset.inspectKind);
    if (inst) openInspector(inst.id);
  });
});

// Stage interactive orbit (Pure 3D) + click-to-inspect overlays
const stageCanvas = $('stage-canvas'), tooltip = $('stage-tooltip');
let stageDrag = null;
stageCanvas.addEventListener('mousedown', e => {
  if (S.baseMode === 'pure3d') stageDrag = { x: e.clientX, y: e.clientY, pan: e.button !== 0 || e.shiftKey };
});
stageCanvas.addEventListener('contextmenu', e => e.preventDefault());
window.addEventListener('mouseup', () => { stageDrag = null; });
stageCanvas.addEventListener('mousemove', e => {
  const r = stageCanvas.getBoundingClientRect();
  const mx = e.clientX - r.left, my = e.clientY - r.top;
  if (stageDrag && S.baseMode === 'pure3d' && S.pure3dCam) {
    S.userOrbitedPure3d = true;
    const dx = e.clientX - stageDrag.x, dy = e.clientY - stageDrag.y;
    stageDrag.x = e.clientX; stageDrag.y = e.clientY;
    if (stageDrag.pan) {
      const s = S.pure3dCam.dist * 0.0015, cy = Math.cos(S.pure3dCam.yaw), sy = Math.sin(S.pure3dCam.yaw);
      S.pure3dCam.target[0] -= -sy * dx * s; S.pure3dCam.target[1] -= cy * dx * s; S.pure3dCam.target[2] += dy * s;
    } else {
      S.pure3dCam.yaw -= dx * 0.008;
      S.pure3dCam.pitch = Math.max(-1.45, Math.min(1.45, S.pure3dCam.pitch + dy * 0.008));
    }
    renderStage();
    return;
  }
  const hit = S.hitTargets.find(t => Math.hypot(mx - t.x, my - t.y) <= t.r);
  if (hit) {
    tooltip.hidden = false; tooltip.textContent = hit.label;
    tooltip.style.left = Math.min(r.width - 220, mx + 14) + 'px';
    tooltip.style.top = Math.max(10, my - 28) + 'px';
    stageCanvas.style.cursor = 'pointer';
  } else {
    tooltip.hidden = true;
    stageCanvas.style.cursor = S.baseMode === 'pure3d' ? 'grab' : 'crosshair';
  }
});
stageCanvas.addEventListener('click', e => {
  const r = stageCanvas.getBoundingClientRect();
  const mx = e.clientX - r.left, my = e.clientY - r.top;
  const hit = S.hitTargets.find(t => Math.hypot(mx - t.x, my - t.y) <= t.r);
  if (hit) openInspector(hit.device);
});
stageCanvas.addEventListener('wheel', e => {
  if (S.baseMode !== 'pure3d' || !S.pure3dCam) return;
  e.preventDefault();
  S.userOrbitedPure3d = true;
  S.pure3dCam.dist = Math.max(0.8, Math.min(12.0, S.pure3dCam.dist * Math.exp(e.deltaY * 0.001)));
  renderStage();
}, { passive: false });
window.addEventListener('resize', () => { renderStage(); renderPiP(); });

// ---------------------------------------------------------------- SSE Event Stream
function applySnapshot(s) {
  Acq.begin(S, s);
  S.decodedScans = {}; S.decodedBg = {}; S.decodedCloud = null;
  S.status = s.status; S.meta = s.meta; S.health = s.health; S.conn = s.sim_connected;
  S.fusion = s.fusion; S.cloud = s.fusion_cloud; S.scans = s.scans || {}; S.removedBg = s.removed_bg || {};
  if (s.display_options && typeof s.display_options.max_points_per_scan === 'number' && S.scanPointBudget === null) {
    S.scanPointBudget = s.display_options.max_points_per_scan;
  }
  if (s.frame && Acq.isCurrent(S, s.frame)) onFrame(s.frame); else syncImages();
  for (const f of Object.values(s.frames || {})) if (f.instrument && Acq.isCurrent(S, f)) onFrame(f);
  const dispPatch = {};
  if (S.layers.removed_bg.on) dispPatch.removed_bg = true;
  if (S.scanPointBudget !== null && (!s.display_options || s.display_options.max_points_per_scan !== S.scanPointBudget)) {
    dispPatch.max_points_per_scan = S.scanPointBudget;
  }
  if (Object.keys(dispPatch).length > 0) postDisplayOptions(dispPatch);
  renderAll();
}

function renderAll() {
  syncPure3dOrbitFromPreset();
  applyPaletteTokens();
  renderHeader();
  renderControls();
  renderFusionChrome();
  renderHealthStrip();
  renderInspector();
  renderStage();
  renderPiP();
  renderSensors();
}

function connect() {
  const es = new EventSource('/api/events');
  es.addEventListener('snapshot', e => applySnapshot(JSON.parse(e.data)));
  es.addEventListener('meta', e => {
    const m = JSON.parse(e.data);
    Acq.begin(S, m); S.decodedScans = {}; S.decodedBg = {}; S.decodedCloud = null;
    S.meta = m;
    syncImages(); renderAll();
  });
  es.addEventListener('status', e => {
    S.status = JSON.parse(e.data); S.conn = S.status.sim_connected !== false;
    syncPure3dOrbitFromPreset();
    renderHeader(); renderControls(); renderFusionChrome();
  });
  es.addEventListener('health', e => {
    S.health = JSON.parse(e.data);
    renderHealthStrip(); renderFusionChrome(); renderInspector(); renderSensors();
  });
  es.addEventListener('scan', e => {
    const s = JSON.parse(e.data); if (!Acq.isCurrent(S, s)) return;
    S.scans[s.stream] = s;
    renderFusionChrome(); renderStage();
    if (S.page === 'sensors' && S.selected === s.stream) renderSensors();
  });
  es.addEventListener('frame', e => {
    const f = JSON.parse(e.data); if (!Acq.isCurrent(S, f)) return;
    onFrame(f); renderFusionChrome();
  });
  es.addEventListener('fusion', e => {
    const f = JSON.parse(e.data); if (!Acq.isCurrent(S, f)) return;
    S.fusion = f;
    if (f.removed_bg && f.removed_bg.stream) S.removedBg[f.removed_bg.stream] = f.removed_bg;
    renderHeader(); renderFusionChrome(); renderStage();
  });
  es.addEventListener('fusion_cloud', e => {
    const c = JSON.parse(e.data); if (!Acq.isCurrent(S, c)) return;
    S.cloud = c;
    renderFusionChrome(); renderStage(); renderPiP();
  });
  es.addEventListener('connection', e => {
    const c = JSON.parse(e.data); S.conn = c.sim_connected; renderHeader(); renderControls();
  });
  es.addEventListener('ack', e => {
    const a = JSON.parse(e.data); if (a.state && S.status) S.status.state = a.state; renderControls();
  });
  es.onerror = () => { S.conn = false; renderHeader(); renderControls(); };
}

async function init() {
  S.cfg = await (await fetch('/api/config')).json();
  const disp = displayCfg();
  if (disp && disp.scan_point_budget && S.scanPointBudget === null) {
    S.scanPointBudget = disp.scan_point_budget.default;
  }
  syncPure3dOrbitFromPreset();
  applyPaletteTokens();
  const sp = $('speed');
  sp.innerHTML = S.cfg.speed.choices.map(c => `<option value="${c}">≤ ${c}×</option>`).join('')
    + (S.cfg.speed.allow_unthrottled ? '<option value="max">尽快 max</option>' : '');
  $('views').innerHTML = Object.entries(S.cfg.presets)
    .map(([k, p]) => `<button class="seg-btn" data-preset="${k}">${p.label}</button>`).join('');
  document.querySelectorAll('#views button').forEach(b => b.addEventListener('click', () => send('view', { preset: b.dataset.preset })));
  showPage(); renderAll(); connect();
  setInterval(() => { renderFusionChrome(); }, 500);
}
init();
