// Viewer (V1): Overview + Sensors over the gateway's /api/events stream. Talks only to the gateway (same origin).
// Missing data is shown as missing: no interpolation, no reuse of a neighbouring sample, no fake frames.
'use strict';
const $ = id => document.getElementById(id);
const DEVICE_COLORS = [[255, 120, 80], [80, 190, 255], [180, 230, 90], [230, 120, 230], [250, 210, 80]];
const S = {
  cfg: null, epoch: null, pass_id: null, status: null, meta: null, health: null, fusion: null, cloud: null,
  frame: null, scans: {}, conn: false, pending: false, page: 'overview', selected: null, pcMode: 'scans',
  browser: { frames: [], lastSeq: null, missingSeq: 0, e2e: [] },
};
const fmt = (v, d = 2, unit = '') => (v === null || v === undefined || Number.isNaN(v)) ? '—' : `${(+v).toFixed(d)}${unit}`;
const kv = (pairs) => pairs.map(([k, v, cls]) => `<div><label>${k}</label><span class="${cls || ''}">${v}</span></div>`).join('');
const colorFor = stream => DEVICE_COLORS[Object.keys(S.scans).concat(Object.keys((S.meta && S.meta.devices) || {}))
  .filter((v, i, a) => a.indexOf(v) === i).sort().indexOf(stream) % DEVICE_COLORS.length] || [200, 200, 200];

const pc = new PointCloudView($('pc'));
const devpc = new PointCloudView($('dev-pc'));

// ---------------------------------------------------------------- pages
function showPage() {
  S.page = (location.hash || '#overview').slice(1);
  for (const p of ['overview', 'sensors']) $(`page-${p}`).hidden = p !== S.page;
  document.querySelectorAll('nav a').forEach(a => a.classList.toggle('active', a.dataset.page === S.page));
  renderSensors();
}
window.addEventListener('hashchange', showPage);

// ---------------------------------------------------------------- controls
async function send(cmd, args = {}) {
  if (S.pending) return;
  S.pending = true; renderControls();
  const btn = document.querySelector(`[data-cmd="${cmd}"]`); if (btn) btn.classList.add('busy');
  $('ack').className = 'ack'; $('ack').textContent = `${cmd} … 等待仿真确认`;
  const t0 = performance.now();
  try {
    const r = await fetch('/api/control', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ cmd, args }) });
    const a = await r.json();
    const ms = (performance.now() - t0).toFixed(0);
    $('ack').className = 'ack ' + (a.ok ? 'ok' : 'err');
    $('ack').textContent = a.ok ? `✓ ${cmd} 已确认 → ${a.state}（${ms} ms）` : `✗ ${cmd}: ${a.error}`;
  } catch (e) {
    $('ack').className = 'ack err'; $('ack').textContent = `✗ ${cmd}: ${e}`;
  } finally {
    S.pending = false; if (btn) btn.classList.remove('busy'); renderControls();
  }
}
document.querySelectorAll('[data-cmd]').forEach(b => b.addEventListener('click', () => send(b.dataset.cmd)));
$('speed').addEventListener('change', e => send('speed', { rate: e.target.value === 'max' ? null : +e.target.value }));
document.querySelectorAll('input[name=pcmode]').forEach(r => r.addEventListener('change', e => { S.pcMode = e.target.value; renderCloud(); }));
$('dev-select').addEventListener('change', e => { S.selected = e.target.value; renderSensors(); });

function renderControls() {
  const st = S.status ? S.status.state : null, live = S.cfg && S.cfg.source === 'live';
  const allowed = { start: ['idle', 'completed'], pause: ['running'], resume: ['paused'], reset: ['idle', 'running', 'paused', 'completed'] };
  document.querySelectorAll('[data-cmd]').forEach(b => { b.disabled = S.pending || !S.conn || !allowed[b.dataset.cmd].includes(st); });
  $('speed').disabled = S.pending || !S.conn;
  document.querySelectorAll('#views button').forEach(b => {
    b.disabled = S.pending || !S.conn || !live || st === 'stopped';
    b.classList.toggle('on', S.status && S.status.preset === b.dataset.preset);
    b.title = live ? '' : '回放：本次记录没有演示画面，不能切换视角';
  });
  const rate = S.status ? S.status.requested_rate : undefined;
  if (rate !== undefined && document.activeElement !== $('speed')) $('speed').value = rate === null ? 'max' : String(rate);
}

// ---------------------------------------------------------------- header
function renderHeader() {
  const src = S.cfg ? S.cfg.source : null;
  const b = $('source-badge');
  b.textContent = src === 'live' ? '● LIVE' : src === 'replay' ? '⟲ REPLAY' : '—';
  b.className = 'badge ' + (src || '');
  b.title = src === 'live' ? 'Isaac Sim 实时仿真（仿真可慢于墙钟，见实测实时因子）' : '回放已录制的 pass，不是实时数据';
  const s = S.status || {};
  $('h-pass').textContent = S.pass_id || '—（无进行中的 pass）';
  $('h-epoch').textContent = S.epoch ?? '—';
  $('h-state').textContent = s.state || '—';
  $('h-simt').textContent = s.sim_t === null || s.sim_t === undefined ? '—' : `${s.sim_t.toFixed(3)} s` + (s.pass_sim_s ? ` / ${(+s.pass_sim_s).toFixed(2)}` : '');
  $('h-rtf').textContent = s.rtf_measured === null || s.rtf_measured === undefined ? '—（未运行）' : `${s.rtf_measured.toFixed(3)}×`;
  $('h-req').textContent = s.requested_rate === undefined ? '—' : s.requested_rate === null ? '尽快 max' : `≤ ${s.requested_rate}×`;
  $('h-conn').textContent = S.conn ? '已连接' : '断开';
  $('h-conn').style.color = S.conn ? 'var(--ok)' : 'var(--bad)';
}

// ---------------------------------------------------------------- presentation frame
function onFrame(f) {
  S.frame = f;
  const now = Date.now() / 1000;
  S.browser.frames.push(now); while (S.browser.frames.length > 2 && now - S.browser.frames[0] > S.cfg.rate_window_s) S.browser.frames.shift();
  if (S.browser.lastSeq !== null && f.seq > S.browser.lastSeq + 1) S.browser.missingSeq += f.seq - S.browser.lastSeq - 1;
  S.browser.lastSeq = f.seq;
  S.browser.e2e.push(now - f.rendered_wall); if (S.browser.e2e.length > 100) S.browser.e2e.shift();
  $('frame').src = 'data:image/jpeg;base64,' + f.jpeg_b64;
  if (S.page === 'sensors' && S.selected === 'presentation') $('dev-frame').src = $('frame').src;
}
function renderFrameInfo() {
  const f = S.frame, now = Date.now() / 1000, miss = $('frame-missing');
  const age = f ? now - f.received_wall : null;
  if (!f) { miss.hidden = false; miss.className = 'missing'; miss.textContent = S.cfg && S.cfg.source === 'replay' ? '本 pass 未录制演示画面 · not recorded' : '无画面 · no frame'; }
  else if (age > S.cfg.stale_after_s && S.status && S.status.state === 'running') { miss.hidden = false; miss.className = 'missing stale'; miss.textContent = `画面过期 ${age.toFixed(1)} s · stale`; }
  else miss.hidden = true;
  const fr = S.browser.frames, fps = fr.length > 1 ? (fr.length - 1) / (fr[fr.length - 1] - fr[0]) : null;
  const e2e = S.browser.e2e.length ? S.browser.e2e.slice().sort((a, b) => a - b) : null;
  $('frame-info').innerHTML = f ? kv([
    ['视角 preset', f.preset], ['帧号 seq', f.seq], ['仿真 t', f.sim_t === null ? '—（时间未推进）' : fmt(f.sim_t, 3, ' s')],
    ['浏览器实测 fps', fmt(fps, 1)], ['端到端延迟 p50', e2e ? fmt(1000 * e2e[Math.floor(e2e.length / 2)], 0, ' ms') : '—'],
    ['端到端延迟 p95', e2e ? fmt(1000 * e2e[Math.floor(e2e.length * 0.95)], 0, ' ms') : '—'],
    ['浏览器侧丢帧', S.browser.missingSeq], ['分辨率', `${f.width}×${f.height}`], ['JPEG', `${(f.jpeg_bytes / 1024).toFixed(0)} KB · ${fmt(f.encode_ms, 1)} ms`],
    ['帧龄 age', fmt(age, 2, ' s')],
  ]) : kv([['状态', S.cfg && S.cfg.source === 'replay' ? '回放：无演示画面' : '尚未收到画面', 'na']]);
}

// ---------------------------------------------------------------- point clouds
function renderCloud() {
  pc.layers.clear();
  let info = [];
  if (S.pcMode === 'scans') {
    $('pc-mode').textContent = 'live scans · portal frame';
    const legend = [];
    for (const [stream, s] of Object.entries(S.scans)) {
      const c = colorFor(stream);
      pc.setLayer(stream, b64ToF32(s.xyz_b64), c);
      legend.push(`<span class="legend-dot" style="background:rgb(${c})"></span>${stream}`);
      info.push([`${stream} t`, `${fmt(s.t_start, 2)}–${fmt(s.t_end, 2)} s`], [`${stream} 点数`, `${s.points} (显示 ${s.shown})`]);
    }
    $('pc-legend').innerHTML = legend.join('') || '<span class="na">尚无扫描 · no scans</span>';
  } else {
    $('pc-mode').textContent = 'fusion accumulated · cart frame';
    const c = S.cloud;
    if (c && c.points) {
      const xyz = b64ToF32(c.xyz_b64), src = b64ToF32(c.source_b64), cols = new Uint8Array(src.length * 3);
      for (let i = 0; i < src.length; i++) { const k = colorFor(c.sources[src[i]] || ''); cols.set(k, 3 * i); }
      pc.setLayer('cart', xyz, [200, 200, 200], cols);
      info.push(['累积体素', c.points], ['截至仿真 t', fmt(c.t_end, 2, ' s')]);
      $('pc-legend').innerHTML = c.sources.map(s => `<span class="legend-dot" style="background:rgb(${colorFor(s)})"></span>${s}`).join('');
    } else $('pc-legend').innerHTML = '<span class="na">尚无融合点云</span>';
  }
  pc.draw();
  $('pc-info').innerHTML = kv(info);
}

// ---------------------------------------------------------------- fusion
function renderFusion() {
  const f = S.fusion, d = S.cloud && S.cloud.dimensions;
  if (!f) { $('fusion').innerHTML = kv([['状态', S.cfg && !S.cfg.fusion.enabled ? '融合已关闭' : '尚无结果', 'na']]); return; }
  $('fusion').innerHTML = kv([
    ['估计速度 v_est', fmt(f.v_est, 3, ' m/s')], ['本圈速度 v_scan', fmt(f.v_scan, 3, ' m/s')],
    ['长 length', d ? fmt(d.length_m, 3, ' m') : '—'], ['宽 width', d ? fmt(d.width_m, 3, ' m') : '—'], ['高 height', d ? fmt(d.height_m, 3, ' m') : '—'],
    ['累积体素', f.accumulated], ['前景点 (本圈)', f.foreground], ['最后一圈', `${f.stream} @ ${fmt(f.t_start, 2)} s`],
    ['处理耗时', fmt(f.proc_ms, 1, ' ms')], ['预算/圈', fmt(f.budget_ms, 0, ' ms')], ['发布→融合延迟', fmt(f.latency_ms, 1, ' ms')],
    ['已处理圈数', f.processed], ['积压 backlog', f.backlog], ['背景去除', f.background ? (S.cfg.fusion.background_pass || '是') : '无（未配置空轨 pass）', f.background ? '' : 'na'],
  ]) + (d ? `<div style="grid-column:1/-1"><label>尺寸定义</label><span>${d.definition}</span></div>` : '');
}

// ---------------------------------------------------------------- health
const STATE_CLASS = { ok: 'ok', stale: 'stale', 'no data': 'nodata', 'not captured': 'notcap', paused: 'stale', completed: 'stale', idle: 'stale' };
function renderHealth() {
  const h = S.health; if (!h) return;
  const rows = Object.values(h.devices).sort((a, b) => (b.instrument - a.instrument) || a.stream.localeCompare(b.stream));
  $('health').querySelector('tbody').innerHTML = rows.map(d => `<tr>
    <td>${d.stream}${d.instrument ? '' : ' <small>(演示，非仪器)</small>'}</td><td class="${STATE_CLASS[d.state] || ''}" title="${d.reason || ''}">${d.state}</td>
    <td>${fmt(d.rate_hz, 2)}</td><td>${fmt(d.nominal_hz, 1)}</td><td>${d.received}</td><td class="${d.missing ? 'na' : ''}">${d.missing ?? '—'}</td>
    <td>${fmt(d.age_s, 2)}</td><td>${d.latency_s === null || d.latency_s === undefined ? '—' : (1000 * d.latency_s).toFixed(0)}</td><td>${fmt(d.last_sim_t, 2)}</td></tr>`).join('');
  const g = h.gateway, s = S.status || {};
  if (g) $('gw').innerHTML = kv([
    ['网关收到扫描', g.counts.scans], ['网关收到画面', g.counts.frames], ['浏览器连接', g.browsers.browsers],
    ['本浏览器丢弃', JSON.stringify((g.browsers.dropped || [])[0] || {})],
    ['仿真端渲染帧', s.frames_rendered ?? '—'], ['仿真端编码丢帧', s.frames_dropped_encode ?? '—'],
    ['live 通道丢弃', s.live_dropped ? JSON.stringify(s.live_dropped) : '—'], ['JPEG 编码均值', fmt(s.encode_ms_mean, 1, ' ms')],
  ]);
  updateDeviceSelect();
}

// ---------------------------------------------------------------- sensors page
function updateDeviceSelect() {
  const sel = $('dev-select'), ids = Object.keys(S.health.devices).sort();
  if ([...sel.options].map(o => o.value).join() !== ids.join()) {
    sel.innerHTML = ids.map(i => `<option value="${i}">${i}</option>`).join('');
    if (!S.selected || !ids.includes(S.selected)) S.selected = ids.find(i => i.startsWith('lidar')) || ids[0];
    sel.value = S.selected;
  }
}
function renderSensors() {
  if (S.page !== 'sensors' || !S.health) return;
  const id = S.selected, h = S.health.devices[id];
  if (!h) return;
  const meta = (S.meta && S.meta.devices && S.meta.devices[id]) || {};
  const inst = (S.cfg.instruments || []).find(i => i.id === id);
  $('dev-title').textContent = `${id} · ${h.kind}${h.instrument ? '' : '（演示相机，不计入七路仪器）'}`;
  $('dev-badge').textContent = h.state; $('dev-badge').className = 'badge small ' + (h.state === 'ok' ? 'replay' : 'live');
  const isLidar = h.kind === 'lidar', isPres = id === 'presentation';
  $('dev-pc').hidden = !isLidar; $('dev-frame-wrap').hidden = !isPres;
  const missing = $('dev-missing');
  missing.hidden = h.state === 'ok';
  missing.textContent = h.state === 'not captured' ? `未采集：${h.reason}` : h.state === 'no data' ? '本 epoch 尚无数据 · no data' :
    h.state === 'stale' ? `数据过期：${fmt(h.age_s, 1)} s 未更新（显示的是最后一次真实样本，不做插值）` :
    `仿真${h.state}：${fmt(h.age_s, 1)} s 无新数据（显示最后一次真实样本）`;
  const rows = [['frame_id', meta.frame_id || (inst && inst.frame) || '—'], ['状态', h.state],
    ['实测速率', fmt(h.rate_hz, 2, ' Hz') + `（窗口 ${S.cfg.rate_window_s} s，墙钟）`], ['标称速率', fmt(h.nominal_hz, 2, ' Hz（每仿真秒）')],
    ['已接收', h.received], ['缺失（序列间隙）', h.missing ?? '—'], ['数据龄', fmt(h.age_s, 2, ' s')],
    ['传输延迟', h.latency_s === null || h.latency_s === undefined ? '—' : fmt(1000 * h.latency_s, 1, ' ms')], ['最后样本仿真时间', fmt(h.last_sim_t, 3, ' s')]];
  if (isLidar) {
    const s = S.scans[id];
    devpc.layers.clear();
    if (s) devpc.setLayer(id, b64ToF32(s.xyz_b64), colorFor(id));
    devpc.draw();
    rows.push(['硬件', `${meta.revision || '—'} · ${meta.channels || '—'} ch · ${meta.horizontal_resolution || '—'} × ${meta.rotation_hz || '—'} Hz`],
      ['最近距离 min range', fmt(meta.min_range_m, 2, ' m')], ['仿真原生通道', meta.native_channels ?? '—']);
    if (s) rows.push(['扫描时间 t_start–t_end', `${s.t_start.toFixed(3)} – ${s.t_end.toFixed(3)} s（仿真，pass 相对，float64）`],
      ['点数', `${s.points}（显示 ${s.shown}，每 ${s.stride} 点取 1）`], ['距离范围', s.range_m ? `${s.range_m[0].toFixed(3)} – ${s.range_m[1].toFixed(3)} m` : '—'],
      ['强度范围', s.intensity ? `${s.intensity[0].toFixed(3)} – ${s.intensity[1].toFixed(3)}（无单位，仿真占位）` : '—'], ['有回波的线数', s.rings],
      ['显示坐标系', s.frame], ['发布（墙钟 UTC）', new Date(s.published_wall * 1000).toISOString().slice(11, 23)], ['接收（墙钟 UTC）', new Date(s.received_wall * 1000).toISOString().slice(11, 23)]);
  }
  if (isPres && S.frame) {
    $('dev-frame').src = $('frame').src;
    rows.push(['视角', S.frame.preset], ['帧号', S.frame.seq], ['仿真 t', fmt(S.frame.sim_t, 3, ' s')], ['分辨率', `${S.frame.width}×${S.frame.height}`],
      ['渲染（墙钟 UTC）', new Date(S.frame.rendered_wall * 1000).toISOString().slice(11, 23)], ['JPEG', `${S.frame.jpeg_bytes} B`]);
  }
  $('dev-table').querySelector('tbody').innerHTML = rows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join('');
}

// ---------------------------------------------------------------- event stream
function applySnapshot(s) {
  S.epoch = s.epoch; S.pass_id = s.pass_id; S.status = s.status; S.meta = s.meta; S.health = s.health;
  S.fusion = s.fusion; S.cloud = s.fusion_cloud; S.scans = s.scans || {}; S.conn = s.sim_connected;
  S.frame = null; S.browser = { frames: [], lastSeq: null, missingSeq: 0, e2e: [] };
  if (s.frame) onFrame(s.frame); else $('frame').removeAttribute('src');
  renderAll();
}
function renderAll() { renderHeader(); renderControls(); renderFrameInfo(); renderCloud(); renderFusion(); renderHealth(); renderSensors(); }

function connect() {
  const es = new EventSource('/api/events');
  es.addEventListener('snapshot', e => applySnapshot(JSON.parse(e.data)));
  es.addEventListener('meta', e => {   // new epoch: clean state, nothing carried over from the previous pass
    const m = JSON.parse(e.data);
    S.epoch = m.epoch; S.pass_id = m.pass_id; S.meta = m; S.scans = {}; S.fusion = null; S.cloud = null; S.frame = null;
    S.browser = { frames: [], lastSeq: null, missingSeq: 0, e2e: [] };
    $('frame').removeAttribute('src'); renderAll();
  });
  es.addEventListener('status', e => { S.status = JSON.parse(e.data); S.conn = S.status.sim_connected !== false; renderHeader(); renderControls(); });
  es.addEventListener('health', e => { S.health = JSON.parse(e.data); renderHealth(); renderFrameInfo(); renderSensors(); });
  es.addEventListener('scan', e => { const s = JSON.parse(e.data); if (s.epoch !== S.epoch) return; S.scans[s.stream] = s; if (S.pcMode === 'scans') renderCloud(); });
  es.addEventListener('frame', e => { const f = JSON.parse(e.data); if (f.epoch !== S.epoch) return; onFrame(f); });
  es.addEventListener('fusion', e => { const f = JSON.parse(e.data); if (f.epoch !== S.epoch) return; S.fusion = f; renderFusion(); });
  es.addEventListener('fusion_cloud', e => { const c = JSON.parse(e.data); if (c.epoch !== S.epoch) return; S.cloud = c; renderFusion(); if (S.pcMode === 'cart') renderCloud(); });
  es.addEventListener('connection', e => { const c = JSON.parse(e.data); S.conn = c.sim_connected; renderHeader(); renderControls(); });
  es.addEventListener('ack', e => { const a = JSON.parse(e.data); if (a.state && S.status) S.status.state = a.state; renderControls(); });
  es.onerror = () => { S.conn = false; renderHeader(); renderControls(); };
}

async function init() {
  S.cfg = await (await fetch('/api/config')).json();
  const sp = $('speed');
  sp.innerHTML = S.cfg.speed.choices.map(c => `<option value="${c}">≤ ${c}×</option>`).join('') + (S.cfg.speed.allow_unthrottled ? '<option value="max">尽快 max</option>' : '');
  $('views').innerHTML = '视角 ' + Object.entries(S.cfg.presets).map(([k, p]) => `<button data-preset="${k}">${p.label}</button>`).join(' ');
  document.querySelectorAll('#views button').forEach(b => b.addEventListener('click', () => send('view', { preset: b.dataset.preset })));
  showPage(); renderAll(); connect();
  setInterval(() => { renderFrameInfo(); }, 500);
}
init();
