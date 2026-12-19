// Application frame shared by all pages: top bar, data-source switch (live or a recorded pass), timeline with
// seek, page switching.
'use strict';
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
  // The save choice is settled before a pass starts and cannot change once it is writing, so the box is
  // offered only where 'start' is, and shows what the running pass actually decided.
  const saveBox = $('save-pass');
  if (saveBox) {
    const live = S.cfg && S.cfg.source === 'live';
    const startable = !!a && a[0] === 'start';
    saveBox.disabled = S.pending || !S.conn || !live || !startable;
    const label = $('save-pass-label');
    if (label) {
      if (!live) label.title = '回放不写盘';
      else if (!startable) label.title = '保存与否在过车开始前决定；本次已在进行中';
      else label.title = '勾选后本次过车（含机器狗任务）写入 runs/；不勾只看不写盘';
    }
    if (!startable && S.status && typeof S.status.saving === 'boolean'
        && document.activeElement !== saveBox) saveBox.checked = S.status.saving;
  }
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
  S.page = ['sensors', 'robot', 'perf'].includes(hash) ? hash : 'fusion';
  $('page-fusion').hidden = S.page !== 'fusion';
  $('page-sensors').hidden = S.page !== 'sensors';
  $('page-robot').hidden = S.page !== 'robot';
  $('page-perf').hidden = S.page !== 'perf';
  document.querySelectorAll('.tab').forEach(a => a.classList.toggle('active', a.dataset.page === S.page));
  syncSubscriptions();
  scheduleAll();
}
window.addEventListener('hashchange', showPage);
function openSensor(id) { focusSensor(id); }
