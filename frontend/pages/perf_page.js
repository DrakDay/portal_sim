// The 性能 page: which display mode is showing, and the events that switch between them.
//
// 实时 renders the latest profile event the gateway pushed; 历史记录 renders a saved session read back
// through /api/profiles (backend/profile_history.py). Both show the same tables (pages/perf_tables.js)
// and the same chart (render/stack_chart.js), from the same statistics; what differs is only where the
// numbers came from and how the page says so.
//
// Split in Commit 5.2 (2026-12-20): this file keeps the page's own state and leaves the rendering of a
// table or a chart to the two modules above.
'use strict';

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
      ? '回放模式下只有网关自身的数据：用 <code>python -m backend --replay … --profile</code> 启动网关。以前保存的记录在「历史记录」里。'
      : '还没有性能数据。在「融合视图」打开「实时仿真」面板，把<b>性能记录</b>设为「开」再启动仿真；' +
        '或用 <code>python -m backend --live --profile</code> 启动网关。统计只在开启记录时计算，默认关闭。以前保存的记录在「历史记录」里。';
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

// ---- 历史记录 (backend/profile_history.py over wip/data/profiles; statistics computed by portal_core/profiling/analysis.py)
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
