// 性能: how long the simulator and the gateway take. 实时 shows the last seconds as the gateway reports them; a saved pass
// is read back through /api/profiles (backend/profile_history.py). Both are the same statistics in one shape (perfData),
// so the page draws them the same way. Tables are in pages/perf_tables.js, the chart in render/stack_chart.js.
'use strict';

// sel: null for 实时, or { session, pass }. range: the seconds the chart shows.
const perfView = { list: null, reading: false, error: null, sel: undefined, detail: null, range: null, compareSel: null, compare: null, all: false, tab: 'stack' };
const perfKey = s => (s ? `${s.session}|${s.pass || ''}` : '');
const perfSel = key => { const [session, pass] = key.split('|'); return session ? { session, pass: pass || null } : null; };
const perfQuery = (s, a = 'session', b = 'pass') => `${a}=${encodeURIComponent(s.session)}&${b}=${encodeURIComponent(s.pass || '')}`;
const sessionTime = s => {
  if (!(s.start_us > 0)) return s.session;
  const d = new Date(s.start_us / 1000), p = v => String(v).padStart(2, '0');
  return `${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
};
// Every saved pass, and the whole session where it holds no pass: [key, name].
function perfChoices() {
  return ((perfView.list && perfView.list.sessions) || []).flatMap(s => (s.passes.length
    ? s.passes.map(p => [perfKey({ session: s.session, pass: p.pass_id }), `${passTime(p.pass_id)}${known(p.duration_s) ? `，${fmt(p.duration_s, 0)} 秒` : ''}`])
    : [[perfKey({ session: s.session }), `${sessionTime(s)}，没有过车${s.processes.includes('sim') ? '' : '，只有网关'}`]]));
}
async function loadPerfList() {
  const v = perfView;
  v.list = { sessions: [] }; v.reading = true;
  try { v.list = await getJson('/api/profiles'); v.error = null; } catch (e) { v.error = e.message; }
  v.reading = false;
  // A replayed pass opens with its own timing when it was recorded.
  if (v.sel === undefined) {
    const own = isReplay() && perfChoices().find(([k]) => k.endsWith(`|${S.cfg.replay_pass}`));
    v.sel = null;
    if (own) openPerf(own[0]);
  }
  schedule('page');
}
// Where the chart of a saved pass ends: at its last update, the robot's mission included.
const perfEnd = d => Math.max(d.series.t_s.length ? d.series.t_s[d.series.t_s.length - 1] : d.duration_s, 0.001);
async function openPerf(key) {
  const v = perfView, sel = perfSel(key);
  Object.assign(v, { sel, detail: null, error: null, compareSel: null, compare: null });
  if (v.tab === 'cmp') v.tab = 'stack';
  schedule('page');
  if (!sel) return;
  try {
    const d = await getJson(`/api/profiles/detail?${perfQuery(sel)}`);
    if (perfKey(v.sel) !== key) return;                              // another one was chosen meanwhile
    v.detail = d; v.range = [0, perfEnd(d)];
  } catch (e) { v.error = e.message; }
  schedule('page');
}
ACTIONS.perf = key => { closeMenus(); openPerf(key); };
ACTIONS.compare = async key => {
  const v = perfView;
  closeMenus();
  v.compareSel = perfSel(key); v.compare = null;
  if (!v.compareSel) { if (v.tab === 'cmp') v.tab = 'stack'; schedule('page'); return; }
  v.tab = 'cmp'; schedule('page');
  try { v.compare = await getJson(`/api/profiles/compare?${perfQuery(v.sel, 'a', 'a_pass')}&${perfQuery(v.compareSel, 'b', 'b_pass')}`); } catch (e) { v.error = e.message; }
  schedule('page');
};
ACTIONS.perftab = t => { perfView.tab = t; schedule('page'); };
ACTIONS.compareall = () => { perfView.all = !perfView.all; schedule('page'); };
// Zoom the chart to one slow update.
ACTIONS.slow = ts => {
  const d = perfView.detail, t = (+ts - d.t0_us) / 1e6;
  perfView.range = PerfLogic.zoomRange([t - 1, t + 1], 0.5, 1, 0, perfEnd(d), 0.2);
  schedule('page');
};

// ---- one shape for both sources:
// { rtf, step: {p50, p95, max, mean}, series, x: [x0, x1], stack, slowest: [{t, ms, parts, ts}], segments, latency, spans, gpu, memory, rss }
const peak = (counters, group, name, stat) => Math.max(...Object.values(counters).map(c => (c && c[group] && c[group][name] && c[group][name][stat]) ?? -Infinity));
const finite = v => (Number.isFinite(v) ? v : null);
function livePerf() {
  const p = S.profile, sim = p.sim, gw = p.gateway, st = sim && sim.steps, gpu = ((sim && sim.counters) || (gw && gw.counters) || {}).gpu0, proc = sim && sim.counters && sim.counters.process;
  return {
    rtf: st ? st.rtf : null, mission: Boolean(st && st.phase === 'mission'), step: st ? st.ms : null, series: st ? { ...st.series, t_s: st.series.age_s.map(a => -a) } : null, x: [-pp().window_s, 0],
    stack: st ? st.stack_mean_ms : null, slowest: st ? [{ t: st.slowest.sim_t, ms: st.slowest.ms, parts: st.slowest.parts }] : [],
    segments: gw && gw.segments, latency: (gw && gw.latency) || {}, spans: { sim: (sim && sim.spans) || {}, gateway: (gw && gw.spans) || {} },
    gpu: gpu ? gpu.last.util_pct : null, memory: gpu ? gpu.last.memory_used_mib : null, rss: proc ? proc.last.rss_mib : null,
  };
}
function savedPerf(d) {
  const m = d.summary, sim = m.sim, c = m.counters;
  return {
    rtf: sim ? sim.rtf_wall : null, step: sim ? sim.step_ms : null, missionLoop: m.mission || null, series: d.series, x: perfView.range, stack: d.series.ms.length ? d.series.stack_mean_ms : null,
    slowest: sim ? sim.slowest.map(r => ({ t: r.sim_t, ms: r.dur_ms, parts: r.children, ts: r.ts })) : [],
    segments: d.segments, latency: Object.assign({}, ...Object.values(m.latency)), spans: m.spans,
    gpu: finite(peak(c, 'gpu0', 'util_pct', 'mean')), memory: finite(peak(c, 'gpu0', 'memory_used_mib', 'max')), rss: finite(peak({ sim: c.sim }, 'process', 'rss_mib', 'max')),
  };
}
// What the page shows now: { data } or { text } saying why there is nothing.
function perfNow() {
  const v = perfView, cfg = pp();
  if (v.sel) return v.detail ? { data: savedPerf(v.detail) } : { text: v.error ? `读不到：${v.error}` : '正在读取' };
  const fresh = PerfLogic.freshness(S.profile, perfAge(), cfg.stale_after_s);
  if (fresh !== 'none') return { data: livePerf(), stale: fresh === 'stale' };
  return { text: '现在没有性能数据。新建巡检时打开“性能记录”，或者在上面选一次以前的记录。' };
}

const PERF_TABS = [['stack', '每步的组成'], ['slow', '最慢的更新'], ['lat', '端到端延迟'], ['span', '线程']];
function perfTable(d) {
  switch (perfView.tab) {
    case 'slow': return slowTableHtml(d.slowest);
    case 'lat': return segmentsHtml(d.segments, d.latency, '这段记录没有经过网关，没有这项数据');
    case 'span': return `<table class="perf-table">${spansTableHtml(Object.entries(d.spans).flatMap(([proc, s]) => Object.entries(s).map(([n, st]) => [PROC_NAME[proc] || proc, n, st])))}</table>`;
    case 'cmp': return compareHtml(perfView.compare, perfView.all);
    default: return d.stack ? `<table class="perf-table">${stackTableHtml(d.stack)}</table>` : '<p class="dim">没有仿真更新</p>';
  }
}
function perfKpis(d) {
  const cfg = pp(), ms = v => (known(v) ? `${fmt(v, 0)} ms` : '—'), gb = v => (known(v) ? `${fmt(v / 1024, 1)} GB` : '—'), s = d.step || {};
  const pass = d.missionLoop ? '过车' : '';
  return [[`${pass}每步中位数`, ms(s.p50)], [`${pass}每步 95%`, ms(s.p95), PerfLogic.level(s.p95, cfg.step_warn_p95_ms)], [`${pass}最慢一步`, ms(s.max)],
    ...(d.missionLoop ? [['复检每步中位数', ms(d.missionLoop.step_ms.p50)], ['复检每步 95%', ms(d.missionLoop.step_ms.p95), PerfLogic.level(d.missionLoop.step_ms.p95, cfg.step_warn_p95_ms)]] : []),
    ['显卡占用', known(d.gpu) ? `${fmt(d.gpu, 0)}%` : '—'], ['显存', gb(d.memory)], ['仿真内存', gb(d.rss)]]
    .map(([k, v, level]) => `<div class="${level === 'warn' ? 'warn' : ''}" ${level === 'warn' ? `title="超过 ${cfg.step_warn_p95_ms} ms"` : ''}><span class="dim">${k}</span><b>${v}</b></div>`).join('');
}
// Live: the speed of what runs now. Saved: the pass and, when the robot went out, the mission (a recording made before
// 2026-12-23 kept no sim time for the mission, so its speed is unknown).
function perfTitle(d) {
  if (!d) return '性能';
  const x = v => `实时的 ${fmt(v, 2)} 倍`;
  const y = v => (known(v) ? `${fmt(v, 2)} 倍` : '未记录');
  if (d.missionLoop) return `仿真速度：过车 ${y(d.rtf)}，复检 ${y(d.missionLoop.rtf_wall)}`;
  return known(d.rtf) ? `${d.mission ? '复检中，' : ''}仿真速度是${x(d.rtf)}` : '性能';
}
function renderPerf() {
  const v = perfView;
  if (!v.list) loadPerfList();
  const now = perfNow(), d = now.data, choices = perfChoices(), cur = perfKey(v.sel), nameOfKey = k => (choices.find(c => c[0] === k) || [k, k])[1];
  $('perf-title').textContent = perfTitle(d);
  $('perf-state').textContent = (now.stale ? '数据已经停止更新' : !v.sel && d ? `最近 ${fmt(pp().window_s, 0)} 秒`
    : '') + (v.reading ? '　正在读取以前的记录' : '');
  putMenus($('perf-menus'), menuHtml('perf', v.sel ? nameOfKey(cur) : '实时', choicesHtml('perf', [['', '实时'], ...choices], cur)) +
    (v.sel && v.detail ? menuHtml('compare', v.compareSel ? `对比 ${nameOfKey(perfKey(v.compareSel))}` : '对比',
      choicesHtml('compare', [['', '不对比'], ...choices.filter(([k]) => k !== cur)], perfKey(v.compareSel))) +
      `<a class="gb" href="/api/profiles/trace?${perfQuery(v.sel)}" download title="可以在 Perfetto 里打开">下载 trace</a>` : ''));
  $('page-perf').classList.toggle('none', !d);
  if (!d) { put($('page-perf').querySelector('.empty'), `<h2>${v.sel ? '' : '没有性能数据'}</h2><p>${esc(now.text)}</p>`); return; }
  put($('perf-legend'), `每次仿真更新的耗时（ms）${d.missionLoop || d.mission ? '，浅色底是复检' : ''}${legendHtml()}`);
  const span = d.x[1] - d.x[0];
  drawStackChart(d.series, d.x[0], d.x[1], { dim: now.stale, emptyText: isReplay() && !v.sel ? '回放时没有仿真更新。在右上角选一次以前的记录。' : '这段时间没有仿真更新', ticks: v.sel ? 10 : 5,
    tickLabel: t => (v.sel ? `${fmt(t, span < 3 ? 1 : 0)} 秒` : t > -1e-9 ? '现在' : `${fmt(-t, 0)} 秒前`) });
  put($('perf-kpis'), perfKpis(d));
  put($('perf-tabs'), segHtml('perftab', [...PERF_TABS, ...(v.compareSel ? [['cmp', '对比']] : [])], v.tab));
  put($('perf-table'), perfTable(d));
}

// ---- the chart: hover, and zoom and move in a saved pass
const perfChart = $('perf-chart');
let perfDrag = null;
const drawPerf = () => schedule('page');
perfChart.addEventListener('mousemove', e => {
  const L = stackChart.layout;
  if (!perfDrag || !L) { stackChartHover(e, k => STACK_LABEL[k] || k, drawPerf); return; }
  const move = -((e.clientX - perfDrag.x) / L.w) * (perfDrag.range[1] - perfDrag.range[0]);
  perfView.range = PerfLogic.panRange(perfDrag.range, move, 0, perfEnd(perfView.detail));
  drawPerf();
});
perfChart.addEventListener('mouseleave', e => { showTip(e, ''); stackChartHover(null, null, drawPerf); });
perfChart.addEventListener('mousedown', e => { if (perfView.detail) perfDrag = { x: e.clientX, range: [...perfView.range] }; e.preventDefault(); });
window.addEventListener('mouseup', () => { perfDrag = null; });
perfChart.addEventListener('wheel', e => {
  const d = perfView.detail, L = stackChart.layout;
  if (!d || !L) return;
  e.preventDefault();
  const at = Math.max(0, Math.min(1, (e.clientX - perfChart.getBoundingClientRect().left - L.left) / L.w));
  perfView.range = PerfLogic.zoomRange(perfView.range, at, Math.exp(e.deltaY * 0.0015), 0, perfEnd(d), 0.2);
  drawPerf();
}, { passive: false });
perfChart.addEventListener('dblclick', () => { const d = perfView.detail; if (d) { perfView.range = [0, perfEnd(d)]; drawPerf(); } });
