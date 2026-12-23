// Performance: how long the simulator and the gateway take. Live shows the last seconds as the gateway reports them; a saved pass
// is read back through /api/profiles (backend/profile_history.py). Both are the same statistics in one shape (perfData),
// so the page draws them the same way. Tables are in pages/perf_tables.js, the chart in render/stack_chart.js.
'use strict';

// sel: null for Live, or { session, pass }. range: the seconds the chart shows.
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
    ? s.passes.map(p => [perfKey({ session: s.session, pass: p.pass_id }), `${passTime(p.pass_id)}${known(p.duration_s) ? `, ${fmt(p.duration_s, 0)} s` : ''}`])
    : [[perfKey({ session: s.session }), `${sessionTime(s)}, no pass${s.processes.includes('sim') ? '' : ', gateway only'}`]]));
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
  if (v.sel) return v.detail ? { data: savedPerf(v.detail) } : { text: v.error ? `Cannot read: ${v.error}` : 'Reading' };
  const fresh = PerfLogic.freshness(S.profile, perfAge(), cfg.stale_after_s);
  if (fresh !== 'none') return { data: livePerf(), stale: fresh === 'stale' };
  return { text: 'No performance data now. Turn on "Record performance" when you start an inspection, or pick an earlier recording above.' };
}

const PERF_TABS = [['stack', 'Step breakdown'], ['slow', 'Slowest updates'], ['lat', 'End-to-end delay'], ['span', 'Threads']];
function perfTable(d) {
  switch (perfView.tab) {
    case 'slow': return slowTableHtml(d.slowest);
    case 'lat': return segmentsHtml(d.segments, d.latency, 'This recording did not go through the gateway, so there is no such data');
    case 'span': return `<table class="perf-table">${spansTableHtml(Object.entries(d.spans).flatMap(([proc, s]) => Object.entries(s).map(([n, st]) => [PROC_NAME[proc] || proc, n, st])))}</table>`;
    case 'cmp': return compareHtml(perfView.compare, perfView.all);
    default: return d.stack ? `<table class="perf-table">${stackTableHtml(d.stack)}</table>` : '<p class="dim">No simulator updates</p>';
  }
}
function perfKpis(d) {
  const cfg = pp(), ms = v => (known(v) ? `${fmt(v, 0)} ms` : '—'), gb = v => (known(v) ? `${fmt(v / 1024, 1)} GB` : '—'), s = d.step || {};
  const pass = t => (d.missionLoop ? `Pass ${t}` : t.charAt(0).toUpperCase() + t.slice(1));
  return [[pass('step median'), ms(s.p50)], [pass('step 95%'), ms(s.p95), PerfLogic.level(s.p95, cfg.step_warn_p95_ms)], [pass('slowest step'), ms(s.max)],
    ...(d.missionLoop ? [['Re-inspection step median', ms(d.missionLoop.step_ms.p50)], ['Re-inspection step 95%', ms(d.missionLoop.step_ms.p95), PerfLogic.level(d.missionLoop.step_ms.p95, cfg.step_warn_p95_ms)]] : []),
    ['GPU load', known(d.gpu) ? `${fmt(d.gpu, 0)}%` : '—'], ['GPU memory', gb(d.memory)], ['Simulator memory', gb(d.rss)]]
    .map(([k, v, level]) => `<div class="${level === 'warn' ? 'warn' : ''}" ${level === 'warn' ? `title="Over ${cfg.step_warn_p95_ms} ms"` : ''}><span class="dim">${k}</span><b>${v}</b></div>`).join('');
}
// Live: the speed of what runs now. Saved: the pass and, when the robot went out, the mission (a recording made before
// 2026-12-23 kept no sim time for the mission, so its speed is unknown).
function perfTitle(d) {
  if (!d) return 'Performance';
  const x = v => `${fmt(v, 2)}× real time`;
  const y = v => (known(v) ? `${fmt(v, 2)}×` : 'not recorded');
  if (d.missionLoop) return `Sim speed: pass ${y(d.rtf)}, re-inspection ${y(d.missionLoop.rtf_wall)}`;
  return known(d.rtf) ? `${d.mission ? 'Re-inspecting, ' : ''}sim speed ${x(d.rtf)}` : 'Performance';
}
function renderPerf() {
  const v = perfView;
  if (!v.list) loadPerfList();
  const now = perfNow(), d = now.data, choices = perfChoices(), cur = perfKey(v.sel), nameOfKey = k => (choices.find(c => c[0] === k) || [k, k])[1];
  $('perf-title').textContent = perfTitle(d);
  $('perf-state').textContent = (now.stale ? 'Data stopped updating' : !v.sel && d ? `Last ${fmt(pp().window_s, 0)} s`
    : '') + (v.reading ? '  Reading earlier recordings' : '');
  putMenus($('perf-menus'), menuHtml('perf', v.sel ? nameOfKey(cur) : 'Live', choicesHtml('perf', [['', 'Live'], ...choices], cur)) +
    (v.sel && v.detail ? menuHtml('compare', v.compareSel ? `Compare ${nameOfKey(perfKey(v.compareSel))}` : 'Compare',
      choicesHtml('compare', [['', 'No comparison'], ...choices.filter(([k]) => k !== cur)], perfKey(v.compareSel))) +
      `<a class="gb" href="/api/profiles/trace?${perfQuery(v.sel)}" download title="Opens in Perfetto">Download trace</a>` : ''));
  $('page-perf').classList.toggle('none', !d);
  if (!d) { put($('page-perf').querySelector('.empty'), `<h2>${v.sel ? '' : 'No performance data'}</h2><p>${esc(now.text)}</p>`); return; }
  put($('perf-legend'), `Time per simulator update (ms)${d.missionLoop || d.mission ? ', re-inspection on the light band' : ''}${legendHtml()}`);
  const span = d.x[1] - d.x[0];
  drawStackChart(d.series, d.x[0], d.x[1], { dim: now.stale, emptyText: isReplay() && !v.sel ? 'A replay has no simulator updates. Pick an earlier recording at the top right.' : 'No simulator updates in this period', ticks: v.sel ? 10 : 5,
    tickLabel: t => (v.sel ? `${fmt(t, span < 3 ? 1 : 0)} s` : t > -1e-9 ? 'now' : `${fmt(-t, 0)} s ago`) });
  put($('perf-kpis'), perfKpis(d));
  put($('perf-tabs'), segHtml('perftab', [...PERF_TABS, ...(v.compareSel ? [['cmp', 'Comparison']] : [])], v.tab));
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
