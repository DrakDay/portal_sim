// The Performance page's tables and labels: one row of statistics turned into one row of HTML.
//
// Every number here is computed elsewhere: the simulator and the gateway measure, and
// portal_core/profiling/analysis.py aggregates (docs/ENGINEERING_STANDARDS.md). This file formats.
'use strict';

const STACK_LABEL = {
  render: 'Render and engine', 'lidar.callback': 'LiDAR callback', 'rgb.callback': 'RGB callback', 'thermal.callback': 'Thermal callback',
  capture_check: 'Capture check', pose: 'Set pose', 'presentation.grab': 'View grab', other: 'Other',
};
const SPAN_LABEL = {
  'lidar.returns': 'LiDAR returns', 'lidar.queue_wait': 'LiDAR queue', 'lidar.publish': 'LiDAR publish',
  'thermal.synth': 'Thermal synthesis', 'thermal.write': 'Thermal write', 'thermal.preview': 'Thermal preview encode', 'thermal.backpressure': 'Thermal queue wait',
  'rgb.jpeg_encode': 'RGB preview encode', 'rgb.png_backpressure': 'RGB write wait', 'presentation.jpeg': 'View encode',
  'status.publish': 'Status publish', control: 'Control commands', pace_wait: 'Pacing wait', still_render: 'Still render', 'pass.write': 'Write pass',
  'fusion.process': 'Fusion per scan', 'fusion.cloud': 'Fusion cloud', 'fusion.add_frame': 'Camera frame into fusion',
  'fusion.new_epoch': 'Fusion new pass', 'fusion.queue_wait.scan': 'Fusion scan queue', 'fusion.queue_wait.frame': 'Fusion frame queue',
  'gw.lock_wait': 'Gateway lock wait', 'replay.prepare_wait': 'Replay prefetch wait',
};
const LATENCY_LABEL = {
  'scan.publish_to_gateway': 'Scan, simulator publish to gateway', 'scan.publish_to_fusion_result': 'Scan, simulator publish to fusion result',
  'fusion.scan_publish_to_sse': 'Fusion result, scan publish to browser push', 'scan.publish_to_sse': 'Scan preview, simulator publish to browser push',
  'frame.presentation.render_to_gateway': 'View, render to gateway', 'frame.presentation.render_to_sse': 'View, render to browser push',
  'frame.rgb.render_to_gateway': 'RGB, render to gateway', 'frame.rgb.render_to_sse': 'RGB, render to browser push',
  'frame.thermal.render_to_gateway': 'Thermal, synthesis to gateway', 'frame.thermal.render_to_sse': 'Thermal, synthesis to browser push',
  'status.publish_to_gateway': 'Status, publish to gateway', 'status.publish_to_sse': 'Status, publish to browser push',
  'frame.presentation.publish_to_gateway': 'View, publish after encoding to gateway', 'frame.rgb.publish_to_gateway': 'RGB, publish after encoding to gateway',
  'frame.thermal.publish_to_gateway': 'Thermal, publish after encoding to gateway', 'fusion.scan_publish_to_sse.fusion_cloud': 'Fusion cloud, scan publish to browser push',
  'scan.publish_to_sse.fusion_cloud': 'Fusion cloud, scan publish to browser push',
};
const spanLabel = n => SPAN_LABEL[n] || n.replace(/^gw\.message\./, 'Gateway handling ').replace(/^sse\.write\./, 'Push write ').replace(/^sse\.queue\./, 'Push queue ');
// seg.<path>.<segment> is one segment of a path, such as seg.presentation.sim.
const latencyLabel = n => {
  const [, path, part] = /^seg\.(\w+)\.(\w+)$/.exec(n) || [];
  if (!path) return LATENCY_LABEL[n] || n;
  return `${(PATH_INFO[path] || [path])[0]}, ${part === 'total' ? 'total' : SEGMENT_LABEL[part] || part}`;
};
const PROC_NAME = { sim: 'Simulator', gateway: 'Gateway' };

function perfAge() { return S.profile ? (performance.now() - S.profileAt) / 1000 : Infinity; }
function statCells(st, warnAt) {
  if (!st || !st.count) return '<td>—</td><td>—</td><td>—</td><td>—</td>';
  const lv = PerfLogic.level(st.p95, warnAt);
  return `<td>${st.count}</td><td>${fmt(st.p50, 1)}</td><td class="${lv}">${fmt(st.p95, 1)}</td><td>${fmt(st.max, 1)}</td>`;
}
// ---- shared tables (inputs are the statistics computed by sim / gateway / portal_core/profiling/analysis.py)
function stackTableHtml(stackMean) {
  const cfg = pp(), rows = PerfLogic.shares(stackMean, cfg.stack_keys);
  return '<tr><th>Part</th><th>Mean ms</th><th>Share</th></tr>' + rows.map(r =>
    `<tr><td><i class="sw" style="background:${esc(cfg.stack_colors[r.key])}"></i>${esc(STACK_LABEL[r.key] || r.key)}</td>` +
    `<td>${fmt(r.ms, 1)}</td><td class="share"><span class="bar" style="width:${(0.8 * Math.min(100, r.pct)).toFixed(1)}%"></span>${fmt(r.pct, 0)}%</td></tr>`).join('');
}
const partName = n => STACK_LABEL[n] || SPAN_LABEL[n] || (n === 'app_update' ? 'Render and engine' : n);
// The slowest updates and what they spent the time on. `ts` is there for a saved pass, and opens the chart at the update.
function slowTableHtml(rows) {
  if (!rows.length) return '<p class="dim">No simulator updates</p>';
  return '<table class="perf-table"><tr><th>Sim time</th><th>Took ms</th><th>Where it went</th></tr>' + rows.map(r =>
    `<tr ${r.ts ? `data-act="slow:${r.ts}" title="Show on the chart"` : ''}><td>${fmt(r.t, 3)} s</td><td>${fmt(r.ms, 1)}</td>` +
    `<td>${Object.entries(r.parts).sort((a, b) => b[1] - a[1]).slice(0, 4).map(([n, v]) => `${esc(partName(n))} ${fmt(v, 0)}`).join(', ')}</td></tr>`).join('') + '</table>';
}
function latencyTableHtml(lat, emptyText) {
  const rows = Object.entries(lat || {}).filter(([n]) => !n.startsWith('seg.')).sort(([a], [b]) => a.localeCompare(b));
  return rows.length
    ? '<tr><th>Path</th><th>Count</th><th>Median ms</th><th>95% ms</th><th>Max ms</th></tr>' + rows.map(([n, st]) =>
      `<tr title="${esc(n)}"><td>${esc(latencyLabel(n))}</td>${statCells(st, pp().latency_warn_p95_ms)}</tr>`).join('')
    : `<tr><td class="na">${emptyText}</td></tr>`;
}
// End-to-end delay: rows computed by the gateway (portal_core/profiling/live_stats.py latency_segments); drawn only
const PATH_INFO = {
  presentation: ['Simulator view', 'render to browser push'], rgb: ['Camera', 'render to browser push'], thermal: ['Thermal', 'synthesis to browser push'],
  fusion: ['Fusion result', 'scan publish to browser push'], fusion_cloud: ['Fusion cloud', 'scan publish to browser push'],
  scan: ['Scan preview', 'scan publish to browser push'], status: ['Status', 'publish to browser push'],
};
const SEG_GATEWAY_LABEL = { fusion: 'queue + fusion', fusion_cloud: 'fusion + cloud', scan: 'thinning and encoding' };
function segLabel(row, key) {
  if (key === 'sim') return row.path === 'thermal' ? 'preview encoding' : 'encoding';
  if (key === 'transport') return 'transport';
  if (key === 'gateway') return SEG_GATEWAY_LABEL[row.path] || 'gateway';
  return row.estimated && !row.segments.some(s => s.key === 'gateway') ? 'gateway + push' : 'push';
}
const SEGMENT_LABEL = { sim: 'in simulator', transport: 'transport', gateway: 'in gateway', push: 'push' };
function segmentsHtml(rows, raw, emptyText) {
  const cfg = pp();
  if (!rows || !rows.length) return `<p class="dim">${emptyText}</p>`;
  const max = Math.max(...rows.map(r => r.segments.reduce((s, g) => s + g.p50, 0)), 1e-6);
  const legend = cfg.segment_keys.map(k => `<span><i style="background:${esc(cfg.segment_colors[k])}"></i>${SEGMENT_LABEL[k] || k}</span>`).join('');
  const body = rows.map(r => {
    const [name, small] = PATH_INFO[r.path] || [r.path, ''], level = PerfLogic.level(r.total.p95, cfg.latency_warn_p95_ms);
    const bar = r.segments.map(g => `<i style="width:${(g.p50 / max) * 100}%;background:${esc(cfg.segment_colors[g.key])}" title="${esc(segLabel(r, g.key))}, 95% within ${fmt(g.p95, 1)} ms"></i>`).join('');
    const parts = r.segments.map(g => `${esc(segLabel(r, g.key))} ${fmt(g.p50, 1)}`).join(', ');
    return `<tr title="${r.count} messages${r.estimated ? ', segments estimated by subtracting cumulative times' : ''}"><td>${esc(name)}<small>${esc(small)}</small></td>` +
      `<td><div class="seg-bar">${bar}</div><div class="seg-parts">${parts}</div></td><td>${fmt(r.total.p50, 1)}</td><td class="${level}">${fmt(r.total.p95, 1)}</td></tr>`;
  }).join('');
  return `<div class="legend">${legend}</div><table class="perf-table seg-table"><tr><th>Data</th><th>Median per segment, ms</th><th>Total median</th><th>Total 95%</th></tr>${body}</table>` +
    `<details><summary class="dim">Raw timing of each path</summary><table class="perf-table">${latencyTableHtml(raw, 'None')}</table></details>`;
}
// rows: [[process label, span name, stats]]; spans already shown in the composition are left out
function spansTableHtml(rows) {
  const cfg = pp();
  const keep = rows.filter(([proc, n]) => !(proc === PROC_NAME.sim && (cfg.stack_keys.includes(n) || n === 'app_update' || n === 'step'))
    && !/^sse\.(write|queue)\.(health|ack|meta|profile)$/.test(n));
  keep.sort((a, b) => (b[2].mean || 0) * (b[2].count || 0) - (a[2].mean || 0) * (a[2].count || 0));
  return keep.length
    ? '<tr><th>Process</th><th>Step</th><th>Count</th><th>Median ms</th><th>95% ms</th><th>Max ms</th></tr>' + keep.map(([proc, n, st]) =>
      `<tr title="${esc(n)}"><td>${proc}</td><td>${esc(spanLabel(n))}</td>${statCells(st)}</tr>`).join('')
    : '<tr><td class="na">—</td></tr>';
}
function legendHtml() {
  const cfg = pp();
  return cfg.stack_keys.map(key => `<span><i style="background:${esc(cfg.stack_colors[key])}"></i>${esc(STACK_LABEL[key] || key)}</span>`).join('');
}

// Two passes side by side. Slower or larger is worse for everything but the speed.
const COMPARE_LABEL = { rtf_wall: 'Sim speed, pacing included', rtf_steps: 'Sim speed, steps only', step_ms_p50: 'Step median ms', step_ms_p95: 'Step 95% ms' };
const COMPARE_ROWS = 20;
function deltaCell(a, b, higherIsBetter = false) {
  if (!known(a) || !known(b)) return '<td>—</td>';
  const d = b - a, worse = higherIsBetter ? d < 0 : d > 0;
  return `<td class="${d === 0 ? '' : worse ? 'up' : 'down'}">${d >= 0 ? '+' : ''}${fmt(d, 2)}${a ? `, ${d >= 0 ? '+' : ''}${((d / a) * 100).toFixed(0)}%` : ''}</td>`;
}
function compareHtml(c, all) {
  if (!c) return '<p class="dim">Reading</p>';
  const row = (name, a, b, digits, higher, title = '') => `<tr title="${esc(title)}"><td>${esc(name)}</td><td>${fmt(a, digits)}</td><td>${fmt(b, digits)}</td>${deltaCell(a, b, higher)}</tr>`;
  const spans = c.rows.filter(r => r.a_count && r.b_count && !/^sse\.(write|queue)\.(health|ack|meta|profile)$/.test(r.name))
    .sort((x, y) => Math.abs((y.b_p95 || 0) - (y.a_p95 || 0)) - Math.abs((x.b_p95 || 0) - (x.a_p95 || 0)));
  const more = spans.length - COMPARE_ROWS;
  return `<table class="perf-table"><tr><th></th><th>${esc(passTime(c.a.pass_id) || c.a.session)}</th><th>${esc(passTime(c.b.pass_id) || c.b.session)}</th><th>Difference</th></tr>` +
    Object.entries(c.sim).map(([k, [a, b]]) => row(COMPARE_LABEL[k] || k, a, b, 2, k.startsWith('rtf'))).join('') +
    Object.entries(c.gpu_memory_peak_mib).map(([n, v]) => row(`Peak GPU memory MiB, ${n}`, v.a, v.b, 0)).join('') +
    '<tr><th>Steps, 95% ms, largest difference first</th></tr>' + (all ? spans : spans.slice(0, COMPARE_ROWS)).map(r =>
      row(r.kind === 'latency' ? latencyLabel(r.name) : `${PROC_NAME[r.process] || r.process}, ${spanLabel(r.name)}`, r.a_p95, r.b_p95, 1, false, r.name)).join('') + '</table>' +
    (more > 0 ? `<button class="gb" data-act="compareall">${all ? 'Only the largest differences' : `${more} more`}</button>` : '');
}

if (typeof module !== 'undefined') module.exports = {
  STACK_LABEL, SPAN_LABEL, LATENCY_LABEL, PATH_INFO, PROC_NAME,
  spanLabel, latencyLabel, perfAge, statCells,
  stackTableHtml, slowTableHtml, compareHtml, latencyTableHtml, segLabel, segmentsHtml, spansTableHtml, legendHtml,
};
