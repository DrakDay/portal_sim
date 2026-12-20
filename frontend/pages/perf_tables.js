// The 性能 page's tables and labels: one row of statistics turned into one row of HTML.
//
// Split out of pages/perf_page.js in Commit 5.2 (2026-12-20), which held the labels, the tables, the
// chart and the page frame at 450 lines. The two display modes -- 实时 and 历史记录 -- render the SAME
// tables from the same statistics, so they were already shared functions; they are now a file, and the
// page frame that decides which mode is showing is what remains in perf_page.js.
//
// Every number here is computed elsewhere: the simulator and the gateway measure, and
// portal_core/profiling/analysis.py aggregates (docs/ENGINEERING_STANDARDS.md). This file formats.
'use strict';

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

// ---- shared tables (inputs are the statistics computed by sim / gateway / portal_core/profiling/analysis.py)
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
// 端到端延迟（分段）: rows computed by the gateway (portal_core/profiling/live_stats.py latency_segments); drawn only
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

if (typeof module !== 'undefined') module.exports = {
  STACK_LABEL, SPAN_LABEL, LATENCY_LABEL, PATH_INFO, PROC_NAME,
  spanLabel, latencyLabel, perfAge, statCells, perfKpi,
  stackTableHtml, latencyTableHtml, segLabel, segmentsHtml, spansTableHtml, legendHtml,
};
