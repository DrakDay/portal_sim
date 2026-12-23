// The 性能 page's tables and labels: one row of statistics turned into one row of HTML.
//
// Every number here is computed elsewhere: the simulator and the gateway measure, and
// portal_core/profiling/analysis.py aggregates (docs/ENGINEERING_STANDARDS.md). This file formats.
'use strict';

const STACK_LABEL = {
  render: '渲染与引擎', 'lidar.callback': 'LiDAR 回调', 'rgb.callback': 'RGB 回调', 'thermal.callback': '热像回调',
  capture_check: '采集检查', pose: '设置位姿', 'presentation.grab': '仿真画面抓取', other: '其他',
};
const SPAN_LABEL = {
  'lidar.returns': 'LiDAR 回波处理', 'lidar.queue_wait': 'LiDAR 排队', 'lidar.publish': 'LiDAR 发布',
  'thermal.synth': '热像合成', 'thermal.write': '热像写盘', 'thermal.preview': '热像预览编码', 'thermal.backpressure': '热像队列等待',
  'rgb.jpeg_encode': 'RGB 预览编码', 'rgb.png_backpressure': 'RGB 写盘等待', 'presentation.jpeg': '仿真画面编码',
  'status.publish': '状态发布', control: '控制命令', pace_wait: '限速等待', still_render: '静帧渲染', 'pass.write': '写出一遍',
  'fusion.process': '融合每圈', 'fusion.cloud': '融合点云', 'fusion.add_frame': '相机帧进融合',
  'fusion.new_epoch': '融合新一遍', 'fusion.queue_wait.scan': '融合扫描排队', 'fusion.queue_wait.frame': '融合帧排队',
  'gw.lock_wait': '网关等锁', 'replay.prepare_wait': '回放等预取',
};
const LATENCY_LABEL = {
  'scan.publish_to_gateway': '扫描，从仿真发布到网关', 'scan.publish_to_fusion_result': '扫描，从仿真发布到融合结果',
  'fusion.scan_publish_to_sse': '融合结果，从扫描发布到推送浏览器', 'scan.publish_to_sse': '扫描预览，从仿真发布到推送浏览器',
  'frame.presentation.render_to_gateway': '仿真画面，从渲染到网关', 'frame.presentation.render_to_sse': '仿真画面，从渲染到推送浏览器',
  'frame.rgb.render_to_gateway': 'RGB，从渲染到网关', 'frame.rgb.render_to_sse': 'RGB，从渲染到推送浏览器',
  'frame.thermal.render_to_gateway': '热像，从合成完成到网关', 'frame.thermal.render_to_sse': '热像，从合成完成到推送浏览器',
  'status.publish_to_gateway': '状态，从发布到网关', 'status.publish_to_sse': '状态，从发布到推送浏览器',
  'frame.presentation.publish_to_gateway': '仿真画面，从编码后发布到网关', 'frame.rgb.publish_to_gateway': 'RGB，从编码后发布到网关',
  'frame.thermal.publish_to_gateway': '热像，从编码后发布到网关', 'fusion.scan_publish_to_sse.fusion_cloud': '融合点云，从扫描发布到推送浏览器',
  'scan.publish_to_sse.fusion_cloud': '融合点云，从扫描发布到推送浏览器',
};
const spanLabel = n => SPAN_LABEL[n] || n.replace(/^gw\.message\./, '网关处理 ').replace(/^sse\.write\./, '推送写出 ').replace(/^sse\.queue\./, '推送排队 ');
// seg.<path>.<segment> is one segment of a path, such as seg.presentation.sim.
const latencyLabel = n => {
  const [, path, part] = /^seg\.(\w+)\.(\w+)$/.exec(n) || [];
  if (!path) return LATENCY_LABEL[n] || n;
  return `${(PATH_INFO[path] || [path])[0]}，${part === 'total' ? '合计' : SEGMENT_LABEL[part] || part}`;
};
const PROC_NAME = { sim: '仿真', gateway: '网关' };

function perfAge() { return S.profile ? (performance.now() - S.profileAt) / 1000 : Infinity; }
function statCells(st, warnAt) {
  if (!st || !st.count) return '<td>—</td><td>—</td><td>—</td><td>—</td>';
  const lv = PerfLogic.level(st.p95, warnAt);
  return `<td>${st.count}</td><td>${fmt(st.p50, 1)}</td><td class="${lv}">${fmt(st.p95, 1)}</td><td>${fmt(st.max, 1)}</td>`;
}
// ---- shared tables (inputs are the statistics computed by sim / gateway / portal_core/profiling/analysis.py)
function stackTableHtml(stackMean) {
  const cfg = pp(), rows = PerfLogic.shares(stackMean, cfg.stack_keys);
  return '<tr><th>组成</th><th>平均 ms</th><th>占比</th></tr>' + rows.map(r =>
    `<tr><td><i class="sw" style="background:${esc(cfg.stack_colors[r.key])}"></i>${esc(STACK_LABEL[r.key] || r.key)}</td>` +
    `<td>${fmt(r.ms, 1)}</td><td class="share"><span class="bar" style="width:${(0.8 * Math.min(100, r.pct)).toFixed(1)}%"></span>${fmt(r.pct, 0)}%</td></tr>`).join('');
}
const partName = n => STACK_LABEL[n] || SPAN_LABEL[n] || (n === 'app_update' ? '渲染与引擎' : n);
// The slowest updates and what they spent the time on. `ts` is there for a saved pass, and opens the chart at the update.
function slowTableHtml(rows) {
  if (!rows.length) return '<p class="dim">没有仿真更新</p>';
  return '<table class="perf-table"><tr><th>仿真时间</th><th>用时 ms</th><th>用在哪里</th></tr>' + rows.map(r =>
    `<tr ${r.ts ? `data-act="slow:${r.ts}" title="在图上看"` : ''}><td>${fmt(r.t, 3)} 秒</td><td>${fmt(r.ms, 1)}</td>` +
    `<td>${Object.entries(r.parts).sort((a, b) => b[1] - a[1]).slice(0, 4).map(([n, v]) => `${esc(partName(n))} ${fmt(v, 0)}`).join('，')}</td></tr>`).join('') + '</table>';
}
function latencyTableHtml(lat, emptyText) {
  const rows = Object.entries(lat || {}).filter(([n]) => !n.startsWith('seg.')).sort(([a], [b]) => a.localeCompare(b));
  return rows.length
    ? '<tr><th>路径</th><th>次数</th><th>中位数 ms</th><th>95% ms</th><th>最大 ms</th></tr>' + rows.map(([n, st]) =>
      `<tr title="${esc(n)}"><td>${esc(latencyLabel(n))}</td>${statCells(st, pp().latency_warn_p95_ms)}</tr>`).join('')
    : `<tr><td class="na">${emptyText}</td></tr>`;
}
// 端到端延迟: rows computed by the gateway (portal_core/profiling/live_stats.py latency_segments); drawn only
const PATH_INFO = {
  presentation: ['仿真画面', '从渲染到推给浏览器'], rgb: ['相机', '从渲染到推给浏览器'], thermal: ['热像', '从合成到推给浏览器'],
  fusion: ['融合结果', '从扫描发布到推给浏览器'], fusion_cloud: ['融合点云', '从扫描发布到推给浏览器'],
  scan: ['扫描预览', '从扫描发布到推给浏览器'], status: ['状态', '从发布到推给浏览器'],
};
const SEG_GATEWAY_LABEL = { fusion: '排队 + 融合', fusion_cloud: '融合 + 生成点云', scan: '抽稀与编码' };
function segLabel(row, key) {
  if (key === 'sim') return row.path === 'thermal' ? '预览编码' : '编码';
  if (key === 'transport') return '传输';
  if (key === 'gateway') return SEG_GATEWAY_LABEL[row.path] || '网关处理';
  return row.estimated && !row.segments.some(s => s.key === 'gateway') ? '网关 + 推送' : '推送';
}
const SEGMENT_LABEL = { sim: '仿真内', transport: '传输', gateway: '网关内', push: '推送' };
function segmentsHtml(rows, raw, emptyText) {
  const cfg = pp();
  if (!rows || !rows.length) return `<p class="dim">${emptyText}</p>`;
  const max = Math.max(...rows.map(r => r.segments.reduce((s, g) => s + g.p50, 0)), 1e-6);
  const legend = cfg.segment_keys.map(k => `<span><i style="background:${esc(cfg.segment_colors[k])}"></i>${SEGMENT_LABEL[k] || k}</span>`).join('');
  const body = rows.map(r => {
    const [name, small] = PATH_INFO[r.path] || [r.path, ''], level = PerfLogic.level(r.total.p95, cfg.latency_warn_p95_ms);
    const bar = r.segments.map(g => `<i style="width:${(g.p50 / max) * 100}%;background:${esc(cfg.segment_colors[g.key])}" title="${esc(segLabel(r, g.key))}，95% 在 ${fmt(g.p95, 1)} ms 内"></i>`).join('');
    const parts = r.segments.map(g => `${esc(segLabel(r, g.key))} ${fmt(g.p50, 1)}`).join('，');
    return `<tr title="${r.count} 条消息${r.estimated ? '，各段由累计时间相减得到' : ''}"><td>${esc(name)}<small>${esc(small)}</small></td>` +
      `<td><div class="seg-bar">${bar}</div><div class="seg-parts">${parts}</div></td><td>${fmt(r.total.p50, 1)}</td><td class="${level}">${fmt(r.total.p95, 1)}</td></tr>`;
  }).join('');
  return `<div class="legend">${legend}</div><table class="perf-table seg-table"><tr><th>数据</th><th>各段中位数 ms</th><th>合计中位数</th><th>合计 95%</th></tr>${body}</table>` +
    `<details><summary class="dim">每条路径的原始计时</summary><table class="perf-table">${latencyTableHtml(raw, '没有')}</table></details>`;
}
// rows: [[process label, span name, stats]]; spans already shown in the composition are left out
function spansTableHtml(rows) {
  const cfg = pp();
  const keep = rows.filter(([proc, n]) => !(proc === '仿真' && (cfg.stack_keys.includes(n) || n === 'app_update' || n === 'step'))
    && !/^sse\.(write|queue)\.(health|ack|meta|profile)$/.test(n));
  keep.sort((a, b) => (b[2].mean || 0) * (b[2].count || 0) - (a[2].mean || 0) * (a[2].count || 0));
  return keep.length
    ? '<tr><th>进程</th><th>环节</th><th>次数</th><th>中位数 ms</th><th>95% ms</th><th>最大 ms</th></tr>' + keep.map(([proc, n, st]) =>
      `<tr title="${esc(n)}"><td>${proc}</td><td>${esc(spanLabel(n))}</td>${statCells(st)}</tr>`).join('')
    : '<tr><td class="na">—</td></tr>';
}
function legendHtml() {
  const cfg = pp();
  return cfg.stack_keys.map(key => `<span><i style="background:${esc(cfg.stack_colors[key])}"></i>${esc(STACK_LABEL[key] || key)}</span>`).join('');
}

// Two passes side by side. Slower or larger is worse for everything but the speed.
const COMPARE_LABEL = { rtf_wall: '仿真速度，含限速', rtf_steps: '仿真速度，只算每步', step_ms_p50: '每步中位数 ms', step_ms_p95: '每步 95% ms' };
const COMPARE_ROWS = 20;
function deltaCell(a, b, higherIsBetter = false) {
  if (!known(a) || !known(b)) return '<td>—</td>';
  const d = b - a, worse = higherIsBetter ? d < 0 : d > 0;
  return `<td class="${d === 0 ? '' : worse ? 'up' : 'down'}">${d >= 0 ? '+' : ''}${fmt(d, 2)}${a ? `，${d >= 0 ? '+' : ''}${((d / a) * 100).toFixed(0)}%` : ''}</td>`;
}
function compareHtml(c, all) {
  if (!c) return '<p class="dim">正在读取</p>';
  const row = (name, a, b, digits, higher, title = '') => `<tr title="${esc(title)}"><td>${esc(name)}</td><td>${fmt(a, digits)}</td><td>${fmt(b, digits)}</td>${deltaCell(a, b, higher)}</tr>`;
  const spans = c.rows.filter(r => r.a_count && r.b_count && !/^sse\.(write|queue)\.(health|ack|meta|profile)$/.test(r.name))
    .sort((x, y) => Math.abs((y.b_p95 || 0) - (y.a_p95 || 0)) - Math.abs((x.b_p95 || 0) - (x.a_p95 || 0)));
  const more = spans.length - COMPARE_ROWS;
  return `<table class="perf-table"><tr><th></th><th>${esc(passTime(c.a.pass_id) || c.a.session)}</th><th>${esc(passTime(c.b.pass_id) || c.b.session)}</th><th>差</th></tr>` +
    Object.entries(c.sim).map(([k, [a, b]]) => row(COMPARE_LABEL[k] || k, a, b, 2, k.startsWith('rtf'))).join('') +
    Object.entries(c.gpu_memory_peak_mib).map(([n, v]) => row(`显存最高 MiB，${n}`, v.a, v.b, 0)).join('') +
    '<tr><th>环节，95% ms，差得最多的在前</th></tr>' + (all ? spans : spans.slice(0, COMPARE_ROWS)).map(r =>
      row(r.kind === 'latency' ? latencyLabel(r.name) : `${PROC_NAME[r.process] || r.process}，${spanLabel(r.name)}`, r.a_p95, r.b_p95, 1, false, r.name)).join('') + '</table>' +
    (more > 0 ? `<button class="gb" data-act="compareall">${all ? '只看差得最多的' : `还有 ${more} 项`}</button>` : '');
}

if (typeof module !== 'undefined') module.exports = {
  STACK_LABEL, SPAN_LABEL, LATENCY_LABEL, PATH_INFO, PROC_NAME,
  spanLabel, latencyLabel, perfAge, statCells,
  stackTableHtml, slowTableHtml, compareHtml, latencyTableHtml, segLabel, segmentsHtml, spansTableHtml, legendHtml,
};
