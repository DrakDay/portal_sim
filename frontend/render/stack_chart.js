// The stacked per-update time chart of the 性能 page, and its hover tooltip.
//
// Split out of pages/perf_page.js in Commit 5.2 (2026-12-20). Both display modes draw it -- 实时 from
// the latest profile event, 历史记录 from a saved session -- so it takes the series and the axis range
// rather than reading either mode's state, and keeps one bar list per chart for the hover test.
//
// The series is what the profiler measured: `t_s` are update END times in seconds. Nothing here
// recomputes a duration.
'use strict';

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

if (typeof module !== 'undefined') module.exports = { perfCharts, drawStackChart, chartTip };
