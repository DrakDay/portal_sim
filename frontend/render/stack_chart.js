// The time every simulator update took, stacked by its parts, and what hovering it shows (Performance page).
//
// The series is what the profiler measured: `t_s` are the ends of the updates in seconds. Nothing is recomputed here.
'use strict';

const stackChart = { bars: [], hover: -1, series: null, layout: null };
const STACK_PAD = { left: 48, right: 8, top: 10, bottom: 24 };
// opts: emptyText, dim (the numbers are old), ticks, tickLabel(t).
// series.phase[i] is 'mission' for an update while the robot is out (absent in older data: all pass).
const isMission = (s, i) => Boolean(s && s.phase && s.phase[i] === 'mission');
function drawStackChart(series, x0, x1, opts) {
  const cfg = pp(), ch = stackChart, el = $('perf-chart'), msg = $('perf-chart-msg'), [W, H, dpr] = fitCanvas(el);
  if (!W || !H) return;
  const ctx = el.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);
  ch.series = series;
  msg.hidden = Boolean(series && series.ms.length);
  if (!msg.hidden) { msg.textContent = opts.emptyText; ch.bars = []; ch.layout = null; return; }
  const { left, top } = STACK_PAD, w = W - left - STACK_PAD.right, h = H - top - STACK_PAD.bottom;
  const visible = series.ms.filter((_, i) => series.t_s[i] >= x0 && series.t_s[i] - series.ms[i] / 1e3 <= x1);
  const yMax = PerfLogic.niceCeil(Math.max(cfg.step_warn_p95_ms, ...(visible.length ? visible : [1])) * 1.05);
  const bars = PerfLogic.stackBars(series, cfg.stack_keys, { x0, x1, width: w, height: h, yMax });
  ch.bars = bars.map(b => ({ ...b, x: b.x + left }));
  ch.layout = { left, w };
  ctx.font = `12px ${themeColour('--font')}`;
  ctx.fillStyle = themeColour('--dim'); ctx.strokeStyle = themeColour('--line'); ctx.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const y = top + h - (h * i) / 4;
    ctx.beginPath(); ctx.moveTo(left, y + 0.5); ctx.lineTo(left + w, y + 0.5); ctx.stroke();
    ctx.fillText(`${Math.round((yMax * i) / 4)}`, 4, y + 4);
  }
  for (const t of PerfLogic.ticks(x0, x1, opts.ticks || 8)) {
    const x = left + ((t - x0) / (x1 - x0)) * w;
    ctx.fillText(opts.tickLabel(t), Math.min(left + w - 30, Math.max(left, x - 12)), top + h + 17);
  }
  // The robot's updates stand on a light band, so where the mission starts and ends shows at a glance.
  // One band per unbroken run of mission updates: per bar, the gaps between bars would stripe it.
  ctx.fillStyle = themeColour('--line'); ctx.globalAlpha = 0.5;
  let run = null;
  for (const b of [...bars, null]) {
    if (b && isMission(series, b.i)) { run = run ? [run[0], b.x + b.w] : [b.x, b.x + b.w]; continue; }
    if (run) { ctx.fillRect(left + run[0], top, run[1] - run[0], h); run = null; }
  }
  ctx.globalAlpha = opts.dim ? 0.45 : 1;
  for (const b of bars) {
    for (const part of b.segs) {
      ctx.fillStyle = cfg.stack_colors[part.key];
      ctx.fillRect(left + b.x, top + part.y, Math.max(1, b.w - (b.w > 3 ? 1 : 0)), part.h);
    }
    if (b.i === ch.hover) { ctx.strokeStyle = themeColour('--ink'); ctx.strokeRect(left + b.x + 0.5, top + h - b.h + 0.5, Math.max(1, b.w - 1), b.h); }
  }
  ctx.globalAlpha = 1;
  // The configured limit of one update.
  const y = top + h - (cfg.step_warn_p95_ms / yMax) * h;
  ctx.setLineDash([4, 4]); ctx.strokeStyle = themeColour('--ink');
  ctx.beginPath(); ctx.moveTo(left, y + 0.5); ctx.lineTo(left + w, y + 0.5); ctx.stroke();
  ctx.setLineDash([]);
}
// Show the update under the pointer; `redraw` runs when another one is marked.
function stackChartHover(e, labelOf, redraw) {
  const ch = stackChart, s = ch.series, cfg = pp();
  const i = e ? PerfLogic.hitBar(ch.bars, e.clientX - $('perf-chart').getBoundingClientRect().left) : -1;
  const head = i < 0 || !s ? '' : `${isMission(s, i) ? 'Re-inspection, ' : ''}${known(s.sim_t[i]) ? `sim ${fmt(s.sim_t[i], 3)} s, ` : ''}took ${fmt(s.ms[i], 1)} ms`;
  if (e) showTip(e, i < 0 || !s ? '' : `<b>${head}</b>` + cfg.stack_keys.filter(k => s.stack[k][i] > 0.05)
    .map(k => `<div><i class="sw" style="background:${esc(cfg.stack_colors[k])}"></i>${esc(labelOf(k))} ${fmt(s.stack[k][i], 1)}</div>`).join(''));
  if (ch.hover !== i) { ch.hover = i; redraw(); }
}

if (typeof module !== 'undefined') module.exports = { stackChart, drawStackChart, stackChartHover };
