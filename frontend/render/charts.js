// The small charts: a value the gateway sent against pass time, a line per side, the time on screen marked. The values
// come from S.series (shell/samples.js); a dashed line is the limit fusion used. Hovering reads any time.
'use strict';

const SIDE_COLOUR = { left: 'var(--s1)', right: 'var(--s2)' };
// Lines of the instruments of one kind, coloured by side.
const sideLines = (type, prefix) => instruments(type).map(i => ({ name: `${prefix}.${i.id}`, label: Labels.sideLabel(i.side), colour: SIDE_COLOUR[i.side] || 'var(--ink)' }));
function axleLines(axle) {
  return ['left', 'right'].map(side => ({ name: `level.axle_${axle}_${side}`, label: Labels.sideLabel(side), colour: SIDE_COLOUR[side] }));
}
const one = name => () => [{ name, label: '', colour: 'var(--ink)' }];
const limitOf = type => { const f = Findings.fromFusion(S.fusion).find(x => x.type === type); return f ? f.threshold : null; };
const CHARTS = {
  heat: { title: 'Hottest', unit: '°C', digits: 1, lines: () => sideLines('thermal', 'heat') },
  sound: { title: 'Loudest', unit: 'dB', digits: 1, lines: () => sideLines('acoustic', 'sound') },
  speed: { title: 'Cart speed', unit: 'm/s', digits: 2, zero: true, lines: one('speed') },
  voxels: { title: 'Fused voxels', unit: '', digits: 0, zero: true, lines: one('voxels') },
  proc: { title: 'Fusion per scan', unit: 'ms', digits: 0, zero: true, lines: one('proc'), limit: () => S.fusion && S.fusion.budget_ms },
  latency: { title: 'Fusion delay', unit: 'ms', digits: 0, zero: true, lines: one('latency') },
  step: { title: 'Sim per step', unit: 'ms', digits: 0, zero: true, lines: one('step') },
};
// "level1": the sound level fusion measured at both ends of axle 1.
function chartSpec(key) {
  const m = /^level(\d+)$/.exec(key);
  return m ? { title: `Axle ${m[1]} sound`, unit: 'dB', digits: 1, lines: () => axleLines(m[1]), limit: () => limitOf('abnormal_sound') } : CHARTS[key];
}
// The axles whose sound level is measured, from fusion's own list of axle ends.
const levelCharts = () => [...new Set(Findings.axleEnds(S.fusion).map(e => /^axle_(\d+)_/.exec(e.name)[1]))].map(n => `level${n}`);

const chartHtml = key => `<div class="ct" data-chart="${key}"><div class="ct-h"><span>${esc(chartSpec(key).title)}</span><span class="r" data-now></span></div><div class="mini"><svg></svg></div></div>`;
// The span of pass time the charts cover: the cart's pass, which is when the instruments and fusion have something to say.
function chartSpan() {
  const first = Timeline.steps(S.phases, passEnd())[0];
  return first ? first.t1 : 1;
}
function readingHtml(spec, lines, t) {
  const parts = lines.map(l => [l, Series.at(S.series[l.name], t)]).filter(([, v]) => v !== null);
  if (!parts.length) return '<span class="dim">No data</span>';
  const text = v => (spec.digits ? v.toFixed(spec.digits) : fmtInt(Math.round(v)));
  return parts.map(([l, v]) => `${l.label ? `<i class="sw" style="background:${l.colour}"></i><span class="dim">${esc(l.label)}</span> ` : ''}<b>${text(v)}</b>`).join(' ') + ` <span class="dim">${spec.unit}</span>`;
}
function renderChart(el) {
  const spec = chartSpec(el.dataset.chart), lines = spec.lines(), box = el.querySelector('.mini');
  const w = box.clientWidth, h = box.clientHeight, t = simT(), end = chartSpan();
  put(el.querySelector('[data-now]'), readingHtml(spec, lines, t ?? end));
  if (!w || !h) return;
  const rows = lines.map(l => S.series[l.name] || []), limit = spec.limit ? spec.limit() : null;
  let hi = Math.max(Series.max(rows), limit ?? -Infinity);
  let lo = spec.zero ? 0 : -Series.max(rows.map(r => r.map(([a, v]) => [a, -v])));
  if (!Number.isFinite(hi)) { put(box.firstChild, ''); return; }
  if (!spec.zero) lo = Math.min(lo, limit ?? lo);
  if (hi - lo < 1e-6) hi = lo + 1;
  const x = v => 3 + (v / end) * (w - 6), y = v => h - 3 - ((v - lo) / (hi - lo)) * (h - 8);
  el.chartX = x; el.chartEnd = end;
  let svg = `<path d="M0 ${h - 0.5}H${w}" stroke="var(--line)"/>`;
  if (known(limit)) svg += `<path d="M0 ${y(limit).toFixed(1)}H${w}" stroke="var(--dim)" stroke-dasharray="4 4"/>`;
  for (const l of lines) svg += `<path d="${Series.path(S.series[l.name], x, y, end)}" fill="none" stroke="${l.colour}" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>`;
  if (t !== null) {
    const at = Math.min(t, end);
    if (t < end) svg += `<path d="M${x(at).toFixed(1)} 0V${h}" stroke="var(--acc)"/>`;
    for (const l of lines) {
      const v = Series.at(S.series[l.name], at);
      if (v !== null) svg += `<circle cx="${x(at).toFixed(1)}" cy="${y(v).toFixed(1)}" r="4" fill="${l.colour}" stroke="var(--pap)" stroke-width="2"/>`;
    }
  }
  put(box.firstChild, svg);
}
function renderCharts(root) { root.querySelectorAll('[data-chart]').forEach(renderChart); }

const chartTipEl = $('tip');
function showTip(e, html) {
  chartTipEl.hidden = !html;
  if (!html) return;
  put(chartTipEl, html);
  const w = chartTipEl.offsetWidth, h = chartTipEl.offsetHeight;
  chartTipEl.style.left = `${Math.max(8, e.clientX + 14 + w > window.innerWidth - 8 ? e.clientX - 14 - w : e.clientX + 14)}px`;
  chartTipEl.style.top = `${Math.max(8, e.clientY + 14 + h > window.innerHeight - 8 ? e.clientY - 14 - h : e.clientY + 14)}px`;
}
document.addEventListener('pointermove', e => {
  const box = e.target.closest && e.target.closest('.mini');
  if (!box) { if (chartTipEl.dataset.by === 'chart') { chartTipEl.dataset.by = ''; showTip(e, ''); } return; }
  const el = box.parentElement, r = box.getBoundingClientRect();
  if (!el.chartEnd) return;
  const t = Math.max(0, Math.min(el.chartEnd, ((e.clientX - r.left - 3) / (r.width - 6)) * el.chartEnd)), spec = chartSpec(el.dataset.chart);
  chartTipEl.dataset.by = 'chart';
  showTip(e, `${seconds(t, 2)}<br>${readingHtml(spec, spec.lines(), t)}`);
});

if (typeof module !== 'undefined') module.exports = { chartHtml, renderCharts, showTip };
