// 性能 page helpers (2026-12-16): layout of the per-update stacked chart and display classification of the
// statistics the simulator and the gateway computed (portal_core/profiling/live_stats.py). Nothing is measured or averaged
// here: the numbers are drawn as received. Pure functions; tested under Node (tests/unit/frontend/logic/test_perf_logic.py).
'use strict';
const PerfLogic = (() => {
  // Rounded-up axis maximum: 1, 2, 2.5 or 5 times a power of ten.
  function niceCeil(v) {
    if (!(v > 0) || !Number.isFinite(v)) return 1;
    const p = Math.pow(10, Math.floor(Math.log10(v)));
    for (const m of [1, 2, 2.5, 5, 10]) if (v <= m * p + 1e-9) return m * p;
    return 10 * p;
  }

  // One bar per update: it ends at its end time and is as wide as the wall time the update took, so the chart reads as
  // a timeline; segments stack the parts in `keys` order from the bottom. Live: ages (right edge = now).
  // series: { age_s: [], ms: [], sim_t: [], stack: { key: [] } }; returns [{ i, x, w, h, segs: [{ key, y, h }] }].
  function stackBars(series, keys, o) {
    if (!series || !series.ms || !series.ms.length) return [];
    const t_s = series.age_s.map(a => -a);
    return stackBarsRange({ ...series, t_s }, keys, { x0: -o.windowS, x1: 0, width: o.width, height: o.height, yMax: o.yMax });
  }

  // Same layout over an explicit time range [x0, x1] (s): series.t_s are the update end times (history view).
  function stackBarsRange(series, keys, o) {
    if (!series || !series.ms || !series.ms.length || !(o.x1 > o.x0)) return [];
    const { x0: r0, x1: r1, width, height, yMax } = o;
    const sx = width / (r1 - r0), sy = height / yMax;
    const out = [];
    for (let i = 0; i < series.ms.length; i++) {
      const end = series.t_s[i], ms = series.ms[i];
      const x1 = (end - r0) * sx, x0 = (end - ms / 1e3 - r0) * sx;
      if (x1 < 0 || x0 > width) continue;
      const left = Math.max(0, x0), w = Math.max(1, Math.min(width, x1) - left);
      let y = height;
      const segs = [];
      for (const k of keys) {
        const v = ((series.stack || {})[k] || [])[i] || 0;
        if (v <= 0) continue;
        const h = Math.min(y, v * sy);
        y -= h;
        segs.push({ key: k, y, h });
      }
      out.push({ i, x: left, w, h: Math.min(height, ms * sy), segs });
    }
    return out;
  }

  // Index of the bar under canvas x (nearest one within tolerance px), or -1.
  function hitBar(bars, x, tolerance = 3) {
    let best = -1, bestD = Infinity;
    for (const b of bars) {
      const d = x < b.x ? b.x - x : x > b.x + b.w ? x - (b.x + b.w) : 0;
      if (d < bestD) { bestD = d; best = b.i; }
    }
    return bestD <= tolerance ? best : -1;
  }

  // 'warn' when a value exceeds its configured threshold, 'ok' when below, '' when unknown.
  function level(v, threshold) {
    if (v === null || v === undefined || Number.isNaN(+v) || !(threshold > 0)) return '';
    return +v > threshold ? 'warn' : 'ok';
  }

  // Page state from the last 'profile' event and its age (s): none (never received), stale, live.
  function freshness(payload, ageS, staleAfterS) {
    if (!payload) return 'none';
    return ageS > staleAfterS ? 'stale' : 'live';
  }

  // Share of each part in the mean update (percent of the mean step time; parts are disjoint by construction).
  function shares(stackMean, keys) {
    const total = keys.reduce((s, k) => s + (stackMean[k] || 0), 0);
    return keys.map(k => ({ key: k, ms: stackMean[k] || 0, pct: total > 0 ? (100 * (stackMean[k] || 0)) / total : 0 }));
  }

  // History chart view range: zoom by `factor` (< 1 = in) about the fraction `at` (0..1) of the current range, kept
  // inside [lo, hi] and no narrower than minSpan; pan by ds seconds, clamped.
  function zoomRange(r, at, factor, lo, hi, minSpan) {
    const span = Math.min(hi - lo, Math.max(minSpan, (r[1] - r[0]) * factor));
    const c = r[0] + at * (r[1] - r[0]);
    let a = c - at * span;
    a = Math.max(lo, Math.min(hi - span, a));
    return [a, a + span];
  }
  function panRange(r, ds, lo, hi) {
    const span = r[1] - r[0];
    const a = Math.max(lo, Math.min(hi - span, r[0] + ds));
    return [a, a + span];
  }

  // Axis ticks (s) for a range: about `target` ticks on a 1/2/5 step.
  function ticks(r0, r1, target = 8) {
    const raw = (r1 - r0) / target;
    if (!(raw > 0)) return [];
    const p = Math.pow(10, Math.floor(Math.log10(raw)));
    const step = [1, 2, 5, 10].map(m => m * p).find(s => s >= raw) || 10 * p;
    const digits = Math.max(0, -Math.floor(Math.log10(step) + 1e-9));
    const out = [];
    for (let k = Math.ceil(r0 / step - 1e-9); k * step <= r1 + 1e-9; k++) out.push(Number((k * step).toFixed(digits)));
    return out;
  }

  return { niceCeil, stackBars, stackBarsRange, hitBar, level, freshness, shares, zoomRange, panRange, ticks };
})();
if (typeof module !== 'undefined') module.exports = PerfLogic;
