// The history behind the small charts: values the gateway sent, kept against pass time for the pass that is open.
//
// The gateway sends the latest value only, so a chart starts when the page is opened. A replayed pass keeps its history
// when it is played again or a time is chosen, because the recording and its results are the same.
'use strict';

const Series = (() => {
  const SAME_T = 1e-6;                             // two samples closer than this are one sample

  const create = () => ({});
  // Values arrive almost in order; a jump back in a replay inserts or replaces.
  function push(store, name, t, v) {
    if (!Number.isFinite(t) || !Number.isFinite(v)) return;
    const rows = store[name] || (store[name] = []);
    let i = rows.length;
    while (i > 0 && rows[i - 1][0] > t + SAME_T) i--;
    if (i > 0 && Math.abs(rows[i - 1][0] - t) <= SAME_T) rows[i - 1][1] = v;
    else rows.splice(i, 0, [t, v]);
  }
  // The last value at or before t, or null.
  function at(rows, t) {
    if (!rows || !Number.isFinite(t)) return null;
    let lo = 0, hi = rows.length;
    while (lo < hi) { const m = (lo + hi) >> 1; if (rows[m][0] <= t + SAME_T) lo = m + 1; else hi = m; }
    return lo ? rows[lo - 1][1] : null;
  }
  // A step wider than this many typical steps is missing data, and the line is broken there.
  const GAP_STEPS = 6;
  function gapOf(rows) {
    if (rows.length < 3) return Infinity;
    const d = rows.slice(1).map((r, i) => r[0] - rows[i][0]).sort((a, b) => a - b);
    return GAP_STEPS * d[d.length >> 1];
  }
  // SVG path of the rows up to tMax, broken where data is missing.
  function path(rows, x, y, tMax = Infinity) {
    if (!rows || !rows.length) return '';
    const gap = gapOf(rows);
    let d = '', prev = null;
    for (const [t, v] of rows) {
      if (t > tMax) break;
      d += `${prev === null || t - prev > gap ? 'M' : 'L'}${x(t).toFixed(1)} ${y(v).toFixed(1)}`;
      prev = t;
    }
    return d;
  }
  const max = list => list.reduce((m, rows) => (rows || []).reduce((n, r) => Math.max(n, r[1]), m), -Infinity);

  return { create, push, at, path, max };
})();

if (typeof module !== 'undefined') module.exports = Series;
