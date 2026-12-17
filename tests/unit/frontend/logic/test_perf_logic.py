"""frontend/logic/perf_logic.js under Node: layout and classification for the performance page."""
from __future__ import annotations

import unittest

from tests.fixtures.node import run_node
from tests.fixtures.repository import ROOT


class ViewerPerfLogic(unittest.TestCase):
    """Layout of the live charts and classification of the measurements."""

    def run_js(self, body: str):
        script = ("const P = require(process.argv[1]);\n" + body)
        return run_node(script, str(ROOT / 'frontend' / 'logic' / 'perf_logic.js'))

    def test_layout_and_classification(self):
        out = self.run_js(r"""
const keys = ['render', 'pose', 'other'];
const series = { age_s: [1.0, 0.1, 9.0], ms: [100, 50, 10], sim_t: [0.1, 0.2, 0.0],
                 stack: { render: [80, 40, 10], pose: [10, 0, 0], other: [10, 10, 0] } };
const bars = P.stackBars(series, keys, { windowS: 5, width: 500, height: 100, yMax: 200 });
console.log(JSON.stringify({
  bars, hit: P.hitBar(bars, 395), miss: P.hitBar(bars, 10),
  nice: [P.niceCeil(0), P.niceCeil(87), P.niceCeil(250), P.niceCeil(260), P.niceCeil(1.2)],
  lv: [P.level(300, 250), P.level(100, 250), P.level(null, 250), P.level(5, 0)],
  fresh: [P.freshness(null, 0, 3), P.freshness({}, 4, 3), P.freshness({}, 1, 3)],
  shares: P.shares({ render: 30, pose: 10, other: 0 }, keys),
}));
""")
        r = out                                                           # run_node returns the parsed JSON line
        bars = r['bars']
        self.assertEqual([b['i'] for b in bars], [0, 1])                   # the 9 s old update is outside the window
        b0 = bars[0]                                                      # ends 1 s ago, lasted 0.1 s, 100 px per s
        self.assertAlmostEqual(b0['x'], 390.0)
        self.assertAlmostEqual(b0['w'], 10.0)
        self.assertAlmostEqual(b0['h'], 50.0)
        self.assertEqual([s['key'] for s in b0['segs']], ['render', 'pose', 'other'])
        self.assertAlmostEqual(b0['segs'][0]['y'], 60.0)                  # stacked from the bottom
        self.assertAlmostEqual(b0['segs'][2]['y'] + b0['segs'][2]['h'], 55.0)
        self.assertEqual((r['hit'], r['miss']), (0, -1))
        self.assertEqual(r['nice'], [1, 100, 250, 500, 2])
        self.assertEqual(r['lv'], ['warn', 'ok', '', ''])
        self.assertEqual(r['fresh'], ['none', 'stale', 'live'])
        self.assertEqual([round(s['pct']) for s in r['shares']], [75, 25, 0])


class ViewerHistoryLogic(unittest.TestCase):
    def test_range_layout_zoom_pan_ticks(self):
        r = run_node(r"""
const P = require(process.argv[1]);
const s = { t_s: [1.0, 2.0, 10.0], ms: [100, 500, 50], sim_t: [0, 0, 0], stack: { render: [100, 500, 50] } };
console.log(JSON.stringify({
  bars: P.stackBarsRange(s, ['render'], { x0: 0, x1: 5, width: 500, height: 100, yMax: 1000 }),
  zin: P.zoomRange([0, 10], 0.5, 0.5, 0, 10, 0.2), zmin: P.zoomRange([4, 6], 0.5, 0.01, 0, 10, 0.2),
  zout: P.zoomRange([2, 4], 0.0, 100, 0, 10, 0.2), edge: P.zoomRange([0, 10], 1.0, 0.5, 0, 10, 0.2),
  pan: P.panRange([2, 4], 100, 0, 10), panl: P.panRange([2, 4], -1, 0, 10),
  ticks: P.ticks(0, 60, 8), small: P.ticks(1.0, 1.5, 5),
}));
""", str(ROOT / 'frontend' / 'logic' / 'perf_logic.js'))
        self.assertEqual([b['i'] for b in r['bars']], [0, 1])               # the update ending at 10 s is outside
        self.assertAlmostEqual(r['bars'][0]['x'], 90.0)
        self.assertAlmostEqual(r['bars'][0]['w'], 10.0)
        self.assertAlmostEqual(r['bars'][1]['x'], 150.0)                    # 1.5 s .. 2.0 s
        self.assertEqual(r['zin'], [2.5, 7.5])
        self.assertAlmostEqual(r['zmin'][1] - r['zmin'][0], 0.2)
        self.assertEqual(r['zout'], [0, 10])
        self.assertEqual(r['edge'], [5, 10])
        self.assertEqual((r['pan'], r['panl']), ([8, 10], [1, 3]))
        self.assertEqual(r['ticks'], [0, 10, 20, 30, 40, 50, 60])
        self.assertEqual(r['small'], [1.0, 1.1, 1.2, 1.3, 1.4, 1.5])
