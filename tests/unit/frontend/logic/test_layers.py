"""frontend/logic/layers.js under Node: the sound map as pixels."""
from __future__ import annotations

import unittest

from tests.fixtures.node import run_node
from tests.fixtures.repository import ROOT


class SoundMap(unittest.TestCase):
    def test_top_row_is_the_highest_z_and_the_left_array_sees_x_mirrored(self):
        script = r"""
const L = require(process.argv[1]);
const a = { nx: 3, nz: 2, x_m: [-1, 1], z_m: [0, 0.5], level_db: [50, 51, 52, 60, 61, 62] };
const red = m => { const p = L.soundMapRgba(a, [0, 100], m, v => [v, 0, 0]); return [0, 1, 2, 3, 4, 5].map(i => p[4 * i]); };
console.log(JSON.stringify({ plain: red(false), mirrored: red(true), peak: L.soundPeak(a) }));
"""
        r = run_node(script, str(ROOT / 'frontend' / 'logic' / 'layers.js'))
        self.assertEqual(r['plain'], [60, 61, 62, 50, 51, 52])
        self.assertEqual(r['mirrored'], [62, 61, 60, 52, 51, 50])
        self.assertEqual(r['peak'], dict(db=62, x=1, z=0.5))


if __name__ == '__main__':
    unittest.main()
