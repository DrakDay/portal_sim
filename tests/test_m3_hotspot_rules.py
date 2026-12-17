"""M3 hotspot rules (user decision 2026-12-14): apparent rise threshold, minimum size, part association + candidates."""
import json
import shutil
import subprocess
import sys
import unittest
from fnmatch import fnmatchcase
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from fusion.voxel_grid import voxel_keys  # noqa: E402
from fusion.thermal.hotspots import detect_hotspots  # noqa: E402
from portal_core.sensors import thermal as th  # noqa: E402
from portal_core.config import load_config  # noqa: E402

CFG = load_config(environ={}).as_dict()
HOT = CFG['fusion']['thermal']['hotspot']
PARTS = CFG['fusion']['thermal']['nominal_parts']
EV = lambda idx: dict(streams=['thermal_left'], frame_seqs=[1], t_first=1.0, t_last=1.0)  # noqa: E731


def emissivity_of(part_name: str) -> float:
    """temperatures.yaml cart part rule of a fault part (first matching rule, as synth/thermal_parts.py)."""
    for rule in CFG['temperatures']['cart_parts']:
        if any(fnmatchcase(part_name, m) for m in rule['match']):
            return float(rule['emissivity'])
    raise KeyError(part_name)


def cloud(n_hot: int, hot_c: float, cool_c: float = 26.8, centre=(0.5, 0.0, 0.1)):
    """n_hot connected voxels at hot_c next to a large cool background (median = cool_c)."""
    hot = np.array([[centre[0] + 0.01 * i, centre[1], centre[2]] for i in range(n_hot)])
    cool = np.array([[-0.3 + 0.01 * (i % 40), -0.3, 0.01 * (i // 40)] for i in range(400)])
    pts = np.vstack([hot, cool]) + 0.005                     # voxel centres
    med = np.array([hot_c] * n_hot + [cool_c] * len(cool), np.float32)
    return np.column_stack([pts, np.zeros(len(pts))]), voxel_keys(pts, 0.01), med


def detect(rows, keys, med, **over):
    return detect_hotspots(rows, keys, med, med, np.ones(len(med), bool), hotspot_cfg=dict(HOT, **over),
                           nominal_parts=PARTS, cart_center_x=0.0, evidence_fn=EV)


class ApparentRise(unittest.TestCase):
    def test_threshold_admits_the_smallest_configured_fault(self):
        """apparent_rise_c <= emissivity(part) x smallest true delta_c of every configured fault type."""
        faults = CFG['temperatures']['faults']
        need = {}
        for kind, f in faults.items():
            part = f['parts'][0].format(axle=1, side='left')
            need[kind] = emissivity_of(part) * float(f['delta_c'][0])
        self.assertLessEqual(HOT['apparent_rise_c'], min(need.values()), need)

    def test_wheel_16c_true_rise_is_detected_on_the_apparent_rise(self):
        """+16.1 C true on a wheel (emissivity 0.85) is about +13.7 C apparent: detected at 12, not at 15."""
        rise = 16.1 * emissivity_of('wheel_1_left')
        rows, keys, med = cloud(HOT['min_voxels'] + 5, 26.8 + rise)
        self.assertEqual(len(detect(rows, keys, med)), 1)
        self.assertEqual(len(detect(rows, keys, med, apparent_rise_c=15.0)), 0)   # old placeholder threshold


class MinimumSize(unittest.TestCase):
    def test_leak_fragments_below_min_voxels_are_dropped(self):
        n = HOT['min_voxels']
        for size, expect in ((n - 1, 0), (n, 1)):
            rows, keys, med = cloud(size, 60.0)
            self.assertEqual(len(detect(rows, keys, med)), expect, size)
        self.assertGreaterEqual(n, 11)           # batch2: leak fragments up to 10 voxels (fusion.yaml comment)


class PartAssociation(unittest.TestCase):
    def test_bearing_inside_wheel_hub_wins_and_wheel_is_a_candidate(self):
        bearing = next(p for p in PARTS if p['name'] == 'bearing_1_left')
        part, dist, cands = th.associate_part_candidates(bearing['xyz_m'], PARTS, HOT['max_part_distance_m'])
        self.assertEqual((part, dist), ('bearing_1_left', 0.0))
        self.assertEqual([c['name'] for c in cands], ['wheel_1_left'])
        self.assertEqual(th.associate_part(bearing['xyz_m'], PARTS, HOT['max_part_distance_m']), ('bearing_1_left', 0.0))

    def test_wheel_face_outside_the_bearing_is_the_wheel(self):
        wheel = next(p for p in PARTS if p['name'] == 'wheel_1_right')
        c = np.asarray(wheel['xyz_m']) + np.array([0.0, 0.0, 0.09])          # rim, outside the bearing sphere
        part, dist, cands = th.associate_part_candidates(c, PARTS, HOT['max_part_distance_m'])
        self.assertEqual((part, dist, cands), ('wheel_1_right', 0.0, []))

    def test_outside_all_volumes_nearest_surface_with_nearby_candidates(self):
        part, dist, cands = th.associate_part_candidates([0.0, 0.0, 0.26], PARTS, HOT['max_part_distance_m'])
        self.assertEqual((part, dist, cands), (None, None, []))

    def test_hotspot_record_carries_candidates_and_validates(self):
        bearing = next(p for p in PARTS if p['name'] == 'bearing_2_right')
        rows, keys, med = cloud(HOT['min_voxels'] + 2, 70.0, centre=bearing['xyz_m'])
        rows[:, 0] -= 0.01 * (HOT['min_voxels'] + 2) / 2                    # centroid on the bearing centre
        hs = detect(rows, voxel_keys(rows[:, :3], 0.01), med)
        self.assertEqual(hs[0]['part'], 'bearing_2_right')
        self.assertEqual([c['name'] for c in hs[0]['part_candidates']], ['wheel_2_right'])
        th.validate_hotspot(hs[0])
        legacy = {k: v for k, v in hs[0].items() if k != 'part_candidates'}  # older recordings: field absent
        th.validate_hotspot(legacy)


class ViewerCandidates(unittest.TestCase):
    def test_label_lists_candidates(self):
        node = shutil.which('node')
        if node is None:
            raise unittest.SkipTest('node not on PATH (optional test dependency for viewer JS unit tests)')
        script = r"""
const L = require(process.argv[1]);
const h = {id: 0, part: 'bearing_1_left', side: 'left', t_peak_c: 70, t_stat_c: 69, delta_c: 42, n_voxels: 80,
           t_reference_c: 27, state: 'candidate', part_candidates: [{name: 'wheel_1_left', distance_m: 0, centre_distance_m: 0.06}]};
const a = L.formatHotspotLabel(h);
const b = L.formatHotspotLabel(Object.assign({}, h, {part_candidates: undefined}));
console.log(JSON.stringify({a, b}));
"""
        p = subprocess.run([node, '-e', script, str(ROOT / 'frontend' / 'logic' / 'fusion_logic.js')], capture_output=True, text=True,
                           encoding='utf-8', check=True)
        r = json.loads(p.stdout)
        self.assertEqual(r['a']['candidates'], ['wheel_1_left'])
        self.assertIn('alt: wheel_1_left', r['a']['detailLine'])
        self.assertEqual(r['b']['candidates'], [])
        self.assertNotIn('alt:', r['b']['detailLine'])


if __name__ == '__main__':
    unittest.main()
