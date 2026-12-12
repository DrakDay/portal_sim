"""M1 tests without Isaac Sim. Run: python -m unittest discover -s tests  (works under pytest too)."""
from __future__ import annotations

import ast
import json
import sys
import tempfile
import threading
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from portal_core import LIDAR_DTYPE, LidarProfile, LivePublisher, LiveSource, Run, RunWriter, select_points  # noqa: E402
from portal_core.config import load_config  # noqa: E402
from fusion.online import OnlineLidarFusion  # noqa: E402

NATIVE_EL = list(np.linspace(44.5, -44.5, 128))


class Boundaries(unittest.TestCase):
    """PROJECT_STRUCTURE §1: only sim/ and tools/ touch Isaac; fusion and portal_core never read truth."""

    def test_no_isaac_and_no_truth_outside_sim(self):
        for pkg in ('portal_core', 'fusion', 'evaluation'):
            for f in (ROOT / pkg).glob('*.py') if (ROOT / pkg).exists() else []:
                tree = ast.parse(f.read_text(encoding='utf-8'))
                mods = {n.module or '' for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
                mods |= {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
                self.assertFalse({m for m in mods if m.split('.')[0] in ('isaacsim', 'omni', 'pxr', 'carb')}, f)
                # writer.py is the generation-side truth writer; truth.py is the truth module for evaluation and
                # allowlisted diagnostics (tests/test_boundaries.py keeps fusion and the observation readers off it).
                if pkg != 'evaluation' and f.name not in ('writer.py', 'truth.py'):
                    src = f.read_text(encoding='utf-8')
                    docs = {id(n.value) for n in ast.walk(tree) if isinstance(n, ast.Expr) and isinstance(n.value, ast.Constant)}
                    for code in [n.value for n in ast.walk(tree)
                                 if isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in docs]:
                        self.assertNotIn('truth/', code, f)
                        self.assertNotIn('labels.json', code, f)
                    self.assertNotIn("'truth'", src, f)


def synthetic_run(root: Path, scans: dict) -> Run:
    w = RunWriter(root)
    dev = dict(kind='lidar', native_channels=128, scan_period_ns=100_000_000, emitter_elevation_deg_attr=NATIVE_EL,
               ring_elevation_deg=NATIVE_EL)
    for stream, items in scans.items():
        for t0, pts in items:
            w.write_lidar_scan(stream, pts, t0, t0 + 0.1, {})
    w.write_truth('cart_trajectory.csv', 't,cart_x\n')
    eye = np.eye(4).tolist()
    w.finish(dict(streams={s: dict(kind='lidar') for s in scans}, devices={s: dev for s in scans},
                  calibration={s: dict(sensor_to_portal=eye) for s in scans}, plan=dict(secret=1)))
    return Run(w.dir)


def points(xyz, t, ring=0):
    p = np.zeros(len(xyz), LIDAR_DTYPE)
    p['x'], p['y'], p['z'] = xyz.T
    p['t'], p['ring'] = t, ring
    return p


class RunIO(unittest.TestCase):
    def test_roundtrip_and_allowlist(self):
        with tempfile.TemporaryDirectory() as d:
            a = points(np.ones((5, 3)), np.arange(5) * 0.01 + 1.0)
            run = synthetic_run(Path(d), {'lidar_left': [(1.0, a)], 'lidar_right': [(1.0, a)]})
            self.assertEqual(run.lidar_streams, ['lidar_left', 'lidar_right'])
            self.assertNotIn('plan', run.manifest)                    # generation-only keys are hidden
            got = list(run.iter_scans())
            self.assertEqual(len(got), 2)
            self.assertEqual(got[0]['points'].dtype, LIDAR_DTYPE)
            self.assertEqual(got[0]['points']['t'].dtype, np.float64)


class Profile(unittest.TestCase):
    def test_uniform_64_from_128_and_min_range(self):
        prof = LidarProfile(64, 0.5, tuple(NATIVE_EL))
        kept = prof.kept_rings()
        self.assertEqual(len(kept), 64)
        self.assertTrue(np.all(np.diff(kept) == 2))                   # every other beam of a monotonic table
        xyz = np.array([[0.3, 0, 0], [1.0, 0, 0], [1.0, 0, 0]])
        p = points(xyz, np.zeros(3), ring=0)
        p['ring'] = [kept[0], kept[0], kept[0] + 1]
        out = select_points(p, prof)
        self.assertEqual(len(out), 1)                                 # too close / thinned ring dropped


class Live(unittest.TestCase):
    def test_roundtrip(self):
        pub = LivePublisher('127.0.0.1', 0, queue_scans=4)
        port = pub.server.getsockname()[1]
        pub.set_meta(dict(pass_id='pass_test', calibration={}, devices={}, plan=dict(secret=1)))
        got = []
        def consume():
            src = LiveSource('127.0.0.1', port, connect_timeout_s=10)
            got.append(src.manifest)
            got.extend(src.iter_scans())
        th = threading.Thread(target=consume)
        th.start()
        self.assertTrue(pub.wait_for_subscriber(10))
        pts = points(np.random.default_rng(0).normal(size=(100, 3)), np.linspace(0, 0.1, 100))
        pub.publish_scan('lidar_left', dict(t_start=0.0, t_end=0.1), pts)
        pub.close()
        th.join(10)
        self.assertEqual(got[0]['pass_id'], 'pass_test')
        self.assertNotIn('plan', got[0])
        self.assertEqual(len(got), 2)
        np.testing.assert_array_equal(got[1]['points'], pts)

    def test_rejects_non_local_bind(self):
        with self.assertRaises(ValueError):
            LivePublisher('0.0.0.0', 0, 4)


class OnlineFusion(unittest.TestCase):
    def test_speed_and_length_of_synthetic_cart(self):
        """Rigid 0.8 m point body passing at 0.3 m/s, seen by two sensors; each scan sees a moving window of it."""
        rng = np.random.default_rng(1)
        body = np.c_[rng.uniform(-0.4, 0.4, 6000), rng.choice([-0.45, 0.45], 6000) + rng.normal(0, 0.002, 6000),
                     np.round(rng.uniform(0.02, 0.26, 6000) / 0.02) * 0.02]
        body = body[(np.abs(body[:, 0] % 0.1) > 0.02)]               # periodic gaps give structure to register on
        v, x0, scans = 0.3, -0.8, {'lidar_left': [], 'lidar_right': []}
        for k in range(30):
            t0 = 1.0 + 0.1 * k
            for side, sgn in (('lidar_left', 1), ('lidar_right', -1)):
                sel = body[body[:, 1] * sgn > 0]
                t = t0 + rng.uniform(0, 0.1, len(sel))
                xyz = sel.copy()
                xyz[:, 0] += x0 + v * (t - 1.0)
                vis = np.abs(xyz[:, 0]) < 0.6                         # field of view window fixed in the portal frame
                scans[side].append((t0, points(xyz[vis], t[vis], ring=0)))
        with tempfile.TemporaryDirectory() as d:
            run = synthetic_run(Path(d), scans)
            cfg = load_config().as_dict()
            lidar = dict(channels=128, min_range_m=0.0, rotation_hz=10)
            f = OnlineLidarFusion(run.manifest, lidar, cfg['fusion'], cfg['portal'], background=None)
            for s in run.iter_scans():
                f.process(s)
            vs = [r['v_est'] for r in f.results[10:] if r['v_est'] is not None]
            self.assertAlmostEqual(float(np.median(vs)), v, delta=0.01)
            cloud = f.cart_cloud()
            self.assertAlmostEqual(float(np.ptp(cloud[:, 0])), 0.8, delta=0.03)


if __name__ == '__main__':
    unittest.main()
