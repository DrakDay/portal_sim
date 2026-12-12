"""P3 capture layer (audits A4, A5, B5, B6): pure parts checked against frozen copies of the pre-P3 code (bc61d53).

The reference functions below are verbatim copies of the code they replaced, with the module-level LIVE / CAP / LIDAR
globals turned into arguments. They exist only to prove the refactor is behaviour-preserving; do not use elsewhere.
"""
from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from portal_core import LIDAR_DTYPE, RunWriter  # noqa: E402
from portal_core.config import ConfigError, load_config  # noqa: E402
from portal_core.truth import HitClasses, hit_prim_table, hits_name, load_hits, recorded_scene_paths  # noqa: E402
from sim.capture_plan import FLUSH_UPDATES, PassPlan, drive_pass  # noqa: E402
from sim.lidar_returns import RaycastContext, ReturnProcessor  # noqa: E402

# ---- frozen pre-P3 references -------------------------------------------------------------------------------------
GS_LABEL = '<unmapped: 3DGS or non-prim>'
REPLACED = ' [raycast]'


def reference_finalize(sc, side, stable_ids, LIVE, CAP, LIDAR):  # noqa: N803 - names as in pre-P3 sim/capture.py
    valid = np.isfinite(sc['r']) & (sc['r'] > 0)
    az, el, r = np.radians(sc['az'][valid]), np.radians(sc['el'][valid]), sc['r'][valid].copy()
    inten = sc['intensity'][valid].astype(np.float32).copy()
    t = (sc['ts_ns'] + sc['off_ns'][valid]) * 1e-9
    d = np.c_[np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)]
    paths = np.array([stable_ids.get(o, GS_LABEL) for o in sc['obj'][valid]], dtype=object) if sc['obj'] is not None \
        else np.full(int(valid.sum()), GS_LABEL, dtype=object)
    keep = np.ones(len(r), bool)
    rc = LIVE['raycaster']
    if rc is not None:
        R, o = LIVE['sensor_pose'][side]
        dw = d @ R.T
        cx = (lambda tt: LIVE['cart_x'](tt)) if LIVE['cart_x'] else None
        gs = paths == GS_LABEL
        rng, nrm, hit = rc.cast(o, dw[gs], cx(t[gs]) if cx else None, LIVE['far_m'])
        ok = rng > 0
        gi = np.flatnonzero(gs)
        r[gi[ok]] = rng[ok]
        inten[gi[ok]] = CAP['lidar']['replaced_intensity'] * np.abs(np.einsum('ij,ij->i', nrm[ok], dw[gs][ok]))
        paths[gi[ok]] = np.array([h + REPLACED for h in hit[ok]], dtype=object)
        keep[gi[~ok]] = False
        LIVE['replaced'] += int(ok.sum()); LIVE['replace_missed'] += int((~ok).sum())
        if len(LIVE['validation']) < CAP['lidar']['validation_scans']:
            mi = np.flatnonzero(~gs)[:: max(1, int((~gs).sum()) // 2000)]
            vr, _, vh = rc.cast(o, dw[mi], cx(t[mi]) if cx else None, LIVE['far_m'])
            same = (vr > 0) & (vh == paths[mi])
            LIVE['validation'].append(dict(side=side, rays=int(len(mi)), same_prim=int(same.sum()),
                                           abs_dr_median_m=float(np.median(np.abs(vr[same] - r[mi][same]))) if same.any() else None,
                                           abs_dr_p95_m=float(np.percentile(np.abs(vr[same] - r[mi][same]), 95)) if same.any() else None))
    else:
        LIVE['gs_kept'] += int((paths == GS_LABEL).sum())
    nz = LIDAR['range_noise']
    if nz:
        sig = nz['sigma_near_m'] + (nz['sigma_far_m'] - nz['sigma_near_m']) * \
            np.clip((r - nz['knee_m']) / (nz['far_m'] - nz['knee_m']), 0, None) ** 2
        r = np.maximum(r + LIVE['rng'][side].normal(0.0, 1.0, len(r)) * sig, 1e-3)
    pts = np.empty(int(keep.sum()), LIDAR_DTYPE)
    rr, dd = r[keep], d[keep]
    pts['x'], pts['y'], pts['z'] = (dd * rr[:, None]).T
    pts['intensity'], pts['ring'], pts['t'] = inten[keep], sc['ring'][valid][keep], t[keep]
    order = np.argsort(pts['t'], kind='stable')
    return pts[order], paths[keep][order]


REFERENCE_M1_CLASSES = (('cart', '/World/Cart'), ('room proxy (3DGS re-cast)', '/World/LidarProxy'), ('rails', '/World/Rails'),
                        ('portal frame', '/World/Portal/frame'), ('sensor housings', '/World/Portal/sensors'))
REFERENCE_VIEWER_CLASSES = [('3DGS / non-prim', (150, 150, 150)), ('cart', (230, 60, 50)), ('rail proxy', (60, 120, 255)),
                            ('portal proxy', (40, 200, 120)), ('sensor housing', (240, 190, 40)), ('other prim', (200, 80, 220))]


def reference_class_of(path: str) -> str:            # evaluation/m1_lidar.py
    if path.startswith('<'):
        return '3DGS (not replaced)'
    for name, prefix in REFERENCE_M1_CLASSES:
        if path.startswith(prefix):
            return name
    return 'other'


def reference_hit_class(path: str) -> int:           # tools/pointcloud_view.py
    if path.startswith('<'):
        return 0
    for k, prefix in ((1, '/World/Cart'), (2, '/World/Rails'), (3, '/World/Portal/frame'), (4, '/World/Portal/sensors')):
        if path.startswith(prefix):
            return k
    return 5


# ---- synthetic inputs ---------------------------------------------------------------------------------------------
class FakeRaycaster:
    """Deterministic stand-in for sim/lidar_raycast.SceneRaycaster.cast (misses, cart-time dependence, two prims)."""

    def __init__(self):
        self.calls = 0

    def cast(self, origin, dirs, cart_x, max_t):
        self.calls += 1
        rng = 1.0 + 3.0 * np.abs(dirs[:, 0]) + 0.5 * np.abs(dirs[:, 1])
        if cart_x is not None:
            rng = rng + 0.1 * np.asarray(cart_x)
        rng = np.where(dirs[:, 2] > 0.6, -1.0, np.minimum(rng, max_t))
        nrm = dirs * np.array([1.0, -1.0, 1.0])
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True)
        path = np.where(dirs[:, 1] > 0, '/World/Cart/test/frame', '/World/LidarProxy/room').astype(object)
        path[rng < 0] = ''
        return rng, nrm, path


def make_scan(seed: int, ts_ns: int, n: int = 6000, with_obj: bool = True) -> dict:
    g = np.random.default_rng(seed)
    r = g.uniform(0.2, 40.0, n)
    r[g.random(n) < 0.03] = 0.0
    r[g.random(n) < 0.01] = np.nan
    return dict(ts_ns=ts_ns, az=g.uniform(-180, 180, n), el=g.uniform(-45, 45, n), r=r,
                intensity=g.random(n).astype(np.float32), ring=g.integers(0, 128, n).astype(np.uint16),
                off_ns=np.sort(g.integers(0, 100_000_000, n)).astype(np.int64),
                obj=np.array(g.integers(0, 6, n), dtype=object) if with_obj else None)


STABLE_IDS = {1: '/World/Rails/rail_left', 2: '/World/Portal/frame/post', 3: '/World/Cart/test/body',
              4: '/World/Portal/sensors/lidar_left/body'}          # 0 and 5 map to no prim (3DGS)


class ReturnProcessingEquivalence(unittest.TestCase):
    """A5: the configured chain reproduces pre-P3 finalize() bit for bit, including RNG consumption order."""

    def setUp(self):
        self.cfg = load_config(environ={}).as_dict()
        self.cap, self.lidar = self.cfg['capture'], self.cfg['sensors']['lidar']
        self.sides = self.cap['lidar']['sides']
        plan = PassPlan.from_config(self.cap)
        self.cart_x = plan.cart_x_array
        rot = {s: np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]) * (1 if k == 0 else -1)
               for k, s in enumerate(self.sides)}
        self.pose = {s: (rot[s], np.array([0.0, 0.79 * (1 - 2 * k), 0.34])) for k, s in enumerate(self.sides)}

    def run_both(self, *, replace: bool, cart: bool, noise: bool, with_obj: bool = True):
        cap = dict(self.cap, lidar=dict(self.cap['lidar'], gs_returns='replace' if replace else 'keep', validation_scans=3))
        lidar = dict(self.lidar, range_noise=self.lidar['range_noise'] if noise else None)
        seed = 42
        rc_old, rc_new = FakeRaycaster(), FakeRaycaster()
        live = dict(raycaster=rc_old if replace else None, sensor_pose=self.pose, cart_x=self.cart_x if cart else None,
                    far_m=50.0, validation=[], replaced=0, replace_missed=0, gs_kept=0,
                    rng={s: np.random.default_rng([seed, k]) for k, s in enumerate(cap['lidar']['sides'])})
        ctx = RaycastContext(raycaster=rc_new, sensor_pose=self.pose, cart_x=self.cart_x if cart else None, far_m=50.0) \
            if replace else None
        proc = ReturnProcessor.from_config(cap['lidar']['return_processing'], cap['lidar'], lidar, seed=seed, raycast=ctx)
        for k in range(10):                     # interleaved sides, as the two writers deliver them
            side = self.sides[k % len(self.sides)]
            sc = make_scan(100 + k, ts_ns=1_000_000_000 + 100_000_000 * (k // 2), with_obj=with_obj)
            want_pts, want_paths = reference_finalize(sc, side, STABLE_IDS, live, cap, lidar)
            got_pts, got_paths = proc(sc, side, STABLE_IDS)
            self.assertEqual(got_pts.dtype, LIDAR_DTYPE)
            self.assertEqual(got_pts.tobytes(), want_pts.tobytes(), f'scan {k}')
            self.assertEqual(got_paths.tolist(), want_paths.tolist(), f'scan {k}')
        self.assertEqual(rc_new.calls, rc_old.calls)
        gs = proc.step('gs_returns').diagnostics()
        self.assertEqual(gs, dict(mode=cap['lidar']['gs_returns'], replaced=live['replaced'],
                                  dropped_no_mesh_hit=live['replace_missed'], kept_unreplaced=live['gs_kept'],
                                  raycast_vs_rtx_on_mesh_hits=live['validation']))
        return gs

    def test_default_chain_replace_with_cart(self):
        self.assertEqual(tuple(self.cap['lidar']['return_processing']), ('gs_returns', 'range_noise'))
        self.assertEqual(self.cap['lidar']['validation_rays'], 2000)
        gs = self.run_both(replace=True, cart=True, noise=True)
        self.assertGreater(gs['replaced'], 0)
        self.assertGreater(gs['dropped_no_mesh_hit'], 0)
        self.assertEqual(len(gs['raycast_vs_rtx_on_mesh_hits']), 3)

    def test_replace_without_cart_keep_mode_and_no_noise(self):
        self.run_both(replace=True, cart=False, noise=True)
        self.assertGreater(self.run_both(replace=False, cart=False, noise=True)['kept_unreplaced'], 0)
        self.run_both(replace=True, cart=True, noise=False)
        self.run_both(replace=True, cart=True, noise=True, with_obj=False)

    def test_processors_share_no_state(self):
        """A4: two captures in one process start from the same seeded state."""
        cap, lidar = self.cap['lidar'], self.lidar
        outputs = []
        for _ in range(2):
            proc = ReturnProcessor.from_config(cap['return_processing'], cap, lidar, seed=7, raycast=RaycastContext(
                raycaster=FakeRaycaster(), sensor_pose=self.pose, cart_x=None, far_m=50.0))
            pts, _ = proc(make_scan(1, 1_000_000_000), self.sides[0], STABLE_IDS)
            outputs.append((pts.tobytes(), proc.step('gs_returns').diagnostics()))
        self.assertEqual(outputs[0], outputs[1])

    def test_step_order_and_names_come_from_config(self):
        cap, lidar = dict(self.cap['lidar'], gs_returns='keep'), self.lidar
        proc = ReturnProcessor.from_config(['range_noise', 'gs_returns'], cap, lidar, seed=1, raycast=None)
        self.assertEqual([s.name for s in proc.steps], ['range_noise', 'gs_returns'])
        # gs_returns feeds manifest capture_diagnostics.gs_returns: never silently absent (review P3-1).
        with self.assertRaisesRegex(ValueError, r"must include \['gs_returns'\]"):
            ReturnProcessor.from_config(['range_noise'], cap, lidar, seed=1, raycast=None)
        with self.assertRaisesRegex(KeyError, 'not configured'):
            ReturnProcessor.from_config(['gs_returns'], cap, lidar, seed=1, raycast=None).step('range_noise')
        with self.assertRaisesRegex(ValueError, 'unknown return processing steps'):
            ReturnProcessor.from_config(['self_exclusion'], cap, lidar, seed=1, raycast=None)
        with self.assertRaisesRegex(ValueError, 'raycast context'):
            ReturnProcessor.from_config(['gs_returns'], dict(cap, gs_returns='replace'), lidar, seed=1, raycast=None)


class PassPlanEquivalence(unittest.TestCase):
    def test_matches_pre_p3_arithmetic(self):
        cap = load_config(environ={}).as_dict()['capture']
        p = cap['pass']
        plan = PassPlan.from_config(cap)
        duration_move = (p['x_end'] - p['x_start']) / p['speed_mps']
        t_move0, t_move1 = p['warmup_s'], p['warmup_s'] + duration_move
        t_total = t_move1 + p['tail_s']
        dt = 1.0 / cap['timeline']['updates_hz']
        self.assertEqual((plan.t_move0, plan.t_move1, plan.t_total, plan.dt), (t_move0, t_move1, t_total, dt))
        import math
        self.assertEqual(plan.n_updates, math.ceil(t_total / dt) + 3)
        times = np.linspace(-0.5, t_total + 0.5, 997)
        for t in times:
            self.assertEqual(plan.cart_x(float(t)), p['x_start'] + p['speed_mps'] * min(max(float(t) - t_move0, 0.0), duration_move))
        np.testing.assert_array_equal(plan.cart_x_array(times),
                                      p['x_start'] + p['speed_mps'] * np.clip(np.asarray(times) - t_move0, 0.0, duration_move))
        period = 100_000_000
        for ts in range(0, int(9e9), period // 4):
            t0, t1 = ts * 1e-9, (ts + period) * 1e-9
            self.assertEqual(plan.in_window(ts, period), t0 >= t_move0 - 1e-9 and t1 <= t_total + 1e-9, ts)


class FakeTimeline:
    def __init__(self, dt):
        self.dt, self.t, self.playing, self.events = dt, 0.0, False, []

    def play(self):
        self.playing = True; self.events.append('play')

    def stop(self):
        self.playing = False; self.events.append('stop')

    def get_current_time(self):
        return self.t


class FakePublisher:
    def __init__(self, events):
        self.events, self.dropped, self.closed = events, 2, False
        events.append('open')

    def close(self):
        self.closed = True; self.events.append('close')


class DrivePassResources(unittest.TestCase):
    """Review P3-3: timeline and live publisher are released when an update, the wait or the setup raises."""

    def setUp(self):
        self.plan = PassPlan.from_config(load_config(environ={}).as_dict()['capture'])
        self.tl = FakeTimeline(self.plan.dt)
        self.carts = []

    def update_failing_at(self, k):
        calls = []

        def update():
            calls.append(1)
            if len(calls) == k:
                raise RuntimeError('update failed')
            self.tl.t += self.tl.dt
        return update

    def live(self):
        box = {}

        def open_live():
            box['pub'] = FakePublisher(self.tl.events)
            return box['pub']
        return box, open_live

    def test_normal_pass(self):
        box, open_live = self.live()
        clock = iter([10.0, 12.5]).__next__
        run = drive_pass(self.plan, self.tl, self.update_failing_at(0), self.carts.append, open_live=open_live,
                         prepare_live=lambda pub: self.tl.events.append('wait'), clock=clock)
        self.assertEqual(self.tl.events, ['open', 'wait', 'play', 'stop', 'close'])
        self.assertEqual((run.updates, run.live_dropped, run.wall_s), (self.plan.n_updates, 2, 2.5))
        self.assertEqual(len(run.traj), self.plan.n_updates)
        self.assertEqual(self.carts[0], self.plan.cart_x(self.plan.dt))
        self.assertEqual([x for _, x in run.traj], self.carts)
        self.assertAlmostEqual(self.tl.t, (self.plan.n_updates + FLUSH_UPDATES) * self.plan.dt)

    def test_update_error_stops_timeline_and_closes_live_channel(self):
        for k in (1, 50, self.plan.n_updates + 2):                 # first update, mid-pass, during the flush
            self.tl = FakeTimeline(self.plan.dt)
            box, open_live = self.live()
            with self.assertRaisesRegex(RuntimeError, 'update failed'):
                drive_pass(self.plan, self.tl, self.update_failing_at(k), self.carts.append, open_live=open_live)
            self.assertFalse(self.tl.playing)
            self.assertEqual(self.tl.events[-2:], ['stop', 'close'])
            self.assertTrue(box['pub'].closed)

    def test_wait_error_closes_live_channel_without_playing(self):
        box, open_live = self.live()

        def prepare(pub):
            raise TimeoutError('no subscriber')
        with self.assertRaises(TimeoutError):
            drive_pass(self.plan, self.tl, self.update_failing_at(0), self.carts.append, open_live=open_live, prepare_live=prepare)
        self.assertEqual(self.tl.events, ['open', 'close'])

    def test_stop_error_still_closes_live_channel(self):
        box, open_live = self.live()

        def stop():
            raise RuntimeError('stop failed')
        self.tl.stop = stop
        with self.assertRaisesRegex(RuntimeError, 'stop failed'):
            drive_pass(self.plan, self.tl, self.update_failing_at(0), self.carts.append, open_live=open_live)
        self.assertTrue(box['pub'].closed)


class TruthModule(unittest.TestCase):
    PATHS = ['<unmapped: 3DGS or non-prim>', '<GS>', '/World/Cart', '/World/Cart/test/wheel', '/World/CartX/a',
             '/World/LidarProxy/room [raycast]', '/World/Cart/test/frame [raycast]', '/World/Rails/rail_left',
             '/World/Rails/rail_right [raycast]', '/World/Portal/frame/post_left', '/World/Portal/sensors/lidar_left/body',
             '/World/Portal/sensors/rgb_top/body', '/World/Portal/other', '/World/Environment/room', '', 'Cart']

    def setUp(self):
        config = load_config(environ={})
        self.classes = HitClasses(config.hit_classes, config.as_dict()['scene']['paths'])

    def test_hit_classes_reproduce_both_pre_p3_tables(self):
        self.assertEqual([self.classes.label(p) for p in self.PATHS], [reference_class_of(p) for p in self.PATHS])
        self.assertEqual(self.classes.viewer_indices(self.PATHS).tolist(), [reference_hit_class(p) for p in self.PATHS])
        self.assertEqual(self.classes.palette, REFERENCE_VIEWER_CLASSES)
        self.assertEqual(self.classes.viewer_index_of_scene_path('cart'), 1)
        self.assertEqual(self.classes.class_label_of_scene_path('cart'), 'cart')

    def test_prefixes_follow_scene_paths(self):
        config = load_config(environ={}, overrides={'scene': {'paths': {'cart': '/World/Wagon', 'cart_component': '/World/Wagon/test'}}})
        classes = HitClasses(config.hit_classes, config.as_dict()['scene']['paths'])
        self.assertEqual(classes.label('/World/Wagon/test/body'), 'cart')
        self.assertEqual(classes.label('/World/Cart/test/body'), 'other')

    def write_run(self, root: Path, manifest_extra: dict, hit: str) -> Path:
        writer = RunWriter(root)
        writer.write_hit_prims({'0': hit})
        writer.finish(dict(streams={}, **manifest_extra))
        return writer.dir

    def test_recordings_are_classified_with_their_own_path_convention(self):
        """Review P3-2: renaming the cart in the working tree must not reclassify old recordings."""
        renamed = load_config(environ={}, overrides={'scene': {'paths': {'cart': '/World/Wagon', 'cart_component': '/World/Wagon/test'}}})
        recorded = dict(load_config(environ={}).as_dict()['scene']['paths'])
        with tempfile.TemporaryDirectory() as tmp:
            legacy = self.write_run(Path(tmp), {}, '/World/Cart/test/body')                      # pre-P2 manifest
            current = self.write_run(Path(tmp), {'resolved_config': {'scene': {'paths': recorded}}}, '/World/Cart/test/body')
            wagon = self.write_run(Path(tmp), {'resolved_config': renamed.as_dict()}, '/World/Wagon/test/body')
            no_paths = self.write_run(Path(tmp), {'resolved_config': {'portal': {}}}, '/World/Cart/test/body')
            for run_dir in (legacy, current, wagon, no_paths):
                classes = HitClasses.for_run(renamed.hit_classes, run_dir)
                self.assertEqual(classes.labels(hit_prim_table(run_dir)).tolist(), ['cart'], classes.source)
            self.assertIn('legacy', recorded_scene_paths(legacy, renamed.hit_classes.legacy_scene_paths)[1])
            self.assertIn('manifest', recorded_scene_paths(wagon, renamed.hit_classes.legacy_scene_paths)[1])
            # The working tree's convention would have lost the cart in the legacy recording.
            self.assertEqual(HitClasses(renamed.hit_classes, renamed.as_dict()['scene']['paths']).label('/World/Cart/test/body'), 'other')
            with self.assertRaisesRegex(KeyError, r"\['cart'\] not defined by"):
                HitClasses(renamed.hit_classes, {k: v for k, v in recorded.items() if k != 'cart'})

    def test_hits_file_name_is_shared_by_writer_and_readers(self):
        for t in (0.0, 1.0, 1.1, 7.6000000001, 123.4567894):
            self.assertEqual(hits_name('lidar_left', t), f'lidar_left_hits_{t:010.6f}.npy')
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            idx = np.array([0, 2, 1], np.uint16)
            writer.write_lidar_hits('lidar_right', 1.3, idx)
            writer.write_hit_prims({'0': GS_LABEL, '1': '/World/Rails/rail_left', '2': '/World/Cart/test'})
            writer.write_cart_trajectory('t,cart_x\n')
            np.testing.assert_array_equal(load_hits(writer.dir, 'lidar_right', 1.3), idx)
            self.assertTrue((writer.dir / 'truth' / 'lidar_right_hits_001.300000.npy').is_file())
            self.assertEqual(hit_prim_table(writer.dir), [GS_LABEL, '/World/Rails/rail_left', '/World/Cart/test'])
            self.assertEqual(writer.truth_files(), ['cart_trajectory.csv', 'lidar_hit_prims.json',
                                                    'lidar_right_hits_001.300000.npy'])


class CaptureConfigValidation(unittest.TestCase):
    def expect(self, overrides, pattern):
        with self.assertRaisesRegex(ConfigError, pattern):
            load_config(environ={}, overrides=overrides)

    def test_rejects_invalid_return_processing_and_hit_classes(self):
        self.expect({'capture': {'lidar': {'return_processing': ['range_noise', 'range_noise']}}},
                    r'capture\.lidar\.return_processing: duplicate step')
        self.expect({'capture': {'lidar': {'return_processing': ['self_exclusion']}}}, r'capture\.lidar\.return_processing')
        self.expect({'capture': {'lidar': {'validation_rays': 0}}}, r'capture\.lidar\.validation_rays')
        self.expect({'hit_classes': {'prefixed': [{'label': 'cart', 'scene_path': 'wagon', 'viewer': 'cart'}]}},
                    r'hit_classes\.prefixed\.0\.scene_path: unknown scene path')
        self.expect({'hit_classes': {'other': {'label': 'other', 'viewer': 'missing'}}}, r'hit_classes\.other\.viewer')
        self.expect({'hit_classes': {'other': {'label': 'cart', 'viewer': 'other prim'}}}, r'hit_classes: duplicate label')
        self.expect({'hit_classes': {'unmapped': {'label': '3DGS (not replaced)', 'viewer': 'cart'}}},
                    r'hit_classes\.viewer_palette: first entry')
        # Review P3-1: the gs_returns setting must be applied and recorded.
        self.expect({'capture': {'lidar': {'return_processing': ['range_noise']}}},
                    r'capture\.lidar\.return_processing: must include gs_returns')
        # Review P3-2: cart metrics need a cart class; old recordings need every prefix in the legacy convention.
        self.expect({'hit_classes': {'prefixed': [{'label': 'rails', 'scene_path': 'rails', 'viewer': 'rail proxy'}]}},
                    r"hit_classes\.prefixed: needs a class with scene_path 'cart'")
        self.expect({'hit_classes': {'prefixed': [{'label': 'cart', 'scene_path': 'cart', 'viewer': 'cart'},
                                                  {'label': 'room', 'scene_path': 'environment', 'viewer': 'other prim'}]}},
                    r"hit_classes\.legacy_scene_paths: missing 'environment'")
        self.expect({'hit_classes': {'legacy_scene_paths': {'wagon': '/World/Wagon'}}}, r'hit_classes\.legacy_scene_paths\.wagon')


if __name__ == '__main__':
    unittest.main()
