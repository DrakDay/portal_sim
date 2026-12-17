"""P3 capture layer (audits A4, A5, B5, B6): pure parts checked against frozen copies of the pre-P3 code (bc61d53).

The reference functions below are verbatim copies of the code they replaced, with the module-level LIVE / CAP / LIDAR
globals turned into arguments. They exist only to prove the refactor is behaviour-preserving; do not use elsewhere.
"""
from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from portal_core import LIDAR_DTYPE, RunWriter  # noqa: E402
from portal_core.config import ConfigError, load_config  # noqa: E402
from portal_core.runs.truth import (HitClasses, hit_prim_table, hits_name, load_hits,  # noqa: E402
                                    recorded_scene_paths, recorded_sensor_ids, sensor_ids_from_instances)
from sim.acquisition.plan import FLUSH_UPDATES, PassPlan, drive_pass  # noqa: E402
from sim.acquisition.lidar.returns import (BodyContext, RaycastContext, ReturnProcessor,  # noqa: E402
                                           body_occluder_ids, rtx_hidden_body_ids)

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
    """Deterministic stand-in for sim/acquisition/lidar/raycast.py SceneRaycaster.cast (misses, cart-time dependence, two prims)."""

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
        # Pre-P3 reference = no LiDAR body visible to any LiDAR (all_lidar_bodies, the A9 fallback value).
        cap = dict(self.cap, lidar=dict(self.cap['lidar'], gs_returns='replace' if replace else 'keep', validation_scans=3,
                                        lidar_bodies='all_lidar_bodies'))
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
        self.assertEqual(tuple(self.cap['lidar']['return_processing']), ('gs_returns', 'lidar_bodies', 'range_noise'))
        self.assertEqual(self.cap['lidar']['lidar_bodies'], 'only_self')
        self.assertEqual(self.cap['lidar']['validation_rays'], 2000)
        gs = self.run_both(replace=True, cart=True, noise=True)
        self.assertGreater(gs['replaced'], 0)
        self.assertGreater(gs['dropped_no_mesh_hit'], 0)
        self.assertEqual(len(gs['raycast_vs_rtx_on_mesh_hits']), 3)

    def test_object_ids_resolve_like_per_entry_parsing_and_dict_lookup(self):
        """Sim speed: objId words + StableIdTable == isaacsim parse_object_ids (int.from_bytes) + stable_ids.get."""
        from sim.acquisition.lidar.returns import StableIdTable, object_id_words
        from portal_core.runs.truth import UNMAPPED_HIT
        g = np.random.default_rng(7)
        stable = {1: '/World/a', 2**64 + 1: '/World/b_same_low_word', 2**127 + 3: '/World/c', 0xDEADBEEF << 70: '/World/d'}
        others = [int(v) for v in g.integers(5, 2**62, 300)] + [2**65 + 1, 3 << 64]          # unregistered (3DGS)
        pool = list(stable) + others
        ids = [pool[i] for i in g.integers(0, len(pool), 6000)]
        raw = np.frombuffer(b''.join(v.to_bytes(16, 'little') for v in ids + [99] * 37), dtype=np.uint8)
        table = StableIdTable()
        for buf in (raw, raw.view(np.uint32), raw.view(np.uint64)):
            groups = np.ascontiguousarray(buf).reshape(len(ids) + 37, -1)
            want = [stable.get(int.from_bytes(gr.tobytes(), byteorder='little'), UNMAPPED_HIT) for gr in groups][:len(ids)]
            words = object_id_words(buf, len(ids))
            self.assertEqual(words.shape, (len(ids), 2))
            self.assertEqual(table.paths(words, stable).tolist(), want, buf.dtype)
        grown = {**stable, others[0]: '/World/new'}                    # map grows: table rebuilt
        self.assertEqual(table.paths(object_id_words(raw, len(ids)), grown).tolist(),
                         [grown.get(v, UNMAPPED_HIT) for v in ids])
        self.assertEqual(StableIdTable().paths(object_id_words(raw, 5), {}).tolist(), [UNMAPPED_HIT] * 5)
        with self.assertRaises(ValueError):
            object_id_words(raw, len(ids) + 38)
        with self.assertRaises(ValueError):
            object_id_words(raw.view(np.int16), 10)

    def test_decode_from_object_id_words_equals_per_return_ids(self):
        from sim.acquisition.lidar.returns import StableIdTable, decode, object_id_words
        for k in range(3):
            sc = make_scan(300 + k, ts_ns=2_000_000_000)
            raw = np.frombuffer(b''.join(int(v).to_bytes(16, 'little') for v in sc['obj']), dtype=np.uint8)
            coded = dict(sc, obj=None, obj_words=object_id_words(raw, len(sc['obj'])), id_table=StableIdTable())
            a, b = decode(sc, 'left', STABLE_IDS), decode(coded, 'left', STABLE_IDS)
            self.assertEqual(a.paths.tolist(), b.paths.tolist())
            np.testing.assert_array_equal(a.range_m, b.range_m)

    def test_scan_worker_equals_inline_processing(self):
        """Sim speed: queued processing (one worker, arrival order) gives the same points, paths and RNG use as inline."""
        import threading
        from sim.acquisition.lidar.returns import ScanWorker
        cap = dict(self.cap, lidar=dict(self.cap['lidar'], lidar_bodies='all_lidar_bodies', validation_scans=3))
        results = {}
        for capacity in (0, 2):
            ctx = RaycastContext(raycaster=FakeRaycaster(), sensor_pose=self.pose, cart_x=self.cart_x, far_m=50.0)
            proc = ReturnProcessor.from_config(cap['lidar']['return_processing'], cap['lidar'], self.lidar, seed=42, raycast=ctx)
            worker, out, order = ScanWorker(capacity), {}, []
            for k in range(12):
                side = self.sides[k % len(self.sides)]
                sc = make_scan(500 + k, ts_ns=1_000_000_000 + 100_000_000 * (k // 2))

                def task(k=k, sc=sc, side=side):
                    order.append(k)
                    out[k] = proc(sc, side, dict(STABLE_IDS))
                worker.submit(task)
            worker.drain()
            worker.close()
            self.assertEqual(order, list(range(12)))
            results[capacity] = (out, proc.step('gs_returns').diagnostics())
        for k in range(12):
            self.assertEqual(results[2][0][k][0].tobytes(), results[0][0][k][0].tobytes())
            self.assertEqual(results[2][0][k][1].tolist(), results[0][0][k][1].tolist())
        self.assertEqual(results[2][1], results[0][1])
        # bounded: a full queue blocks the producer, nothing is dropped; a failure is re-raised on the loop
        gate, done = threading.Event(), []
        worker = ScanWorker(1)
        worker.submit(lambda: gate.wait(5))
        worker.submit(lambda: done.append(1))
        t = threading.Thread(target=lambda: worker.submit(lambda: done.append(2)))
        t.start()
        t.join(0.2)
        self.assertTrue(t.is_alive())                      # waiting for space
        gate.set()
        t.join(5)
        worker.drain()
        self.assertEqual(done, [1, 2])
        worker.submit(lambda: 1 / 0)
        with self.assertRaisesRegex(RuntimeError, 'LiDAR return processing failed'):
            worker.drain()
        with self.assertRaises(RuntimeError):
            worker.submit(lambda: None)
        worker.close()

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
                raycaster=FakeRaycaster(), sensor_pose=self.pose, cart_x=None, far_m=50.0),
                bodies=BodyContext(occluders=FakeOccluders(), sensor_pose=self.pose, far_m=50.0))
            pts, _ = proc(make_scan(1, 1_000_000_000), self.sides[0], STABLE_IDS)
            outputs.append((pts.tobytes(), proc.step('gs_returns').diagnostics()))
        self.assertEqual(outputs[0], outputs[1])

    def test_step_order_and_names_come_from_config(self):
        cap, lidar = dict(self.cap['lidar'], gs_returns='keep', lidar_bodies='all_lidar_bodies'), self.lidar
        proc = ReturnProcessor.from_config(['gs_returns', 'lidar_bodies'], cap, lidar, seed=1, raycast=None)
        self.assertEqual([s.name for s in proc.steps], ['gs_returns', 'lidar_bodies'])
        # Review A9-1: bodies before noise, after the 3DGS re-cast.
        for order in (['gs_returns', 'range_noise', 'lidar_bodies'], ['range_noise', 'gs_returns', 'lidar_bodies'],
                      ['lidar_bodies', 'gs_returns']):
            with self.assertRaisesRegex(ValueError, 'must keep the order'):
                ReturnProcessor.from_config(order, cap, lidar, seed=1, raycast=None)
        # gs_returns / lidar_bodies feed manifest capture_diagnostics: never silently absent (review P3-1, A9).
        with self.assertRaisesRegex(ValueError, r"must include \['gs_returns', 'lidar_bodies'\]"):
            ReturnProcessor.from_config(['range_noise'], cap, lidar, seed=1, raycast=None)
        with self.assertRaisesRegex(KeyError, 'not configured'):
            ReturnProcessor.from_config(['gs_returns', 'lidar_bodies'], cap, lidar, seed=1, raycast=None).step('range_noise')
        with self.assertRaisesRegex(ValueError, 'unknown return processing steps'):
            ReturnProcessor.from_config(['self_exclusion'], cap, lidar, seed=1, raycast=None)
        with self.assertRaisesRegex(ValueError, 'raycast context'):
            ReturnProcessor.from_config(['gs_returns', 'lidar_bodies'], dict(cap, gs_returns='replace'), lidar, seed=1, raycast=None)
        with self.assertRaisesRegex(ValueError, 'body occluders'):
            ReturnProcessor.from_config(['gs_returns', 'lidar_bodies'], dict(cap, lidar_bodies='only_self'), lidar, seed=1, raycast=None)


OTHER_BODY = {'left': '/World/Portal/sensors/lidar_right/body', 'right': '/World/Portal/sensors/lidar_left/body'}
BODY_RANGE = 1.6


class FakeOccluders:
    """Each side sees the other LiDAR's housing as a wall at BODY_RANGE m for rays pointing across the track."""

    def __init__(self):
        self.sides = []

    def cast(self, side, origin, dirs, max_t):
        self.sides.append(side)
        across = dirs[:, 1] * (-1 if side == 'left' else 1) > 0.6
        t = np.where(across, BODY_RANGE, -1.0)
        nrm = np.tile([0.0, 1.0 if side == 'left' else -1.0, 0.0], (len(dirs), 1))
        path = np.where(across, OTHER_BODY[side], '').astype(object)
        return t, nrm, path

    def summary(self):
        return {s: dict(prims=[OTHER_BODY[s]], triangles=12) for s in OTHER_BODY}


class LidarBodiesStep(unittest.TestCase):
    """A9: only_self adds the other LiDARs' bodies where they are closer, touches nothing else, keeps RNG use."""

    def setUp(self):
        base = ReturnProcessingEquivalence()
        base.setUp()
        self.cap, self.lidar, self.pose, self.sides = base.cap, base.lidar, base.pose, base.sides

    def chains(self, gs_mode: str):
        procs = {}
        for mode in ('all_lidar_bodies', 'only_self'):
            cap = dict(self.cap['lidar'], gs_returns=gs_mode, lidar_bodies=mode)
            raycast = RaycastContext(raycaster=FakeRaycaster(), sensor_pose=self.pose, cart_x=None, far_m=50.0) \
                if gs_mode == 'replace' else None
            bodies = BodyContext(occluders=FakeOccluders(), sensor_pose=self.pose, far_m=50.0) if mode == 'only_self' else None
            procs[mode] = ReturnProcessor.from_config(cap['return_processing'], cap, self.lidar, seed=42, raycast=raycast, bodies=bodies)
        return procs

    def test_only_self_changes_only_closer_body_rays(self):
        procs = self.chains('keep')                   # keep: no dropped rays, so both outputs align point by point
        total = {s: 0 for s in self.sides}
        for k in range(6):
            side = self.sides[k % 2]
            sc = make_scan(200 + k, ts_ns=1_000_000_000 + 100_000_000 * (k // 2))
            (old, old_paths), (new, new_paths) = (procs[m](sc, side, STABLE_IDS) for m in ('all_lidar_bodies', 'only_self'))
            self.assertEqual(len(old), len(new))
            body = np.array([p == OTHER_BODY[side] + ' [raycast]' for p in new_paths])
            self.assertTrue(body.any())
            total[side] += int(body.sum())
            same = ~body
            self.assertEqual(new[same].tobytes(), old[same].tobytes())          # untouched rays and their noise identical
            self.assertEqual(new_paths[same].tolist(), old_paths[same].tolist())
            r = lambda p: np.sqrt(p['x'].astype(float) ** 2 + p['y'] ** 2 + p['z'] ** 2)  # noqa: E731
            self.assertTrue(np.all(np.abs(r(new[body]) - BODY_RANGE) < 0.02))      # body range + device noise
            self.assertTrue(np.all(r(old[body]) > BODY_RANGE - 0.02))              # only returns behind the body
        diag = procs['only_self'].step('lidar_bodies').diagnostics()
        self.assertEqual(diag['mode'], 'only_self')
        self.assertEqual(diag['body_returns'], total)
        self.assertEqual(procs['all_lidar_bodies'].step('lidar_bodies').diagnostics()['body_returns'], {})

    def test_foreground_just_in_front_of_a_body_stays_foreground(self):
        """Review A9-1 repro: a 1.5999 m return in front of a 1.6 m body must not be replaced (noise comes after bodies)."""
        cap = dict(self.cap['lidar'], gs_returns='keep', lidar_bodies='only_self')
        noisy = dict(self.lidar, range_noise=dict(self.lidar['range_noise'], sigma_near_m=0.05, sigma_far_m=0.05))
        proc = ReturnProcessor.from_config(cap['return_processing'], cap, noisy, seed=3, raycast=None,
                                           bodies=BodyContext(occluders=FakeOccluders(), sensor_pose=self.pose, far_m=50.0))
        n = 400
        # Left LiDAR (test pose): sensor -x maps to portal -y, i.e. azimuth 180 deg points across the track at the right body.
        scan = dict(ts_ns=1_000_000_000, az=np.full(n, 180.0), el=np.zeros(n), r=np.r_[np.full(n // 2, BODY_RANGE - 1e-4), np.full(n // 2, 3.0)],
                    intensity=np.ones(n, np.float32), ring=np.zeros(n, np.uint16), off_ns=np.arange(n, dtype=np.int64),
                    obj=np.array([3] * n, dtype=object))
        pts, paths = proc(scan, 'left', STABLE_IDS)
        body = np.array([p.startswith(OTHER_BODY['left']) for p in paths])
        order = np.argsort(pts['t'])
        self.assertFalse(body[order][:n // 2].any())            # 1.5999 m foreground kept as the cart prim
        self.assertTrue(body[order][n // 2:].all())             # 3 m returns behind the body replaced
        self.assertEqual(paths[order][0], STABLE_IDS[3])

    def test_body_restores_rays_without_mesh_hit(self):
        procs = self.chains('replace')
        sc = make_scan(300, 1_000_000_000)
        (old, _), (new, new_paths) = (procs[m](sc, 'left', STABLE_IDS) for m in ('all_lidar_bodies', 'only_self'))
        self.assertGreater(procs['all_lidar_bodies'].step('gs_returns').diagnostics()['dropped_no_mesh_hit'], 0)
        self.assertGreaterEqual(len(new), len(old))
        self.assertTrue(any(p.startswith(OTHER_BODY['left']) for p in new_paths))

    def test_capture_cli_overrides(self):
        from portal_core.simulator_cli import config_overrides
        from sim import capture
        self.assertEqual(config_overrides(capture.parse_args(['--empty', '--lidar-bodies', 'all_lidar_bodies'])),
                         {'capture': {'pass': {'cart_present': False}, 'lidar': {'lidar_bodies': 'all_lidar_bodies'}}})
        self.assertEqual(config_overrides(capture.parse_args([])), {})
        cfg = load_config(environ={}, overrides=config_overrides(capture.parse_args(['--lidar-bodies', 'all_lidar_bodies'])))
        self.assertEqual(cfg.capture.lidar.lidar_bodies, 'all_lidar_bodies')

    def test_each_lidar_sees_other_lidars_never_itself(self):
        ids = {'left': 'lidar_left', 'right': 'lidar_right'}
        assembled = list(ids.values())
        self.assertEqual(body_occluder_ids(ids, assembled, 'only_self'), {'left': ['lidar_right'], 'right': ['lidar_left']})
        three = dict(ids, top='lidar_top')
        for side, others in body_occluder_ids(three, list(three.values()), 'only_self').items():
            self.assertNotIn(three[side], others)
            self.assertEqual(len(others), 2)
        self.assertEqual(body_occluder_ids(ids, assembled, 'all_lidar_bodies'), {'left': [], 'right': []})
        with self.assertRaises(ValueError):
            body_occluder_ids(ids, assembled, 'none')

    def test_single_side_capture_uses_every_assembled_body(self):
        """Review A9-2: capture.lidar.sides: [left] still hides and sees the right LiDAR, which stays assembled."""
        instances = load_config(environ={}, overrides={'capture': {'lidar': {'sides': ['left']}}}).as_dict()['sensors']['instances']
        assembled = [i['id'] for i in instances if i['type'] == 'lidar']
        self.assertEqual(assembled, ['lidar_left', 'lidar_right'])
        self.assertEqual(body_occluder_ids({'left': 'lidar_left'}, assembled, 'only_self'), {'left': ['lidar_right']})
        self.assertEqual(body_occluder_ids({'left': 'lidar_left'}, assembled, 'all_lidar_bodies'), {'left': []})
        self.assertEqual(rtx_hidden_body_ids(instances, ['rgb', 'thermal', 'acoustic'])[:2], ['lidar_left', 'lidar_right'])

    def test_rtx_hides_all_lidar_bodies_and_unlisted_types(self):
        instances = load_config(environ={}).as_dict()['sensors']['instances']
        lidar = ['lidar_left', 'lidar_right']
        self.assertEqual(rtx_hidden_body_ids(instances, ['rgb', 'thermal', 'acoustic']), lidar)
        self.assertEqual(rtx_hidden_body_ids(instances, ['rgb']),
                         lidar + ['thermal_left', 'thermal_right', 'acoustic_left', 'acoustic_right'])


class PassPlanEquivalence(unittest.TestCase):
    def test_matches_pre_p3_arithmetic(self):
        cap = load_config(environ={}).as_dict()['capture']
        p = cap['pass']
        plan = PassPlan.from_config(cap)
        sign = 1.0 if p['x_end'] > p['x_start'] else -1.0
        duration_move = abs(p['x_end'] - p['x_start']) / p['speed_mps']
        t_move0, t_move1 = p['warmup_s'], p['warmup_s'] + duration_move
        t_total = t_move1 + p['tail_s']
        dt = 1.0 / cap['timeline']['updates_hz']
        self.assertEqual((plan.t_move0, plan.t_move1, plan.t_total, plan.dt), (t_move0, t_move1, t_total, dt))
        import math
        self.assertEqual(plan.n_updates, math.ceil(t_total / dt) + 3)
        times = np.linspace(-0.5, t_total + 0.5, 997)
        for t in times:
            self.assertEqual(plan.cart_x(float(t)),
                             p['x_start'] + sign * (p['speed_mps'] * min(max(float(t) - t_move0, 0.0), duration_move)))
        np.testing.assert_array_equal(plan.cart_x_array(times), p['x_start'] + sign * (
            p['speed_mps'] * np.clip(np.asarray(times) - t_move0, 0.0, duration_move)))
        period = 100_000_000
        for ts in range(0, int(9e9), period // 4):
            t0, t1 = ts * 1e-9, (ts + period) * 1e-9
            self.assertEqual(plan.in_window(ts, period), t0 >= t_move0 - 1e-9 and t1 <= t_total + 1e-9, ts)


class PassPlanDirection(unittest.TestCase):
    """2026-12-16: the cart may travel along -X (x_start > x_end); speed_mps stays a magnitude."""

    def plan(self, x0, x1, motion='constant'):
        return PassPlan(cart_present=True, speed_mps=0.25, x_start=x0, x_end=x1, warmup_s=1.0, tail_s=0.3,
                        updates_hz=60.0, motion=motion, step_m=0.1)

    def test_reverse_mirrors_forward(self):
        fwd, rev = self.plan(-0.8, 0.8), self.plan(0.8, -0.8)
        self.assertEqual((fwd.direction, rev.direction), (1.0, -1.0))
        self.assertEqual((fwd.velocity_mps, rev.velocity_mps), (0.25, -0.25))
        self.assertAlmostEqual(rev.duration_move, 6.4)
        self.assertEqual((fwd.t_total, fwd.n_updates, fwd.window), (rev.t_total, rev.n_updates, rev.window))
        times = np.linspace(-0.5, rev.t_total + 0.5, 503)
        np.testing.assert_allclose(rev.cart_x_array(times), -fwd.cart_x_array(times), atol=1e-12)
        self.assertEqual((rev.cart_x(0.0), rev.cart_x(rev.t_total)), (0.8, -0.8))
        self.assertTrue(np.all(np.diff(rev.cart_x_array(times)) <= 0))

    def test_reverse_steps_stay_on_grid_and_stop_at_end(self):
        rev = self.plan(0.8, -0.8, motion='steps')
        xs = rev.cart_x_array(np.linspace(0.0, rev.t_total, 2001))
        np.testing.assert_allclose(np.round((0.8 - xs) / 0.1) * 0.1, 0.8 - xs, atol=1e-9)
        self.assertAlmostEqual(float(xs.min()), -0.8)
        self.assertTrue(np.all(np.diff(xs) <= 1e-12))

    def test_config_rejects_zero_travel(self):
        with self.assertRaisesRegex(Exception, 'capture.pass.x_end'):
            load_config(environ={}, overrides={'capture': {'pass': {'x_start': 0.3, 'x_end': 0.3}}})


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

    def test_before_close_runs_after_stop_and_before_the_live_channel_closes(self):
        """Review M2-R1 #3/#4: RGB drains while the channel is open, also when an update fails."""
        for k in (0, 50):
            self.tl = FakeTimeline(self.plan.dt)
            box, open_live = self.live()
            flush = lambda: self.tl.events.append('rgb_stop')  # noqa: E731
            if k:
                with self.assertRaisesRegex(RuntimeError, 'update failed'):
                    drive_pass(self.plan, self.tl, self.update_failing_at(k), self.carts.append, open_live=open_live,
                               before_close=flush)
            else:
                drive_pass(self.plan, self.tl, self.update_failing_at(0), self.carts.append, open_live=open_live,
                           before_close=flush)
            self.assertEqual(self.tl.events[-3:], ['stop', 'rgb_stop', 'close'])

    def test_before_close_error_still_closes_live_channel(self):
        box, open_live = self.live()

        def flush():
            raise OSError('disk full')
        with self.assertRaisesRegex(OSError, 'disk full'):
            drive_pass(self.plan, self.tl, self.update_failing_at(0), self.carts.append, open_live=open_live,
                       before_close=flush)
        self.assertTrue(box['pub'].closed)

    def test_rgb_acquisition_only_with_an_rgb_instrument(self):
        from sim.acquisition.plan import rgb_acquisition_enabled
        cfg = load_config(environ={}).as_dict()
        self.assertTrue(rgb_acquisition_enabled(cfg['capture'], cfg['sensors']))
        no_rgb = dict(cfg['sensors'], instances=[i for i in cfg['sensors']['instances'] if i['type'] != 'rgb'])
        self.assertFalse(rgb_acquisition_enabled(cfg['capture'], no_rgb))
        self.assertFalse(rgb_acquisition_enabled(dict(cfg['capture'], rgb_enabled=False), cfg['sensors']))


class TruthModule(unittest.TestCase):
    PATHS = ['<unmapped: 3DGS or non-prim>', '<GS>', '/World/Cart', '/World/Cart/test/wheel', '/World/CartX/a',
             '/World/LidarProxy/room [raycast]', '/World/Cart/test/frame [raycast]', '/World/Rails/rail_left',
             '/World/Rails/rail_right [raycast]', '/World/Portal/frame/post_left', '/World/Portal/sensors/lidar_left/body',
             '/World/Portal/sensors/rgb_top/body', '/World/Portal/other', '/World/Environment/room', '', 'Cart']

    def setUp(self):
        config = load_config(environ={})
        self.ids = sensor_ids_from_instances(config.as_dict()['sensors']['instances'])
        self.classes = HitClasses(config.hit_classes, config.as_dict()['scene']['paths'], sensor_ids=self.ids)

    def test_hit_classes_reproduce_both_pre_p3_tables(self):
        # A9 splits the LiDAR housings out of 'sensor housings'; pre-A9 recordings never contain LiDAR body hits.
        lidar_housing = ('/World/Portal/sensors/lidar_left/', '/World/Portal/sensors/lidar_right/')
        self.assertEqual([self.classes.label(p) for p in self.PATHS],
                         ['LiDAR housings (placeholder boxes)' if p.startswith(lidar_housing) else reference_class_of(p)
                          for p in self.PATHS])
        # Review A9-4: placeholder housing box vs the OS0 asset model mesh.
        for label, want in (('/World/Portal/sensors/lidar_right/body [raycast]', 'LiDAR housings (placeholder boxes)'),
                            ('/World/Portal/sensors/lidar_right/body', 'LiDAR housings (placeholder boxes)'),
                            ('/World/Portal/sensors/lidar_right/os0/os0_mesh [raycast]', 'LiDAR OS0 model meshes'),
                            ('/World/Portal/sensors/lidar_right/bodyX', 'LiDAR OS0 model meshes'),
                            ('/World/Portal/sensors/thermal_right/body', 'sensor housings')):
            self.assertEqual(self.classes.label(label), want, label)
        self.assertEqual(self.classes.viewer_indices(self.PATHS).tolist(), [reference_hit_class(p) for p in self.PATHS])
        self.assertEqual(self.classes.palette, REFERENCE_VIEWER_CLASSES)
        self.assertEqual(self.classes.viewer_index_of_scene_path('cart'), 1)
        self.assertEqual(self.classes.class_label_of_scene_path('cart'), 'cart')

    def test_prefixes_follow_scene_paths(self):
        config = load_config(environ={}, overrides={'scene': {'paths': {'cart': '/World/Wagon', 'cart_component': '/World/Wagon/test'}}})
        classes = HitClasses(config.hit_classes, config.as_dict()['scene']['paths'], sensor_ids=self.ids)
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
            self.assertEqual(HitClasses(renamed.hit_classes, renamed.as_dict()['scene']['paths'], sensor_ids=self.ids)
                             .label('/World/Cart/test/body'), 'other')
            with self.assertRaisesRegex(KeyError, r"\['cart'\] not defined by"):
                HitClasses(renamed.hit_classes, {k: v for k, v in recorded.items() if k != 'cart'}, sensor_ids=self.ids)

    def test_lidar_housing_class_uses_the_recorded_lidar_ids(self):
        config = load_config(environ={})
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            writer.write_hit_prims({'0': '/World/Portal/sensors/lidar_b/body [raycast]', '1': '/World/Portal/sensors/lidar_left/body',
                                    '2': '/World/Portal/sensors/lidar_b2/body', '3': '/World/Portal/sensors/thermal_left/body'})
            writer.finish(dict(streams={'lidar_a': dict(kind='lidar'), 'lidar_b': dict(kind='lidar')},
                               calibration={'lidar_a': dict(frame_id='portal/lidar_a'), 'lidar_b': dict(frame_id='portal/lidar_b')}))
            self.assertEqual(recorded_sensor_ids(writer.dir), {'lidar': ['lidar_a', 'lidar_b']})
            classes = HitClasses.for_run(config.hit_classes, writer.dir)
            self.assertEqual(classes.labels(hit_prim_table(writer.dir)).tolist(),
                             ['LiDAR housings (placeholder boxes)', 'sensor housings', 'sensor housings', 'sensor housings'])
            self.assertEqual(classes.viewer_indices(hit_prim_table(writer.dir)).tolist(), [4, 4, 4, 4])
        with self.assertRaisesRegex(KeyError, 'need sensor instance ids'):
            HitClasses(config.hit_classes, config.as_dict()['scene']['paths'])

    def test_recordings_without_frame_ids_use_generic_classes(self):
        """Review A9-3: older manifests without calibration frame_id evaluate without errors."""
        config = load_config(environ={})
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            writer.write_hit_prims({'0': '/World/Portal/sensors/lidar_right/body', '1': '/World/Cart/test/x'})
            writer.finish(dict(streams={'lidar_left': dict(kind='lidar')}, calibration={'lidar_left': dict(sensor_to_portal=np.eye(4).tolist())}))
            self.assertEqual(recorded_sensor_ids(writer.dir), {})
            classes = HitClasses.for_run(config.hit_classes, writer.dir)
            self.assertEqual(classes.labels(hit_prim_table(writer.dir)).tolist(), ['sensor housings', 'cart'])
            bare = RunWriter(Path(tmp))
            bare.write_hit_prims({'0': '/World/Cart/test/x'})
            bare.finish(dict())                                   # neither streams nor calibration
            self.assertEqual(HitClasses.for_run(config.hit_classes, bare.dir).label('/World/Cart/test/x'), 'cart')

    def test_m1_body_visibility_wording_follows_mode(self):
        from evaluation.m1_lidar import body_visibility_line
        own = body_visibility_line(dict(mode='only_self', body_returns={'left': 3}))
        self.assertIn('never its own', own); self.assertIn('placeholder boxes', own); self.assertIn('OS0 model', own)
        legacy = body_visibility_line(dict(mode='all_lidar_bodies', body_returns={}))
        self.assertIn('no LiDAR housing or OS0 model is visible', legacy)
        self.assertNotIn('sees the other', legacy)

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
        # A9: the body step is always configured, after gs_returns; only non-LiDAR types in other_sensor_bodies.
        self.expect({'capture': {'lidar': {'return_processing': ['gs_returns', 'range_noise']}}},
                    r'capture\.lidar\.return_processing: must include lidar_bodies')
        self.expect({'capture': {'lidar': {'return_processing': ['lidar_bodies', 'gs_returns', 'range_noise']}}},
                    r'lidar_bodies after gs_returns and before range_noise')
        self.expect({'capture': {'lidar': {'return_processing': ['gs_returns', 'range_noise', 'lidar_bodies']}}},
                    r'capture\.lidar\.return_processing: steps must keep the order')
        self.expect({'hit_classes': {'prefixed': [{'label': 'cart', 'scene_path': 'cart', 'viewer': 'cart', 'sensor_child': 'body'}]}},
                    r'hit_classes\.prefixed\.0\.sensor_child: needs sensor_type')
        self.expect({'capture': {'lidar': {'lidar_bodies': 'none'}}}, r'capture\.lidar\.lidar_bodies')
        self.expect({'capture': {'lidar': {'other_sensor_bodies': ['lidar']}}}, r'capture\.lidar\.other_sensor_bodies')
        self.expect({'capture': {'lidar': {'other_sensor_bodies': ['rgb', 'rgb']}}}, r'other_sensor_bodies: duplicate type')
        # Review P3-2: cart metrics need a cart class; old recordings need every prefix in the legacy convention.
        self.expect({'hit_classes': {'prefixed': [{'label': 'rails', 'scene_path': 'rails', 'viewer': 'rail proxy'}]}},
                    r"hit_classes\.prefixed: needs a class with scene_path 'cart'")
        self.expect({'hit_classes': {'prefixed': [{'label': 'cart', 'scene_path': 'cart', 'viewer': 'cart'},
                                                  {'label': 'room', 'scene_path': 'environment', 'viewer': 'other prim'}]}},
                    r"hit_classes\.legacy_scene_paths: missing 'environment'")
        self.expect({'hit_classes': {'legacy_scene_paths': {'wagon': '/World/Wagon'}}}, r'hit_classes\.legacy_scene_paths\.wagon')


if __name__ == '__main__':
    unittest.main()
