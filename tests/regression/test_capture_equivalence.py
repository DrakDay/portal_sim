"""Capture layer against frozen copies of the code it replaced (bc61d53): LiDAR return processing bit for bit,
including the order in which random numbers are consumed, and the pass plan arithmetic.

The reference functions are verbatim copies with the former module globals turned into arguments.
"""
from __future__ import annotations

import unittest

import numpy as np

from portal_core import LIDAR_DTYPE
from portal_core.config import load_config
from sim.acquisition.lidar.returns import BodyContext, RaycastContext, ReturnProcessor
from sim.acquisition.plan import PassPlan
from tests.fixtures.lidar_returns import FakeOccluders, FakeRaycaster, STABLE_IDS, make_scan, sensor_setup


GS_LABEL = '<unmapped: 3DGS or non-prim>'
REPLACED = ' [raycast]'


def reference_finalize(sc, side, stable_ids, LIVE, CAP, LIDAR):  # noqa: N803 - names as in the replaced sim/capture.py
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


class ReturnProcessingEquivalence(unittest.TestCase):
    """The configured chain reproduces the replaced finalize() bit for bit, including RNG consumption order."""

    def setUp(self):
        self.cfg, self.cap, self.lidar, self.sides, self.pose = sensor_setup()
        self.cart_x = PassPlan.from_config(self.cap).cart_x_array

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
        """Two captures in one process start from the same seeded state."""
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
        # Bodies before noise, after the 3DGS re-cast.
        for order in (['gs_returns', 'range_noise', 'lidar_bodies'], ['range_noise', 'gs_returns', 'lidar_bodies'],
                      ['lidar_bodies', 'gs_returns']):
            with self.assertRaisesRegex(ValueError, 'must keep the order'):
                ReturnProcessor.from_config(order, cap, lidar, seed=1, raycast=None)
        # gs_returns / lidar_bodies feed manifest capture_diagnostics: never silently absent.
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
