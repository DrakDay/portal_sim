"""sim/acquisition/lidar/returns.py: the lidar_bodies step of return processing."""
from __future__ import annotations

import unittest

import numpy as np

from portal_core.config import load_config
from sim.acquisition.lidar.returns import (BodyContext, RaycastContext, ReturnProcessor, body_occluder_ids,
                                           rtx_hidden_body_ids)
from tests.fixtures.lidar_returns import (BODY_RANGE, FakeOccluders, FakeRaycaster, OTHER_BODY, STABLE_IDS, make_scan,
                                          sensor_setup)


class LidarBodiesStep(unittest.TestCase):
    """lidar_bodies = only_self adds the other LiDARs' bodies where they are closer, touches nothing else, keeps RNG use."""

    def setUp(self):
        _, self.cap, self.lidar, self.sides, self.pose = sensor_setup()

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
        """A 1.5999 m return in front of a 1.6 m body must not be replaced (noise comes after bodies)."""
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
        """capture.lidar.sides: [left] still hides and sees the right LiDAR, which stays assembled."""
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


class PosedBodyInTheGsStep(unittest.TestCase):
    """The walking robot reaches the gs_returns re-cast as a pose per ray, not one pose per scan.

    The user's requirement is that every instrument works while the robot walks (2026-12-18). A scan's
    rays span a scan period, and the robot keeps moving through it; handing the raycaster one pose for
    the whole scan would smear its returns along the path it walked. These checks pin that the step asks
    for a pose at each return's own time and passes it through.
    """

    def setUp(self):
        _, self.cap, self.lidar, self.sides, self.pose = sensor_setup()

    def processor(self, body_pose):
        cap = dict(self.cap['lidar'], gs_returns='replace', lidar_bodies='all_lidar_bodies')
        rc = FakeRaycaster()
        ctx = RaycastContext(raycaster=rc, sensor_pose=self.pose, cart_x=None, far_m=50.0,
                             body_pose=body_pose)
        return rc, ReturnProcessor.from_config(cap['return_processing'], cap, self.lidar, seed=42,
                                               raycast=ctx, bodies=None)

    def test_the_step_asks_for_a_pose_at_every_ray_time(self):
        asked = []

        def body_pose(times):
            asked.append(np.asarray(times, float))
            return np.tile(np.eye(4), (len(times), 1, 1))

        rc, proc = self.processor(body_pose)
        sc = make_scan(7, ts_ns=1_000_000_000)
        proc(sc, self.sides[0], STABLE_IDS)
        self.assertTrue(asked, 'the re-cast never asked where the body was')
        self.assertTrue(rc.body_calls, 'the pose never reached the raycaster')
        # One pose per ray cast, and the times spread across the scan rather than being one repeated value.
        for times in asked:
            self.assertGreater(len(times), 1)
            self.assertGreater(float(times.max() - times.min()), 0.0)

    def test_without_a_pose_nothing_posed_is_cast(self):
        """No robot walking: the context carries no provider and the re-cast is exactly as it was."""
        rc, proc = self.processor(None)
        proc(make_scan(7, ts_ns=1_000_000_000), self.sides[0], STABLE_IDS)
        self.assertEqual(rc.body_calls, 0)

    def test_where_the_body_is_changes_the_returns(self):
        """A pose that is wrong by a metre must not give the same ranges as the right one."""
        def at(x):
            def poses(times):
                m = np.tile(np.eye(4), (len(times), 1, 1))
                m[:, 3, 0] = x                       # row 3 is the translation (row-vector convention)
                return m
            return poses

        near, far = self.processor(at(0.0)), self.processor(at(1.0))
        sc = make_scan(7, ts_ns=1_000_000_000)
        a, _ = near[1](sc, self.sides[0], STABLE_IDS)
        b, _ = far[1](make_scan(7, ts_ns=1_000_000_000), self.sides[0], STABLE_IDS)
        self.assertNotEqual(a.tobytes(), b.tobytes())
