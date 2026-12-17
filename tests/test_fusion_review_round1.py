"""Regression tests for review round 1 of perf/fusion-vectorise (each failed on 3910f3f). No Isaac Sim."""
from __future__ import annotations

import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from fusion.voxel_grid import KEY_OFFSET, KEY_STRIDE, voxel_keys
from fusion.compute.dispatch import ComputeBackend
from fusion.lidar.motion import MotionEstimator
from fusion.compute.numpy_kernels import registration_scores
from fusion.rgb.frames import FrameStore
from portal_core.config import load_config
from reference_fusion_loops import shift_loop

from test_rgb_colour import RED, colouriser, down_camera, image, scan

PARAMS = dict(register_step_m=0.0025, register_search_m=0.05, accumulate_voxel_m=0.01, register_min_hits=1,
              motion_bin_z_m=0.02)
EST = MotionEstimator(PARAMS, np.arange(-2.5, 2.5, 0.005), (-0.02, 0.316), {'a': 10.0})
CAM = down_camera([0.0, 0.0, 2.0])
DELTAS = np.arange(-0.05, 0.05 + 0.00125, 0.0025)


def _model(seed=0, n=3000):
    rng = np.random.default_rng(seed)
    return np.unique(voxel_keys(rng.uniform([-0.4, -0.45, 0.0], [0.4, 0.45, 0.3], (n, 3)), 0.01))


class _Gate:
    """Hold FrameStore._decode until released (deterministic pending decodes)."""

    def __init__(self, test: unittest.TestCase):
        self.event = threading.Event()
        test.addCleanup(self.event.set)
        orig = FrameStore._decode

        def slow(store, item):
            self.event.wait(timeout=10.0)
            return orig(store, item)
        self.patch = patch.object(FrameStore, '_decode', slow)


class Major1GpuRuntimeFailureTests(unittest.TestCase):
    def test_runtime_gpu_failure_recomputes_on_numpy_then_disables_gpu(self):
        class Failing:
            calls = 0

            @staticmethod
            def registration_scores(*a, **k):
                Failing.calls += 1
                raise RuntimeError('synthetic CUDA launch failure')

        backend = ComputeBackend('numpy', gpu_max_failures=2)
        backend.active, backend._kernels = 'gpu', Failing                 # an initialised GPU backend that fails
        rng = np.random.default_rng(1)
        fg, s, model = rng.uniform(-0.4, 0.4, (500, 3)), np.zeros(500), _model()
        ref = registration_scores(fg, s, DELTAS, 0.01, model)
        np.testing.assert_array_equal(backend.registration_scores(fg, s, DELTAS, 0.01, model), ref)
        self.assertEqual((backend.active, backend.gpu_failures), ('gpu', 1))
        np.testing.assert_array_equal(backend.registration_scores(fg, s, DELTAS, 0.01, model), ref)
        self.assertEqual((backend.active, backend.gpu_failures), ('numpy', 2))
        self.assertIn('gpu disabled after 2', backend.describe()['reason'])
        np.testing.assert_array_equal(backend.registration_scores(fg, s, DELTAS, 0.01, model), ref)
        self.assertEqual(Failing.calls, 2)                                   # disabled: no further GPU attempts

    def test_config_has_failure_limit(self):
        self.assertGreaterEqual(load_config(environ={}).as_dict()['fusion']['compute']['gpu_max_failures'], 1)


class Major2StrandedColourTests(unittest.TestCase):
    def test_decoded_deferred_scan_is_coloured_without_a_new_scan(self):
        gate = _Gate(self)
        with gate.patch:
            col = colouriser({'cam': CAM}, decode_policy='on_demand', decode_threads=1)
            self.addCleanup(col.close)
            col.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
            self.assertTrue(scan(col, [[0.0, 0.0, 0.0]], times=[0.0])['deferred'])
            gate.event.set()
            for _ in range(500):
                if col.drain():                                            # non-blocking, no new accumulation
                    break
                time.sleep(0.01)
        self.assertEqual((col.pending_jobs, col.totals['coloured']), (0, 1))

    def test_gateway_publishes_final_cloud_after_last_scan_and_drops_on_reset(self):
        import gateway.fusion_worker as fw
        published, state = [], dict(pending=0, drained=0, discarded=0)

        class FakeFusion:
            _source_index = {'lidar_left': 0}

            def __init__(self, *a, **k):
                pass

            @property
            def pending_colour(self):
                return state['pending']

            def process(self, scan):
                state['pending'] = 1                                       # last scan's colour still decoding
                return dict(stream='lidar_left', t_start=0.0, t_end=0.1, points=1, foreground=1, v_scan=0.2,
                            v_est=0.2, accumulated=1, proc_s=0.001, latency_s=0.0, colour=dict(deferred=True))

            def drain_colour(self):
                if state['pending'] and state.get('ready'):
                    state['pending'], state['drained'] = 0, state['drained'] + 1
                    return 1
                return 0

            def discard_colour(self):
                n, state['pending'] = state['pending'], 0
                state['discarded'] += n
                return n

            def coloured_cart_cloud(self):
                rows = np.array([[0.0, 0, 0, 0]])
                return rows, dict(rgb=np.array([[9, 9, 9]], np.uint8), coloured=np.array([True]),
                                  range_m=np.array([0.5]), count=np.array([1]), summary=dict(coverage=1.0))

            def cart_cloud(self):
                return np.array([[0.0, 0, 0, 0]])

            def close(self):
                pass

        cfg = load_config().as_dict()
        portal = dict(cart=dict(width_y=1.0, height=0.3), envelope=cfg['portal']['envelope'])
        acq1, acq2 = dict(generation='g', epoch=1), dict(generation='g', epoch=2)
        with patch.object(fw, 'OnlineLidarFusion', FakeFusion):
            w = fw.FusionWorker(cfg['sensors']['lidar'], cfg['fusion'], portal, None, cloud_every_scans=100,
                                cloud_max_points=10, on_result=lambda r, c, a: published.append((r, c, a)))
            self.addCleanup(w.close)
            w.new_epoch(dict(pass_id='p', devices={'x': 1}), acq1)
            w.submit(dict(stream='lidar_left', entry=dict(t_start=0.0, t_end=0.1), published_wall=None), acq1)
            for _ in range(300):
                if published:
                    break
                time.sleep(0.01)
            self.assertEqual(published[0][1], None)                          # scan result, no cloud yet
            state['ready'] = True                                            # decode finishes; no further scan
            for _ in range(300):
                if len(published) > 1:
                    break
                time.sleep(0.01)
            result, cloud, acq = published[1]
            self.assertIsNone(result)
            self.assertEqual(acq, acq1)                                      # original acquisition identity
            self.assertEqual(cloud['colour']['coverage'], 1.0)
            # Reset while colour is pending: dropped with a count, never published under the new epoch.
            w.submit(dict(stream='lidar_left', entry=dict(t_start=0.2, t_end=0.3), published_wall=None), acq1)
            state['ready'] = False
            for _ in range(300):
                if len(published) > 2:
                    break
                time.sleep(0.01)
            w.new_epoch(dict(pass_id='p2', devices={'x': 1}), acq2)
            for _ in range(300):
                if w.colour_dropped:
                    break
                time.sleep(0.01)
            time.sleep(0.2)
        self.assertEqual((w.colour_dropped, state['discarded']), (1, 1))
        self.assertFalse([p for p in published if p[2] == acq2])


class Major3BoundedQueueTests(unittest.TestCase):
    def test_backlog_is_bounded_with_oldest_dropped_and_counted(self):
        gate = _Gate(self)
        with gate.patch:
            col = colouriser({'cam': CAM}, decode_policy='on_demand', decode_threads=1, frame_buffer_s=10.0,
                             max_pending_scans=3, max_frame_offset_s=0.05)
            self.addCleanup(col.close)
            for i in range(30):
                t = 0.1 * i
                col.add_frame('cam', dict(sim_t=t), rgb=image(RED))
                scan(col, [[0.0, 0.0, 0.0]], times=[t])
                self.assertLessEqual(col.pending_jobs, 3)
            self.assertEqual(col.totals['dropped_overflow'], 27)
            gate.event.set()
            col.flush(timeout_s=10.0)
        summary = col.cloud_colours(np.zeros(0, np.int64))['summary']
        self.assertEqual((summary['dropped_overflow'], summary['scans_accounted']), (27, 30))

    def test_evicted_frames_are_never_decoded_or_recached(self):
        gate = _Gate(self)
        with gate.patch:
            col = colouriser({'cam': CAM}, decode_policy='on_demand', decode_threads=1, frame_buffer_s=0.05,
                             max_pending_scans=100, max_frame_offset_s=0.05)
            self.addCleanup(col.close)
            for i in range(30):
                t = 0.1 * i
                col.add_frame('cam', dict(sim_t=t), rgb=image(RED))
                scan(col, [[0.0, 0.0, 0.0]], times=[t])
            gate.event.set()
            col.flush(timeout_s=10.0)
        store = col.stores['cam']
        self.assertTrue(set(store._decoded) <= {f[0] for f in store.frames}, 'cache holds evicted frames')
        self.assertLessEqual(len(store._decoded), len(store.frames))
        self.assertGreaterEqual(col.totals['evicted'], 28)
        self.assertEqual(col.pending_jobs, 0)


class Major4CorrelationTieTests(unittest.TestCase):
    def test_reviewer_tie_fixture_keeps_old_sign(self):
        rng = np.random.default_rng(12)
        for _ in range(62):
            a = (rng.random((30, 2)) < .15).astype(np.float32)
            b = (rng.random((30, 2)) < .15).astype(np.float32)
        self.assertEqual(EST._shift(a, b, 10), shift_loop(a, b, 10))
        self.assertGreater(EST._shift(a, b, 10), 0)

    def test_small_sparse_profiles_match_old_exactly(self):
        rng = np.random.default_rng(99)
        for trial in range(400):
            n, nz = int(rng.integers(5, 60)), int(rng.integers(1, 4))
            p = float(rng.uniform(0.05, 0.4))
            a = (rng.random((n, nz)) < p).astype(np.float32)
            b = (rng.random((n, nz)) < p).astype(np.float32)
            lag = int(rng.integers(1, max(2, n // 2)))
            self.assertEqual(EST._shift(a, b, lag), shift_loop(a, b, lag), f'trial {trial}')


class Minor5FlushTotalsTests(unittest.TestCase):
    def test_final_deferred_scan_counts_in_pass_camera_totals(self):
        sync = colouriser({'cam': CAM}, decode_policy='on_demand', decode_threads=0)
        sync.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
        scan(sync, [[0.0, 0.0, 0.0], [0.02, 0.0, 0.0]], times=[0.0, 0.0])
        gate = _Gate(self)
        with gate.patch:
            late = colouriser({'cam': CAM}, decode_policy='on_demand', decode_threads=1)
            self.addCleanup(late.close)
            late.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
            r = scan(late, [[0.0, 0.0, 0.0], [0.02, 0.0, 0.0]], times=[0.0, 0.0])
            self.assertTrue(r['deferred'])
            gate.event.set()
            late.flush(timeout_s=10.0)
        keys = np.zeros(0, np.int64)
        s_sync, s_late = sync.cloud_colours(keys)['summary'], late.cloud_colours(keys)['summary']
        self.assertEqual(s_late['per_camera'], {'cam': 2})
        self.assertEqual((s_late['per_camera'], s_late['coloured_points']),
                         (s_sync['per_camera'], s_sync['coloured_points']))


class Minor6PackedRangeTests(unittest.TestCase):
    def _both(self, fg, voxel_m):
        model = voxel_keys(fg, voxel_m)
        model = np.unique(model)
        s = np.zeros(len(fg))
        d = np.zeros(1)
        dense = registration_scores(fg, s, d, voxel_m, model)
        import fusion.voxel_grid as voxel_grid
        with patch.object(voxel_grid, '_MAX_GRID_CELLS', 0):
            packed = registration_scores(fg, s, d, voxel_m, model)
        return dense, packed

    def test_reviewer_case_beyond_field_range(self):
        dense, packed = self._both(np.array([[0.0, 0.4, 0.0]]), 0.00001)
        np.testing.assert_array_equal(dense, packed)
        self.assertEqual(int(dense[0]), 1)

    def test_boundary_indices(self):
        v = 0.01
        for idx in (KEY_STRIDE - 1 - KEY_OFFSET, KEY_STRIDE - KEY_OFFSET, -KEY_OFFSET, -KEY_OFFSET - 1):           # last in-range, first out, both ends
            y = (idx + 0.5) * v
            fg = np.array([[0.0, y, 0.05], [0.0, 0.0, 0.05]])
            dense, packed = self._both(fg, v)
            np.testing.assert_array_equal(dense, packed, f'index {idx}')


if __name__ == '__main__':
    unittest.main()
