"""fusion/rgb/colouring.py, speed options: on-demand decoding with deferred colouring, prefetch, bounded
backlog and skipping of stable voxels.
"""
from __future__ import annotations

import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from fusion.rgb.frames import FrameStore
from tests.fixtures.rgb_colouring import BLUE, GREEN, RED, cloud, colouriser, down_camera, image, scan


CAM = down_camera([0.0, 0.0, 2.0])
P0 = [[0.0, 0.0, 0.0]]


class OnDemandDecodeTests(unittest.TestCase):
    def test_only_the_nearest_frame_is_decoded_and_result_matches_sync(self):
        results = {}
        for policy, threads in (('on_arrival', 0), ('on_demand', 0), ('on_demand', 2)):
            col = colouriser({'cam': CAM}, decode_policy=policy, decode_threads=threads, max_frame_offset_s=0.05)
            self.addCleanup(col.close)
            for t, c in ((0.00, RED), (0.04, BLUE), (0.08, GREEN), (0.12, RED)):
                col.add_frame('cam', dict(sim_t=t), rgb=image(c))
            scan(col, P0, times=[0.085])                                     # nearest: 0.08 (GREEN)
            col.flush(timeout_s=5.0)
            c = cloud(col, P0)
            results[(policy, threads)] = (tuple(c['rgb'][0]), col.stores['cam'].decoded)
        self.assertEqual(results[('on_demand', 0)], (GREEN, 1))
        self.assertEqual(results[('on_demand', 2)], (GREEN, 1))              # one frame decoded, not four
        self.assertEqual(results[('on_arrival', 0)][0], GREEN)

    def test_scan_waiting_for_decode_is_deferred_then_coloured_without_blocking(self):
        gate, started = threading.Event(), threading.Event()
        self.addCleanup(gate.set)
        orig = FrameStore._decode

        def slow(store, item):
            started.set()
            gate.wait(timeout=5.0)
            return orig(store, item)

        with patch.object(FrameStore, '_decode', slow):
            col = colouriser({'cam': CAM}, decode_policy='on_demand', decode_threads=1)
            self.addCleanup(col.close)
            col.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
            out = {}
            t = threading.Thread(target=lambda: out.setdefault('r', scan(col, P0, times=[0.0])), daemon=True)
            t.start()
            t.join(timeout=0.5)
            self.assertFalse(t.is_alive(), 'colour_scan blocked on a pending decode')
            self.assertTrue(out['r']['deferred'])
            self.assertEqual((out['r']['coloured'], col.pending_jobs), (0, 1))
            self.assertTrue(started.wait(timeout=2.0))
            gate.set()
            self.assertEqual(col.flush(timeout_s=5.0), 1)
        self.assertEqual(col.pending_jobs, 0)
        self.assertEqual(tuple(cloud(col, P0)['rgb'][0]), RED)

    def test_deferred_scans_complete_in_order_on_later_calls(self):
        col = colouriser({'cam': CAM}, decode_policy='on_demand', decode_threads=1)
        self.addCleanup(col.close)
        col.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
        first = scan(col, P0, times=[0.0])
        col.stores['cam'].wait(col.stores['cam'].frames[0], 5.0)
        second = scan(col, [[0.3, 0.0, 0.0]], times=[0.0])                 # same frame, now decoded
        completed = (1 if not first['deferred'] else 0) + second['completed_scans']
        self.assertEqual(completed, 2)
        self.assertEqual(col.pending_jobs, 0)

    def test_prefetch_decodes_frame_predicted_for_next_scan(self):
        col = colouriser({'cam': CAM}, decode_policy='on_demand', decode_threads=1, max_frame_offset_s=0.05)
        self.addCleanup(col.close)
        for t in (0.00, 0.04, 0.08):
            col.add_frame('cam', dict(sim_t=t), rgb=image(RED))
        scan(col, P0, times=[0.0])
        scan(col, P0, times=[0.1])                                           # period 0.1 -> next t_ref 0.2
        col.flush(5.0)
        before = col.totals['prefetched']
        col.add_frame('cam', dict(sim_t=0.12), rgb=image(BLUE))             # 0.08 from prediction: not prefetched
        col.add_frame('cam', dict(sim_t=0.19), rgb=image(BLUE))             # within half the 0.07 s interval
        self.assertEqual(col.totals['prefetched'] - before, 1)

    def test_unknown_policy_and_decoder_rejected(self):
        with self.assertRaises(ValueError):
            colouriser({'cam': CAM}, decode_policy='eager')
        with self.assertRaises(ValueError):
            colouriser({'cam': CAM}, jpeg_decoder='nvjpeg')


class StableSkipTests(unittest.TestCase):
    def test_stable_voxels_are_not_reprojected_but_keep_range_and_are_counted(self):
        col = colouriser({'cam': CAM}, stable_count=2)
        col.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
        scan(col, P0, times=[0.0])
        scan(col, P0, times=[0.0])
        col.add_frame('cam', dict(sim_t=0.1), rgb=image(BLUE))
        r = scan(col, P0, times=[0.1])
        self.assertEqual((r['coloured'], r['skipped_stable']), (0, 1))
        c = cloud(col, P0)
        self.assertEqual((tuple(c['rgb'][0]), int(c['count'][0])), (RED, 2))
        self.assertEqual(c['summary']['skipped_stable'], 1)

    def test_disabled_by_default(self):
        col = colouriser({'cam': CAM})
        col.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
        for _ in range(4):
            r = scan(col, P0, times=[0.0])
        self.assertEqual((r['skipped_stable'], int(cloud(col, P0)['count'][0])), (0, 4))


class DecodeGate:
    """Hold FrameStore._decode until released (deterministic pending decodes)."""

    def __init__(self, test: unittest.TestCase):
        self.event = threading.Event()
        test.addCleanup(self.event.set)
        orig = FrameStore._decode

        def slow(store, item):
            self.event.wait(timeout=10.0)
            return orig(store, item)
        self.patch = patch.object(FrameStore, '_decode', slow)


class DeferredScans(unittest.TestCase):
    """A scan whose frame is still decoding is coloured later, without blocking fusion."""

    def test_decoded_deferred_scan_is_coloured_without_a_new_scan(self):
        gate = DecodeGate(self)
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

    def test_final_deferred_scan_counts_in_pass_camera_totals(self):
        sync = colouriser({'cam': CAM}, decode_policy='on_demand', decode_threads=0)
        sync.add_frame('cam', dict(sim_t=0.0), rgb=image(RED))
        scan(sync, [[0.0, 0.0, 0.0], [0.02, 0.0, 0.0]], times=[0.0, 0.0])
        gate = DecodeGate(self)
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

    def test_async_decode_never_blocks_and_uses_ready_frame_or_skips(self):
        import threading
        from unittest.mock import patch
        from fusion.rgb.frames import FrameStore

        gate = threading.Event()
        started = threading.Event()
        self.addCleanup(gate.set)

        orig_decode = FrameStore._decode

        def slow_decode(store_self, item):
            if item[0] >= 0.02:
                started.set()
                gate.wait(timeout=5.0)
            return orig_decode(store_self, item)

        cam = down_camera([0.0, 0.0, 2.0])
        with patch.object(FrameStore, '_decode', slow_decode):
            # Case A: only frame is still decoding -> colour_scan must not block; skips and counts pending.
            col = colouriser({'cam': cam}, decode_threads=1)
            self.addCleanup(col.close)
            col.add_frame('cam', dict(sim_t=0.02), rgb=image(RED))
            self.assertTrue(started.wait(timeout=2.0))
            out = {}
            t = threading.Thread(target=lambda: out.setdefault('r', scan(col, [[0.0, 0.0, 0.0]], times=[0.02])), daemon=True)
            t.start()
            t.join(timeout=0.4)
            self.assertFalse(t.is_alive(), 'colour_scan blocked on unfinished decode future')
            self.assertEqual(out['r']['coloured'], 0)
            self.assertGreaterEqual(out['r'].get('pending_skips', 0), 1)

            # Case B: earlier frame already decoded, nearer frame still decoding -> uses ready frame without blocking.
            started.clear()
            col2 = colouriser({'cam': cam}, decode_threads=1, max_frame_offset_s=0.1)
            self.addCleanup(col2.close)
            col2.add_frame('cam', dict(sim_t=0.0), rgb=image(BLUE))
            # Wait for the first (fast) frame to finish decoding.
            for _ in range(200):
                if col2.stores['cam'].decoded >= 1:
                    break
                import time
                time.sleep(0.005)
            col2.add_frame('cam', dict(sim_t=0.03), rgb=image(RED))
            self.assertTrue(started.wait(timeout=2.0))
            out2 = {}
            t2 = threading.Thread(target=lambda: out2.setdefault('r', scan(col2, [[0.0, 0.0, 0.0]], times=[0.03])), daemon=True)
            t2.start()
            t2.join(timeout=0.4)
            self.assertFalse(t2.is_alive(), 'colour_scan blocked instead of using already-decoded frame')
            self.assertEqual(out2['r']['coloured'], 1)
            self.assertEqual(tuple(cloud(col2, [[0.0, 0.0, 0.0]])['rgb'][0]), BLUE)


class BoundedBacklog(unittest.TestCase):
    def test_backlog_is_bounded_with_oldest_dropped_and_counted(self):
        gate = DecodeGate(self)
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
        gate = DecodeGate(self)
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
