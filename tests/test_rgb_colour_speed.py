"""Stage-8 speed options (fusion/rgb_colour.py): on-demand decoding with deferred colouring, prefetch, stable-voxel
skip and JPEG decoder choice. Deterministic synthetic cameras; no Isaac Sim."""
from __future__ import annotations

import io
import sys
import threading
import unittest
from unittest.mock import patch

import numpy as np

from fusion.rgb_colour import FrameStore, RgbColouriser, decode_jpeg_reduced

from test_rgb_colour import BLUE, GREEN, RED, cloud, colouriser, down_camera, image, scan

CAM = down_camera([0.0, 0.0, 2.0])
P0 = [[0.0, 0.0, 0.0]]


def jpeg(arr: np.ndarray) -> bytes:
    from PIL import Image
    buf = io.BytesIO()
    Image.fromarray(arr).save(buf, 'JPEG', quality=92)
    return buf.getvalue()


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


class JpegDecoderTests(unittest.TestCase):
    def test_opencv_and_pil_give_same_size_and_pixels(self):
        rng = np.random.default_rng(0)
        arr = (rng.random((96, 160, 3)) * 255).astype(np.uint8)
        data = jpeg(arr)
        for width in (40, 64, 160):
            a = decode_jpeg_reduced(data, width, 'pil')
            b = decode_jpeg_reduced(data, width, 'opencv')
            self.assertEqual(a.shape, b.shape)
            self.assertLessEqual(int(np.abs(a.astype(int) - b.astype(int)).max()), 1)

    def test_opencv_missing_falls_back_to_pil(self):
        data = jpeg(np.full((48, 64, 3), 200, np.uint8))
        with patch.dict(sys.modules, {'cv2': None}):
            img = decode_jpeg_reduced(data, 32, 'opencv')
        self.assertEqual(img.shape, (24, 32, 3))


if __name__ == '__main__':
    unittest.main()
