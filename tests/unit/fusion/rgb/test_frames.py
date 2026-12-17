"""fusion/rgb/frames.py: frame store, reduced decoding and decode statistics."""
from __future__ import annotations

import io
import sys
import unittest
from unittest.mock import patch

import numpy as np

from fusion.rgb.frames import FrameStore, decode_jpeg_reduced
from tests.fixtures.rgb_colouring import BLUE, RED, W, down_camera, image


class LosslessFrames(unittest.TestCase):
    """Recorded PNG frames are reduced to the configured sample width."""

    def test_lossless_arrays_reduce_to_their_own_width(self):
        arr = np.zeros((48, 640, 3), np.uint8)
        arr[:, 1::2] = 200                                         # alternating columns: box reduction averages them
        for width, shape, value in ((640, (48, 640, 3), None), (320, (24, 320, 3), 100), (100, (8, 107, 3), None)):
            store = FrameStore('cam', None, 1.0, 64, lossless_width_px=width)
            store.add(dict(sim_t=0.0), rgb=arr)
            img = store.image(store.frames[0])
            self.assertEqual(img.shape, shape)
            if value is not None:
                self.assertTrue((img == value).all())

    def test_lossless_width_defaults_to_jpeg_sample_width(self):
        store = FrameStore('cam', None, 1.0, 160)
        store.add(dict(sim_t=0.0), rgb=np.zeros((48, 640, 3), np.uint8))
        self.assertEqual(store.image(store.frames[0]).shape[1], 160)


def jpeg(arr: np.ndarray) -> bytes:
    from PIL import Image
    buf = io.BytesIO()
    Image.fromarray(arr).save(buf, 'JPEG', quality=92)
    return buf.getvalue()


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


class DecodeCounters(unittest.TestCase):
    """Decode statistics stay consistent when frames are decoded on several threads."""

    def test_decode_counters_are_thread_safe(self):
        import threading
        from concurrent.futures import ThreadPoolExecutor
        from unittest.mock import patch
        import fusion.rgb.colouring as rc_mod
        from fusion.rgb.frames import FrameStore

        barrier = threading.Barrier(2, timeout=2.0)
        tl = threading.local()

        def synced_perf_counter():
            n = getattr(tl, 'n', 0)
            tl.n = n + 1
            if n == 0:
                return 10.0
            barrier.wait()
            return 11.0

        with ThreadPoolExecutor(max_workers=2) as pool:
            store = FrameStore('cam', down_camera([0.0, 0.0, 2.0]), 1.0, W, executor=pool)
            with patch.object(rc_mod.time, 'perf_counter', synced_perf_counter):
                store.add(dict(sim_t=0.0), rgb=image(RED))
                store.add(dict(sim_t=0.1), rgb=image(BLUE))
                pool.shutdown(wait=True)
        self.assertEqual(store.decoded, 2)
        self.assertAlmostEqual(store.decode_s, 2.0, places=6)
