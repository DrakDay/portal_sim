"""portal_core/sensors/media_foundation.py: a real MP4 from the encoder Windows ships, on the CPU so it runs anywhere."""
from __future__ import annotations

import struct
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from portal_core.sensors import media_foundation as mf


def _box(data: bytes, name: bytes) -> int:
    """Offset of a box's payload in an MP4."""
    at = data.find(name)
    if at < 0:
        raise AssertionError(f'no {name!r} in the file')
    return at + 4


@unittest.skipUnless(sys.platform == 'win32' and mf.available()[0], 'needs Windows Media Foundation')
class RealFile(unittest.TestCase):
    def write(self, frames, size=(320, 240), fps=20.0):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'v.mp4'
            writer = mf.Mp4Writer(path, size, fps, quality=70, hardware=False)
            for i in range(frames):
                writer.append(np.full((size[1], size[0], 3), 10 * i, np.uint8))
            writer.close()
            writer.close()
            return writer, path.read_bytes()

    def test_every_frame_is_in_the_file_at_the_right_rate(self):
        writer, data = self.write(12)
        self.assertEqual(writer.encoder, mf.SOFTWARE)
        self.assertIn(b'avc1', data)
        self.assertEqual(struct.unpack_from('>I', data, _box(data, b'stsz') + 8)[0], 12)
        mdhd = _box(data, b'mdhd')
        timescale, duration = struct.unpack_from('>II', data, mdhd + 12) if data[mdhd] == 0 else \
            struct.unpack_from('>IQ', data, mdhd + 20)
        self.assertAlmostEqual(duration / timescale, 12 / 20.0, places=2)

    def test_a_size_h264_cannot_hold_is_refused(self):
        with self.assertRaisesRegex(ValueError, 'even'):
            self.write(1, size=(321, 240))

    def test_a_path_that_cannot_be_written_is_an_error(self):
        with self.assertRaises(OSError):
            mf.Mp4Writer(Path('no/such/folder/v.mp4'), (320, 240), 20.0, quality=70, hardware=False)


class ColourPlanes(unittest.TestCase):
    def test_colour_is_interleaved_after_the_luma(self):
        rgb = np.zeros((4, 8, 3), np.uint8)
        rgb[..., 0] = 255                                       # red: U below, V above the neutral 128
        nv12 = mf._nv12(rgb)
        self.assertEqual(nv12.shape, (6, 8))
        self.assertTrue((nv12[4:, 0::2] < 128).all() and (nv12[4:, 1::2] > 200).all())


@unittest.skipUnless(sys.platform == 'win32' and mf.available()[0], 'needs Windows Media Foundation')
class OpeningTogether(unittest.TestCase):
    def test_encoders_open_one_at_a_time(self):
        """Seven streams of a pass start on the same frame, each on its own thread. The GPU encoder crashed or hung when
        two of them opened at once (measured 2026-12-22)."""
        inside, most = [], []

        def slow_open(writer, *_):
            inside.append(writer)
            most.append(len(inside))
            time.sleep(0.01)
            inside.remove(writer)

        with mock.patch.object(mf.Mp4Writer, '_open', slow_open):
            threads = [threading.Thread(target=mf.Mp4Writer, args=(Path('unused.mp4'), (320, 240), 20.0),
                                        kwargs=dict(quality=70, hardware=True)) for _ in range(7)]
            for t in threads:
                t.start()
            for t in threads:
                t.join()
        self.assertEqual(most, [1] * 7)


if __name__ == '__main__':
    unittest.main()
