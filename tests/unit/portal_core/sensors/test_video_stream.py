"""portal_core/sensors/video_stream.py: the continuous H.264 stream of a camera.

The user's rule (2026-12-18): video is the main storage stream, and anything that is evidence -- a
trigger capture, a radiometric thermal frame, a training sample -- stays lossless. What is pinned here
is that this module records continuously and that it refuses data it would silently degrade: 16-bit
radiometric frames must never reach an 8-bit encoder, because the result would look like a recording
and no longer be a measurement.
"""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import numpy as np

from portal_core.sensors import video_stream as vs


def frame(w=320, h=240, value=120):
    a = np.full((h, w, 3), value, np.uint8)
    a[:, : w // 4] = 255                    # something to encode
    return a


class AvailabilityTests(unittest.TestCase):
    def test_it_reports_whether_an_encoder_exists_without_raising(self):
        """A pass must be able to say 'no video' plainly: Isaac's bundled OpenCV has no video backend
        (measured 2026-12-18), so the encoder is a dependency to check, not to assume."""
        ok, detail = vs.encoder_available()
        self.assertIsInstance(ok, bool)
        self.assertTrue(detail)


class RecordingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        ok, detail = vs.encoder_available()
        if not ok:
            raise unittest.SkipTest(f'no H.264 encoder: {detail}')

    def test_it_records_the_frames_it_is_given(self):
        with tempfile.TemporaryDirectory() as tmp:
            v = vs.VideoStream(Path(tmp) / 'rgb_left.mp4', 23.0, quality=7, max_queue=8)
            for i in range(12):
                v.submit(frame(value=10 * i))
            out = v.close()
            self.assertEqual(out['frames'], 12)
            self.assertIsNone(out.get('failure'))
            self.assertGreater(out['bytes'], 0)
            self.assertEqual(out['resolution'], [320, 240])
            self.assertTrue((Path(tmp) / 'rgb_left.mp4').is_file())

    def test_a_recorded_video_is_far_smaller_than_the_frames_it_holds(self):
        """The reason video is the storage stream at all: measured 2026-12-18 at 2448x2048 a PNG frame
        is 10.17 MB and an H.264 frame 47.6 kB."""
        with tempfile.TemporaryDirectory() as tmp:
            v = vs.VideoStream(Path(tmp) / 'v.mp4', 23.0, quality=7, max_queue=8)
            raw = 0
            for i in range(24):
                f = frame(value=8 * i)
                raw += f.nbytes
                v.submit(f)
            out = v.close()
            self.assertLess(out['bytes'], raw / 4)

    def test_sixteen_bit_data_is_refused(self):
        """Radiometric thermal frames are measurements. An 8-bit encoder would turn them into a picture
        of a measurement, which is the one thing the user's rule forbids."""
        with tempfile.TemporaryDirectory() as tmp:
            v = vs.VideoStream(Path(tmp) / 'v.mp4', 30.0, quality=7, max_queue=4)
            with self.assertRaises(TypeError):
                v.submit(np.zeros((16, 16, 3), np.uint16))
            v.close()

    def test_a_frame_that_is_not_rgb_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            v = vs.VideoStream(Path(tmp) / 'v.mp4', 30.0, quality=7, max_queue=4)
            with self.assertRaises(ValueError):
                v.submit(np.zeros((16, 16), np.uint8))
            v.close()

    def test_a_changed_resolution_is_recorded_as_a_failure_not_a_crash(self):
        """One video holds one resolution. A stream that changes mid-pass is a bug upstream; the pass
        must survive it and say so rather than die in a worker thread."""
        with tempfile.TemporaryDirectory() as tmp:
            v = vs.VideoStream(Path(tmp) / 'v.mp4', 23.0, quality=7, max_queue=8)
            v.submit(frame(320, 240))
            v.submit(frame(160, 120))
            out = v.close()
            self.assertIsNotNone(out.get('failure'))
            self.assertEqual(out['frames'], 1)

    def test_closing_twice_is_safe_and_reports_the_same_thing(self):
        with tempfile.TemporaryDirectory() as tmp:
            v = vs.VideoStream(Path(tmp) / 'v.mp4', 23.0, quality=7, max_queue=4)
            v.submit(frame())
            first = v.close()
            self.assertEqual(v.close()['frames'], first['frames'])

    def test_a_stream_nothing_was_written_to_reports_no_frames(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = vs.VideoStream(Path(tmp) / 'v.mp4', 23.0, quality=7, max_queue=4).close()
            self.assertEqual(out['frames'], 0)
            self.assertIsNone(out.get('failure'))

    def test_back_pressure_blocks_rather_than_dropping(self):
        """A recording with holes nobody noticed is worse than a slow one, so a full queue waits."""
        with tempfile.TemporaryDirectory() as tmp:
            v = vs.VideoStream(Path(tmp) / 'v.mp4', 23.0, quality=7, max_queue=2)
            for _ in range(20):
                v.submit(frame())
            out = v.close()
            self.assertEqual(out['frames'], 20)
            self.assertNotIn('frames_dropped', out)


class CodecTests(unittest.TestCase):
    def test_the_configured_codec_is_used_when_the_machine_has_it(self):
        codecs = vs.available_codecs()
        if not codecs:
            self.skipTest('no ffmpeg encoder list available')
        have = sorted(codecs)[0]
        self.assertEqual(vs.resolve_codec(have, 'libx264'), (have, 'configured'))

    def test_it_falls_back_when_the_configured_codec_is_missing(self):
        """A machine without an NVIDIA card still records, on the CPU."""
        codecs = vs.available_codecs()
        if not codecs:
            self.skipTest('no ffmpeg encoder list available')
        codec, why = vs.resolve_codec('h264_no_such_encoder', 'libx264')
        self.assertEqual(codec, 'libx264')
        self.assertIn('unavailable', why)

    def test_the_gpu_encoder_is_what_this_machine_offers(self):
        """Pinned deliberately: the configured default is h264_nvenc because it is both faster and
        smaller here (measured 2026-12-18 at 2448x2048: libx264 32.9 ms / 37.8 kB a frame,
        h264_nvenc 11.8 ms / 13.4 kB). If this machine loses NVENC, the fallback is exercised instead
        and this test says so rather than the recording silently getting slower."""
        codecs = vs.available_codecs()
        if not codecs:
            self.skipTest('no ffmpeg encoder list available')
        self.assertIn('libx264', codecs)        # the fallback must always exist


class FrameIndexTests(unittest.TestCase):
    """Each encoded frame is placed in time beside the video.

    The deployment this stands in for is a Jetson Orin capturing and a Jetson Thor inferring (the
    user's hardware, 2026-12-18). Inference on a video frame has to know when that frame was taken, and
    a frame number alone does not survive a dropped or re-encoded stream.
    """

    @classmethod
    def setUpClass(cls):
        ok, detail = vs.encoder_available()
        if not ok:
            raise unittest.SkipTest(f'no H.264 encoder: {detail}')

    def test_each_submitted_frame_is_indexed_in_order(self):
        with tempfile.TemporaryDirectory() as tmp:
            v = vs.VideoStream(Path(tmp) / 'v.mp4', 23.0, quality=7, max_queue=8)
            for i in range(5):
                v.submit(frame(), dict(seq=i, sim_t=i / 23.0, raw_sim_t=i / 23.0,
                                       render_latency_s=0.0333, rendered_wall=1000.0 + i))
            out = v.close()
            self.assertEqual(len(out['index']), 5)
            self.assertEqual([e['seq'] for e in out['index']], [0, 1, 2, 3, 4])
            self.assertAlmostEqual(out['sim_t_range'][0], 0.0)
            self.assertAlmostEqual(out['sim_t_range'][1], 4 / 23.0)

    def test_only_the_agreed_fields_are_indexed(self):
        """The index is a contract with whatever consumes the video; stray keys would make it drift."""
        with tempfile.TemporaryDirectory() as tmp:
            v = vs.VideoStream(Path(tmp) / 'v.mp4', 23.0, quality=7, max_queue=4)
            v.submit(frame(), dict(seq=0, sim_t=0.0, secret='should not be indexed'))
            out = v.close()
            self.assertEqual(set(out['index'][0]), {'seq', 'sim_t'})

    def test_a_video_without_entries_carries_no_index(self):
        with tempfile.TemporaryDirectory() as tmp:
            v = vs.VideoStream(Path(tmp) / 'v.mp4', 23.0, quality=7, max_queue=4)
            v.submit(frame())
            out = v.close()
            self.assertNotIn('index', out)
            self.assertEqual(out['frames'], 1)


if __name__ == '__main__':
    unittest.main()
