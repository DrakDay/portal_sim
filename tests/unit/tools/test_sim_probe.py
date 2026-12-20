"""tools/sim_probe.py: the parts that work without Isaac Sim.

The probe itself needs Kit, but the two things most likely to go wrong quietly do not: reading a
recorded MP4's real dimensions, and refusing to write where a recording lives.
"""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from tests.fixtures.repository import ROOT
from tools.sim_probe import MODES, PROBE_ROOT, _mp4_resolution, parse_args, probe_dir

RECORDINGS = sorted((ROOT / 'wip' / 'data' / 'probes').glob('*_ptz-video/video/*.mp4'))


class Mp4Resolution(unittest.TestCase):
    """Read from the container, never from the configuration.

    The configuration claimed 1920x1080 throughout the period when the encoder was being handed another
    device's size, so a check that trusts it proves nothing. cv2.VideoCapture cannot open these files in
    this Isaac build (isOpened() False, 0x0 dimensions, measured 2026-12-20), which is why the ISO
    14496-12 `tkhd` box is parsed directly: it needs no codec.
    """

    def setUp(self):
        self.tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))

    def test_a_missing_file_reads_as_none(self):
        self.assertIsNone(_mp4_resolution(self.tmp / 'nope.mp4'))

    def test_an_empty_file_reads_as_none(self):
        (self.tmp / 'empty.mp4').write_bytes(b'')
        self.assertIsNone(_mp4_resolution(self.tmp / 'empty.mp4'))

    def test_a_file_without_a_track_header_reads_as_none(self):
        (self.tmp / 'garbage.mp4').write_bytes(b'not an mp4 at all' * 50)
        self.assertIsNone(_mp4_resolution(self.tmp / 'garbage.mp4'))

    def test_a_truncated_file_reads_as_none_rather_than_a_wrong_size(self):
        """A half-written recording must not answer with a plausible-looking resolution."""
        (self.tmp / 'short.mp4').write_bytes(b'\x00' * 24 + b'tkhd' + b'\x00' * 8)
        self.assertIsNone(_mp4_resolution(self.tmp / 'short.mp4'))

    def test_it_reads_a_synthetic_version_0_track_header(self):
        """v0 tkhd: version+flags(4) creation(4) modification(4) id(4) reserved(4) duration(4),
        then reserved(8) layer(2) alternate_group(2) volume(2) reserved(2) matrix(36), then 16.16
        width and height."""
        body = bytes([0]) + b'\x00\x00\x00'                 # version 0 + flags
        body += b'\x00' * 20                                 # creation..duration
        body += b'\x00' * (8 + 2 + 2 + 2 + 2 + 36)            # reserved..matrix
        body += (1920 << 16).to_bytes(4, 'big') + (1080 << 16).to_bytes(4, 'big')
        (self.tmp / 'v0.mp4').write_bytes(b'\x00\x00\x00\x00' + b'tkhd' + body)
        self.assertEqual(_mp4_resolution(self.tmp / 'v0.mp4'), (1920, 1080))

    def test_it_reads_a_synthetic_version_1_track_header(self):
        """v1 widens creation/modification/duration to 64 bits; the dimensions sit 12 bytes later."""
        body = bytes([1]) + b'\x00\x00\x00'
        body += b'\x00' * 32                                 # creation(8) modification(8) id(4) res(4) duration(8)
        body += b'\x00' * (8 + 2 + 2 + 2 + 2 + 36)
        body += (640 << 16).to_bytes(4, 'big') + (512 << 16).to_bytes(4, 'big')
        (self.tmp / 'v1.mp4').write_bytes(b'\x00\x00\x00\x00' + b'tkhd' + body)
        self.assertEqual(_mp4_resolution(self.tmp / 'v1.mp4'), (640, 512))

    @unittest.skipUnless(RECORDINGS, 'no probe recording in wip/data/probes')
    def test_it_reads_the_recordings_this_machine_produced(self):
        """The L1 result itself: the payload's two heads record at their own sizes."""
        sizes = {path.stem: _mp4_resolution(path) for path in RECORDINGS}
        for stem, size in sizes.items():
            with self.subTest(stem=stem):
                self.assertIsNotNone(size, f'{stem}: no track header')
        if 'ptz_rgb' in sizes:
            self.assertEqual(sizes['ptz_rgb'], (1920, 1080))
        if 'ptz_thermal' in sizes:
            self.assertEqual(sizes['ptz_thermal'], (640, 512))


class ProbeOutput(unittest.TestCase):
    def test_the_default_directory_is_under_the_probe_root(self):
        """Never runs/: a probe is not a recording, and nothing downstream may mistake one for a pass."""
        out = probe_dir(None, 'ptz-video')
        self.assertIn(PROBE_ROOT.as_posix(), out.as_posix())
        self.assertNotIn('/runs/', out.as_posix())
        self.assertTrue(out.name.endswith('_ptz-video'))

    def test_an_explicit_directory_is_used_as_given(self):
        self.assertEqual(probe_dir('somewhere/else', 'ptz-video'), Path('somewhere/else'))


class Arguments(unittest.TestCase):
    def test_every_mode_parses(self):
        for mode in MODES:
            with self.subTest(mode=mode):
                self.assertEqual(parse_args(['--mode', mode]).mode, mode)

    def test_a_mode_is_required(self):
        with self.assertRaises(SystemExit):
            parse_args([])

    def test_an_unknown_mode_is_refused(self):
        with self.assertRaises(SystemExit):
            parse_args(['--mode', 'everything'])


if __name__ == '__main__':
    unittest.main()
