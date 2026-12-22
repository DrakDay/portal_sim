"""sim/acquisition/acoustic.py with the real RunWriter and Run: a pass on disk, live, unsaved and aborted."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from portal_core.runs import truth
from portal_core.runs.reader import Run
from portal_core.runs.replay import iter_replay
from portal_core.runs.writer import RunWriter
from tests.fixtures.acoustic_pass import capture, record, sound_defect


class AcousticCaptureTests(unittest.TestCase):
    def write(self, tmp, **kw):
        writer = RunWriter(Path(tmp), reserved_root=Path(tmp) / 'reserved', pass_id='pass_test')
        cap, manifest, blocks = record([sound_defect()], writer=writer, **kw)
        diagnostics = {}
        self.assertEqual(cap.finish(manifest['streams'], diagnostics), [])
        writer.finish({k: v for k, v in manifest.items() if k != 'pass_id'})
        return cap, Run(writer.dir), blocks, diagnostics

    def test_the_recording_reads_back_as_the_blocks_that_were_published(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            cap, run, blocks, _ = self.write(tmp, until=2.5)
            self.assertEqual(run.acoustic_streams, ['acoustic_left', 'acoustic_right'])
            got = [s for s in iter_replay(run, feed_audio=True) if s['kind'] == 'audio']
            self.assertEqual(len(got), 2 * 15)
            sent = {(b.stream, b.entry['seq']): b.samples for b in blocks}
            for s in got[::17]:
                np.testing.assert_array_equal(s['samples'], sent[s['stream'], s['entry']['seq']])
            meta = json.loads((run.dir / 'acoustic_left' / 'meta.json').read_text(encoding='utf-8'))
            self.assertEqual((meta['unit'], len(meta['microphones_portal_m'])), ('Pa', 64))

    def test_the_blocks_cover_the_window_and_stop_at_its_end(self):
        cap = capture()
        self.assertAlmostEqual(cap.plan.window[0] + cap.blocks * cap.block_s, cap.plan.window[1], delta=cap.block_s)
        self.assertLessEqual(cap.blocks * cap.block_s, cap.plan.window[1] - cap.plan.window[0] + 1e-6)

    def test_an_aborted_pass_keeps_only_what_arrived(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            cap, run, _, diagnostics = self.write(tmp, until=2.0)
            n = len(run.audio_blocks('acoustic_left'))
            self.assertEqual(n, 10)
            self.assertEqual(np.load(run.dir / 'acoustic_left' / 'waveform.npy', mmap_mode='r').shape, (64, n * cap.n))
            self.assertEqual(diagnostics['acoustic_left']['blocks_missing'], cap.blocks - n)

    def test_what_was_injected_is_written_to_truth_only(self):
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            _, run, _, _ = self.write(tmp, until=1.2)
            events = json.loads((run.dir / truth.TRUTH_DIR / truth.SOUND_EVENTS_FILE).read_text(encoding='utf-8'))
            self.assertEqual(events['sound_defects'], [sound_defect()])
            with np.load(run.dir / truth.TRUTH_DIR / truth.SOUND_SOURCES_FILE) as z:
                self.assertEqual(z['xyz_portal_m'].shape, (5, len(z['t']), 3))
            self.assertNotIn('noisy', json.dumps(dict(run.manifest)))
            self.assertNotIn('noisy', (run.dir / 'acoustic_left' / 'meta.json').read_text(encoding='utf-8'))

    def test_an_unsaved_pass_is_published_and_finishes_without_a_writer(self):
        cap, _, blocks = record(until=1.35)
        self.assertEqual([b.entry['seq'] for b in blocks if b.stream == 'acoustic_left'], [0, 1, 2])
        self.assertEqual({b.entry['pass_id'] for b in blocks}, {'pass_test'})
        streams = {}
        self.assertEqual(cap.finish(streams, {}), [])
        self.assertEqual(streams, {})

    def test_a_failed_block_ends_the_pass_with_the_reason(self):
        cap = capture()
        cap.start(None, generation='g', epoch=1)
        cap._synthesizers = lambda: 1 / 0
        cap.advance(1.2)
        cap.stop()
        with self.assertRaisesRegex(RuntimeError, 'acoustic capture failed'):
            cap.check()
        self.assertEqual(len(cap.finish({}, {})), 1)

    def test_the_same_capture_runs_a_second_pass(self):
        cap = capture()
        for epoch in (1, 2):
            cap.start(None, generation='g', epoch=epoch)
            cap.advance(1.25)
            cap.stop()
            cap.check()
            self.assertEqual(cap.kept, dict(acoustic_left=2, acoustic_right=2))


if __name__ == '__main__':
    unittest.main()
