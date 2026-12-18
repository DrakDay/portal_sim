"""portal_core/runs/reader.py and writer.py: what is written to runs/<pass_id>/ and what an observer may read back."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from portal_core import LIDAR_DTYPE, RunWriter
from portal_core.sensors import thermal as th
from tests.fixtures.lidar_recording import lidar_points, lidar_run
from tests.fixtures.rgb_recording import rgb_run
from tests.fixtures.thermal_stream import thermal_run


class LidarScans(unittest.TestCase):
    def test_roundtrip_and_allowlist(self):
        with tempfile.TemporaryDirectory() as d:
            a = lidar_points(np.ones((5, 3)), np.arange(5) * 0.01 + 1.0)
            run = lidar_run(Path(d), {'lidar_left': [(1.0, a)], 'lidar_right': [(1.0, a)]})
            self.assertEqual(run.lidar_streams, ['lidar_left', 'lidar_right'])
            self.assertNotIn('plan', run.manifest)                    # generation-only keys are hidden
            got = list(run.iter_scans())
            self.assertEqual(len(got), 2)
            self.assertEqual(got[0]['points'].dtype, LIDAR_DTYPE)
            self.assertEqual(got[0]['points']['t'].dtype, np.float64)


class RgbFrames(unittest.TestCase):
    """Lossless RGB frames: written once, read back exactly, confined to the stream directory."""

    def test_lossless_roundtrip_append_only_and_allowlist(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, pixels, writer = rgb_run(Path(tmp))
            entry = run.frames('rgb_top')[0]
            self.assertEqual(entry['sim_t'], 1.000000001)
            np.testing.assert_array_equal(run.load_rgb('rgb_top', entry), pixels)
            self.assertTrue(run.frame_jpeg('rgb_top', entry).startswith(b'\xff\xd8'))
            self.assertNotIn('labels', run.manifest)
            before = (writer.dir / 'rgb_top' / entry['file']).read_bytes()
            with self.assertRaises(ValueError):
                writer.write_rgb_frame('rgb_top', pixels, entry)
            self.assertEqual((writer.dir / 'rgb_top' / entry['file']).read_bytes(), before)
            with self.assertRaises(ValueError):
                run.load_rgb('rgb_top', dict(file='../manifest.json'))


class ThermalFrames(unittest.TestCase):
    """T2 writer / reader: recorded radiometric frames and generation truth (no Isaac)."""

    def entry(self, seq, sim_t):
        return dict(generation='g', epoch=1, pass_id='x', stream='thermal_left', instrument=True, kind='thermal', seq=seq,
                    sim_t=sim_t, raw_sim_t=sim_t, reference_time=dict(referenceTimeNumerator=0, referenceTimeDenominator=1),
                    encoding='png16_kelvin', kelvin_per_lsb=0.01)

    def test_frames_round_trip_and_truth_isolation(self):
        import json
        import tempfile
        from concurrent.futures import ThreadPoolExecutor
        from portal_core import Run, RunWriter
        rng = np.random.default_rng(3)
        temps = [rng.uniform(15, 90, (48, 64)) for _ in range(3)]
        temps[1][0, 0] = np.nan                                         # no data -> raw 0 -> NaN when read
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            with ThreadPoolExecutor(2) as pool:
                futures = [writer.write_thermal_frame('thermal_left', th.celsius_to_raw(t, 0.01), self.entry(k + 1, 1 + k / 30),
                                                      executor=pool) for k, t in enumerate(temps)]
                futures += [writer.write_thermal_mask('thermal_left', 1 + k / 30, np.full((48, 64), k, np.uint16), executor=pool)
                            for k in range(3)]
                for f in futures:
                    f.result()
            writer.write_thermal_instances('thermal_left', {'0': '', '1': '/World/Cart/test/bearing_1_left'})
            writer.write_thermal_events(dict(defects=[], parts={}))
            with self.assertRaises(ValueError):                         # times must increase
                writer.write_thermal_frame('thermal_left', th.celsius_to_raw(temps[0], 0.01), self.entry(9, 1.0))
            with self.assertRaises(ValueError):                         # contract: kind / encoding
                writer.write_thermal_frame('thermal_left', th.celsius_to_raw(temps[0], 0.01), dict(self.entry(9, 2.0), kind='rgb'))
            writer.finish(dict(streams={'thermal_left': dict(kind='thermal', instrument=True, directory='thermal_left',
                                                             encoding='png16_kelvin', unit='K', kelvin_per_lsb=0.01)}))
            run = Run(writer.dir)
            self.assertEqual(run.thermal_streams, ['thermal_left'])
            frames = run.frames('thermal_left')
            self.assertEqual([f['seq'] for f in frames], [1, 2, 3])
            for f, t in zip(frames, temps):
                back = run.load_thermal_c('thermal_left', f)
                ok = np.isfinite(t)
                np.testing.assert_allclose(back[ok], t[ok], atol=0.005 + 1e-9)
                self.assertTrue(np.isnan(back[~ok]).all())
            truth = writer.dir / 'truth' / 'thermal_left'
            self.assertEqual(len(list(truth.glob('*.png'))), 3)
            self.assertEqual(json.loads((truth / 'instances.json').read_text())['1'], '/World/Cart/test/bearing_1_left')
            self.assertTrue((writer.dir / 'truth' / 'thermal_events.json').exists())
            with self.assertRaises(ValueError):                         # observation reader cannot reach truth/
                run.load_thermal_c('thermal_left', dict(file='../truth/thermal_events.json'))
            with self.assertRaises(ValueError):
                run.load_thermal_c('rgb_top', frames[0])


class ThermalStreams(unittest.TestCase):
    def test_failed_thermal_png_is_not_indexed(self):
        """MINOR 4: the frame index never lists a PNG that was not written."""
        import tempfile
        import numpy as np
        from unittest.mock import patch
        from portal_core import RunWriter
        from portal_core.sensors import thermal as th
        with tempfile.TemporaryDirectory() as tmp:
            w = RunWriter(Path(tmp))
            e = dict(generation='g', epoch=1, pass_id=w.pass_id, stream='thermal_left', instrument=True, kind='thermal',
                     seq=1, sim_t=1.0, raw_sim_t=1.0, reference_time={}, encoding='png16_kelvin', kelvin_per_lsb=0.01)
            raw = th.celsius_to_raw(np.full((4, 6), 20.0), 0.01)
            with patch('portal_core.sensors.thermal.encode_png16', side_effect=OSError('disk full')):
                with self.assertRaises(OSError):
                    w.write_thermal_frame('thermal_left', raw, e)
            self.assertEqual(w.frame_index.get('thermal_left'), [])
            w.write_thermal_frame('thermal_left', raw, dict(e, seq=2, sim_t=1.1))
            self.assertEqual([f['seq'] for f in w.frame_index['thermal_left']], [2])

    def test_rgb_readers_reject_thermal_streams(self):
        """MINOR 7."""
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            run = thermal_run(tmp)
            entry = run.frames('thermal_left')[0]
            with self.assertRaises(ValueError):
                run.load_rgb('thermal_left', entry)
            with self.assertRaises(ValueError):
                run.frame_jpeg('thermal_left', entry)
            self.assertEqual(run.load_thermal_c('thermal_left', entry).shape, (48, 64))


class IncompleteRuns(unittest.TestCase):
    """A pass that did not finish is marked and is not offered as a recording."""

    def test_incomplete_marker(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            try:
                raise RuntimeError('render product lost')
            except RuntimeError:
                marker = writer.mark_incomplete('RuntimeError: render product lost', end_reason='error', epoch=3)
            data = json.loads(marker.read_text(encoding='utf-8'))
            self.assertEqual(marker.name, 'INCOMPLETE.json')
            self.assertEqual((data['pass_id'], data['end_reason'], data['epoch'], data['manifest_written']),
                             (writer.pass_id, 'error', 3, False))
            self.assertIn('render product lost', data['traceback'])


class PassIdTests(unittest.TestCase):
    """Recording ids are timestamps (2026-12-18, the user's choice), not a counter."""

    def test_the_id_is_a_readable_local_timestamp(self):
        from datetime import datetime

        from portal_core.runs.writer import new_pass_id

        fixed = datetime(2026, 12, 18, 14, 30, 52)
        self.assertEqual(new_pass_id(now=fixed), 'pass_20261218_143052')
        self.assertEqual(new_pass_id('live_', now=fixed), 'live_20261218_143052')

    def test_ids_sort_chronologically_by_name(self):
        """A counter needed every existing directory scanned to find the next number; a timestamp does
        not, and still lists in the order things happened."""
        from datetime import datetime

        from portal_core.runs.writer import new_pass_id

        stamps = [datetime(2026, 12, 18, 9, 5, 1), datetime(2026, 12, 18, 14, 30, 52),
                  datetime(2026, 12, 19, 0, 0, 0)]
        ids = [new_pass_id(now=t) for t in stamps]
        self.assertEqual(ids, sorted(ids))

    def test_a_second_recording_in_the_same_second_does_not_overwrite_the_first(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            first = RunWriter(root, pass_id='pass_20261218_143052')
            second = RunWriter(root, pass_id='pass_20261218_143052')
            self.assertNotEqual(first.dir, second.dir)
            self.assertEqual(second.pass_id, second.dir.name)
            self.assertTrue(first.dir.is_dir() and second.dir.is_dir())

    def test_an_id_can_be_issued_before_the_writer_exists(self):
        """A live pass needs an id even when it is not going to be saved: the gateway, the viewer and the
        live channel all carry pass_id, and an unsaved pass must not need a second format."""
        from portal_core.runs.writer import new_pass_id

        with tempfile.TemporaryDirectory() as d:
            issued = new_pass_id()
            writer = RunWriter(Path(d), pass_id=issued)
            self.assertEqual(writer.pass_id, issued)
            self.assertEqual(writer.dir.name, issued)
