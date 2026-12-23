"""backend/sources/replay.py: a recorded pass delivered in the live message format (controls, seek, prefetch)."""
from __future__ import annotations

import tempfile
import threading
import time
import unittest
from pathlib import Path

import numpy as np

from backend.sources.replay import ReplaySource
from portal_core import Run, RunWriter
from portal_core.live.control import COMPLETED, IDLE, PAUSED, RUNNING
from portal_core.runs.view_recording import ViewRecorder
from portal_core.sensors import thermal as th
from tests.fixtures.free_camera import VALID_CAMERA
from tests.fixtures.live_session import META, points, synthetic_run, wait_until
from tests.fixtures.rgb_recording import rgb_run
from tests.fixtures.thermal_stream import thermal_run


class ReplayTests(unittest.TestCase):
    def test_replay_controls_and_message_format(self):
        from backend.sources.replay import ReplaySource
        with tempfile.TemporaryDirectory() as tmp:
            w = RunWriter(Path(tmp))
            for k in range(5):
                for s in ('lidar_left', 'lidar_right'):
                    w.write_lidar_scan(s, points(5, 0.1 * k), 0.1 * k, 0.1 * k + 0.1, {})
            w.finish(dict(streams={s: dict(kind='lidar') for s in ('lidar_left', 'lidar_right')}, devices=META['devices'],
                          calibration=META['calibration'], plan=dict(defects=['hidden'])))
            run = Run(w.dir)
            msgs = []
            src = ReplaySource(run, msgs.append, rate=None, status_hz=50, rtf_window_s=1)
            src.start()
            self.addCleanup(src.close)
            self.assertNotIn('plan', msgs[0]['meta'])                          # observation allowlist only
            self.assertFalse(src.control('view', dict(preset='overview'), 'r0')['ok'])
            self.assertFalse(src.control('pause', {}, 'r1')['ok'])
            a = src.control('start', {}, 'r2')
            self.assertEqual((a['ok'], a['state'], a['epoch']), (True, RUNNING, 1))
            self.assertTrue(wait_until(lambda: src.state == COMPLETED))
            scans = [m for m in msgs if m['type'] == 'scan']
            self.assertEqual(len(scans), 10)
            self.assertEqual([m['entry']['t_end'] for m in scans], sorted(m['entry']['t_end'] for m in scans))
            self.assertEqual(set(scans[0]) >= {'stream', 'entry', 'points', 'received_wall', 'published_wall'}, True)
            a = src.control('reset', {}, 'r3')
            self.assertEqual((a['state'], a['epoch'], src.cursor), (IDLE, 2, 0))
            self.assertEqual([m['epoch'] for m in msgs if m['type'] == 'meta'], [0, 1, 2])

    def test_replay_has_no_presentation_camera(self):
        from backend.sources.replay import ReplaySource
        with tempfile.TemporaryDirectory() as tmp:
            w = RunWriter(Path(tmp))
            w.write_lidar_scan('lidar_left', points(5, 0.0), 0.0, 0.1, {})
            w.finish(dict(streams=dict(lidar_left=dict(kind='lidar')), devices=META['devices'], calibration=META['calibration']))
            src = ReplaySource(Run(w.dir), lambda m: None, rate=None, status_hz=50, rtf_window_s=1)
            src.start()
            self.addCleanup(src.close)
            self.assertFalse(src.control('camera', dict(VALID_CAMERA), 'r0')['ok'])


class ReplayViewTests(unittest.TestCase):
    """The pictures the viewer was shown and the robot's walk, replayed on the pass clock."""

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        run = synthetic_run(tmp.name, scans=4)               # scans end at 0.1 .. 0.4 s
        rec = ViewRecorder(run.dir, run.pass_id, dict(presentation=dict(kind='presentation', frames_per_sim_s=10)))
        for k in range(1, 9):
            rec.frame(dict(sim_t=k / 10, pass_id=run.pass_id, epoch=1, generation='old', seq=k), b'sim%d' % k)
        rec.frame(dict(stream='ptz_rgb_live', robot=True, sim_t=0.75, pass_id=run.pass_id), b'ptz')
        for t, phase in ((0.5, 'approach'), (0.7, 'capture'), (0.8, None)):
            rec.status(dict(sim_t=t, pass_id=run.pass_id, mission=dict(active=phase is not None, phase=phase, waypoint='wp_1')))
        rec.close()
        self.msgs = []
        self.src = ReplaySource(run, self.msgs.append, rate=None, status_hz=50, rtf_window_s=1)
        self.src.start()
        self.addCleanup(self.src.close)

    def pictures(self, epoch):
        return [(m['entry'].get('stream', 'presentation'), m['jpeg']) for m in self.msgs
                if m['type'] == 'frame' and m['acq']['epoch'] == epoch]

    def test_pictures_continue_after_the_last_scan_under_the_replays_own_identity(self):
        self.src.control('start', {}, 'r1')
        self.assertTrue(wait_until(lambda: self.src.state == COMPLETED))
        got = self.pictures(1)
        self.assertEqual([j for s, j in got if s == 'presentation'], [b'sim%d' % k for k in range(1, 9)])
        self.assertIn(('ptz_rgb_live', b'ptz'), got)
        entry = next(m['entry'] for m in self.msgs if m['type'] == 'frame')
        self.assertEqual((entry['generation'], entry['epoch']), (self.src.generation, 1))

    def test_the_phases_are_known_from_the_start_and_the_stream_is_announced(self):
        meta = self.msgs[0]['meta']
        self.assertEqual([(p['t'], p['phase']) for p in meta['phases']], [(0.5, 'approach'), (0.7, 'capture'), (0.8, None)])
        self.assertEqual(meta['streams']['presentation']['frames_per_sim_s'], 10)

    def test_a_seek_delivers_the_latest_picture_and_the_robots_state_at_that_time(self):
        self.src.control('seek', dict(t=0.72), 'r1')
        self.assertTrue(wait_until(lambda: self.src.seek_to is None))
        self.assertEqual(self.pictures(1), [('presentation', b'sim7')])
        self.assertEqual(self.src.status()['mission']['phase'], 'capture')

    def test_a_restart_puts_the_robot_back(self):
        self.src.control('seek', dict(t=0.72), 'r1')
        self.assertTrue(wait_until(lambda: self.src.seek_to is None))
        self.src.control('reset', {}, 'r2')
        self.assertFalse(self.src.status()['mission']['active'])


class ReplayDeliveryOrderTests(unittest.TestCase):
    """A scan being delivered when reset / pause is requested is delivered before the acknowledgement."""

    def run_case(self, cmd):
        from backend.sources.replay import ReplaySource
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        run = synthetic_run(tmp.name)
        msgs, entered, release = [], threading.Event(), threading.Event()

        def on_message(m):
            if m['type'] == 'scan' and not entered.is_set():
                entered.set()
                release.wait(5)                            # delivery of the first scan is held here
            msgs.append(m)

        src = ReplaySource(run, on_message, rate=None, status_hz=50, rtf_window_s=1)
        src.start()
        self.addCleanup(src.close)
        src.control('start', {}, 'r1')
        self.assertTrue(entered.wait(5))
        result = {}
        t = threading.Thread(target=lambda: result.update(src.control(cmd, {}, 'r2')))
        t.start()
        t.join(0.3)
        self.assertTrue(t.is_alive(), f'{cmd} acknowledged while a scan was still being delivered')
        release.set()
        t.join(5)
        self.assertTrue(result['ok'])
        return msgs, result

    def test_no_old_scan_after_reset_ack(self):
        msgs, result = self.run_case('reset')
        new_meta = next(i for i, m in enumerate(msgs) if m['type'] == 'meta' and m['epoch'] == result['epoch'])
        late = [m for m in msgs[new_meta:] if m['type'] == 'scan' and m['acq']['epoch'] != result['epoch']]
        self.assertEqual(late, [])
        self.assertTrue(all(m['acq']['epoch'] == 1 for m in msgs[:new_meta] if m['type'] == 'scan'))

    def test_no_scan_after_pause_ack(self):
        msgs, _ = self.run_case('pause')
        count = sum(m['type'] == 'scan' for m in msgs)
        time.sleep(0.3)
        self.assertEqual(sum(m['type'] == 'scan' for m in msgs), count)


class ReplaySeekTests(unittest.TestCase):
    def test_seek_redelivers_up_to_target_in_a_new_epoch_then_holds(self):
        from backend.sources.replay import ReplaySource
        with tempfile.TemporaryDirectory() as tmp:
            run = synthetic_run(tmp, scans=6)                 # scans end at 0.1 .. 0.6 s, two streams
            msgs = []
            src = ReplaySource(run, msgs.append, rate=1.0, status_hz=50, rtf_window_s=1)
            src.start()
            self.addCleanup(src.close)
            a = src.control('seek', dict(t=0.35), 'r1')
            self.assertEqual((a['ok'], a['state'], a['epoch']), (True, PAUSED, 1))
            self.assertTrue(wait_until(lambda: src.seek_to is None))
            scans = [m for m in msgs if m['type'] == 'scan' and m['acq']['epoch'] == 1]
            self.assertEqual(sorted(round(m['entry']['t_end'], 6) for m in scans), [0.1, 0.1, 0.2, 0.2, 0.3, 0.3])
            self.assertEqual((src.state, round(src.sim_t, 6)), (PAUSED, 0.3))
            time.sleep(0.2)                                   # held: nothing more is delivered while paused
            self.assertEqual(len([m for m in msgs if m['type'] == 'scan' and m['acq']['epoch'] == 1]), 6)
            self.assertIsNone(msgs[-1]['status']['seeking'] if msgs[-1]['type'] == 'status' else None)
            src.control('speed', dict(rate=None), 'r2')
            self.assertTrue(src.control('resume', {}, 'r3')['ok'])
            self.assertTrue(wait_until(lambda: src.state == COMPLETED))
            self.assertEqual(len([m for m in msgs if m['type'] == 'scan' and m['acq']['epoch'] == 1]), 12)

    def test_seek_backwards_and_past_the_end(self):
        from backend.sources.replay import ReplaySource
        with tempfile.TemporaryDirectory() as tmp:
            run = synthetic_run(tmp, scans=4)
            msgs = []
            src = ReplaySource(run, msgs.append, rate=None, status_hz=50, rtf_window_s=1)
            src.start()
            self.addCleanup(src.close)
            src.control('seek', dict(t=99.0), 'r1')
            self.assertTrue(wait_until(lambda: src.seek_to is None))
            self.assertEqual(len([m for m in msgs if m['type'] == 'scan' and m['acq']['epoch'] == 1]), 8)
            src.control('seek', dict(t=0.1), 'r2')
            self.assertTrue(wait_until(lambda: src.seek_to is None))
            ep2 = [m for m in msgs if m['type'] == 'scan' and m['acq']['epoch'] == 2]
            self.assertEqual([round(m['entry']['t_end'], 6) for m in ep2], [0.1, 0.1])
            self.assertEqual([m['epoch'] for m in msgs if m['type'] == 'meta'], [0, 1, 2])


class ReplayPrefetchTests(unittest.TestCase):
    def test_prefetch_delivers_the_same_messages_in_the_same_order(self):
        import numpy as np
        from backend.sources.replay import ReplaySource

        def replay(run, **kw):
            msgs = []
            src = ReplaySource(run, msgs.append, rate=None, status_hz=50, rtf_window_s=1, **kw)
            src.start()
            self.addCleanup(src.close)
            src.control('start', {}, 'r1')
            self.assertTrue(wait_until(lambda: src.state == COMPLETED))
            return [m for m in msgs if m['type'] == 'scan']

        with tempfile.TemporaryDirectory() as tmp:
            run = synthetic_run(tmp, scans=8)
            seq, par = replay(run), replay(run, prepare_threads=4, lookahead_items=6)
            self.assertEqual([(m['stream'], m['entry']['t_end']) for m in seq], [(m['stream'], m['entry']['t_end']) for m in par])
            for a, b in zip(seq, par):
                np.testing.assert_array_equal(a['points'], b['points'])


class ReplayRgbFrames(unittest.TestCase):
    """Recorded RGB frames are delivered with their recorded identity and camera."""

    def test_replay_frame_identity_and_recorded_camera(self):
        with tempfile.TemporaryDirectory() as tmp:
            run, _, _ = rgb_run(Path(tmp))
            frames, arrived = [], threading.Event()
            def receive(msg):
                if msg['type'] == 'frame':
                    frames.append(msg)
                    arrived.set()
            source = ReplaySource(run, receive, rate=None, status_hz=100, rtf_window_s=2)
            source.start()
            try:
                source.control('start', {}, 'test')
                self.assertTrue(arrived.wait(5))
                frame = frames[0]
                self.assertEqual(frame['entry']['camera'], run.manifest['calibration']['rgb_top'])
                self.assertEqual(frame['acq'], dict(generation=source.generation, epoch=1))
                self.assertEqual(frame['entry']['epoch'], 1)
                self.assertEqual(frame['entry']['sim_t'], run.frames('rgb_top')[0]['sim_t'])
            finally:
                source.close()

    def test_recording_without_rgb_remains_readable(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            writer.finish(dict(streams={}))
            run = Run(writer.dir)
            self.assertEqual(run.rgb_streams, [])
            source = ReplaySource(run, lambda _: None, rate=None, status_hz=10, rtf_window_s=2)
            self.assertEqual(source.items, [])


class ReplayThermalFrames(unittest.TestCase):
    def test_thermal_frames_at_preview_rate_in_live_format(self):
        from backend.sources.replay import ReplaySource
        from portal_core.live.control import COMPLETED
        with tempfile.TemporaryDirectory() as tmp:
            run = thermal_run(tmp)
            msgs = []
            src = ReplaySource(run, msgs.append, rate=None, status_hz=50, rtf_window_s=1)
            src.start()
            self.addCleanup(src.close)
            self.assertTrue(src.control('start', {}, 'r1')['ok'])
            self.assertTrue(wait_until(lambda: src.state == COMPLETED))
            frames = [m for m in msgs if m['type'] == 'frame']
            self.assertEqual([m['entry']['seq'] for m in frames], [2, 4, 6])        # 30 Hz recorded -> 15 Hz preview
            for m in frames:
                th.validate_frame_entry(m['entry'], live=True)
                self.assertEqual(m['entry']['kind'], 'thermal')
                self.assertEqual(m['jpeg'][:2], b'\xff\xd8')
            grid = th.decode_grid(frames[0]['entry']['radiometric'])
            np.testing.assert_allclose(grid, 21.0, atol=0.05)                    # seq 2 = 21 deg C
