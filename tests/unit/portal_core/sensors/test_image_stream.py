"""portal_core/sensors/image_stream.py: frame schedule, delivery gate, off-loop PNG and JPEG encoding."""
from __future__ import annotations

import math
import tempfile
import threading
import unittest
from pathlib import Path

import numpy as np

from portal_core import Run, RunWriter
from portal_core.config import load_config
from portal_core.sensors.image_stream import FrameSchedule
from sim.acquisition.plan import PassPlan
from tests.fixtures.profile_sessions import install_profiler


class OffLoopEncoding(unittest.TestCase):
    """Asynchronous PNG keeps recorded pixels, order and index; live JPEG drops only display frames."""

    def frames(self, n=12):
        rng = np.random.default_rng(7)
        return [rng.integers(0, 256, size=(18, 32, 3), dtype=np.uint8) for _ in range(n)]

    def test_async_png_identical_to_sync_and_never_drops(self):
        from portal_core.sensors.image_stream import PngSink
        frames = self.frames()
        with tempfile.TemporaryDirectory() as tmp:
            runs = {}
            for threads, level in ((0, 6), (3, 6), (3, 1), (2, 0)):
                writer = RunWriter(Path(tmp) / f'{threads}_{level}')
                sink = PngSink(threads, max_pending=2)
                for k, px in enumerate(frames):
                    sink.submit(writer, 'rgb_top', px, dict(seq=k + 1, sim_t=1 + k / 30), level)
                sink.drain()
                sink.close()
                writer.finish(dict(streams={'rgb_top': dict(kind='rgb', directory='rgb_top')}))
                run = Run(writer.dir)
                runs[(threads, level)] = run
                self.assertEqual([e['seq'] for e in run.frames('rgb_top')], list(range(1, len(frames) + 1)))
                for e, px in zip(run.frames('rgb_top'), frames):
                    np.testing.assert_array_equal(run.load_rgb('rgb_top', e), px)
            sync, threaded = runs[(0, 6)], runs[(3, 6)]
            for a, b in zip(sync.frames('rgb_top'), threaded.frames('rgb_top')):
                self.assertEqual((sync.dir / 'rgb_top' / a['file']).read_bytes(),
                                 (threaded.dir / 'rgb_top' / b['file']).read_bytes())

    def test_rgba_buffer_stores_the_same_rgb_pixels_and_jpeg(self):
        from portal_core.sensors.image_stream import PngSink, encode_jpeg
        frames = self.frames(4)
        rgba = [np.dstack([f, np.full(f.shape[:2], 17 * k, np.uint8)]) for k, f in enumerate(frames)]
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            sink = PngSink(2, max_pending=3)
            for k, px in enumerate(rgba):
                sink.submit(writer, 'rgb_top', px, dict(seq=k + 1, sim_t=2 + k / 30), 6)
            sink.drain()
            sink.close()
            writer.finish(dict(streams={'rgb_top': dict(kind='rgb', directory='rgb_top')}))
            run = Run(writer.dir)
            for e, px in zip(run.frames('rgb_top'), frames):
                self.assertEqual((e['width'], e['height']), (32, 18))
                np.testing.assert_array_equal(run.load_rgb('rgb_top', e), px)
        self.assertEqual(encode_jpeg(rgba[1], 80), encode_jpeg(frames[1], 80))

    def test_png_failures_are_reported_not_swallowed(self):
        from portal_core.sensors.image_stream import PngSink
        for threads in (0, 2):
            with self.subTest(threads=threads), tempfile.TemporaryDirectory() as tmp:
                writer = RunWriter(Path(tmp))
                (writer.dir / 'rgb_top').mkdir()
                px = self.frames(2)
                name = f'{1.0:020.9f}.png'
                (writer.dir / 'rgb_top' / name).write_bytes(b'existing')
                sink = PngSink(threads, max_pending=1)
                sink.submit(writer, 'rgb_top', px[0], dict(seq=1, sim_t=1.0), 6)
                sink.submit(writer, 'rgb_top', px[1], dict(seq=2, sim_t=1.1), 6)
                failures = sink.close()                       # close drains: no worker error is lost
                self.assertEqual([(s, n, type(e)) for s, n, e in failures], [('rgb_top', name, FileExistsError)])
                self.assertEqual(sink.written, 1)
                self.assertEqual((writer.dir / 'rgb_top' / name).read_bytes(), b'existing')
                self.assertEqual(sink.close(), failures)      # idempotent

    def test_unclaimed_png_failures_are_logged_once(self):
        """A pass stopped by before_close and never finished still reports its PNG failures."""
        from portal_core.sensors.image_stream import PngSink
        with tempfile.TemporaryDirectory() as tmp:
            writer = RunWriter(Path(tmp))
            (writer.dir / 'rgb_top').mkdir()
            (writer.dir / 'rgb_top' / f'{1.0:020.9f}.png').write_bytes(b'existing')
            sink = PngSink(2, max_pending=2)
            sink.submit(writer, 'rgb_top', self.frames(1)[0], dict(seq=1, sim_t=1.0), 6)
            sink.close()                                   # stop(): drained, not yet reported
            with self.assertLogs('portal_core.sensors.image_stream', 'ERROR') as logs:
                self.assertEqual(sink.log_unclaimed(), 1)
            self.assertIn('FileExistsError', logs.output[0])
            self.assertEqual(sink.log_unclaimed(), 0)          # once
            claimed = PngSink(0, max_pending=1)
            claimed.failures.append(('rgb_top', 'x.png', OSError('disk full')))
            self.assertEqual(len(claimed.take_failures()), 1)  # finish() reported them
            self.assertEqual(claimed.log_unclaimed(), 0)

    def test_live_jpeg_drops_oldest_and_counts(self):
        from portal_core.sensors.image_stream import JpegPublisher

        class Gate:
            def __init__(self):
                self.go, self.sent = threading.Event(), []

            def publish_frame(self, entry, jpeg):
                self.go.wait(5)
                self.sent.append(entry['seq'])

        gate = Gate()
        pub = JpegPublisher(gate, 80, capacity=2)
        px = self.frames(1)[0]
        pub.submit(px, dict(seq=1))
        import time
        deadline = time.monotonic() + 5
        while pub.q and time.monotonic() < deadline:     # worker has taken seq 1 and blocks in publish
            time.sleep(0.01)
        for seq in range(2, 6):
            pub.submit(px, dict(seq=seq))
        gate.go.set()
        pub.close(5)
        self.assertEqual(gate.sent, [1, 4, 5])
        self.assertEqual(pub.counters(), dict(published=3, dropped=2, errors=0, pending_at_close=0, last_error=None))
        pub.submit(px, dict(seq=6))                      # after close: counted, never published
        self.assertEqual((pub.dropped, gate.sent[-1]), (3, 5))

    def test_live_jpeg_errors_counted_and_logged_pending_reported(self):
        from portal_core.sensors.image_stream import JpegPublisher

        class Failing:
            def publish_frame(self, entry, jpeg):
                raise ConnectionError('subscriber gone')

        px = self.frames(1)[0]
        for capacity in (0, 3):
            pub = JpegPublisher(Failing(), 80, capacity=capacity)
            with self.assertLogs('portal_core.sensors.image_stream', 'ERROR') as logs:
                for seq in (1, 2):
                    pub.submit(px, dict(seq=seq))
                pub.close(5)
            self.assertEqual((pub.errors, pub.published), (2, 0))
            self.assertIn('ConnectionError', pub.last_error)
            self.assertEqual(len(logs.records), 1)       # first failure logged with traceback, the rest counted

        class Stuck:
            def __init__(self):
                self.release = threading.Event()

            def publish_frame(self, entry, jpeg):
                self.release.wait(10)

        stuck = Stuck()
        pub = JpegPublisher(stuck, 80, capacity=4)
        for seq in range(1, 4):
            pub.submit(px, dict(seq=seq))
        with self.assertLogs('portal_core.sensors.image_stream', 'WARNING'):
            pub.close(0.2)
        self.assertEqual(pub.pending_at_close, 3)        # one in flight + two queued
        stuck.release.set()

    def test_delivery_gate_accounts_every_payload_and_keeps_one_per_slot(self):
        from portal_core.sensors.image_stream import DeliveryGate
        sched = FrameSchedule(1.0, 2.0, 30)
        gate = DeliveryGate(sched, (18, 32), max_bad=3)
        px = self.frames(1)[0]
        to_t = lambda r: r[0] / r[1]  # noqa: E731
        kept = []
        # 60 Hz renders from 0.9 s to 2.05 s, each delivered once, some twice (repeated payload), one without time
        for k in range(54, 124):
            ref = (k * 1_000_000_000 // 60, 1_000_000_000)
            for _ in range(2 if k % 7 == 0 else 1):
                r = gate.accept(ref, px, to_t)
                if r:
                    kept.append(r[0])
        self.assertIsNone(gate.accept(None, px, to_t))
        c = gate.counters
        self.assertEqual(kept, list(range(1, 31)))
        self.assertEqual(sched.missing, 0)
        self.assertEqual(c['delivered'], c['kept'] + sum(c[r] for r in DeliveryGate.REASONS))
        self.assertEqual((c['kept'], c['same_slot'], c['no_reference_time']), (30, 30, 1))
        self.assertEqual(c['repeated_reference_time'], sum(1 for k in range(54, 124) if k % 7 == 0))
        self.assertGreater(c['outside_window'], 0)

    def test_delivery_gate_mismatched_buffers(self):
        from portal_core.sensors.image_stream import DeliveryGate
        gate = DeliveryGate(FrameSchedule(0.0, 10.0, 30), (18, 32), max_bad=3)
        to_t = lambda r: r[0] / r[1]  # noqa: E731
        good, wrong = self.frames(1)[0], np.zeros((20, 32, 3), np.uint8)
        self.assertIsNone(gate.accept((0, 30), np.zeros((0,), np.uint8), to_t))      # empty: counted, slot stays open
        self.assertEqual(gate.accept((1, 30), good, to_t), (2, 1 / 30))
        self.assertIsNone(gate.accept((2, 30), wrong, to_t))
        self.assertEqual(gate.accept((3, 30), good, to_t)[0], 4)                    # a good frame resets the run
        self.assertIsNone(gate.accept((4, 30), wrong, to_t))
        self.assertIsNone(gate.accept((5, 30), wrong, to_t))
        with self.assertRaisesRegex(RuntimeError, 'resolution mismatch'):
            gate.accept((6, 30), wrong, to_t)
        self.assertEqual((gate.counters['empty_buffer'], gate.counters['shape_mismatch'], gate.anomalies), (1, 4, 5))

    def test_unusable_names_what_cannot_be_shown_and_leaves_the_window_to_the_gate(self):
        """The viewer path's filter: broken pixels, not cadence.

        A frame the window rejects is still worth showing (the cart has left, or the recording is
        sealed, and an operator is watching a dispatch), so `outside_window` and `same_slot` are NOT
        reasons here. A missing reference time, a repeat, an empty buffer or a wrong shape are: nothing
        can be drawn from them.
        """
        from portal_core.sensors.image_stream import DeliveryGate
        gate = DeliveryGate(FrameSchedule(0.0, 10.0, 30), (18, 32), max_bad=99)
        good, wrong = self.frames(1)[0], np.zeros((20, 32, 3), np.uint8)
        self.assertIsNone(gate.unusable((1, 30), good))
        self.assertEqual(gate.unusable(None, good), 'no_reference_time')
        self.assertEqual(gate.unusable((1, 0), good), 'no_reference_time')
        self.assertEqual(gate.unusable((1, 30), np.zeros((0,), np.uint8)), 'empty_buffer')
        self.assertEqual(gate.unusable((1, 30), None), 'empty_buffer')
        self.assertEqual(gate.unusable((1, 30), wrong), 'shape_mismatch')
        # Far outside the window, but perfectly drawable: this is the whole point of the preview path.
        self.assertIsNone(gate.unusable((9_999, 30), good))

    def test_unusable_compares_against_the_previous_delivery_not_this_one(self):
        """`accept` overwrites `last_ref` with the frame in hand, so the preview path needs its own record.

        Reading `last_ref` would make every preview a repeat of itself and show the viewer nothing.
        """
        from portal_core.sensors.image_stream import DeliveryGate
        gate = DeliveryGate(FrameSchedule(0.0, 10.0, 30), (18, 32), max_bad=99)
        good = self.frames(1)[0]
        to_t = lambda r: r[0] / r[1]  # noqa: E731
        # Used as the captures use it: accept() first, then ask about the delivery it was given.
        gate.accept((1, 30), good, to_t)
        self.assertIsNone(gate.unusable((1, 30), good), 'the frame accept() just took is not a repeat of itself')
        gate.accept((1, 30), good, to_t)                       # the same payload again: a genuine repeat
        self.assertEqual(gate.unusable((1, 30), good), 'repeated_reference_time')
        gate.accept((2, 30), good, to_t)
        self.assertIsNone(gate.unusable((2, 30), good))

    def test_unusable_counts_nothing_and_changes_no_state(self):
        """A pure predicate: asking it must not alter what accept() then does with the same delivery."""
        from portal_core.sensors.image_stream import DeliveryGate
        gate = DeliveryGate(FrameSchedule(0.0, 10.0, 30), (18, 32), max_bad=2)
        wrong = np.zeros((20, 32, 3), np.uint8)
        before = dict(gate.counters)
        for _ in range(10):
            gate.unusable((1, 30), wrong)
        self.assertEqual(gate.counters, before)
        self.assertEqual(gate.bad_run, 0, 'unusable must not advance the consecutive-bad-frame fault count')

    def test_23_hz_on_60_hz_timeline_counts_only_renderable_slots(self):
        """Basler 23 Hz: the last slot of [1.0, 7.7) starts at 7.6957 s and holds no 60 Hz render instant."""
        import math
        s = FrameSchedule(1.0, 7.7, 23, step=1 / 60)
        self.assertEqual((s.expected_nominal, s.expected), (155, 154))
        renders = [math.floor((60 + k) / 60 * 1e9) / 1e9 for k in range(0, 402)]     # 1.0 .. 7.6833, ns-quantized
        kept = [q for q in (s.select(t) for t in renders) if q is not None]
        self.assertEqual(kept, list(range(1, 155)))
        self.assertEqual(s.missing, 0)
        self.assertEqual(FrameSchedule(1.0, 7.7, 30, step=1 / 60).expected, 201)     # divisor rate: unchanged
        with self.assertRaises(ValueError):
            FrameSchedule(0, 1, 23, step=0)

    def test_schedule_peek_does_not_consume(self):
        s = FrameSchedule(0, 1, 30)
        self.assertEqual(s.peek(0.0), 1)
        self.assertEqual(s.peek(0.0), 1)
        self.assertEqual(s.received, 0)
        s.commit(1)
        self.assertIsNone(s.peek(0.01))
        self.assertEqual(s.peek(1 / 30), 2)
        with self.assertRaises(ValueError):
            s.commit(1)


class FrameScheduleCadence(unittest.TestCase):
    """Frame slots on the float64 timeline: no false loss, real gaps counted."""

    def test_cadence_float64_and_missing_slots(self):
        schedule = FrameSchedule(1, 7.7, 30)
        samples = [schedule.select(i / 60) for i in range(480)]
        self.assertEqual([s for s in samples if s is not None], list(range(1, 202)))
        self.assertEqual(schedule.missing, 0)
        schedule = FrameSchedule(1, 1.1, 30)
        self.assertEqual(schedule.select(1.0), 1)
        self.assertIsNone(schedule.select(1.0))
        self.assertEqual(schedule.select(1.07), 3)
        self.assertEqual(schedule.missing, 1)

    def test_nanosecond_quantized_camera_cadence_has_no_false_loss(self):
        import math
        schedule = FrameSchedule(1, 7.7, 30)
        times = [math.floor(i / 30 * 1e9) / 1e9 for i in range(30, 231)]
        self.assertEqual([schedule.select(t) for t in times], list(range(1, 202)))
        self.assertEqual(schedule.missing, 0)


def stamps(n_updates: int, dt: float, every: int, phase: int, quant: str, latency_s: float):
    """Delivered reference times on the timeline grid, quantized to integer ns, shifted by a float latency."""
    out = []
    for k in range(phase, n_updates, every):
        t = k * dt
        # Replicator reference times seen 2026-12-14: up to 2 ns below the exact grid time
        ns = dict(floor=math.floor(t * 1e9), round=round(t * 1e9), early=math.floor(t * 1e9) - 1,
                  late=math.ceil(t * 1e9) + 1)[quant]
        out.append(ns / 1e9 - latency_s)
    return out


class MultiTickSlots(unittest.TestCase):
    """A frame on a 30 Hz slot boundary arriving a few ns early must not fall into the previous slot."""

    def setUp(self):
        cfg = load_config(environ={}).as_dict()
        self.plan = PassPlan.from_config(cfg['capture'])
        self.sensors = cfg['sensors']

    def run_schedule(self, fps, every, phase, quant, latency_updates):
        dt = self.plan.dt
        s = FrameSchedule(*self.plan.window, fps, step=dt)
        seqs = [q for t in stamps(self.plan.n_updates + 10, dt, every, phase, quant, latency_updates * dt)
                if (q := s.select(t)) is not None]
        return s, seqs

    def test_thermal_30hz_keeps_every_slot(self):
        fps = float(self.sensors['thermal']['fps'])
        every = round(self.plan.updates_hz / fps)
        for phase in range(every):
            for quant in ('floor', 'round', 'early', 'late'):
                for lat in (0, 1, 2, 3):
                    s, seqs = self.run_schedule(fps, every, phase, quant, lat)
                    with self.subTest(phase=phase, quant=quant, latency=lat):
                        self.assertEqual(len(seqs), s.expected)
                        self.assertEqual(seqs, list(range(1, s.expected + 1)))     # contiguous, nothing same_slot
        self.assertEqual(s.expected, 201)                                          # 6.7 s window at 30 Hz

    def test_rgb_20hz_keeps_every_slot(self):
        """[USER 2026-12-19] RGB at 20 Hz under render_mode: rtx_multitick -- a frame every 3rd update,
        on every phase, must still fill each slot exactly once (was 23 fps, every update, 154 slots)."""
        for profile in ('dataset', 'live'):
            fps = float(self.sensors['rgb']['profiles'][profile]['fps'])
            every = round(self.plan.updates_hz / fps)
            self.assertEqual(every, 3, 'a 20 Hz tick on a 60 Hz timeline renders every 3rd update')
            for phase in range(every):
                for quant in ('floor', 'round', 'early', 'late'):
                    for lat in (0, 2):
                        s, seqs = self.run_schedule(fps, every, phase, quant, lat)
                        with self.subTest(profile=profile, phase=phase, quant=quant, latency=lat):
                            self.assertEqual(len(seqs), s.expected)
                            self.assertEqual(seqs, list(range(1, s.expected + 1)))  # contiguous
                            self.assertEqual(s.expected, 134)                       # 6.7 s window at 20 Hz


class DeliveryGateBuffers(unittest.TestCase):
    """Buffers other than RGB (segmentation ids) pass the same delivery gate."""

    def test_delivery_gate_for_segmentation_buffers(self):
        from portal_core.sensors.image_stream import DeliveryGate, FrameSchedule
        gate = DeliveryGate(FrameSchedule(0.0, 1.0, 30, step=1 / 60), (4, 6), 3, dtype=np.uint32, channels=None)
        ok = np.zeros((4, 6), np.uint32)
        self.assertEqual(gate.accept((0, 1), ok, lambda r: r[0] / r[1])[0], 1)
        self.assertIsNone(gate.accept((1, 30), np.zeros((4, 6, 1), np.uint32), lambda r: r[0] / r[1]))   # 3-D rejected
        self.assertIsNone(gate.accept((2, 30), ok.astype(np.uint16), lambda r: r[0] / r[1]))             # dtype rejected
        self.assertEqual(gate.counters['shape_mismatch'], 2)
        with self.assertRaises(RuntimeError):                                                                 # persistent
            gate.accept((3, 30), ok[:2], lambda r: r[0] / r[1])
        self.assertTrue(DeliveryGate(FrameSchedule(0, 1, 30), (4, 6), 2).accept((0, 1), np.zeros((4, 6, 3), np.uint8),
                                                                                lambda r: 0.0))      # RGB default


class ProfilerSpans(unittest.TestCase):
    """The encoder threads report their work to the profiler."""

    def test_image_stream_spans(self):
        import numpy as np

        from portal_core.sensors.image_stream import JpegPublisher, PngSink
        p = install_profiler(self)
        published = []

        class Pub:
            def publish_frame(self, entry, jpeg):
                published.append((entry, len(jpeg)))
        j = JpegPublisher(Pub(), quality=80, capacity=0)               # inline encode
        j.submit(np.zeros((8, 8, 3), np.uint8), dict(stream='rgb_top'))
        self.assertEqual(len(published), 1)

        class Writer:
            frame_index = {'rgb_top': [dict(file='f.png')]}

            def write_rgb_frame(self, stream, rgb, entry, compress_level, executor):
                return executor.submit(lambda: 10)
        sink = PngSink(threads=1, max_pending=2)
        sink.submit(Writer(), 'rgb_top', np.zeros((2, 2, 3), np.uint8), {}, 1)
        sink.close()
        names = [(e[1], (e[6] or {}).get('stream')) for e in p.drain() if e[0] == 'X']
        self.assertIn(('rgb.jpeg_encode', 'rgb_top'), names)
        self.assertIn(('rgb.png_backpressure', 'rgb_top'), names)


class ProbeEventUpdates(unittest.TestCase):
    """The updates at which render_latency steps the cart, one change per render phase."""

    def test_two_changes_up_to_period_two(self):
        from portal_core.sensors.image_stream import probe_event_updates
        for period in (1, 2):
            self.assertEqual(probe_event_updates(6, 9, period), [6, 15])

    def test_one_change_per_phase_from_period_three(self):
        """[2026-12-19] 20 Hz RGB on a 60 Hz timeline: two changes bound the latency to two lags that
        differ by at most one, so they never pin it. A change per residue mod period does."""
        from portal_core.sensors.image_stream import probe_event_updates
        self.assertEqual(probe_event_updates(7, 9, 3), [7, 18, 29])
        for period in (3, 4, 5, 6):
            updates = probe_event_updates(6, 9, period)
            self.assertEqual(len(updates), period)
            self.assertEqual(updates[0], 6)                                      # first change unmoved
            self.assertTrue(all(b - a >= 9 for a, b in zip(updates, updates[1:])))  # each pose held
            # Every period of the run is measured from these same events, not just the longest: the
            # probe runs one camera per tick rate. A gap that stalls mod 2 fails thermal's 30 Hz.
            for p in range(1, period + 1):
                self.assertEqual(len({u % p for u in updates}), p,
                                 f'max_period {period}: {updates} misses a phase mod {p}')
