"""sim/scene_builder/robot/capture.py: the payload video's frame accounting.

On 2026-12-19 a mission's `ptz_rgb.mp4` held 607 frames -- 20.23 s -- for a mission that simulated about
119.7 s: roughly 83 % of its frames never reached the encoder. The video spliced what survived into one
continuous strip, which is what the hard cuts the user saw actually were. Two defects made that possible:

1. an empty annotator buffer was skipped with a bare `continue`, counted nowhere and logged nowhere, and
2. `video_frames` was incremented regardless, so even the frame NUMBER did not reveal the loss.

The module needs Kit, so `PayloadCapture` cannot be constructed here. The accounting is pure Python
though, so these cases drive the real methods on an instance whose `__init__` is bypassed, with fake
annotators and videos -- the arithmetic that was wrong is the arithmetic under test. The wiring that
needs Isaac (the tick rate reaching RtxCamera) is checked by reading the syntax tree instead.
"""
from __future__ import annotations

import ast
import sys
import types
import unittest

import numpy as np

from tests.fixtures.repository import ROOT

CAPTURE = ROOT / 'sim' / 'scene_builder' / 'robot' / 'capture.py'
MISSION = ROOT / 'sim' / 'liveview' / 'mission_phase.py'

RGB = 'ptz_rgb'
THERMAL = 'ptz_thermal'


def _capture_module():
    """sim.scene_builder.robot.capture with `payload` stubbed.

    capture.py imports `payload` inside its functions, and payload.py imports pxr at module level. Only
    the two stream names are needed here, so the stub keeps these cases free of USD entirely -- the
    arithmetic under test is plain Python.

    A real payload module (on a machine that has pxr) is left alone, and a stub is never left behind for
    another test in the same process to import by accident: the caller removes it in addCleanup.
    """
    name = 'sim.scene_builder.robot.payload'
    if name in sys.modules:
        return _import_capture(), None
    stub = types.ModuleType(name)
    stub.RGB, stub.THERMAL = RGB, THERMAL
    sys.modules[name] = stub
    return _import_capture(), name


def _import_capture():
    from sim.scene_builder.robot import capture as capture_module
    return capture_module


class _Annotator:
    """Returns the queued buffers in order; an empty array stands for 'the renderer had nothing ready'."""

    def __init__(self, frames):
        self.frames = list(frames)

    def get_data(self):
        return self.frames.pop(0) if self.frames else np.zeros(0)


class _Video:
    def __init__(self):
        self.frames = []

    def submit(self, frame, entry=None):
        self.frames.append(frame)


def _capture(buffers: dict, module):
    """A PayloadCapture with its Kit-dependent __init__ bypassed, wired to fakes."""
    cap = object.__new__(module.PayloadCapture)
    cap.channels = {which: dict(annotator=_Annotator(frames), resolution=(4, 4), tick_rate=30.0,
                               camera=None, sensor=None)
                    for which, frames in buffers.items()}
    cap.videos = {which: _Video() for which in buffers}
    cap.video_counters = {which: dict(recorded=0, empty_buffer=0, not_renderable=0, rejected=0)
                          for which in buffers}
    cap.video_frames = 0
    cap.video_synth = None
    cap.video_id_to_path = {}
    cap.video_thermal_cfg = {}
    cap.video_resolution = None
    return cap


def _frame(value: int = 7):
    return np.full((4, 4, 4), value, dtype=np.uint8)


class FrameAccounting(unittest.TestCase):
    def setUp(self):
        module, stubbed = _capture_module()
        if stubbed is not None:
            self.addCleanup(sys.modules.pop, stubbed, None)
        self.module = module

    def capture(self, buffers: dict):
        return _capture(buffers, self.module)

    def test_an_empty_buffer_is_counted_not_silently_skipped(self):
        """The defect itself: a frame the renderer never produced must leave a trace."""
        cap = self.capture({RGB: [_frame(), np.zeros(0), _frame(), np.zeros(0), np.zeros(0)]})
        for _ in range(5):
            cap.record_video_frame()

        counters = cap.video_diagnostics()[RGB]
        self.assertEqual(counters['recorded'], 2)
        self.assertEqual(counters['empty_buffer'], 3)
        self.assertEqual(counters['attempted'], 5)
        self.assertEqual(counters['recorded_fraction'], 0.4)
        self.assertEqual(len(cap.videos[RGB].frames), 2, 'only real frames reach the encoder')

    def test_video_frames_counts_recorded_frames_not_attempts(self):
        """Before the fix this advanced on every call, so 607 frames looked like 607 samples kept."""
        cap = self.capture({RGB: [np.zeros(0), np.zeros(0), _frame()]})
        for _ in range(3):
            cap.record_video_frame()

        self.assertEqual(cap.video_frames, 1)
        self.assertEqual(cap.video_diagnostics()[RGB]['empty_buffer'], 2)

    def test_a_fully_empty_run_records_nothing_and_says_so(self):
        cap = self.capture({RGB: [np.zeros(0)] * 4})
        for _ in range(4):
            cap.record_video_frame()

        counters = cap.video_diagnostics()[RGB]
        self.assertEqual((cap.video_frames, counters['recorded'], counters['empty_buffer']), (0, 0, 4))
        self.assertEqual(counters['recorded_fraction'], 0.0)

    def test_every_frame_delivered_loses_nothing(self):
        cap = self.capture({RGB: [_frame() for _ in range(6)]})
        for _ in range(6):
            cap.record_video_frame()

        counters = cap.video_diagnostics()[RGB]
        self.assertEqual((counters['recorded'], counters['attempted']), (6, 6))
        self.assertEqual(counters['recorded_fraction'], 1.0)
        self.assertEqual(counters['empty_buffer'] + counters['not_renderable'] + counters['rejected'], 0)

    def test_a_frame_that_cannot_be_rendered_is_its_own_reason(self):
        """The thermal head without a synthesiser: a real buffer, but no picture can be made of it."""
        cap = self.capture({THERMAL: [_frame(), _frame()]})
        cap.video_synth = None                       # _video_rgb returns None for the thermal channel
        for _ in range(2):
            cap.record_video_frame()

        counters = cap.video_diagnostics()[THERMAL]
        self.assertEqual((counters['recorded'], counters['not_renderable']), (0, 2))
        self.assertEqual(counters['empty_buffer'], 0, 'the buffer was not empty; the reason differs')

    def test_a_raising_annotator_is_counted_and_the_dispatch_continues(self):
        class Exploding:
            def get_data(self):
                raise RuntimeError('annotator is gone')

        cap = self.capture({RGB: []})
        cap.channels[RGB]['annotator'] = Exploding()
        with self.assertLogs('sim.scene_builder.robot.capture', level='ERROR'):
            cap.record_video_frame()

        self.assertEqual(cap.video_diagnostics()[RGB]['rejected'], 1)

    def test_each_camera_keeps_its_own_tally(self):
        cap = self.capture({RGB: [_frame(), np.zeros(0)], THERMAL: [_frame(), _frame()]})
        cap.video_synth = None
        for _ in range(2):
            cap.record_video_frame()

        diag = cap.video_diagnostics()
        self.assertEqual(diag[RGB]['recorded'], 1)
        self.assertEqual(diag[RGB]['empty_buffer'], 1)
        self.assertEqual(diag[THERMAL]['not_renderable'], 2)

    def test_the_synthesiser_sequence_skips_frames_that_were_never_taken(self):
        """A dropped frame must not consume a sequence number: the noise model advances per frame."""
        seen = []

        class Synth:
            def frame(self, raw, id_to_path, seq):
                seen.append(seq)
                class F:
                    observed_c = np.zeros((4, 4))
                return F()

        cap = self.capture({THERMAL: [_frame(), np.zeros(0), _frame()]})
        cap.video_synth = Synth()
        cap.video_thermal_cfg = dict(range_c=(0.0, 100.0),
                                     palette_stops=[[0.0, 0, 0, 0], [1.0, 255, 255, 255]])
        for _ in range(3):
            cap.record_video_frame()

        self.assertEqual(seen, [0, 1], 'the empty update consumed no sequence number')
        counters = cap.video_diagnostics()[THERMAL]
        self.assertEqual((counters['recorded'], counters['empty_buffer'], counters['rejected']),
                         (2, 1, 0))

    def test_diagnostics_are_empty_without_a_video(self):
        cap = self.capture({})
        cap.videos = {}
        cap.record_video_frame()                     # must not raise
        self.assertEqual(cap.video_diagnostics(), {})


class Wiring(unittest.TestCase):
    """What needs Isaac to execute, read off the syntax tree instead."""

    def test_payload_capture_takes_a_video_rate_and_ticks_the_camera_with_it(self):
        tree = ast.parse(CAPTURE.read_text(encoding='utf-8'))
        cls = next(n for n in ast.walk(tree)
                   if isinstance(n, ast.ClassDef) and n.name == 'PayloadCapture')
        init = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '__init__')
        names = {a.arg for a in init.args.kwonlyargs} | {a.arg for a in init.args.args}
        self.assertIn('video_rate_hz', names, 'the sampling rate must reach the render product')

        source = ast.unparse(init)
        self.assertIn('RtxCamera', source)
        self.assertIn('tick_rate=tick', source)
        self.assertIn('CameraSensor', source)

    def test_the_mission_passes_the_configured_video_rate(self):
        source = MISSION.read_text(encoding='utf-8')
        self.assertIn('video_rate_hz=', source)
        self.assertIn("rate_hz", source)

    def test_a_multitick_render_product_is_not_destroyed_as_a_replicator_handle(self):
        """A CameraSensor's render product is a Usd prim: calling destroy() on it raises at teardown."""
        tree = ast.parse(CAPTURE.read_text(encoding='utf-8'))
        cls = next(n for n in ast.walk(tree)
                   if isinstance(n, ast.ClassDef) and n.name == 'PayloadCapture')
        close = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'close')
        source = ast.unparse(close)
        self.assertIn('destroy()', source)
        self.assertIn("sensor", source, 'destroy() must be guarded by whether a wrapper owns the product')


if __name__ == '__main__':
    unittest.main()
