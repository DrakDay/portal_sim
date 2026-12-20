"""A live pass the operator chose not to save must still synthesise, count and preview (2026-12-18 rule).

Both capture classes take a `writer=None` in that case. The rule is easy to break by conflating "no
writer" with "no pass": thermal did exactly that until 2026-12-19, counting every frame of an unsaved
pass as `outside_pass` and returning before the synthesis and the preview its own docstring promises.
RGB separates the two with an `accepting` flag and a comment saying why; thermal now does the same.

These modules import omni/isaacsim at module level, so they cannot be imported here. The property under
test is structural -- which condition gates the callback, and whether the optional PNG sink is
dereferenced -- so it is read from the syntax tree, as test_payload_video.py does for the same reason.
"""
from __future__ import annotations

import ast
import unittest

from tests.fixtures.repository import ROOT

THERMAL = ROOT / 'sim' / 'acquisition' / 'thermal.py'
RGB = ROOT / 'sim' / 'acquisition' / 'rgb.py'


def _class(path, name: str) -> ast.ClassDef:
    tree = ast.parse(path.read_text(encoding='utf-8'))
    return next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef) and n.name == name)


def _method(path, cls_name: str, method: str) -> ast.FunctionDef:
    cls = _class(path, cls_name)
    return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == method)


class ThermalAcceptsFramesWithoutAWriter(unittest.TestCase):
    def test_on_frame_is_gated_by_accepting_not_by_the_writer(self):
        source = ast.unparse(_method(THERMAL, 'ThermalCapture', 'on_frame'))
        self.assertIn('self.accepting', source,
                      'an unsaved pass has no writer but is still running')
        self.assertNotIn('self.writer is None', source,
                         'gating on the writer drops every frame of an unsaved pass')

    def test_the_flag_is_opened_by_start_and_closed_by_stop(self):
        start = ast.unparse(_method(THERMAL, 'ThermalCapture', 'start'))
        stop = ast.unparse(_method(THERMAL, 'ThermalCapture', 'stop'))
        self.assertIn('self.accepting = True', start)
        self.assertIn('self.accepting = False', stop)

    def test_writing_the_png16_still_requires_a_writer(self):
        """Only the measurement needs a writer; the synthesis and the preview do not."""
        source = ast.unparse(_method(THERMAL, 'ThermalCapture', '_process'))
        self.assertIn('writer is not None', source)


class RgbFinishesAnUnsavedPass(unittest.TestCase):
    def test_finish_does_not_dereference_the_png_sink_unconditionally(self):
        """self.png is None for an unsaved pass, and finish() used to read .wait_s off it and crash."""
        source = ast.unparse(_method(RGB, 'RgbCapture', 'finish'))
        for attribute in ('self.png.wait_s', 'self.png.bytes'):
            with self.subTest(attribute=attribute):
                index = source.find(attribute)
                self.assertNotEqual(index, -1, f'{attribute} is still reported')
                self.assertIn('self.png is not None', source[:index] + source[index:],
                              'the read must be guarded')
        # Every read of the sink in finish() sits in a conditional expression; none is bare.
        tree = ast.parse(source)
        guarded = {ast.unparse(n) for n in ast.walk(tree) if isinstance(n, ast.IfExp)}
        for attribute in ('self.png.wait_s', 'self.png.bytes'):
            with self.subTest(attribute=attribute):
                self.assertTrue(any(attribute in g and 'self.png is not None' in g for g in guarded),
                                f'{attribute} must be read only when the sink exists')

    def test_on_frame_is_gated_by_accepting_not_by_the_writer(self):
        source = ast.unparse(_method(RGB, 'RgbCapture', 'on_frame'))
        self.assertIn('self.accepting', source)


if __name__ == '__main__':
    unittest.main()
