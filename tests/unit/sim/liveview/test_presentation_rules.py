"""sim/liveview/presentation.py: the two rules in it that were measured, not chosen.

The module imports `pxr` (it drives the camera prim and reads an annotator), so it cannot be imported
without Isaac. `frame_time` is pure arithmetic, so it is lifted out of the syntax tree and executed
against a stand-in -- that tests the behaviour rather than a transcription of it. The still-render
refusal cannot be executed here, so it is checked as structure.
"""
from __future__ import annotations

import ast
import unittest

from tests.fixtures.repository import ROOT

PRES = ROOT / 'sim' / 'liveview' / 'presentation.py'


def _method(name):
    tree = ast.parse(PRES.read_text(encoding='utf-8'))
    cls = next(n for n in ast.walk(tree) if isinstance(n, ast.ClassDef)
               and n.name == 'PresentationController')
    return next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)


def _frame_time():
    """The real `frame_time`, compiled on its own against a stand-in self."""
    fn = _method('frame_time')
    module = ast.Module(body=[fn], type_ignores=[])
    ast.fix_missing_locations(module)
    ns: dict = {}
    exec(compile(module, str(PRES), 'exec'), ns)        # noqa: S102 - the project's own source
    return ns['frame_time']


class _Cap:
    def __init__(self, render_latency=None, probe=None):
        self.render_latency, self.probe = render_latency, probe


class _Self:
    def __init__(self, sim_t, cap):
        self.session = type('S', (), dict(_sim_t=lambda _s, t=sim_t: t, cap=cap))()


class FrameTime(unittest.TestCase):
    """A frame that follows a timeline update shows the state of get_data latency earlier."""

    def setUp(self):
        self.frame_time = _frame_time()

    def test_a_playing_frame_is_stamped_with_render_state_time(self):
        s = _Self(2.0, _Cap(dict(enabled=True, get_data_s=0.05)))
        self.assertAlmostEqual(self.frame_time(s, True), 1.95)

    def test_a_still_frame_keeps_the_raw_time(self):
        """Time is not advancing, so nothing stands between the clock and what is on screen."""
        s = _Self(2.0, _Cap(dict(enabled=True, get_data_s=0.05)))
        self.assertAlmostEqual(self.frame_time(s, False), 2.0)

    def test_an_unmeasured_pass_keeps_the_raw_time(self):
        """Never invented: without a measurement the raw time is the honest answer."""
        for rl in (None, {}, dict(enabled=False, get_data_s=0.05), dict(enabled=True, get_data_s=None)):
            with self.subTest(render_latency=rl):
                self.assertAlmostEqual(self.frame_time(_Self(2.0, _Cap(rl)), True), 2.0)

    def test_a_pass_still_in_its_warm_up_probe_keeps_the_raw_time(self):
        s = _Self(2.0, _Cap(dict(enabled=True, get_data_s=0.05), probe=object()))
        self.assertAlmostEqual(self.frame_time(s, True), 2.0)

    def test_no_pass_has_no_time_at_all(self):
        self.assertIsNone(self.frame_time(_Self(None, _Cap(dict(enabled=True, get_data_s=0.05))), True))


class StillRenderRefusesDuringAMission(unittest.TestCase):
    """Pausing the timeline stops PhysX and the gait does not recover (measured 2026-12-18).

    A view dragged during a mission froze the robot mid-transit for the rest of the run. The callers
    check the state too; this is the backstop, because one caller that forgets costs a whole dispatch.
    """

    def test_the_guard_returns_before_anything_touches_the_timeline(self):
        body = _method('render_still').body
        guard = next((i, n) for i, n in enumerate(body)
                     if isinstance(n, ast.If) and 'mission is not None' in ast.unparse(n.test))
        i, node = guard
        self.assertTrue(any(isinstance(n, ast.Return) for n in node.body),
                        'the guard must return, not merely log')
        pauses = [j for j, n in enumerate(body) if 'pause()' in ast.unparse(n)]
        self.assertTrue(pauses, 'the method is expected to pause the timeline for a still')
        self.assertLess(i, pauses[0], 'a mission must be refused before the timeline is touched')

    def test_the_grab_is_inside_the_profiling_span(self):
        """The grab is part of what a still costs; outside the span it would not be measured as such."""
        src = ast.get_source_segment(PRES.read_text(encoding='utf-8'), _method('render_still'))
        span = src.index("span('still_render'")
        self.assertLess(span, src.index('self.grab_frame()'))


if __name__ == '__main__':
    unittest.main()
