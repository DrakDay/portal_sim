"""sim/liveview/mission_coordinator.py: the presentation view while the robot is out, and the clock it records on.

Until 2026-12-22 the mission's step took no presentation frame and left the camera where the dispatch had put it,
so the viewer showed one still picture for the whole mission. The module needs Isaac, so a method is compiled out of
the real source and run against stand-ins.
"""
from __future__ import annotations

import ast
import contextlib
import time
import types
import unittest

from tests.fixtures.repository import ROOT

SOURCE = ROOT / 'sim' / 'liveview' / 'mission_coordinator.py'


def _method(name, **names):
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    fn = next(f for c in tree.body if isinstance(c, ast.ClassDef) for f in c.body
              if isinstance(f, ast.FunctionDef) and f.name == name)
    module = ast.Module(body=[fn], type_ignores=[])
    ast.fix_missing_locations(module)
    span = types.SimpleNamespace(span=lambda *a, **k: contextlib.nullcontext())
    ns = dict(profiling=types.SimpleNamespace(get=lambda: span), time=time, **names)
    exec(compile(module, str(SOURCE), 'exec'), ns)        # noqa: S102 - the project's own source
    return ns[name]


class _Mission:
    def __init__(self, lasts):
        self.updates, self.lasts = 0, lasts

    def step(self):
        self.updates += 1
        return self.updates < self.lasts


def _run(updates, frame_every):
    """What happened, in order, over a dispatch of `updates` updates made after its pass."""
    log = []
    session = types.SimpleNamespace(
        mission=_Mission(updates), pass_=None, continuous_mission=False, frame_every=frame_every,
        app=types.SimpleNamespace(update=lambda: None),
        cap=types.SimpleNamespace(timed_update=lambda update: log.append('update'), step_time=dict(presentation_s=0.0)),
        presentation=types.SimpleNamespace(follow_robot=lambda: log.append('camera')),
        _grab_frame=lambda playing: log.append('frame' if playing else 'still'))
    coordinator = types.SimpleNamespace(session=session, _finish=lambda p: log.append('finished'))
    step = _method('step')
    while 'finished' not in log:
        step(coordinator)
    return log


class ClockOfADispatchAfterItsPass(unittest.TestCase):
    """The epoch goes on, so times go on: a second zero made the scans and pictures of the mission start again from 0."""

    def origins(self, pass_):
        seen = []
        capture = types.SimpleNamespace(start=lambda writer, *, origin_s, **k: seen.append(origin_s))
        cap = types.SimpleNamespace(capturing=False, cap={'pass': {'defects': ()}}, rgb_capture=capture,
                                    thermal_capture=capture, reset_step_time=lambda: None)
        session = types.SimpleNamespace(pass_=pass_, cap=cap, pass_id='pass_x', sensors={}, period_ns=10**8, generation='g',
                                        epoch=1, publisher=None, _unseal_recording=lambda: None)
        coordinator = types.SimpleNamespace(session=session, _returns=lambda raycast: None, mission_raycast=lambda: None)
        start = _method('start_capture', RunWriter=None, epoch_origin_ns=lambda now, period: 21 * 10**9,
                        sim_runtime=types.SimpleNamespace(sim_now=lambda: 20.95))
        with contextlib.redirect_stdout(None):
            start(coordinator, save=False)
        return [cap.origin_ns * 1e-9, *seen]

    def test_the_mission_keeps_the_zero_of_its_pass(self):
        self.assertEqual(self.origins(dict(origin_ns=12 * 10**9)), [12.0, 12.0, 12.0])

    def test_without_a_pass_it_starts_a_clock(self):
        self.assertEqual(self.origins(None), [21.0, 21.0, 21.0])


class ViewDuringAMission(unittest.TestCase):
    def test_frames_go_on_at_the_configured_rate(self):
        log = _run(updates=40, frame_every=4)
        self.assertEqual(log.count('update'), 40)
        self.assertEqual(log.count('frame'), 10)
        self.assertNotIn('still', log, 'a still render pauses the timeline and the gait does not recover')

    def test_the_camera_is_placed_before_every_update(self):
        log = [e for e in _run(updates=6, frame_every=100) if e != 'frame']
        self.assertEqual(log, ['camera', 'update'] * 6 + ['finished'])


if __name__ == '__main__':
    unittest.main()
