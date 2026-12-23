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
from pathlib import Path

from sim.liveview.recording import LiveRecordingController
from tests.fixtures.repository import ROOT

SOURCE = ROOT / 'sim' / 'liveview' / 'mission_coordinator.py'


class _Span:
    """A profiler stand-in that keeps the spans opened and what was set on them: [name, args]."""

    def __init__(self):
        self.opened = []

    @contextlib.contextmanager
    def span(self, name, cat='', **args):
        rec = [name, dict(args)]
        self.opened.append(rec)
        yield types.SimpleNamespace(set=lambda **more: rec[1].update(more))


def _method(name, profiler=None, **names):
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    fn = next(f for c in tree.body if isinstance(c, ast.ClassDef) for f in c.body
              if isinstance(f, ast.FunctionDef) and f.name == name)
    module = ast.Module(body=[fn], type_ignores=[])
    ast.fix_missing_locations(module)
    profiler = profiler or _Span()
    ns = dict(profiling=types.SimpleNamespace(get=lambda: profiler), time=time, **names)
    exec(compile(module, str(SOURCE), 'exec'), ns)        # noqa: S102 - the project's own source
    return ns[name]


class _Mission:
    def __init__(self, lasts):
        self.updates, self.lasts = 0, lasts

    def step(self):
        self.updates += 1
        return self.updates < self.lasts


def _run(updates, frame_every, profiler=None):
    """What happened, in order, over a dispatch of `updates` updates made after its pass."""
    log, now = [], [10.0]
    session = types.SimpleNamespace(
        mission=_Mission(updates), pass_=None, continuous_mission=False, frame_every=frame_every,
        app=types.SimpleNamespace(update=lambda: None),
        cap=types.SimpleNamespace(timed_update=lambda update: (log.append('update'), now.__setitem__(0, now[0] + 0.25)),
                                  step_time=dict(presentation_s=0.0), origin_ns=4 * 10**9),
        presentation=types.SimpleNamespace(follow_robot=lambda: log.append('camera')),
        _grab_frame=lambda playing: log.append('frame' if playing else 'still'))
    coordinator = types.SimpleNamespace(session=session, _finish=lambda p: log.append('finished'))
    step = _method('step', profiler, sim_runtime=types.SimpleNamespace(sim_now=lambda: now[0]))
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
                                        epoch=1, publisher=None, recording=types.SimpleNamespace(keep_recording=()),
                                        _seal_recording=lambda why: None)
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


class RecordingOfADispatchAfterItsPass(unittest.TestCase):
    """The cart is parked, so the gantry records nothing, as in a dispatch during the pass. A second recording took 2.1 GB
    beside a pass of 1.4 GB (2026-12-22). The instruments in capture.seal.keep_recording go on."""

    def dispatch(self, *, keep=(), sealed_before=False, save=True):
        writers = []
        capture = types.SimpleNamespace(start=lambda writer, **k: writers.append(writer), set_rendering=lambda on: {})
        cap = types.SimpleNamespace(capturing=False, cap={'pass': {'defects': ()}}, rgb_capture=capture,
                                    thermal_capture=capture, reset_step_time=lambda: None, sealed=frozenset(),
                                    sealed_scans=0)
        control = LiveRecordingController(cap, ['lidar_left', 'rgb_top'], keep_recording=keep)
        if sealed_before:
            control.seal('the cart finished its window')
        root = types.SimpleNamespace(mkdir=lambda **k: None)
        resources = types.SimpleNamespace(output=Path('runs'), writable=lambda path: root)
        session = types.SimpleNamespace(pass_=None, cap=cap, pass_id='pass_x', sensors={}, period_ns=10**8, generation='g',
                                        epoch=1, publisher=None, recording=control,
                                        _seal_recording=control.seal,
                                        config=types.SimpleNamespace(resources=resources))
        coordinator = types.SimpleNamespace(session=session, _returns=lambda raycast: None, mission_raycast=lambda: None)
        start = _method('start_capture', epoch_origin_ns=lambda now, period: 0,
                        RunWriter=lambda root, prefix: types.SimpleNamespace(pass_id='mission_1', dir='robot/mission_1'),
                        sim_runtime=types.SimpleNamespace(sim_now=lambda: 0.0))
        with contextlib.redirect_stdout(None):
            start(coordinator, save=save)
        return dict(sealed=sorted(cap.sealed), capturing=cap.capturing, writers=[w is not None for w in writers],
                    own_writer=session.mission_writer is not None)

    def test_a_saved_dispatch_writes_no_gantry_data_and_still_shows_it(self):
        for before in (True, False):          # sealed by the finished pass, or never sealed because a pass was reset
            with self.subTest(sealed_before=before):
                self.assertEqual(self.dispatch(sealed_before=before),
                                 dict(sealed=['lidar_left', 'rgb_top'], capturing=True, writers=[False, False], own_writer=False))

    def test_a_chosen_instrument_records_into_the_mission(self):
        self.assertEqual(self.dispatch(keep=['lidar_left'], sealed_before=True),
                         dict(sealed=['rgb_top'], capturing=True, writers=[True, True], own_writer=True))
        self.assertFalse(self.dispatch(keep=['lidar_left'], save=False)['own_writer'])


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


class ProfiledLikeAPassUpdate(unittest.TestCase):
    """Each update while the robot is out is one simulator 'step' marked as the mission's, with its time after the update,
    so the 性能 page sees the robot's updates (until 2026-12-23 they were 'mission_step' and the page stayed empty)."""

    def test_one_step_per_update_with_phase_and_time(self):
        profiler = _Span()
        _run(3, frame_every=2, profiler=profiler)
        steps = [args for name, args in profiler.opened if name == 'step']
        self.assertEqual([a['phase'] for a in steps], ['mission'] * 3)
        self.assertEqual([a['sim_t'] for a in steps], [6.25, 6.5, 6.75])     # sim now minus the capture origin (4 s)
