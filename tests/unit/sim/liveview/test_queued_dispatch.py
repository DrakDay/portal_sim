"""sim/liveview/session.py: queuing a dispatch until the cart has finished its window.

[USER 2026-12-20, plan A]. On pass_20261220_132624 fusion alerted at t=2.17 s of a 1.0->7.4 s window and
the robot went out there and then. Two things followed: the gantry's recording was sealed at the alert,
and a PhysicsScene (8 substeps an update) was built in the middle of the pass. The second is what cost
the frames -- rgb_top held a clean 0.050 s cadence up to t=2.267 and then ran at 0.25-0.30 s for the rest
of the pass, keeping 46 of 134 expected frames; thermal kept 59 of 201; the LiDAR wrote 12 scans and
stopped at t=2.067.

The cart now runs its window undisturbed and the robot is dispatched the update that window closes,
inside the same pass_id, the same continuous timeline and the same manifest.

`sim/liveview/session.py` imports Isaac at module level, so these take the three methods out of the
source with ast and run them against a stand-in. That is the real source, not a copy: changing the
methods changes what these execute.
"""
from __future__ import annotations

import ast
import unittest
from pathlib import Path

from tests.fixtures.repository import ROOT

SOURCE = ROOT / 'sim' / 'liveview' / 'session.py'
WANTED = ('cart_window_open', 'mission_running', 'queue_mission', '_dispatch_pending_mission')
RUNNING = 'running'


def _methods():
    """The four methods, compiled out of the real file with their own module globals."""
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    cls = next(n for n in tree.body
               if isinstance(n, ast.ClassDef) and any(
                   isinstance(f, ast.FunctionDef) and f.name == 'cart_window_open' for f in n.body))
    picked = [f for f in cls.body if isinstance(f, ast.FunctionDef) and f.name in WANTED]
    missing = set(WANTED) - {f.name for f in picked}
    assert not missing, f'session.py no longer defines {sorted(missing)}'
    ns: dict = {'RUNNING': RUNNING, 'logger': _Logger(), 'next_state': lambda state, cmd: 'mission'}
    module = ast.Module(body=picked, type_ignores=[])
    ast.fix_missing_locations(module)
    exec(compile(module, str(SOURCE), 'exec'), ns)        # noqa: S102 - the project's own source
    return ns


class _Logger:
    def __init__(self):
        self.exceptions = []

    def exception(self, *a, **k):
        self.exceptions.append(a)


class _Session:
    """Only what the four methods touch."""

    def __init__(self, *, state=RUNNING, updates=10, n_updates=100, mission=None, pass_=True):
        self.state, self.pass_id, self.mission = state, 'pass_0001', mission
        self.pass_ = dict(updates=updates, n_updates=n_updates) if pass_ else None
        self.pending_mission = None
        self.sealed_with = []
        self.started = []
        self.raise_on_start = None

    def _close_window(self):
        self.sealed_with.append('the cart finished its window')

    def _start_mission(self, *, save, waypoints=None):
        if self.raise_on_start is not None:
            raise self.raise_on_start
        self.started.append(save)
        return dict(mission=dict(waypoints=2))


class Bound:
    """Binds the extracted methods to a stand-in session."""

    @classmethod
    def setUpClass(cls):
        cls.ns = _methods()

    def bind(self, session):
        for name in WANTED:
            setattr(session, name, self.ns[name].__get__(session, type(session)))
        return session


class WhenTheWindowIsOpen(Bound, unittest.TestCase):
    def test_a_running_pass_inside_its_window_is_open(self):
        s = self.bind(_Session(updates=10, n_updates=100))
        self.assertTrue(s.cart_window_open())

    def test_the_last_update_of_the_window_is_still_open(self):
        s = self.bind(_Session(updates=99, n_updates=100))
        self.assertTrue(s.cart_window_open())

    def test_the_window_is_closed_once_every_update_is_done(self):
        s = self.bind(_Session(updates=100, n_updates=100))
        self.assertFalse(s.cart_window_open())

    def test_a_session_that_is_not_running_has_no_open_window(self):
        s = self.bind(_Session(state='completed'))
        self.assertFalse(s.cart_window_open())

    def test_no_pass_means_no_open_window(self):
        s = self.bind(_Session(pass_=False))
        self.assertFalse(s.cart_window_open())

    def test_a_robot_already_out_closes_the_window_for_queueing(self):
        s = self.bind(_Session(mission=object()))
        self.assertFalse(s.cart_window_open())


class Queueing(Bound, unittest.TestCase):
    def test_queueing_records_save_and_what_is_left(self):
        s = self.bind(_Session(updates=30, n_updates=100))
        out = s.queue_mission(save=True)
        self.assertEqual(s.pending_mission, dict(save=True, waypoints=None))
        self.assertTrue(out['queued'])
        self.assertFalse(out['already_queued'])
        self.assertEqual(out['updates_remaining'], 70)
        self.assertEqual(out['pass_id'], 'pass_0001')

    def test_queueing_starts_nothing_and_seals_nothing(self):
        s = self.bind(_Session())
        s.queue_mission(save=True)
        self.assertEqual(s.started, [], 'the robot must not go out while the cart is passing')
        self.assertEqual(s.sealed_with, [], 'and the gantry must keep recording')

    def test_a_second_queue_is_idempotent(self):
        s = self.bind(_Session())
        s.queue_mission(save=True)
        out = s.queue_mission(save=True)
        self.assertTrue(out['already_queued'])
        self.assertEqual(s.pending_mission, dict(save=True, waypoints=None))

    def test_the_last_request_decides_save(self):
        s = self.bind(_Session())
        s.queue_mission(save=False)
        s.queue_mission(save=True)
        self.assertEqual(s.pending_mission, dict(save=True, waypoints=None))

    def test_updates_remaining_never_goes_negative(self):
        s = self.bind(_Session(updates=120, n_updates=100))
        self.assertEqual(s.queue_mission(save=True)['updates_remaining'], 0)


class DispatchingWhenTheWindowCloses(Bound, unittest.TestCase):
    def queued(self, **kw):
        s = self.bind(_Session(**kw))
        s.queue_mission(save=True)
        return s

    def test_it_seals_then_starts_the_robot(self):
        s = self.queued()
        s._dispatch_pending_mission()
        self.assertEqual(s.sealed_with, ['the cart finished its window'])
        self.assertEqual(s.started, [True])

    def test_the_queue_is_cleared_so_it_cannot_fire_twice(self):
        s = self.queued()
        s._dispatch_pending_mission()
        self.assertIsNone(s.pending_mission)

    def test_save_false_is_honoured(self):
        s = self.bind(_Session())
        s.queue_mission(save=False)
        s._dispatch_pending_mission()
        self.assertEqual(s.started, [False])

    def test_the_state_moves_to_mission(self):
        s = self.queued()
        s._dispatch_pending_mission()
        self.assertEqual(s.state, 'mission')

    def test_a_dispatch_that_raises_leaves_the_pass_running_and_sealed(self):
        """The pass must still be written: a robot that cannot go out is not a reason to lose the cart."""
        s = self.queued()
        s.raise_on_start = RuntimeError('no articulation')
        s._dispatch_pending_mission()
        self.assertEqual(s.sealed_with, ['the cart finished its window'])
        self.assertIsNone(s.pending_mission, 'a failed dispatch must not be retried every update')
        self.assertEqual(s.state, RUNNING, 'the loop finishes the pass the ordinary way')
        self.assertTrue(self.ns['logger'].exceptions)


if __name__ == '__main__':
    unittest.main()
