"""fusion/rgb/scheduler.py: which frames a scan colours with, and the queue of scans still waiting.

Split out of the colouriser on 2026-12-20 (Commit 3.1). Tested here against stand-in frame stores
rather than real ones, because the question is the policy -- never block the LiDAR path, bound the
backlog, account every scan -- and a real store would drag a JPEG decoder in to answer it.
`tests/unit/fusion/rgb/test_colouring_deferral.py` covers the same policy end to end with real decodes.
"""
from __future__ import annotations

import unittest

import numpy as np

from fusion.rgb.scheduler import ColourJob, FrameScheduler


class FakeStore:
    """A frame store that reports whatever decode state the test asks it to."""

    def __init__(self, times=(), *, calibration=object(), ready=True, status='ok'):
        self.frames = [(float(t), dict(sim_t=t)) for t in times]
        self.calibration = calibration
        self.ready = ready
        self.status = status
        self.requested: list[float] = []
        self.waited: list[float] = []

    def nearest(self, t, max_offset_s):
        inside = [f for f in self.frames if abs(f[0] - t) <= max_offset_s]
        return min(inside, key=lambda f: abs(f[0] - t)) if inside else None

    def nearest_ready(self, t, max_offset_s):
        item = self.nearest(t, max_offset_s)
        if item is None:
            return None, None, 'no_frame'
        if not self.ready:
            return None, None, self.status
        return item, np.zeros((2, 2, 3), np.uint8), 'ok'

    def request(self, item):
        self.requested.append(item[0])
        if self.ready:
            return np.zeros((2, 2, 3), np.uint8), 'ok'
        return (None, self.status)

    def wait(self, item, timeout_s=None):
        self.waited.append(item[0])
        self.ready = True                      # the decode finishes while we wait


def counters() -> dict:
    return dict(prefetched=0, evicted=0, deferred=0, max_queue=0, dropped_overflow=0, dropped_reset=0)


def job(t_ref=1.0, n=3) -> ColourJob:
    xyz = np.zeros((n, 3))
    return ColourJob('lidar_left', xyz, np.full(n, t_ref), np.zeros(n), 0.25, np.zeros((0, 3)), t_ref)


def scheduler(policy='on_demand', *, stores=None, max_pending=8, offset=0.1, executor=object(), log=None):
    stores = stores if stores is not None else {'cam_a': FakeStore([1.0])}
    runs = [] if log is None else log

    def run_job(j):
        runs.append(j)
        return dict(coloured=len(j.xyz), per_camera={c: 1 for c, i in j.items.items() if i is not None},
                    frame_offset_s={}, skipped_stable=0)

    s = FrameScheduler(policy, stores=stores, cameras=sorted(stores), executor=executor,
                       max_frame_offset_s=offset, max_pending=max_pending, counters=counters(), run_job=run_job)
    return s, runs


class PolicyValidation(unittest.TestCase):
    def test_an_unknown_decode_policy_is_refused(self):
        with self.assertRaises(ValueError) as ctx:
            scheduler('whenever')
        self.assertIn('rgb_colour.decode_policy', str(ctx.exception))

    def test_both_shipped_policies_are_accepted(self):
        for policy in ('on_demand', 'on_arrival'):
            self.assertEqual(scheduler(policy)[0].policy, policy)


class FrameSelection(unittest.TestCase):
    def test_a_camera_with_no_calibration_abstains(self):
        s, _ = scheduler(stores={'cam_a': FakeStore([1.0], calibration=None)})
        j = job()
        s.select_frames(j)
        self.assertIsNone(j.items['cam_a'])

    def test_an_empty_scan_asks_no_camera_for_a_frame(self):
        store = FakeStore([1.0])
        s, _ = scheduler(stores={'cam_a': store})
        j = job(n=0)
        s.select_frames(j)
        self.assertIsNone(j.items['cam_a'])
        self.assertEqual(store.requested, [], 'nothing to colour means nothing to decode')

    def test_on_demand_requests_the_nearest_frame_even_before_it_is_decoded(self):
        store = FakeStore([0.5, 0.95, 2.0], ready=False, status='pending')
        s, _ = scheduler('on_demand', stores={'cam_a': store}, offset=0.2)
        j = job(t_ref=1.0)
        s.select_frames(j)
        self.assertEqual(j.items['cam_a'][0], 0.95)
        self.assertEqual(store.requested, [0.95], 'on_demand starts the decode of the frame it chose')
        self.assertNotIn('cam_a', j.images, 'and does not pretend to have the image yet')

    def test_on_arrival_skips_a_camera_whose_decode_is_pending_and_counts_it(self):
        store = FakeStore([1.0], ready=False, status='pending')
        s, _ = scheduler('on_arrival', stores={'cam_a': store})
        j = job(t_ref=1.0)
        s.select_frames(j)
        self.assertIsNone(j.items['cam_a'])
        self.assertIsNone(j.images['cam_a'])
        self.assertEqual(j.pending_skips, 1)

    def test_a_frame_outside_the_tolerance_is_not_offered(self):
        s, _ = scheduler(stores={'cam_a': FakeStore([5.0])}, offset=0.1)
        j = job(t_ref=1.0)
        s.select_frames(j)
        self.assertIsNone(j.items['cam_a'])


class Prefetching(unittest.TestCase):
    def test_a_frame_near_the_predicted_next_scan_is_decoded_early(self):
        store = FakeStore([1.0, 1.1])
        s, _ = scheduler('on_demand', stores={'cam_a': store})
        s.note_scan_time('lidar_left', 0.9)
        s.note_scan_time('lidar_left', 1.0)          # period 0.1 -> next scan predicted at 1.1
        s.prefetch(store)
        self.assertEqual(store.requested, [1.1])
        self.assertEqual(s.totals['prefetched'], 1)

    def test_nothing_is_prefetched_without_two_scans_to_predict_from(self):
        store = FakeStore([1.0, 1.1])
        s, _ = scheduler('on_demand', stores={'cam_a': store})
        s.note_scan_time('lidar_left', 1.0)
        s.prefetch(store)
        self.assertEqual(store.requested, [], 'one scan gives no period')

    def test_on_arrival_never_prefetches(self):
        """Under on_arrival every frame is already decoded on arrival; a prefetch would be a second decode."""
        store = FakeStore([1.0, 1.1])
        s, _ = scheduler('on_arrival', stores={'cam_a': store})
        s.note_scan_time('lidar_left', 0.9)
        s.note_scan_time('lidar_left', 1.0)
        s.prefetch(store)
        self.assertEqual(store.requested, [])

    def test_nothing_is_prefetched_without_an_executor(self):
        store = FakeStore([1.0, 1.1])
        s, _ = scheduler('on_demand', stores={'cam_a': store}, executor=None)
        s.note_scan_time('lidar_left', 0.9)
        s.note_scan_time('lidar_left', 1.0)
        s.prefetch(store)
        self.assertEqual(store.requested, [], 'synchronous decoding has nothing to start early')


class QueueBehaviour(unittest.TestCase):
    def test_a_scan_whose_frames_are_ready_is_coloured_immediately(self):
        s, runs = scheduler('on_demand', stores={'cam_a': FakeStore([1.0])})
        done, deferred = s.submit(job(t_ref=1.0))
        self.assertFalse(deferred)
        self.assertEqual(len(done), 1)
        self.assertEqual(len(runs), 1)
        self.assertEqual(s.pending, 0)

    def test_a_scan_waiting_on_a_decode_is_deferred_not_blocked(self):
        store = FakeStore([1.0], ready=False, status='pending')
        s, runs = scheduler('on_demand', stores={'cam_a': store})
        done, deferred = s.submit(job(t_ref=1.0))
        self.assertTrue(deferred)
        self.assertEqual(done, [])
        self.assertEqual(runs, [], 'the LiDAR path must not wait for a JPEG')
        self.assertEqual(s.pending, 1)
        self.assertEqual(s.totals['deferred'], 1)

    def test_a_deferred_scan_is_coloured_by_a_later_call(self):
        store = FakeStore([1.0], ready=False, status='pending')
        s, runs = scheduler('on_demand', stores={'cam_a': store})
        s.submit(job(t_ref=1.0))
        store.ready = True
        self.assertEqual(len(s.drain(block=False)), 1)
        self.assertEqual(len(runs), 1)
        self.assertEqual(s.pending, 0)

    def test_scans_are_coloured_in_arrival_order(self):
        store = FakeStore([1.0, 1.1, 1.2], ready=False, status='pending')
        s, runs = scheduler('on_demand', stores={'cam_a': store}, offset=1.0)
        jobs = [job(t_ref=t) for t in (1.0, 1.1, 1.2)]
        for j in jobs:
            s.submit(j)
        store.ready = True
        s.drain(block=False)
        self.assertEqual([j.t_ref for j in runs], [1.0, 1.1, 1.2])

    def test_the_backlog_is_bounded_and_the_oldest_scan_is_dropped(self):
        store = FakeStore([1.0], ready=False, status='pending')
        s, runs = scheduler('on_demand', stores={'cam_a': store}, max_pending=2, offset=5.0)
        for t in (1.0, 1.1, 1.2, 1.3):
            s.submit(job(t_ref=t))
        self.assertEqual(s.pending, 2)
        self.assertEqual(s.totals['dropped_overflow'], 2)
        self.assertEqual([j.t_ref for j in runs], [1.0, 1.1],
                         'a dropped scan is still accounted (its returns record their range)')

    def test_max_pending_below_one_is_raised_to_one(self):
        s, _ = scheduler('on_demand', max_pending=0)
        self.assertEqual(s.max_pending, 1)

    def test_discarding_drops_every_queued_scan_and_counts_them(self):
        store = FakeStore([1.0], ready=False, status='pending')
        s, runs = scheduler('on_demand', stores={'cam_a': store}, offset=5.0)
        for t in (1.0, 1.1, 1.2):
            s.submit(job(t_ref=t))
        self.assertEqual(s.discard_pending(), 3)
        self.assertEqual(s.pending, 0)
        self.assertEqual(s.totals['dropped_reset'], 3)
        self.assertEqual(len(runs), 3, 'each is accounted once, with every camera abstaining')
        self.assertTrue(all(all(v is None for v in j.images.values()) for j in runs))

    def test_blocking_drain_waits_for_the_decode_and_then_colours(self):
        store = FakeStore([1.0], ready=False, status='pending')
        s, runs = scheduler('on_demand', stores={'cam_a': store})
        s.submit(job(t_ref=1.0))
        self.assertEqual(len(s.drain(block=True, timeout_s=0.01)), 1)
        self.assertEqual(store.waited, [1.0])
        self.assertEqual(len(runs), 1)

    def test_a_decode_that_never_finishes_makes_that_camera_abstain(self):
        """flush() must end the pass even if a frame is stuck: the camera abstains, the scan is coloured."""
        class NeverReady(FakeStore):
            def wait(self, item, timeout_s=None):
                self.waited.append(item[0])      # the timeout expires; still not ready

        store = NeverReady([1.0], ready=False, status='pending')
        s, runs = scheduler('on_demand', stores={'cam_a': store})
        s.submit(job(t_ref=1.0))
        self.assertEqual(len(s.drain(block=True, timeout_s=0.0)), 1)
        self.assertEqual(len(runs), 1)
        self.assertIsNone(runs[0].images['cam_a'])
        self.assertEqual(s.pending, 0)

    def test_an_evicted_frame_is_counted_and_the_camera_abstains(self):
        store = FakeStore([1.0], ready=False, status='evicted')
        s, runs = scheduler('on_demand', stores={'cam_a': store})
        done, deferred = s.submit(job(t_ref=1.0))
        self.assertFalse(deferred, 'evicted is a final answer, not a reason to wait')
        self.assertEqual(len(done), 1)
        self.assertEqual(s.totals['evicted'], 1)
        self.assertIsNone(runs[0].images['cam_a'])


class Reporting(unittest.TestCase):
    def test_offsets_are_measured_from_the_scan_reference_time(self):
        s, _ = scheduler('on_demand', stores={'cam_a': FakeStore([1.05]), 'cam_b': FakeStore([5.0])}, offset=0.1)
        j = job(t_ref=1.0)
        s.select_frames(j)
        offsets = s.offsets_of(j)
        self.assertAlmostEqual(offsets['cam_a'], 0.05)
        self.assertIsNone(offsets['cam_b'], 'a camera with no frame in range reports no offset')

    def test_merge_sums_every_scan_completed_in_one_call(self):
        merged = FrameScheduler.merge([
            (job(), dict(coloured=10, per_camera={'cam_a': 6, 'cam_b': 4}, skipped_stable=1)),
            (job(), dict(coloured=5, per_camera={'cam_a': 5}, skipped_stable=2)),
        ])
        self.assertEqual(merged['coloured'], 15)
        self.assertEqual(merged['per_camera'], {'cam_a': 11, 'cam_b': 4})
        self.assertEqual(merged['skipped_stable'], 3)

    def test_merge_of_nothing_is_zero_not_an_error(self):
        self.assertEqual(FrameScheduler.merge([]), dict(coloured=0, per_camera={}, skipped_stable=0))

    def test_max_queue_records_the_high_water_mark(self):
        store = FakeStore([1.0], ready=False, status='pending')
        s, _ = scheduler('on_demand', stores={'cam_a': store}, offset=5.0)
        for t in (1.0, 1.1, 1.2):
            s.submit(job(t_ref=t))
        store.ready = True
        s.drain(block=False)
        self.assertEqual(s.pending, 0)
        self.assertEqual(s.totals['max_queue'], 3, 'the peak survives the queue draining')
