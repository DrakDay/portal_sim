"""fusion/lidar/tracking.py and the window displacement tracker: who is the cart, and where is it.

Split out of segmentation.py with Commit 3.2 (2026-12-20); WindowDisplacementTracker moved out of
fusion/online.py in the same commit. Both were previously exercised only through the whole pipeline.
"""
from __future__ import annotations

import unittest

import numpy as np

from fusion.lidar.clustering import Cluster, segment
from fusion.lidar.motion import WindowDisplacementTracker
from fusion.lidar.tracking import CartIdentifier

PORTAL = dict(cart=dict(length_x=0.587, width_y=0.914, height=0.266),
              envelope=dict(lateral_tolerance=0.05, vertical_tolerance=0.05))
SEG = dict(cart_size_margin_m=0.10, cart_min_points=10, cart_static_speed_mps=0.03,
           track_match_radius_m=0.60, track_speed_ema_weight=0.5, track_forget_s=2.0)


def box(centre, size, n=60) -> Cluster:
    """A cluster whose bounding box is exactly `size` around `centre`."""
    c, s = np.asarray(centre, float), np.asarray(size, float)
    pts = np.vstack([c - s / 2, c + s / 2, np.tile(c, (max(0, n - 2), 1))])
    return Cluster(xyz=pts, index=np.arange(len(pts)), bbox_min=pts.min(axis=0), bbox_max=pts.max(axis=0))


class CartEnvelope(unittest.TestCase):
    def setUp(self):
        self.ident = CartIdentifier(PORTAL, SEG)

    def test_a_cart_sized_cluster_over_the_track_is_a_candidate(self):
        self.assertEqual(self.ident.reasons(box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25])), [])

    def test_too_few_points_is_a_reason(self):
        why = self.ident.reasons(box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25], n=4))
        self.assertTrue(any('only 4 points' in w for w in why))

    def test_oversize_names_the_axis_that_overflows(self):
        why = self.ident.reasons(box([0.0, 0.0, 0.5], [2.5, 0.8, 0.25]))
        self.assertTrue(any(w.startswith('x extent 2.500 m exceeds') for w in why), why)

    def test_undersize_is_never_a_reason(self):
        """A scan sees one face, and at the ends of a pass only part of it: a minimum would drop the
        cart exactly as it enters and leaves."""
        self.assertEqual(self.ident.reasons(box([0.0, 0.0, 0.05], [0.05, 0.05, 0.05])), [])

    def test_standing_beside_the_track_is_a_reason(self):
        why = self.ident.reasons(box([0.0, 1.4, 0.13], [0.5, 0.4, 0.25]))
        self.assertTrue(any('outside the track corridor' in w for w in why), why)

    def test_a_cart_envelope_without_measurements_is_refused_with_an_explanation(self):
        with self.assertRaises(KeyError) as ctx:
            CartIdentifier(dict(cart=dict(length_x=0.5), envelope=PORTAL['envelope']), SEG)
        message = str(ctx.exception)
        self.assertIn('width_y', message)
        self.assertIn('without_segmentation', message, 'the error must name the fixture to use instead')


class TrackAssociation(unittest.TestCase):
    def setUp(self):
        self.ident = CartIdentifier(PORTAL, SEG)

    def test_a_cluster_that_moves_a_little_keeps_its_id(self):
        a = box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25])
        b = box([0.1, 0.0, 0.13], [0.5, 0.8, 0.25])
        self.assertEqual(self.ident.track([a], 1.0), [1])
        self.assertEqual(self.ident.track([b], 1.1), [1])

    def test_a_cluster_beyond_the_match_radius_is_a_new_track(self):
        a = box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25])
        far = box([5.0, 0.0, 0.13], [0.5, 0.8, 0.25])
        self.assertEqual(self.ident.track([a], 1.0), [1])
        self.assertEqual(self.ident.track([far], 1.1), [2])

    def test_speed_is_measured_along_x_and_smoothed(self):
        for i in range(6):                                        # 0.25 m/s for six scans at 10 Hz
            self.ident.track([box([0.25 * 0.1 * i, 0.0, 0.13], [0.5, 0.8, 0.25])], 1.0 + 0.1 * i)
        self.assertAlmostEqual(self.ident.speed_of(1), 0.25, delta=0.02)

    def test_the_smoothing_weight_is_the_configured_one(self):
        """weight 1.0 takes the raw per-scan difference; 0.5 halves the step toward it."""
        raw = CartIdentifier(PORTAL, dict(SEG, track_speed_ema_weight=1.0))
        for v, ident in ((1.0, raw), (0.5, self.ident)):
            ident.track([box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25])], 1.0)
            ident.track([box([0.1, 0.0, 0.13], [0.5, 0.8, 0.25])], 1.1)    # first vx = 1.0 m/s, no history
            ident.track([box([0.1, 0.0, 0.13], [0.5, 0.8, 0.25])], 1.2)    # second vx = 0.0 m/s
        self.assertAlmostEqual(raw.speed_of(1), 0.0, delta=1e-9)
        self.assertAlmostEqual(self.ident.speed_of(1), 0.5, delta=1e-9)

    def test_a_track_nothing_matched_is_forgotten_after_the_configured_horizon(self):
        """Ids must not accumulate for a whole pass. Measured by whether the id is reused, because
        `speed_of` returns None both for a forgotten track and for one whose speed is not known yet."""
        here = box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25])
        self.assertEqual(self.ident.track([here], 1.0), [1])
        # Something far away, long after: the first track ages out during this call.
        self.ident.track([box([9.0, 0.0, 0.13], [0.5, 0.8, 0.25])], 1.0 + SEG['track_forget_s'] + 0.1)
        self.assertNotIn(1, self.ident._tracks, 'the stale track is gone')
        self.assertEqual(self.ident.track([here], 1.0 + SEG['track_forget_s'] + 0.2), [3],
                         'the same position gets a fresh id, not the forgotten one')

    def test_a_track_still_being_seen_is_never_forgotten(self):
        here = box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25])
        for i in range(40):                                   # well past the 2 s horizon, seen throughout
            self.assertEqual(self.ident.track([here], 1.0 + 0.1 * i), [1])

    def test_a_shorter_horizon_forgets_sooner(self):
        quick = CartIdentifier(PORTAL, dict(SEG, track_forget_s=0.2))
        quick.track([box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25])], 1.0)
        quick.track([box([9.0, 0.0, 0.13], [0.5, 0.8, 0.25])], 1.5)   # 0.5 s > 0.2 s
        self.assertNotIn(1, quick._tracks)
        slow = CartIdentifier(PORTAL, dict(SEG, track_forget_s=5.0))
        slow.track([box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25])], 1.0)
        slow.track([box([9.0, 0.0, 0.13], [0.5, 0.8, 0.25])], 1.5)
        self.assertIn(1, slow._tracks, 'the same gap, a longer horizon: still remembered')

    def test_two_clusters_cannot_claim_the_same_track(self):
        self.ident.track([box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25])], 1.0)
        ids = self.ident.track([box([0.05, 0.0, 0.13], [0.5, 0.8, 0.25]),
                                box([0.1, 0.0, 0.13], [0.5, 0.8, 0.25])], 1.1)
        self.assertEqual(len(set(ids)), 2, 'the second cluster gets its own id, not a duplicate')


class CartChoice(unittest.TestCase):
    def setUp(self):
        self.ident = CartIdentifier(PORTAL, SEG)

    def test_no_candidate_means_no_cart_and_every_cluster_says_why(self):
        clusters = [box([0.0, 1.4, 0.13], [0.5, 0.4, 0.25]), box([0.0, 0.0, 2.0], [4.0, 0.8, 0.25])]
        best, reasons = self.ident.choose(clusters)
        self.assertIsNone(best)
        self.assertTrue(all(reasons))

    def test_the_largest_candidate_wins_while_no_speed_is_known(self):
        small = box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25], n=30)
        big = box([0.1, 0.0, 0.13], [0.5, 0.8, 0.25], n=200)
        best, reasons = self.ident.choose([small, big])
        self.assertEqual(best, 1)
        self.assertTrue(any('larger matching cluster' in r for r in reasons[0]), reasons[0])

    def test_movement_beats_size_once_speeds_are_known(self):
        """The 2026-12-18 finding: a standing quadruped fits the cart envelope, and only motion separates them."""
        for i in range(6):
            moving = box([0.25 * 0.1 * i, 0.0, 0.13], [0.5, 0.8, 0.25], n=30)     # the cart, fewer points
            parked = box([3.0, 0.0, 0.13], [0.5, 0.8, 0.25], n=400)               # something standing still
            ids = self.ident.track([moving, parked], 1.0 + 0.1 * i)
        best, reasons = self.ident.choose([moving, parked], ids)
        self.assertEqual(best, 0, 'the travelling cluster is the cart even with far fewer points')
        self.assertTrue(any('not travelling along the rails' in r for r in reasons[1]), reasons[1])

    def test_a_rejected_candidate_always_carries_a_reason(self):
        """A cluster reported as refused with no reason reads like a bug in the caller."""
        a = box([0.0, 0.0, 0.13], [0.5, 0.8, 0.25], n=100)
        b = box([0.2, 0.0, 0.13], [0.5, 0.8, 0.25], n=50)
        best, reasons = self.ident.choose([a, b])
        for i, why in enumerate(reasons):
            if i != best:
                self.assertTrue(why, f'cluster {i} was refused with no reason')

    def test_the_chosen_cluster_is_the_same_every_time_for_equal_candidates(self):
        """segment() orders equal-size clusters by first member, so max() is deterministic."""
        rows = np.vstack([np.array([[0.0, i * 0.05, 0.1] for i in range(4)]),
                          np.array([[3.0, i * 0.05, 0.1] for i in range(4)])])
        first = [segment(rows, ground_z=0.0, ground_tolerance=0.02, voxel_m=0.05, min_points=1)[0]
                 for _ in range(5)]
        for clusters in first[1:]:
            self.assertEqual([c.index.tolist() for c in clusters],
                             [c.index.tolist() for c in first[0]])


class WindowDisplacement(unittest.TestCase):
    """One displacement per scan window, coalesced across both LiDARs."""

    def tracker(self, streams=2, min_speed=0.05):
        return WindowDisplacementTracker(expected_streams=streams, min_accumulate_speed_mps=min_speed)

    def test_nothing_is_published_until_every_sensor_has_reported(self):
        w = self.tracker()
        self.assertIsNone(w.update('lidar_left', 1.1, (1.09, 1.0), 0.25))
        self.assertEqual(w.update('lidar_right', 1.1, (1.01, 0.98), 0.25), np.mean([
            1.0 + 0.25 * (1.1 - 1.09), 0.98 + 0.25 * (1.1 - 1.01)]))

    def test_an_unregistered_scan_holds_the_last_verified_value(self):
        w = self.tracker(streams=1)
        w.update('lidar_left', 1.1, (1.09, 1.0), 0.25)
        held = w.displacement
        self.assertEqual(w.update('lidar_left', 1.2, (1.19, 9.9), 0.25, registered=False), held)
        self.assertEqual(w.displacement, held, 'an unregistered scan never dead-reckons the estimate on')

    def test_no_track_means_no_update(self):
        w = self.tracker(streams=1)
        self.assertIsNone(w.update('lidar_left', 1.1, None, 0.25))

    def test_a_stalled_scan_projects_with_zero_velocity(self):
        """Below min_accumulate_speed_mps the cart is treated as stopped, so the track time is not extrapolated."""
        w = self.tracker(streams=1, min_speed=0.05)
        self.assertEqual(w.update('lidar_left', 2.0, (1.0, 5.0), 0.25, v_scan=0.001), 5.0)

    def test_an_incomplete_window_is_averaged_when_the_next_one_opens(self):
        """A sensor that missed a window must not make that window's estimate disappear."""
        w = self.tracker(streams=2)
        self.assertIsNone(w.update('lidar_left', 1.1, (1.09, 1.0), 0.25))
        w.update('lidar_left', 1.2, (1.19, 1.1), 0.25)         # a new window opens with the old incomplete
        self.assertAlmostEqual(w.displacement, 1.0 + 0.25 * (1.1 - 1.09))

    def test_a_scan_from_a_closed_window_cannot_revise_the_answer(self):
        w = self.tracker(streams=1)
        w.update('lidar_left', 2.0, (1.99, 5.0), 0.25)
        settled = w.displacement
        self.assertEqual(w.update('lidar_left', 1.0, (0.99, 99.0), 0.25), settled)
        self.assertEqual(w.displacement, settled)

    def test_a_late_scan_is_better_than_nothing_when_nothing_is_established(self):
        w = self.tracker(streams=2)
        w.update('lidar_left', 2.0, (1.99, 5.0), 0.25)         # opens a window, incomplete
        late = w.update('lidar_right', 1.0, (0.99, 3.0), 0.25)  # from a window already closed
        self.assertAlmostEqual(late, 3.0 + 0.25 * (1.0 - 0.99))

    def test_a_direction_reversal_is_not_hidden_by_any_clamp(self):
        w = self.tracker(streams=1)
        for i in range(5):
            w.update('lidar_left', 1.0 + 0.1 * i, (0.99 + 0.1 * i, 0.25 * 0.1 * i), 0.25)
        forward_peak = w.displacement
        for i in range(1, 5):                                  # the cart reverses
            w.update('lidar_left', 1.5 + 0.1 * i, (1.49 + 0.1 * i, forward_peak - 0.25 * 0.1 * i), -0.25)
        self.assertLess(w.displacement, forward_peak - 0.05, 'a genuine reversal updates immediately')

    def test_a_single_sensor_publishes_on_its_own(self):
        w = self.tracker(streams=1)
        self.assertIsNotNone(w.update('lidar_left', 1.1, (1.09, 1.0), 0.25))

    def test_fewer_than_one_expected_stream_is_raised_to_one(self):
        self.assertEqual(WindowDisplacementTracker(expected_streams=0, min_accumulate_speed_mps=0.05)
                         .expected_streams, 1)
