"""portal_core/robot/aiming.py: the gimbal pan that cancels the gait's yaw error. Pure, no Isaac."""
from __future__ import annotations

import unittest

from portal_core.robot.aiming import compensated_pan


class CompensationTests(unittest.TestCase):
    def test_a_perfect_heading_needs_no_correction(self):
        pan, why = compensated_pan(configured_pan_deg=0.0, commanded_yaw_deg=-90.0,
                                   achieved_yaw_deg=-90.0, limit_deg=20.0)
        self.assertAlmostEqual(pan, 0.0)
        self.assertAlmostEqual(why['correction_deg'], 0.0)
        self.assertFalse(why['clamped'])

    def test_the_correction_cancels_the_error_in_both_directions(self):
        """The measured errors ran both ways: the robot came to rest at -70 and at -103 for one -90."""
        for achieved, expect in ((-102.991, 12.991), (-69.839, -20.161)):
            pan, why = compensated_pan(configured_pan_deg=0.0, commanded_yaw_deg=-90.0,
                                       achieved_yaw_deg=achieved, limit_deg=25.0)
            self.assertAlmostEqual(pan, expect, places=3)
            # Aiming the camera: achieved heading + pan must equal the commanded heading.
            self.assertAlmostEqual(achieved + pan, -90.0, places=3)
            self.assertAlmostEqual(why['yaw_error_deg'], expect, places=3)

    def test_the_waypoints_own_pan_is_preserved(self):
        """A waypoint that deliberately looks off-axis must keep doing so after compensation."""
        pan, _ = compensated_pan(configured_pan_deg=30.0, commanded_yaw_deg=0.0,
                                 achieved_yaw_deg=-10.0, limit_deg=20.0)
        self.assertAlmostEqual(pan, 40.0, places=6)

    def test_compensation_stops_at_the_limit_and_says_so(self):
        """Past the arrive tolerance the mission has already given up on the pose; the gimbal must not
        pretend otherwise, and the record has to show the frame was aimed from a rejected stance."""
        pan, why = compensated_pan(configured_pan_deg=0.0, commanded_yaw_deg=0.0,
                                   achieved_yaw_deg=-45.0, limit_deg=20.0)
        self.assertAlmostEqual(pan, 20.0, places=6)
        self.assertTrue(why['clamped'])
        self.assertAlmostEqual(why['yaw_error_deg'], 45.0, places=6)
        self.assertAlmostEqual(why['limit_deg'], 20.0, places=6)

    def test_the_error_takes_the_short_way_round(self):
        """+170 against -170 is 20 degrees apart, not 340; the wrap must not invent a huge correction."""
        pan, why = compensated_pan(configured_pan_deg=0.0, commanded_yaw_deg=170.0,
                                   achieved_yaw_deg=-170.0, limit_deg=25.0)
        self.assertAlmostEqual(why['yaw_error_deg'], -20.0, places=6)
        self.assertAlmostEqual(pan, -20.0, places=6)

    def test_every_measured_error_is_brought_inside_the_half_field_of_view(self):
        """The point of the change: at 2x zoom the half-FOV is 17.2 deg and these errors overran it."""
        measured = (12.4, 12.7, 13.0, 14.0, 19.7, 19.8, 19.9, 20.2)
        half_fov = 17.25
        for err in measured:
            pan, why = compensated_pan(configured_pan_deg=0.0, commanded_yaw_deg=-90.0,
                                       achieved_yaw_deg=-90.0 - err, limit_deg=20.0)
            residual = abs(-90.0 - err + pan - (-90.0))
            self.assertLess(residual, half_fov,
                            f'{err} deg of error left {residual:.1f} deg residual, still off the axis')

    def test_an_error_beyond_the_limit_leaves_a_residual(self):
        """Honest about the bound: 26.8 deg was measured once, and 20 of it can be taken out, not all."""
        pan, why = compensated_pan(configured_pan_deg=0.0, commanded_yaw_deg=-90.0,
                                   achieved_yaw_deg=-90.0 - 26.8, limit_deg=20.0)
        residual = abs(-90.0 - 26.8 + pan - (-90.0))
        self.assertAlmostEqual(residual, 6.8, places=6)
        self.assertTrue(why['clamped'])


if __name__ == '__main__':
    unittest.main()
