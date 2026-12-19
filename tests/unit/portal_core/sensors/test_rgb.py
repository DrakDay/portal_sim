"""portal_core/sensors/rgb.py and instruments.py: resolution, rate, field of view and exposure of the RGB cameras."""
from __future__ import annotations

import unittest

from portal_core.calibration.pinhole import instrument_camera_calibration, project_point
from portal_core.config import load_config
from portal_core.sensors.instruments import sensor_parameters
from tests.fixtures.rgb_recording import TOP_T


def rgb_instance(cfg: dict, cam_id: str) -> dict:
    return next(i for i in cfg['sensors']['instances'] if i['id'] == cam_id)


class RgbResolutionConfig(unittest.TestCase):
    """Resolution and rate are config settings (per profile, per camera) within the sensor limits; intrinsics follow
    the lens focal length, sensor size and resolution."""

    def resolved(self, overrides=None, cam='rgb_top', profile='dataset'):
        from portal_core.sensors.instruments import rgb_acquisition_parameters
        from portal_core.sensors.rgb import rgb_device_record
        cfg = load_config(environ={}, overrides=overrides).as_dict()
        prm = rgb_acquisition_parameters(cfg['sensors'], rgb_instance(cfg, cam), profile)
        cal = instrument_camera_calibration(prm, cfg['sensors']['camera_defaults'], TOP_T, 'portal/' + cam)
        return prm, cal, rgb_device_record(prm, cal, 'ideal pinhole, no distortion')

    def test_profiles_default_full_and_binned_at_20_hz(self):
        """[USER 2026-12-19] 20 Hz, under the 23 fps Basler maximum and a divisor of the 60 Hz
        timeline, so RTX multi-tick frames land on the update grid."""
        from portal_core.sensors.instruments import rgb_acquisition_parameters
        cfg = load_config(environ={}).as_dict()
        expected = dict(live=([1224, 1024], 20, 2.0), dataset=([2448, 2048], 20, 1.0))
        for inst in (i for i in cfg['sensors']['instances'] if i['type'] == 'rgb'):
            for profile, want in expected.items():
                prm = rgb_acquisition_parameters(cfg['sensors'], inst, profile)
                self.assertEqual((prm['resolution'], prm['fps'], prm['binning']), want, (inst['id'], profile))

    def test_config_only_switch_scales_recorded_resolution_intrinsics_and_projection(self):
        base_prm, base_cal, base_dev = self.resolved()
        half = {'sensors': {'rgb': {'profiles': {'dataset': {'resolution': [1224, 1024]}}}}}
        prm, cal, dev = self.resolved(half)
        self.assertEqual(dev['effective']['resolution'], [1224, 1024])
        self.assertEqual(base_dev['effective']['resolution'], [2448, 2048])
        self.assertEqual(dev['effective']['source']['resolution'], 'profiles.dataset')
        for k in ('fx', 'fy', 'cx', 'cy'):
            self.assertAlmostEqual(cal['intrinsics'][k], 0.5 * base_cal['intrinsics'][k], places=9)
        self.assertAlmostEqual(cal['intrinsics']['hfov_deg'], base_cal['intrinsics']['hfov_deg'], places=9)
        for point in ([0, 0, .266], [.3, -.4, .266], [-.2, .35, .1]):
            u0, v0, d0 = project_point(point, base_cal)
            u1, v1, d1 = project_point(point, cal)
            self.assertAlmostEqual(u1, 0.5 * u0, places=7)
            self.assertAlmostEqual(v1, 0.5 * v0, places=7)
            self.assertEqual(d1, d0)
        self.assertEqual(self.resolved(half, profile='live')[0]['resolution'], [1224, 1024])

    def test_per_camera_override_only_changes_that_camera(self):
        o = {'sensors': {'rgb': {'camera_overrides': {'rgb_left': {'live': {'resolution': [2448, 2048], 'fps': 15}}}}}}
        prm, _, dev = self.resolved(o, cam='rgb_left', profile='live')
        self.assertEqual((prm['resolution'], prm['fps']), ([2448, 2048], 15))
        self.assertEqual(dev['effective']['source'], dict(resolution='camera_overrides.rgb_left.live',
                                                          fps='camera_overrides.rgb_left.live'))
        self.assertEqual(self.resolved(o, cam='rgb_left')[0]['resolution'], [2448, 2048])        # dataset default
        self.assertEqual(self.resolved(o, cam='rgb_top', profile='live')[0]['resolution'], [1224, 1024])
        self.assertEqual(self.resolved(o, cam='rgb_right', profile='live')[0]['resolution'], [1224, 1024])

    def test_fov_follows_focal_length_and_sensor_size(self):
        import math
        from portal_core.sensors.rgb import rgb_fov_deg
        cfg = load_config(environ={}).as_dict()
        sw, sh = 2448 * 2.74e-3, 2048 * 2.74e-3
        for cam, focal in (('rgb_top', 3.5), ('rgb_left', 4.0), ('rgb_right', 4.0)):
            prm = sensor_parameters(cfg['sensors'], rgb_instance(cfg, cam))
            self.assertEqual(prm['focal_mm'], focal)
            self.assertAlmostEqual(prm['hfov_deg'], math.degrees(2 * math.atan(sw / (2 * focal))), places=9)
            self.assertAlmostEqual(prm['vfov_deg'], math.degrees(2 * math.atan(sh / (2 * focal))), places=9)
            cal = instrument_camera_calibration(prm, cfg['sensors']['camera_defaults'], TOP_T, 'portal/' + cam)
            self.assertAlmostEqual(cal['intrinsics']['hfov_deg'], prm['hfov_deg'], places=9)
        longer = load_config(environ={}, overrides={'sensors': {'rgb': {'lens': {'focal_length_mm': 6.0}}}}).as_dict()
        top = sensor_parameters(longer['sensors'], rgb_instance(longer, 'rgb_top'))
        self.assertAlmostEqual(top['hfov_deg'], rgb_fov_deg(longer['sensors']['rgb']['sensor'], 6.0)[0])
        self.assertLess(top['hfov_deg'], 60)

    def test_top_roof_coverage_and_blur_free_exposure(self):
        from portal_core.sensors.rgb import blur_free_exposure_s, rgb_footprint_m
        cfg = load_config(environ={}).as_dict()
        rgb, portal = cfg['sensors']['rgb'], cfg['portal']
        distance = portal['portal']['beam_underside_z'] - rgb['body_length'] - portal['cart']['height']
        self.assertAlmostEqual(distance, 0.669, places=3)
        cover = rgb_footprint_m(distance, rgb['sensor'], rgb['lens']['focal_length_mm'], rgb['sensor']['resolution'])
        # Long side (2448 px) across the track.
        self.assertGreaterEqual(cover['width_m'], rgb['coverage_requirement']['across_y'])
        self.assertGreaterEqual(cover['height_m'], rgb['coverage_requirement']['along_x'])
        speed = cfg['capture']['pass']['speed_mps']
        full = blur_free_exposure_s(distance, rgb['sensor'], 3.5, [2448, 2048], speed)
        binned = blur_free_exposure_s(distance, rgb['sensor'], 3.5, [1224, 1024], speed)
        self.assertAlmostEqual(full, distance * 2.74e-6 / 3.5e-3 / speed, places=12)
        self.assertAlmostEqual(binned, 2 * full, places=12)
        self.assertLessEqual(rgb['exposure_s'], full)            # default 0 (ideal) is blur-free
