"""sim/scene_builder/presentation_camera.py: where a presentation preset puts the audience camera.

The point of these is the follow logic. A preset follows the cart (which only moves along +X, so one
scalar places it), follows the inspection robot (which moves in X and Y, so its whole position places
it), or is stationary. The robot-following preset is what the demonstration switches to while the robot
is out: every other configured view frames the track, and the dock is 3.9 m off to +Y and outside all of
them, which is why the robot could not be seen (2026-12-18).

pxr is needed for the module's own imports but no stage is authored here.
"""
from __future__ import annotations

import unittest

from tests.fixtures.repository import CFG
from tests.fixtures.usd import load_pxr


def _cfg():
    """config/ui/presentation.yaml as shipped, as the module reads it (a plain dict)."""
    return CFG.as_dict()['presentation']


class FollowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if load_pxr() is None:
            raise unittest.SkipTest('pxr unavailable')

    def test_a_stationary_preset_ignores_both_positions(self):
        from sim.scene_builder.presentation_camera import preset_pose
        cfg = _cfg()
        eye, target, focal = preset_pose(cfg, 'overview', 5.0, (9.0, 9.0, 9.0))
        self.assertEqual(tuple(eye), tuple(cfg['presets']['overview']['eye']))
        self.assertEqual(tuple(target), tuple(cfg['presets']['overview']['target']))
        self.assertEqual(focal, cfg['presets']['overview']['focal_mm'])

    def test_a_cart_following_preset_offsets_along_x_only(self):
        from sim.scene_builder.presentation_camera import preset_pose
        cfg = _cfg()
        base = cfg['presets']['cart_follow']
        eye, target, _ = preset_pose(cfg, 'cart_follow', 0.75, (9.0, 9.0, 9.0))
        self.assertAlmostEqual(eye[0], base['eye'][0] + 0.75)
        self.assertAlmostEqual(eye[1], base['eye'][1])      # the robot's position must not reach it
        self.assertAlmostEqual(eye[2], base['eye'][2])
        self.assertAlmostEqual(target[0], base['target'][0] + 0.75)

    def test_a_robot_following_preset_offsets_by_the_whole_position(self):
        """The robot walks in X and Y; a camera that only tracked X would lose it on the first turn."""
        from sim.scene_builder.presentation_camera import preset_pose
        cfg = _cfg()
        name = next(n for n, p in cfg['presets'].items() if p.get('follow_robot'))
        base = cfg['presets'][name]
        base.pop('stand_toward_m', None)                    # the offset alone; the side is test_presentation.py's
        robot = (1.378, 3.562, -0.317)
        eye, target, _ = preset_pose(cfg, name, 0.75, robot)
        for i in range(3):
            self.assertAlmostEqual(eye[i], base['eye'][i] + robot[i])
            self.assertAlmostEqual(target[i], base['target'][i] + robot[i])

    def test_a_robot_following_preset_without_a_robot_holds_at_the_origin(self):
        """A scene with no robot on it can say that, rather than guess a position."""
        from sim.scene_builder.presentation_camera import preset_pose
        cfg = _cfg()
        name = next(n for n, p in cfg['presets'].items() if p.get('follow_robot'))
        eye, _, _ = preset_pose(cfg, name, 0.75, None)
        self.assertEqual(tuple(eye), tuple(cfg['presets'][name]['eye']))

    def test_the_robot_view_actually_looks_at_the_robot(self):
        """The configured offsets must frame the robot, not point past it: the target has to land within
        a metre of where the robot stands, or the preset shows the floor beside it."""
        import numpy as np
        from sim.scene_builder.presentation_camera import preset_pose
        cfg = _cfg()
        name = next(n for n, p in cfg['presets'].items() if p.get('follow_robot'))
        robot = np.array([1.378, 3.562, -0.317])
        eye, target, _ = preset_pose(cfg, name, 0.0, robot)
        self.assertLess(float(np.linalg.norm(np.asarray(target) - robot)), 1.0)
        # And the camera stands off it, rather than inside it.
        self.assertGreater(float(np.linalg.norm(np.asarray(eye) - robot)), 1.0)


class ConfiguredPresetTests(unittest.TestCase):
    def test_exactly_one_preset_follows_the_robot(self):
        """The session picks the robot view by this flag, so a second one would make the choice arbitrary."""
        following = [n for n, p in CFG.presentation.presets.items() if getattr(p, 'follow_robot', False)]
        self.assertEqual(len(following), 1, f'expected one follow_robot preset, got {following}')

    def test_no_preset_follows_both(self):
        for name, preset in CFG.presentation.presets.items():
            with self.subTest(preset=name):
                self.assertFalse(preset.follow_cart and getattr(preset, 'follow_robot', False))


if __name__ == '__main__':
    unittest.main()
