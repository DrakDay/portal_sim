"""sim/scene_builder/portal/instruments.py: authoring a camera prim.

Why this exists: `add_camera` is called a second time on prims that are already on the stage. The
robot's PTZ payload is authored per dispatch and survives the dispatch that made it, so a retried or
second dispatch re-defines the same two cameras. `UsdGeom.Xformable.AddXformOp` raises on the second
call -- "The xformOp 'xformOp:transform' already exists in xformOpOrder" -- which failed every robot
dispatch after the first (measured 2026-12-18 in Isaac, nine retries in one session).
"""
from __future__ import annotations

import unittest

from tests.fixtures.repository import CFG
from tests.fixtures.usd import load_pxr


class AddCameraTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if load_pxr() is None:
            raise unittest.SkipTest('pxr unavailable')

    def defaults(self):
        return CFG.as_dict()['sensors']['camera_defaults']

    def test_a_camera_can_be_authored_twice_at_the_same_path(self):
        from pxr import Usd, UsdGeom
        from sim.scene_builder.portal.instruments import add_camera
        stage = Usd.Stage.CreateInMemory()
        d = self.defaults()
        first = add_camera(stage, '/World/Robot/Payload/rgb', 3840, 2160, 60.0, d)
        self.assertTrue(first.GetPrim().IsValid())
        # The second call is the retried dispatch. Before the fix this raised.
        second = add_camera(stage, '/World/Robot/Payload/rgb', 3840, 2160, 60.0, d)
        self.assertTrue(second.GetPrim().IsValid())
        # Still exactly one transform op, not two stacked on each other.
        ops = UsdGeom.Xformable(second.GetPrim()).GetOrderedXformOps()
        self.assertEqual(len(ops), 1)
        self.assertEqual(ops[0].GetOpName(), 'xformOp:transform')

    def test_the_second_authoring_leaves_the_camera_frame_intact(self):
        """The body frame the payload cameras are authored in must survive the re-definition: a camera
        whose transform op was stacked or dropped points somewhere else entirely."""
        from pxr import Usd
        from sim.scene_builder.portal.instruments import add_camera, camera_frame_matrix
        stage = Usd.Stage.CreateInMemory()
        d = self.defaults()
        add_camera(stage, '/World/Robot/Payload/thermal', 640, 512, 95.0, d)
        cam = add_camera(stage, '/World/Robot/Payload/thermal', 640, 512, 95.0, d)
        from pxr import UsdGeom
        ops = UsdGeom.Xformable(cam.GetPrim()).GetOrderedXformOps()
        self.assertEqual(ops[0].Get(), camera_frame_matrix())

    def test_a_fresh_camera_still_gets_its_optics(self):
        from pxr import Usd
        from sim.scene_builder.portal.instruments import add_camera
        stage = Usd.Stage.CreateInMemory()
        d = self.defaults()
        cam = add_camera(stage, '/World/Cam', 1920, 1080, 90.0, d)
        self.assertAlmostEqual(cam.GetHorizontalApertureAttr().Get(), d['horizontal_aperture_mm'], places=4)
        self.assertGreater(cam.GetFocalLengthAttr().Get(), 0.0)


if __name__ == '__main__':
    unittest.main()
