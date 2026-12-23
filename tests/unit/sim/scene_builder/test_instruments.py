"""sim/scene_builder/portal/instruments.py: authoring a camera prim.

`add_camera` can be called again on prims that are already on the stage, because the robot's PTZ payload is authored per
dispatch. `UsdGeom.Xformable.AddXformOp` raises on the second call ("The xformOp 'xformOp:transform' already exists in
xformOpOrder"), so the function has to reuse the op.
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
        # Still one transform op.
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


class ReAuthoringOverAimedOps(unittest.TestCase):
    """A camera that payload.aim() has moved must still be re-authorable.

    payload.aim() writes translate + rotateZ + rotateY onto the payload, and a dispatch that failed after add_payload leaves
    those ops on the camera prim. Reusing the first of them stores a GfMatrix4d in an xformOp:translate:

        Type mismatch for </World/RobotPayload/ptz_rgb.xformOp:translate>: expected 'GfVec3d',
        got 'GfMatrix4d'
    """

    @classmethod
    def setUpClass(cls):
        if load_pxr() is None:
            raise unittest.SkipTest('pxr unavailable')

    def defaults(self):
        return CFG.as_dict()['sensors']['camera_defaults']

    def aimed_camera(self, stage, path):
        """A camera carrying the ops payload.aim() leaves behind."""
        from pxr import Gf, UsdGeom
        from sim.scene_builder.portal.instruments import add_camera
        add_camera(stage, path, 1920, 1080, 69.0, self.defaults())
        xf = UsdGeom.Xformable(stage.GetPrimAtPath(path))
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(-0.942, 1.753, 0.41))
        xf.AddRotateZOp().Set(137.0)
        xf.AddRotateYOp().Set(-12.0)
        return xf

    def test_re_authoring_over_aim_ops_does_not_raise(self):
        from pxr import Usd, UsdGeom
        from sim.scene_builder.portal.instruments import add_camera, camera_frame_matrix
        stage = Usd.Stage.CreateInMemory()
        path = '/World/RobotPayload/ptz_rgb'
        xf = self.aimed_camera(stage, path)
        self.assertEqual([o.GetOpName() for o in xf.GetOrderedXformOps()],
                         ['xformOp:translate', 'xformOp:rotateZ', 'xformOp:rotateY'])
        # The retried dispatch. Before the fix this raised Tf.ErrorException.
        cam = add_camera(stage, path, 1920, 1080, 69.0, self.defaults())
        ops = UsdGeom.Xformable(cam.GetPrim()).GetOrderedXformOps()
        self.assertEqual([o.GetOpName() for o in ops], ['xformOp:transform'],
                         'the aim ops must be cleared, not written over')
        self.assertEqual(ops[0].Get(), camera_frame_matrix())

    def test_a_single_wrong_typed_op_is_replaced_not_reused(self):
        """One translate op alone is still not something a matrix can be written to."""
        from pxr import Gf, Usd, UsdGeom
        from sim.scene_builder.portal.instruments import add_camera, camera_frame_matrix
        stage = Usd.Stage.CreateInMemory()
        path = '/World/RobotPayload/ptz_thermal'
        add_camera(stage, path, 640, 512, 95.0, self.defaults())
        xf = UsdGeom.Xformable(stage.GetPrimAtPath(path))
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(1.0, 2.0, 3.0))
        cam = add_camera(stage, path, 640, 512, 95.0, self.defaults())
        ops = UsdGeom.Xformable(cam.GetPrim()).GetOrderedXformOps()
        self.assertEqual([o.GetOpName() for o in ops], ['xformOp:transform'])
        self.assertEqual(ops[0].Get(), camera_frame_matrix())

    def test_many_dispatches_in_a_row_stay_at_one_transform_op(self):
        """Nine retries in one session is a real number (2026-12-18); ops must not accumulate."""
        from pxr import Usd, UsdGeom
        from sim.scene_builder.portal.instruments import add_camera
        stage = Usd.Stage.CreateInMemory()
        path = '/World/RobotPayload/ptz_rgb'
        for _ in range(9):
            self.aimed_camera(stage, path)                 # a dispatch that aimed, then failed
            cam = add_camera(stage, path, 1920, 1080, 69.0, self.defaults())
        ops = UsdGeom.Xformable(cam.GetPrim()).GetOrderedXformOps()
        self.assertEqual([o.GetOpName() for o in ops], ['xformOp:transform'])
