"""sim/scene_builder/robot/payload.py: where the PTZ cameras sit and where they look (needs pxr, not Kit).

Aiming is where a sign error hides, and a wrongly aimed image is worse than a missing one -- the mission
already refuses to capture from a pose that does not face the cart for exactly that reason. These cases
check the geometry against hand-computed answers rather than against the code's own output.
"""
from __future__ import annotations

import math
import unittest
from pathlib import Path

from portal_core.config import load_config
from tests.fixtures.usd import load_pxr

ROOT = Path(__file__).resolve().parents[4]


class _Ctx:
    def __init__(self, d, paths):
        self.root, self.cfg = ROOT, d
        self.robot, self.sensors, self.portal = d['robot'], d['sensors'], d['portal']
        self.paths = paths


def _ctx():
    from sim.scene_builder.authoring.prim_paths import ScenePaths
    d = load_config(ROOT, environ={}, overrides={'robot': {'enabled': True}}).as_dict()
    return _Ctx(d, ScenePaths.from_config(d['scene']['paths']))


def _stage_with_payload():
    pxr = load_pxr()
    if pxr is None:
        return None, None, None
    Sdf, Usd, UsdGeom, UsdLux = pxr
    from sim.scene_builder.robot import payload

    ctx = _ctx()
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, ctx.paths.world)
    UsdGeom.Xform.Define(stage, ctx.paths.robot)
    info = payload.add_payload(stage, ctx)
    return stage, ctx, info


class PlacementTests(unittest.TestCase):
    def test_both_cameras_are_defined_at_the_configured_resolution(self):
        stage, ctx, info = _stage_with_payload()
        if stage is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        from sim.scene_builder.robot import payload

        self.assertEqual(set(info), {payload.RGB, payload.THERMAL})
        self.assertEqual(info[payload.RGB]['resolution'], list(ctx.sensors['ptz']['rgb']['resolution']))
        self.assertEqual(info[payload.THERMAL]['resolution'], list(ctx.sensors['ptz']['thermal']['resolution']))
        # Pinned, not just self-consistent: the two heads are different cameras, and the payload used to
        # be handed the portal's values (2026-12-19).
        self.assertEqual(info[payload.RGB]['resolution'], [1920, 1080])
        self.assertEqual(info[payload.THERMAL]['resolution'], [640, 512])

    def test_a_disabled_payload_puts_nothing_on_the_stage(self):
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr
        from sim.scene_builder.robot import payload

        ctx = _ctx()
        ctx.sensors = {**ctx.sensors, 'ptz': {**ctx.sensors['ptz'], 'enabled': False}}
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, ctx.paths.robot)
        self.assertEqual(payload.add_payload(stage, ctx), {})
        self.assertFalse(stage.GetPrimAtPath(payload.camera_path(ctx, payload.RGB)))

    def test_aiming_before_the_payload_exists_is_refused(self):
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr
        from sim.scene_builder.robot import payload

        ctx = _ctx()
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, ctx.paths.robot)
        with self.assertRaises(ValueError):
            payload.aim(stage, ctx, body_xyz=(0, 0, 0), body_yaw_deg=0, pan_deg=0, tilt_deg=0, zoom=1.0)


class AimTests(unittest.TestCase):
    def test_the_mount_offset_rotates_with_the_body(self):
        """The offset is in the body frame: facing -Y, a forward offset must move the camera along -Y."""
        stage, ctx, _ = _stage_with_payload()
        if stage is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        from sim.scene_builder.robot import payload

        mx, my, mz = ctx.sensors['ptz']['mount_xyz_m']
        applied = payload.aim(stage, ctx, body_xyz=(1.0, 2.0, -0.317), body_yaw_deg=-90.0,
                              pan_deg=0.0, tilt_deg=0.0, zoom=1.0)
        x, y, z = applied['position_xyz_m']
        # yaw -90: body +X points along portal -Y, body +Y points along portal +X.
        self.assertAlmostEqual(x, 1.0 + my, places=6)
        self.assertAlmostEqual(y, 2.0 - mx, places=6)
        self.assertAlmostEqual(z, -0.317 + mz, places=6)

    def test_pan_adds_to_the_body_heading(self):
        stage, ctx, _ = _stage_with_payload()
        if stage is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        from sim.scene_builder.robot import payload

        applied = payload.aim(stage, ctx, body_xyz=(0, 0, 0), body_yaw_deg=-90.0,
                              pan_deg=15.0, tilt_deg=0.0, zoom=1.0)
        self.assertAlmostEqual(applied['heading_deg'], -75.0, places=6)

    def test_zoom_narrows_the_field_of_view_and_lengthens_the_focal_length(self):
        """hfov_eff = hfov_1x / zoom, which is what the waypoint's framing was computed against."""
        stage, ctx, _ = _stage_with_payload()
        if stage is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = load_pxr()
        from sim.scene_builder.robot import payload

        base = ctx.sensors['ptz']['rgb']['hfov_deg']
        at_1x = payload.aim(stage, ctx, body_xyz=(0, 0, 0), body_yaw_deg=0, pan_deg=0, tilt_deg=0, zoom=1.0)
        f_1x = UsdGeom.Camera(stage.GetPrimAtPath(payload.camera_path(ctx, payload.RGB))).GetFocalLengthAttr().Get()
        at_2x = payload.aim(stage, ctx, body_xyz=(0, 0, 0), body_yaw_deg=0, pan_deg=0, tilt_deg=0, zoom=2.0)
        f_2x = UsdGeom.Camera(stage.GetPrimAtPath(payload.camera_path(ctx, payload.RGB))).GetFocalLengthAttr().Get()

        self.assertAlmostEqual(at_1x['cameras'][payload.RGB]['hfov_deg'], base, places=6)
        self.assertAlmostEqual(at_2x['cameras'][payload.RGB]['hfov_deg'], base / 2, places=6)
        self.assertGreater(f_2x, f_1x, 'zooming in must lengthen the focal length')

    def test_a_negative_tilt_looks_down(self):
        """The waypoints configure negative tilt to look down at the cart; the camera must follow."""
        stage, ctx, _ = _stage_with_payload()
        if stage is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = load_pxr()
        from sim.scene_builder.robot import payload

        from pxr import Gf

        payload.aim(stage, ctx, body_xyz=(0, 0, 0), body_yaw_deg=0.0, pan_deg=0.0, tilt_deg=-30.0, zoom=1.0)
        cam = stage.GetPrimAtPath(payload.camera_path(ctx, payload.RGB))
        world = UsdGeom.XformCache().GetLocalToWorldTransform(cam)
        # A USD camera looks along its own -Z; add_camera maps that to body +X.
        forward = world.TransformDir(Gf.Vec3d(0, 0, -1))
        self.assertLess(forward[2], 0.0, f'a -30 deg tilt must point below the horizon, got {forward}')
        self.assertGreater(forward[0], 0.0, 'and still mostly forward along the body +X')

    def test_the_payload_ignores_the_robot_root_transform(self):
        """The payload is a sibling of the robot, and must stay put when the robot root moves.

        PhysX writes the articulation's pose to Fabric and never back to the USD xform (measured
        2026-12-17, R5), so `/World/Robot` keeps its spawn transform -- the dock -- for the whole run.
        A payload parented under it was dragged back to the dock every frame however far the robot
        walked, and the captures came back showing the far wall and a door (measured 2026-12-18).
        """
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr
        from pxr import Gf

        from sim.scene_builder.robot import payload

        ctx = _ctx()
        self.assertFalse(payload.payload_root(ctx).startswith(ctx.paths.robot + '/'),
                         'the payload must not be a child of the robot root')

        body, yaw = (-0.829488, 2.240419, 0.185575), -102.991
        where = []
        for stale_root_pose in (None, (5.0, -3.0, 0.0)):
            stage = Usd.Stage.CreateInMemory()
            UsdGeom.Xform.Define(stage, ctx.paths.world)
            root = UsdGeom.Xform.Define(stage, ctx.paths.robot)
            if stale_root_pose is not None:
                # Stand in for the spawn transform PhysX leaves behind on the robot root.
                root.AddTranslateOp().Set(Gf.Vec3d(*stale_root_pose))
                root.AddRotateZOp().Set(137.0)
            payload.add_payload(stage, ctx)
            applied = payload.aim(stage, ctx, body_xyz=body, body_yaw_deg=yaw,
                                  pan_deg=13.0, tilt_deg=-6.4, zoom=2.0)
            cam = stage.GetPrimAtPath(payload.camera_path(ctx, payload.RGB))
            w = UsdGeom.XformCache().GetLocalToWorldTransform(cam).ExtractTranslation()
            where.append(tuple(round(float(v), 6) for v in w))
            for got, expected in zip(applied['position_xyz_m'], where[-1]):
                self.assertAlmostEqual(got, expected, places=6)
        self.assertEqual(where[0], where[1],
                         f'a stale robot root moved the camera: {where[0]} vs {where[1]}')

    def test_aiming_twice_does_not_stack_transforms(self):
        """aim() is called once per capture; leftover ops would drift the camera each time."""
        stage, ctx, _ = _stage_with_payload()
        if stage is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        from sim.scene_builder.robot import payload

        first = payload.aim(stage, ctx, body_xyz=(1, 2, 0), body_yaw_deg=10, pan_deg=5, tilt_deg=-5, zoom=2.0)
        for _ in range(3):
            again = payload.aim(stage, ctx, body_xyz=(1, 2, 0), body_yaw_deg=10, pan_deg=5, tilt_deg=-5, zoom=2.0)
        self.assertEqual(first['position_xyz_m'], again['position_xyz_m'])
        self.assertEqual(first['heading_deg'], again['heading_deg'])


if __name__ == '__main__':
    unittest.main()
