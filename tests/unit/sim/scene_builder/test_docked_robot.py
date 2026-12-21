"""Dock suspension preserves the articulated asset and restores exact authored enable states."""
import unittest

from tests.fixtures.usd import load_physx_schema, load_pxr


class DockedRobotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if load_pxr() is None:
            raise unittest.SkipTest('pxr unavailable')

    def test_articulation_is_held_as_a_whole_not_link_by_link(self):
        """PhysX rejects rigidBodyEnabled=false on a link of an articulation (measured 2026-12-19,
        all 16 Spot links). The hold must use the articulation switch and leave links alone."""
        if load_physx_schema() is None:
            raise unittest.SkipTest('PhysxSchema unavailable')
        from pxr import PhysxSchema, Usd, UsdGeom, UsdPhysics
        from sim.scene_builder.robot.hold import DockedRobotHold
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, '/Robot')
        body = UsdGeom.Xform.Define(stage, '/Robot/body')          # the articulation root
        UsdPhysics.ArticulationRootAPI.Apply(body.GetPrim())
        link = UsdGeom.Cube.Define(stage, '/Robot/body/fl_hip')    # a link inside it
        rigid = UsdPhysics.RigidBodyAPI.Apply(link.GetPrim())
        joint = UsdPhysics.RevoluteJoint.Define(stage, '/Robot/body/fl_hip_joint')

        hold = DockedRobotHold(stage, '/Robot')
        hold.hold()
        art = PhysxSchema.PhysxArticulationAPI(body.GetPrim()).GetArticulationEnabledAttr()
        self.assertFalse(art.Get(), 'the articulation itself must be disabled')
        self.assertTrue(rigid.GetRigidBodyEnabledAttr().Get(),
                        'a link of an articulation must keep rigidBodyEnabled: PhysX rejects false')
        self.assertTrue(rigid.GetKinematicEnabledAttr().Get(),
                        'every link kinematic: the articulation switch alone let the robot fall 25 m (2026-12-21)')
        self.assertFalse(joint.GetJointEnabledAttr().Get())
        self.assertEqual(UsdGeom.Imageable(link).ComputeVisibility(), 'inherited')

        hold.release()
        # The real asset carries PhysxArticulationAPI itself (measured 2026-12-19: Spot's
        # /World/Robot/body lists it in apiSchemas with articulationEnabled unauthored = True),
        # so HasAPI is the wrong check. What must come back is the effective value, with no
        # authored opinion left behind by the hold.
        self.assertIsNot(art.Get(), False, 'release must drop the disabling opinion')
        self.assertFalse(body.GetPrim().GetAttribute('physxArticulation:articulationEnabled').HasAuthoredValue(),
                         'release must leave no authored opinion on the articulation')
        self.assertTrue(rigid.GetRigidBodyEnabledAttr().Get())
        self.assertFalse(rigid.GetKinematicEnabledAttr().Get(), 'release must drop the kinematic opinion')
        self.assertIsNot(joint.GetJointEnabledAttr().Get(), False)

    def test_robot_without_articulation_still_suspends_its_bodies(self):
        """The per-body switch is what holds an asset carrying no articulation root (the static
        preview case: no PhysicsScene, bodies would otherwise fall)."""
        from pxr import Usd, UsdGeom, UsdPhysics
        from sim.scene_builder.robot.hold import DockedRobotHold
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, '/Robot')
        body = UsdGeom.Cube.Define(stage, '/Robot/body')
        rigid = UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        hold = DockedRobotHold(stage, '/Robot')
        hold.hold()
        self.assertFalse(rigid.GetRigidBodyEnabledAttr().Get())
        self.assertTrue(rigid.GetKinematicEnabledAttr().Get())
        hold.release()
        self.assertTrue(rigid.GetRigidBodyEnabledAttr().Get())
        self.assertFalse(rigid.GetKinematicEnabledAttr().Get())

    def test_hold_release_preserves_asset_and_existing_session_opinions(self):
        from pxr import Sdf, Usd, UsdGeom, UsdPhysics
        from sim.scene_builder.robot.hold import DockedRobotHold
        stage = Usd.Stage.CreateInMemory()
        root = UsdGeom.Xform.Define(stage, '/Robot')
        body = UsdGeom.Cube.Define(stage, '/Robot/body')
        rigid = UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        joint = UsdPhysics.RevoluteJoint.Define(stage, '/Robot/joint')
        joint.CreateJointEnabledAttr(False)  # release must not blindly enable every joint
        original = stage.GetRootLayer().ExportToString()
        session = stage.GetSessionLayer()
        with Usd.EditContext(stage, session):
            root.GetPrim().CreateAttribute('test:retained', Sdf.ValueTypeNames.String).Set('yes')
        before_session = session.ExportToString()
        hold = DockedRobotHold(stage, '/Robot')
        for _ in range(2):
            hold.hold()
            hold.hold()
            self.assertFalse(rigid.GetRigidBodyEnabledAttr().Get())
            self.assertFalse(joint.GetJointEnabledAttr().Get())
            self.assertTrue(body.GetPrim().HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertEqual(UsdGeom.Imageable(body).ComputeVisibility(), 'inherited')
            hold.release()
            hold.release()
            self.assertTrue(rigid.GetRigidBodyEnabledAttr().Get())
            self.assertFalse(joint.GetJointEnabledAttr().Get())
        self.assertEqual(stage.GetRootLayer().ExportToString(), original)
        self.assertEqual(session.ExportToString(), before_session)

    def test_absent_robot_does_not_change_stage(self):
        from pxr import Usd
        from sim.scene_builder.robot.hold import DockedRobotHold
        stage = Usd.Stage.CreateInMemory()
        before = stage.GetSessionLayer().ExportToString()
        hold = DockedRobotHold(stage, '/Missing')
        hold.hold()
        hold.release()
        self.assertEqual(stage.GetSessionLayer().ExportToString(), before)
