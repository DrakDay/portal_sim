"""The robot's physics scene and what its asset carries: physics_stage.py and robot_assets.py.

The point of these tests is the collider lookup. Spot's 13 colliders compose by *path* but are invisible to child
enumeration (the prototypes they come from are `over` specs, so the geometry has no defining opinion). Counting
them by traversal returns zero and tells you nothing about whether the robot can stand up -- which is exactly the
wrong conclusion this module exists to prevent, so it is pinned here in both directions.
"""
from __future__ import annotations

import unittest

from portal_core.config import load_config
from sim.scene_builder.authoring.prim_paths import ScenePaths
from tests.fixtures.repository import ROOT
from tests.fixtures.usd import load_physx_schema, load_pxr

# The USD schema registry is initialised once per process, by whichever schema library is first asked for a type.
# If UsdPhysics gets there first (as composing the robot asset does), registering the PhysX schema afterwards
# leaves PhysxSceneAPI unregistered. Wire it up at import time, before any test touches UsdPhysics.
load_physx_schema()

def _config():
    return load_config(environ={}, overrides={'robot': {'enabled': True}})


# Read from configuration, never spelled out here. It was `assets/robot/spot/spot.usd` until 2026-12-20,
# a path this repository has never had (the asset is `assets/platforms/spot/spot.usd`), so every check
# that needed it -- including the 13-collider lookup this module exists to pin -- had been quietly
# skipping for as long as it existed. A test that names a path is a test that can be wrong about it.
ASSET = ROOT / _config().as_dict()['robot']['asset']


class ColliderPathTests(unittest.TestCase):
    """Reading the asset's collider paths from its layer; no stage needed."""

    @classmethod
    def setUpClass(cls):
        if load_pxr() is None:
            raise unittest.SkipTest('pxr unavailable')
        if not ASSET.is_file():
            raise unittest.SkipTest(f'{ASSET} not present')

    def test_reads_every_collider_the_asset_declares(self):
        from sim.scene_builder.robot.robot_assets import robot_collider_paths
        paths = robot_collider_paths(ASSET)
        # One per rigid body that has collision geometry: the body, and three segments on each of four legs.
        self.assertEqual(len(paths), 13, paths)
        self.assertTrue(all(p.startswith('/') and '/collisions/' in p for p in paths), paths)
        for leg in ('fl', 'fr', 'hl', 'hr'):
            self.assertTrue(any(f'/{leg}_foot/collisions/' in p for p in paths), f'no foot collider for {leg}')
        self.assertTrue(any('/body/collisions/' in p for p in paths), paths)

    def test_reads_every_visual_mesh_the_asset_declares(self):
        """What the LiDAR re-cast needs, and what enumeration cannot give it.

        `raycast.collect` walks with Usd.PrimRange, which returns nothing under /World/Robot (measured
        2026-12-18: 0 triangles), so the robot was invisible to the LiDAR while the five cameras saw it
        perfectly well. The visuals are built exactly like the colliders -- a scope referencing a
        `/Flattened_Prototype_N` `over` -- so they are read from the layer the same way.
        """
        from sim.scene_builder.robot.robot_assets import robot_visual_paths
        paths = robot_visual_paths(ASSET)
        self.assertEqual(len(paths), 13, paths)
        self.assertTrue(all(p.startswith('/') and '/visuals/' in p for p in paths), paths)
        # The visible shell is split differently from the collision proxies (measured 2026-12-18): the
        # body plus hip, upper and lower leg on each of four legs. The feet carry colliders but no visual
        # of their own -- they are modelled as part of the lower leg.
        self.assertTrue(any('/body/visuals/' in p for p in paths), paths)
        for leg in ('fl', 'fr', 'hl', 'hr'):
            for segment in ('hip', 'uleg', 'lleg'):
                self.assertTrue(any(f'/{leg}_{segment}/visuals/' in p for p in paths),
                                f'no {segment} visual for {leg}')
        self.assertFalse([p for p in paths if '_foot/visuals/' in p],
                         'the asset has no separate foot visual; a change here means the asset changed')

    def test_visuals_exclude_the_shading_a_prototype_carries(self):
        """A prototype holds its geometry beside a `Looks` scope of materials. Taking every child gave 26
        paths for 13 meshes (measured 2026-12-18); a material is not something a LiDAR ray can hit."""
        from sim.scene_builder.robot.robot_assets import robot_visual_paths
        paths = robot_visual_paths(ASSET)
        self.assertFalse([p for p in paths if p.endswith('/Looks')], paths)
        self.assertTrue(all(p.rsplit('/', 1)[-1].startswith('mesh') for p in paths), paths)

    def test_collider_and_visual_paths_are_distinct_sets(self):
        """Both are read by the same walker with a different scope name; a bug that confused the two
        would silently give the LiDAR the collision proxies instead of the visible shell."""
        from sim.scene_builder.robot.robot_assets import robot_collider_paths, robot_visual_paths
        self.assertFalse(set(robot_collider_paths(ASSET)) & set(robot_visual_paths(ASSET)))

    def test_rejects_an_asset_without_a_default_prim(self):
        from pxr import Sdf
        from sim.scene_builder.robot.robot_assets import robot_collider_paths
        layer = Sdf.Layer.CreateAnonymous('.usda')
        with self.assertRaisesRegex(ValueError, 'defaultPrim'):
            robot_collider_paths(layer.identifier)


class ComposedRobotTests(unittest.TestCase):
    """The robot as the scene actually composes it: referenced under the robot root."""

    @classmethod
    def setUpClass(cls):
        if load_pxr() is None:
            raise unittest.SkipTest('pxr unavailable')
        if not ASSET.is_file():
            raise unittest.SkipTest(f'{ASSET} not present')

    def setUp(self):
        from pxr import Usd, UsdGeom
        cfg = _config()
        self.paths = ScenePaths.from_config(cfg.as_dict()['scene']['paths'])
        self.stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageUpAxis(self.stage, UsdGeom.Tokens.z)
        UsdGeom.Xform.Define(self.stage, self.paths.world)
        UsdGeom.Xform.Define(self.stage, self.paths.robot)
        body = self.stage.DefinePrim(self.paths.robot_body(), 'Xform')
        body.GetReferences().AddReference(str(ASSET))

    def test_colliders_compose_by_path(self):
        from sim.scene_builder.robot.robot_assets import robot_collider_paths, robot_colliders
        found = robot_colliders(self.stage, self.paths.robot_body(), ASSET)
        self.assertEqual(len(found), len(robot_collider_paths(ASSET)))
        self.assertEqual(sorted({p.GetTypeName() for p in found}), ['Capsule', 'Cube', 'Sphere'])

    def test_enumeration_does_not_find_them(self):
        """Pinned deliberately: if a future USD makes enumeration work, this fails and the docstring that warns
        against counting by traversal should be revisited -- rather than the warning quietly becoming wrong."""
        from pxr import Usd, UsdPhysics
        root = self.stage.GetPrimAtPath(self.paths.robot)
        enumerated = [p for p in Usd.PrimRange(root, Usd.PrimAllPrimsPredicate)
                      if p.HasAPI(UsdPhysics.CollisionAPI)]
        self.assertEqual(enumerated, [], 'enumeration now finds the colliders; re-check physics_stage docs')

    def test_the_robot_spawns_above_the_floor_not_on_it(self):
        """The legs hang and the body settles down, as the policy's own env config does.

        Measured 2026-12-17: spawned with the body at floor level, the legs end up under the floor and the robot
        never stands up -- it sat at the dock for 20 s commanded at 1 m/s, and walked 5.2 m in 8 s as soon as it
        was spawned `spawn_height_m` higher.
        """
        cfg = _config()
        dock = cfg.robot.dock
        floor_z = dock.position_xyz_m[2]
        self.assertGreater(dock.spawn_height_m, 0.0)
        # The spawn point must clear the floor by more than the body's own height, or the legs start inside it.
        self.assertGreaterEqual(floor_z + dock.spawn_height_m, floor_z + cfg.robot.body_size_xyz_m[2] * 0.5)

    def test_articulation_root_is_present(self):
        from pxr import Usd, UsdPhysics
        body = self.stage.GetPrimAtPath(self.paths.robot_body())
        arts = [p for p in Usd.PrimRange(body, Usd.PrimAllPrimsPredicate)
                if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        self.assertTrue(arts, 'no articulation root: the policy could not drive the robot')


class PhysicsSceneTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if load_pxr() is None:
            raise unittest.SkipTest('pxr unavailable')
        if load_physx_schema() is None:
            raise unittest.SkipTest('PhysxSchema unavailable')

    def test_substep_rate_divides_the_timeline_step(self):
        # Call the fixture here too: pxr's submodule search path is cached at first import, so the PhysX schema
        # has to be wired up before build_physics_scene does its own `from pxr import PhysxSchema`.
        self.assertIsNotNone(load_physx_schema())
        from pxr import Usd, UsdGeom, UsdPhysics
        from sim.scene_builder.robot.physics_stage import build_physics_scene
        cfg = _config()
        resolved = cfg.as_dict()
        paths = ScenePaths.from_config(resolved['scene']['paths'])
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.Xform.Define(stage, paths.world)

        class Ctx:
            root, cfg, portal = ROOT, resolved, resolved['portal']
            robot = resolved['robot']

            def __init__(self, paths):
                self.paths = paths

        dt = build_physics_scene(stage, Ctx(paths))
        updates_hz = resolved['capture']['timeline']['updates_hz']
        substeps = resolved['robot']['physics']['substeps_per_update']
        self.assertAlmostEqual(dt * substeps, 1.0 / updates_hz, places=12)
        scene = UsdPhysics.Scene(stage.GetPrimAtPath(paths.physics_scene))
        self.assertTrue(scene)
        self.assertAlmostEqual(scene.GetGravityMagnitudeAttr().Get(),
                               resolved['robot']['physics']['gravity_m_s2'], places=4)
        self.assertEqual(tuple(scene.GetGravityDirectionAttr().Get()), (0.0, 0.0, -1.0))
        from pxr import PhysxSchema
        physx = PhysxSchema.PhysxSceneAPI(scene.GetPrim())
        self.assertAlmostEqual(physx.GetTimeStepsPerSecondAttr().Get(), updates_hz * substeps, places=6)

    def test_the_scene_comes_back_off_the_stage(self):
        """A dispatch that fails after the physics exists must leave none behind.

        Measured 2026-12-18: the one process whose dispatch got as far as building the physics then
        failed four render-latency probes in a row and kept zero scans, because PhysX kept stepping
        substeps inside every app.update(). Removal is what the rollback depends on.
        """
        self.assertIsNotNone(load_physx_schema())
        from pxr import Usd, UsdGeom
        from sim.scene_builder.robot.physics_stage import build_physics_scene, remove_physics_scene
        cfg = _config()
        resolved = cfg.as_dict()
        paths = ScenePaths.from_config(resolved['scene']['paths'])
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.Xform.Define(stage, paths.world)

        class Ctx:
            root, cfg, portal = ROOT, resolved, resolved['portal']
            robot = resolved['robot']

            def __init__(self, paths):
                self.paths = paths

        ctx = Ctx(paths)
        # Nothing to remove before anything is built, and saying so is not an error.
        self.assertFalse(remove_physics_scene(stage, ctx))
        build_physics_scene(stage, ctx)
        self.assertTrue(stage.GetPrimAtPath(paths.physics_scene))
        self.assertTrue(remove_physics_scene(stage, ctx))
        self.assertFalse(stage.GetPrimAtPath(paths.physics_scene))
        # Building again after a rollback must work: a second dispatch is the normal case.
        build_physics_scene(stage, ctx)
        self.assertTrue(stage.GetPrimAtPath(paths.physics_scene))


if __name__ == '__main__':
    unittest.main()
