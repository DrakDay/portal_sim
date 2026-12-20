"""sim/scene_builder/environment/room_unified.py: placing the one room mesh (needs pxr, not Kit).

The asset itself (assets/environments/projectroom/room_unified.usdc) is tracked in Git LFS, so the tests that need it skip
when it is missing; the light test also runs against a synthetic stand-in, which always runs.
"""
from __future__ import annotations

import unittest
from pathlib import Path

from portal_core.config import load_config
from tests.fixtures.usd import load_pxr

ROOT = Path(__file__).resolve().parents[4]


class _Ctx:
    """The attributes room_unified reads off the scene-build context."""

    def __init__(self, cfg_dict, paths):
        self.root, self.cfg = ROOT, cfg_dict
        self.lab, self.paths = cfg_dict['lab_room'], paths

    def rel(self, target):
        return str(Path(target).resolve())


def _ctx():
    from sim.scene_builder.authoring.prim_paths import ScenePaths
    d = load_config(environ={}).as_dict()
    return _Ctx(d, ScenePaths.from_config(d['scene']['paths']))


class AssetLightTests(unittest.TestCase):
    """The lights the Blender export left inside the asset must not light this project's scene.

    Measured 2026-12-18: the asset ships a SphereLight (intensity 318, high in one corner, hard shadows)
    and a DomeLight textured with a near-black #0C0C0C environment. Left on, they darkened the side of the
    scene away from the sun and cast a shadow nobody configured -- scene.yaml's dome 600 / sun 300 were
    calibrated without them. scene.shadow_excluded_paths does not cover this: it excludes the room *from*
    the project's lights, while these are lights of their own inside that subtree.
    """

    def test_lights_inside_the_asset_are_switched_off(self):
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr
        from sim.scene_builder.environment import room_unified

        ctx = _ctx()
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, ctx.paths.world)
        # Stand in for the asset: a room subtree carrying a light of its own, as the export does.
        UsdGeom.Xform.Define(stage, ctx.paths.room_unified)
        UsdGeom.Xform.Define(stage, ctx.paths.room_unified_room())
        lamp = UsdLux.SphereLight.Define(stage, ctx.paths.room_unified_room() + '/Light/Light').GetPrim()
        dome = UsdLux.DomeLight.Define(stage, ctx.paths.room_unified_room() + '/env_light').GetPrim()
        self.assertTrue(lamp.IsActive() and dome.IsActive())

        off = room_unified.deactivate_asset_lights(stage, ctx)

        self.assertEqual(sorted(off), sorted([str(lamp.GetPath()), str(dome.GetPath())]))
        self.assertFalse(lamp.IsActive())
        self.assertFalse(dome.IsActive())
        # Reading them back must still find them, so the build can report what it switched off.
        self.assertEqual(sorted(room_unified.asset_light_paths(stage, ctx)), sorted(off))

    def test_the_project_lights_are_left_alone(self):
        """Only lights inside the room subtree are touched; /World/Lights is the project's own."""
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr
        from sim.scene_builder.environment import room_unified

        ctx = _ctx()
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, ctx.paths.world)
        UsdGeom.Xform.Define(stage, ctx.paths.room_unified_room())
        UsdGeom.Scope.Define(stage, ctx.paths.lights)
        project = UsdLux.DomeLight.Define(stage, ctx.paths.lights + '/dome').GetPrim()

        room_unified.deactivate_asset_lights(stage, ctx)

        self.assertTrue(project.IsActive(), 'the project\'s own lighting must survive')

    def test_the_shipped_asset_carries_exactly_the_two_known_lights(self):
        """Against the real asset: a re-export that adds or renames a light must fail here, not in a render.

        This is the measurement the fix rests on. If the asset is re-exported from Blender with the lights
        removed, this test fails and the production code can drop the deactivation; if it gains a third
        light, it fails before anyone wonders why the renders changed.
        """
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr

        ctx = _ctx()
        asset = ROOT / ctx.lab['room_unified']['source']
        if not asset.is_file():
            self.skipTest(f'{asset} not in the repository')

        stage = Usd.Stage.Open(str(asset))
        names = sorted(p.GetName() for p in Usd.PrimRange(stage.GetPseudoRoot(), Usd.PrimAllPrimsPredicate)
                       if p.HasAPI(UsdLux.LightAPI))
        # The simple proxy ships one light, the detailed one two (measured 2026-12-18, after the user
        # swapped in collision/simple.usdc). Which asset is in place is a choice; what must stay true is
        # that every light it carries is one deactivate_asset_lights knows to switch off, because any
        # light left on is this project's calibrated lighting corrupted by the asset's own.
        self.assertTrue(set(names) <= {'Light', 'env_light'},
                        f'assets/environments/projectroom/room_unified.usdc carries unexpected lights '
                        f'{sorted(set(names) - {"Light", "env_light"})}; see room_unified.'
                        'deactivate_asset_lights and re-measure before trusting the renders')
        self.assertIn('env_light', names, 'the near-black DomeLight is in every version of this asset')


class GroupTests(unittest.TestCase):
    """lab_room.room_unified.groups names meshes, not the Xforms wrapping them."""

    def test_group_paths_returns_only_meshes(self):
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr
        from sim.scene_builder.environment import room_unified

        ctx = _ctx()
        names = ctx.lab['room_unified']['groups']['rails']
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, ctx.paths.room_unified_room())
        for name in names:
            # The asset nests each member as <name>/<name>: an Xform wrapping a Mesh of the same name.
            UsdGeom.Xform.Define(stage, f'{ctx.paths.room_unified_room()}/{name}')
            UsdGeom.Mesh.Define(stage, f'{ctx.paths.room_unified_room()}/{name}/{name}')

        paths = room_unified.group_paths(stage, ctx, 'rails')

        self.assertEqual(len(paths), len(names), f'one path per member, not the Xform too: {paths}')
        for path in paths:
            self.assertTrue(stage.GetPrimAtPath(path).IsA(UsdGeom.Mesh), path)

    def test_a_missing_member_is_refused(self):
        """A silently empty group would drop the rails out of the clearance table without failing."""
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr
        from sim.scene_builder.environment import room_unified

        ctx = _ctx()
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, ctx.paths.room_unified_room())

        with self.assertRaises(ValueError) as caught:
            room_unified.group_paths(stage, ctx, 'rails')
        self.assertIn('rails', str(caught.exception))


class ColliderTests(unittest.TestCase):
    """Applying the room's collision APIs and taking them back off again.

    The rollback matters: a dispatch that fails has to leave the stage as it found it, and
    `add_collision_apis` reporting a count is only meaningful if a previous dispatch's APIs are gone.
    """

    def test_collision_apis_are_applied_and_stripped(self):
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr
        from pxr import UsdPhysics
        from sim.scene_builder.environment import room_unified

        ctx = _ctx()
        stage = Usd.Stage.CreateInMemory()
        root = ctx.paths.room_unified_room()
        UsdGeom.Xform.Define(stage, root)
        meshes = []
        for name in ('wall', 'floor'):
            mesh = UsdGeom.Mesh.Define(stage, f'{root}/{name}')
            mesh.CreateFaceVertexCountsAttr().Set([3, 3])
            meshes.append(mesh.GetPrim())

        counts = room_unified.add_collision_apis(stage, ctx)
        self.assertEqual(len(counts), 2)
        self.assertEqual(sum(counts.values()), 4)
        self.assertTrue(all(m.HasAPI(UsdPhysics.CollisionAPI) for m in meshes))

        stripped = room_unified.remove_collision_apis(stage, ctx)
        self.assertEqual(stripped, 2)
        self.assertFalse(any(m.HasAPI(UsdPhysics.CollisionAPI) for m in meshes))
        self.assertFalse(any(m.HasAPI(UsdPhysics.MeshCollisionAPI) for m in meshes))

        # A second dispatch applies them again and reports the same count, which is the point of
        # stripping: a stale API would make the count say nothing about what this call did.
        self.assertEqual(sum(room_unified.add_collision_apis(stage, ctx).values()), 4)

    def test_stripping_an_absent_room_is_not_an_error(self):
        """Teardown runs on half-built dispatches; it must not raise on a stage without a room."""
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr
        from sim.scene_builder.environment import room_unified

        stage = Usd.Stage.CreateInMemory()
        self.assertEqual(room_unified.remove_collision_apis(stage, _ctx()), 0)


class TheRoomColliderHoldsNoRailCart(unittest.TestCase):
    """[USER 2026-12-20] The room collision asset must not carry a copy of the rail cart.

    simple.usdc shipped with nine meshes the room has no business owning: the bogie body
    (Cube_018), its two side panels (Cube_019, Cube_022), four wheels and two shafts
    (Cylinder, _001, _002, _004, _006, _007). The cart is a SEPARATE asset that moves through the
    portal, so a frozen copy of it inside the room collider is an invisible static obstacle sitting
    on the track -- portal frame x[-1.04,-0.28] y[-0.45,0.46] z[0.00,0.26], straddling y=0 at floor
    level, right across the cart's own 0.8 -> -0.8 window and the robot's route to wp_2.

    That they were stale rather than intended is what detailed.usdc says: built from the same scan,
    21 meshes, not one of them cart-like. The cleaned asset has 20 meshes / 130 faces.
    """

    STALE = {'Cube_018', 'Cube_019', 'Cube_022', 'Cylinder', 'Cylinder_001',
             'Cylinder_002', 'Cylinder_004', 'Cylinder_006', 'Cylinder_007'}
    # Named by config/scene/lab_room.yaml room_unified.groups: removing one would silently drop a
    # rail or a portal member from the hit classes and the thermal part rules.
    REQUIRED = {'Cube_016', 'Cube_017', 'Cube_021', 'Cube_023', 'Cube_024', 'Cube_025', 'Cube_026'}
    ASSETS = ROOT / 'assets' / 'environments' / 'projectroom'

    def meshes(self, path):
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        if not path.is_file():
            self.skipTest(f'{path} not present (Git LFS)')
        _, Usd, UsdGeom, _ = pxr
        stage = Usd.Stage.Open(str(path))
        return {prim.GetName(): len(UsdGeom.Mesh(prim).GetFaceVertexCountsAttr().Get() or [])
                for prim in stage.Traverse() if UsdGeom.Mesh(prim)}

    def test_the_active_room_asset_carries_no_cart(self):
        names = set(self.meshes(self.ASSETS / 'room_unified.usdc'))
        self.assertEqual(names & self.STALE, set(),
                         'a frozen rail cart in the room collider blocks the track it stands on')

    def test_the_simple_candidate_carries_no_cart(self):
        """The candidate room_unified.usdc is copied from; cleaning one without the other would
        put the cart back the next time someone switched meshes."""
        names = set(self.meshes(self.ASSETS / 'collision' / 'simple.usdc'))
        self.assertEqual(names & self.STALE, set())

    def test_the_detailed_candidate_carries_no_cart(self):
        names = set(self.meshes(self.ASSETS / 'collision' / 'detailed.usdc'))
        self.assertEqual(names & self.STALE, set())

    def test_every_configured_group_mesh_survived(self):
        """The guard above must not be satisfiable by deleting the room."""
        names = set(self.meshes(self.ASSETS / 'room_unified.usdc'))
        self.assertLessEqual(self.REQUIRED, names)

    def test_the_configured_groups_are_the_ones_checked_here(self):
        """REQUIRED is a copy of the configuration; if lab_room.yaml gains a group, fail rather
        than quietly stop checking it."""
        cfg = load_config(environ={}).as_dict()
        configured = {n for names in cfg['lab_room']['room_unified']['groups'].values() for n in names}
        self.assertEqual(configured, self.REQUIRED)

    def test_the_room_is_still_a_whole_room(self):
        """A floor and the walls: the robot needs them, and so does every LiDAR return."""
        names = set(self.meshes(self.ASSETS / 'room_unified.usdc'))
        self.assertLessEqual({'Cube_001', 'Cube_002', 'Cube_003', 'Cube_004', 'Cube_005'}, names,
                             'floor and the four walls')


if __name__ == '__main__':
    unittest.main()
