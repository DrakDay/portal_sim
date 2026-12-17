"""sim/scene_builder/visibility.py: shadow links on a layered stage (needs pxr, not Kit)."""
from __future__ import annotations

import unittest

from portal_core.config import load_config
from tests.fixtures.usd import load_pxr


class ShadowLinkTests(unittest.TestCase):
    """Layered-USD regression: session-layer overrides of scene.shadow_excluded_paths must replace baked exclusions."""

    def test_session_layer_override_replaces_and_clears_baked_exclusions(self):
        pxr = load_pxr()
        if pxr is None:
            self.skipTest('pxr (omni.usd.libs) not available')
        Sdf, Usd, UsdGeom, UsdLux = pxr
        from sim.scene_builder.visibility import exclude_from_light_shadows

        defaults = list(load_config(environ={}).scene.shadow_excluded_paths)
        self.assertGreaterEqual(len(defaults), 2)

        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, '/World')
        UsdGeom.Scope.Define(stage, '/World/Lights')
        dome = UsdLux.DomeLight.Define(stage, '/World/Lights/dome').GetPrim()
        sun = UsdLux.DistantLight.Define(stage, '/World/Lights/sun').GetPrim()
        for p in defaults:
            UsdGeom.Xform.Define(stage, p)

        def targets_and_included(prim):
            coll = UsdLux.LightAPI(prim).GetShadowLinkCollectionAPI()
            q = coll.ComputeMembershipQuery()
            return [str(t) for t in coll.GetExcludesRel().GetTargets()], {p: q.IsPathIncluded(Sdf.Path(p)) for p in defaults}

        # Root layer: bake default exclusions.
        self.assertEqual(exclude_from_light_shadows(stage, '/World/Lights', defaults), 2)
        for light in (dome, sun):
            tgts, inc = targets_and_included(light)
            self.assertEqual(tgts, defaults)
            self.assertTrue(all(not v for v in inc.values()), inc)

        # Session layer: narrow to a single excluded path (must remove the other baked targets).
        narrow = [defaults[0]]
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            self.assertEqual(exclude_from_light_shadows(stage, '/World/Lights', narrow), 2)
        for light in (dome, sun):
            tgts, inc = targets_and_included(light)
            self.assertEqual(tgts, narrow)
            self.assertFalse(inc[defaults[0]])
            self.assertTrue(all(inc[p] for p in defaults[1:]), inc)

        # Session layer: empty list must clear all baked exclusions.
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            self.assertEqual(exclude_from_light_shadows(stage, '/World/Lights', []), 2)
        for light in (dome, sun):
            tgts, inc = targets_and_included(light)
            self.assertEqual(tgts, [])
            self.assertTrue(all(inc.values()), inc)
