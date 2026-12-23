"""sim/runtime.py: the Kit launch arguments, which no Isaac-free test can otherwise observe."""
from __future__ import annotations

import unittest

from sim import runtime


class MultitickArgs(unittest.TestCase):
    """The two renderer settings for per-sensor tick rates.

    `isaacsim.exp.base.python.kit`, the app SimulationApp runs on, sets neither. Without them the renderer ignores
    `omni:sensor:tickRate`: the two thermal cameras configured for 30 Hz delivered a frame on every one of 120 updates, and 60
    of 120 with the settings (measured 2026-12-19). Nothing else would notice, because no sample is lost and the cost is about
    6 ms/step.
    """

    def test_both_gates_are_requested(self):
        self.assertIn('--/rtx/hydra/supportMultiTickRate=true', runtime.MULTITICK_ARGS)
        self.assertIn('--/rtx/rendering/perSensorTickTlas=true', runtime.MULTITICK_ARGS)

    def test_args_are_kit_setting_syntax(self):
        """`extra_args` goes on the Kit command line verbatim, and Kit ignores a malformed entry without a message."""
        for arg in runtime.MULTITICK_ARGS:
            self.assertRegex(arg, r'^--/[\w/]+=(true|false)$', f'not a Kit setting argument: {arg!r}')


class LaunchConfig(unittest.TestCase):
    """What start_app actually hands SimulationApp. `isaacsim` is imported inside the function, so a
    stub module is enough to observe it without Kit."""

    def launch_config(self, *, headless: bool) -> dict:
        import sys
        import types
        seen = {}

        module = types.ModuleType('isaacsim')
        module.SimulationApp = lambda cfg: seen.setdefault('cfg', cfg)
        saved = sys.modules.get('isaacsim')
        sys.modules['isaacsim'] = module
        try:
            runtime.start_app(headless=headless)
        finally:
            if saved is None:
                del sys.modules['isaacsim']
            else:
                sys.modules['isaacsim'] = saved
        return seen['cfg']

    def test_default_viewport_updates_are_disabled(self):
        """Kit's default 1280x720 Viewport otherwise renders the stage once per app update, on top of the configured sensors:
        renders per update 2.000 -> 0.975 for -8.3 ms/step (measured 2026-12-19). Nothing in this project reads that viewport.

        [USER 2026-12-20] Kept although a full capture pass gains no RTF from it, because that pass is bound by LiDAR return
        processing."""
        self.assertIs(self.launch_config(headless=True)['disable_viewport_updates'], True)

    def test_the_gates_are_passed_as_extra_args(self):
        """launch_config takes only the known keys of DEFAULT_LAUNCHER_CONFIG and rejects raw setting paths, so the
        settings have to travel on the command line."""
        cfg = self.launch_config(headless=True)
        self.assertEqual(cfg['extra_args'], list(runtime.MULTITICK_ARGS))

    def test_headless_is_passed_through(self):
        """SimulationApp applies disable_viewport_updates only when headless (simulation_app.py:350),
        so the GUI keeps its viewport; start_app must still report the mode."""
        self.assertIs(self.launch_config(headless=False)['headless'], False)
        self.assertIs(self.launch_config(headless=True)['headless'], True)


class UpdateRate(unittest.TestCase):
    """capture.timeline.updates_hz has to reach Kit, which steps 1/60 s unless told otherwise."""

    def set_rate(self, updates_hz, *, manual=True, takes_effect=True):
        import types
        from unittest import mock
        steps = [1.0 / 60.0]
        loop = types.SimpleNamespace(set_manual_step_size=lambda dt: steps.append(dt) if takes_effect else None,
                                     get_manual_step_size=lambda: steps[-1], get_manual_mode=lambda: manual)
        module = types.ModuleType('omni.kit.loop')
        module._loop = types.SimpleNamespace(acquire_loop_interface=lambda: loop)
        with mock.patch.dict('sys.modules', {'omni': types.ModuleType('omni'), 'omni.kit': types.ModuleType('omni.kit'),
                                             'omni.kit.loop': module}):
            runtime.set_update_rate(updates_hz)
        return steps[-1]

    def test_the_configured_rate_becomes_the_step_of_one_update(self):
        self.assertAlmostEqual(self.set_rate(30.0), 1.0 / 30.0, places=12)

    def test_a_rate_kit_did_not_take_is_an_error(self):
        """Otherwise the pass would be planned at one rate and stepped at another."""
        for case in (dict(takes_effect=False), dict(manual=False)):
            with self.subTest(case), self.assertRaisesRegex(RuntimeError, 'did not take the update step'):
                self.set_rate(30.0, **case)


class SimulationClock(unittest.TestCase):
    """sim_now() is PhysX's clock, the one RTX stamps samples on, never the timeline's.

    Physics time leads timeline time by 2 physics steps after play() (measured 2026-12-21 at every physics rate), so an event
    timed on the timeline is early against every stamp it is compared with.
    """

    def test_reads_the_physics_simulation_time(self):
        import sys
        import types

        manager = type('SimulationManager', (), dict(get_simulation_time=staticmethod(lambda: 1.2541666)))
        names = ('isaacsim', 'isaacsim.core', 'isaacsim.core.simulation_manager')
        saved = {n: sys.modules.get(n) for n in names}
        for n in names:
            sys.modules[n] = types.ModuleType(n)
        sys.modules['isaacsim.core.simulation_manager'].SimulationManager = manager
        try:
            now = runtime.sim_now()
        finally:
            for n, m in saved.items():
                if m is None:
                    del sys.modules[n]
                else:
                    sys.modules[n] = m
        self.assertIsInstance(now, float)
        self.assertEqual(now, 1.2541666)


if __name__ == '__main__':
    unittest.main()
