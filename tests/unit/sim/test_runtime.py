"""sim/runtime.py: the Kit launch arguments, which no Isaac-free test can otherwise observe."""
from __future__ import annotations

import unittest

from sim import runtime


class MultitickArgs(unittest.TestCase):
    """The two renderer gates for per-sensor tick rates.

    `isaacsim.exp.base.python.kit` -- the app SimulationApp runs on -- sets neither, and does not
    inherit from `isaacsim.exp.base.kit`, which does. Without them the renderer ignores
    `omni:sensor:tickRate` entirely: measured 2026-12-19, the two thermal cameras configured for
    30 Hz (`sensors.thermal.render_mode: rtx_multitick`) delivered a frame on every one of 120
    updates, and 60 of 120 once the gates were set. These assertions exist so that regression
    cannot return silently -- it costs no sample, only ~6 ms/step, so nothing else would notice.
    """

    def test_both_gates_are_requested(self):
        self.assertIn('--/rtx/hydra/supportMultiTickRate=true', runtime.MULTITICK_ARGS)
        self.assertIn('--/rtx/rendering/perSensorTickTlas=true', runtime.MULTITICK_ARGS)

    def test_args_are_kit_setting_syntax(self):
        """`extra_args` goes on the Kit command line verbatim; a malformed entry is silently ignored."""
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
        """Kit's default 1280x720 Viewport otherwise renders the stage once per app update, on top of
        the configured sensors: measured 2026-12-19, renders per update 2.000 -> 0.975 (exactly the
        configured 3 x 20/60) for -8.3 ms/step. Nothing in this project reads that viewport.

        Kept by [USER 2026-12-20] even though a full capture pass gains no RTF from it and loses p95
        (that pass is bound by LiDAR return processing, not rendering) -- so this assertion is what
        stops the switch being dropped again on the strength of the pass numbers alone."""
        self.assertIs(self.launch_config(headless=True)['disable_viewport_updates'], True)

    def test_the_gates_are_passed_as_extra_args(self):
        """Raw setting paths are rejected in launch_config itself -- it takes only the known keys of
        DEFAULT_LAUNCHER_CONFIG -- so the gates have to travel on the command line."""
        cfg = self.launch_config(headless=True)
        self.assertEqual(cfg['extra_args'], list(runtime.MULTITICK_ARGS))

    def test_headless_is_passed_through(self):
        """SimulationApp applies disable_viewport_updates only when headless (simulation_app.py:350),
        so the GUI keeps its viewport; start_app must still report the mode honestly."""
        self.assertIs(self.launch_config(headless=False)['headless'], False)
        self.assertIs(self.launch_config(headless=True)['headless'], True)


if __name__ == '__main__':
    unittest.main()
