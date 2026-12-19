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


if __name__ == '__main__':
    unittest.main()
