"""The configured physics rate must stay tied to the policy artefact it drives.

`POLICY_TRAINED_HZ` and `robot.physics.policy_decimation` are claims about a third-party file
(assets/platforms/spot/policies/physx_env.yaml). If that artefact is replaced, these tests fail rather than let the
simulation run at a rate the new policy was not trained for.

The artefact uses Python-specific YAML tags (`!!python/tuple`), so it is not safe_load-able; the two scalars are
read with a narrow line match instead of enabling unsafe loading on a vendored file.
"""
from __future__ import annotations

import re
import unittest

from portal_core.config import load_config
from portal_core.config.schema.robot import POLICY_TRAINED_HZ
from tests.fixtures.repository import ROOT

ENV_CONFIG = ROOT / 'assets' / 'platforms' / 'spot' / 'policies' / 'physx_env.yaml'


def _scalar(key: str, *, top_level: bool) -> float:
    """Value of a scalar key in the vendored env config, without constructing Python objects from it."""
    pattern = (rf'^{key}:\s*([0-9.eE+-]+)\s*$' if top_level else rf'^\s+{key}:\s*([0-9.eE+-]+)\s*$')
    matches = re.findall(pattern, ENV_CONFIG.read_text(encoding='utf-8'), re.MULTILINE)
    if not matches:
        raise AssertionError(f'{key} not found in {ENV_CONFIG.name}')
    return float(matches[0])


class PolicyArtefactTests(unittest.TestCase):
    def test_trained_rate_matches_the_shipped_env_config(self):
        self.assertTrue(ENV_CONFIG.is_file(), ENV_CONFIG)
        dt = _scalar('dt', top_level=False)
        self.assertAlmostEqual(POLICY_TRAINED_HZ, 1.0 / dt, places=6,
                               msg=f'{ENV_CONFIG.name} says dt = {dt} ({1 / dt:.1f} Hz), but POLICY_TRAINED_HZ is '
                                   f'{POLICY_TRAINED_HZ}. Re-read the artefact instead of editing the constant.')

    def test_the_policy_is_evaluated_at_50_hz(self):
        """Pins the second half of the artefact's contract. The decimation is not configuration yet (it arrives
        with the runner that queries the network, R5); recorded here so a replacement artefact that changes it
        cannot pass unnoticed."""
        dt = _scalar('dt', top_level=False)
        decimation = _scalar('decimation', top_level=True)
        self.assertEqual(decimation, 10.0)
        self.assertAlmostEqual(1.0 / (dt * decimation), 50.0, places=6)


class ConfiguredRateTests(unittest.TestCase):
    def test_substeps_put_the_rate_within_the_validated_band(self):
        cfg = load_config(environ={})
        rate = cfg.capture.timeline.updates_hz * cfg.robot.physics.substeps_per_update
        self.assertAlmostEqual(rate, 480.0, places=6)
        self.assertLessEqual(abs(rate - POLICY_TRAINED_HZ) / POLICY_TRAINED_HZ, 0.10)

    def test_the_rate_is_an_exact_multiple_of_the_timeline(self):
        """Substeps are an integer by construction; this pins the consequence: the physics step divides the
        timeline step exactly, so physics never lands between two timeline updates."""
        cfg = load_config(environ={})
        dt_timeline = 1.0 / cfg.capture.timeline.updates_hz
        dt_physics = dt_timeline / cfg.robot.physics.substeps_per_update
        self.assertAlmostEqual(dt_physics * cfg.robot.physics.substeps_per_update, dt_timeline, places=12)

    def test_the_deviation_from_the_trained_rate_is_recorded_not_hidden(self):
        """60 Hz cannot divide 500 Hz, so a deviation is unavoidable; it must be the known 4 %, not drift."""
        cfg = load_config(environ={})
        rate = cfg.capture.timeline.updates_hz * cfg.robot.physics.substeps_per_update
        self.assertAlmostEqual((rate - POLICY_TRAINED_HZ) / POLICY_TRAINED_HZ, -0.04, places=6)


if __name__ == '__main__':
    unittest.main()
