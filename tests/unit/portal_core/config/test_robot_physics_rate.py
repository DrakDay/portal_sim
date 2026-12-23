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

from portal_core.config import ConfigError, load_config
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
    def test_the_rate_is_the_known_4_percent_below_the_trained_one(self):
        """[USER 2026-12-17] 480 Hz: 500 is not a multiple of the 60 Hz update rate."""
        rate = load_config(environ={}).robot.physics.rate_hz
        self.assertEqual(rate, 480.0)
        self.assertAlmostEqual((rate - POLICY_TRAINED_HZ) / POLICY_TRAINED_HZ, -0.04, places=6)

    def test_the_rate_does_not_change_with_the_update_rate(self):
        """The gait depends on the physics rate, so a faster simulation must not change it."""
        cfg = load_config(environ={}, overrides={'capture': {'timeline': {'updates_hz': 30}}})
        self.assertEqual(cfg.robot.physics.rate_hz, 480.0)

    def test_a_rate_far_from_the_trained_one_is_refused(self):
        with self.assertRaisesRegex(ConfigError, 'robot.physics.rate_hz: 360 Hz deviates more than 10 %'):
            load_config(environ={}, overrides={'robot': {'physics': {'rate_hz': 360}}})

    def test_the_rate_must_be_a_whole_multiple_of_the_update_rate(self):
        """Otherwise physics would land between two updates."""
        with self.assertRaisesRegex(ConfigError, 'robot.physics.rate_hz: must be a whole multiple'):
            load_config(environ={}, overrides={'robot': {'physics': {'rate_hz': 500}}})


if __name__ == '__main__':
    unittest.main()
