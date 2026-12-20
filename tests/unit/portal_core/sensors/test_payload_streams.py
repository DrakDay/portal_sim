"""portal_core/sensors/payload_streams.py: the robot payload's stream names, from configuration.

Commit 4.1 (2026-12-20). The gateway held `('ptz_rgb', 'ptz_thermal')` as a literal, so a disabled
payload still registered two devices that never reported and a third head would have been invisible
however the simulator published it. These tests pin the naming rule the simulator already follows and
the derivation from configuration that replaced the literal.
"""
from __future__ import annotations

import unittest

from portal_core.config import load_config
from portal_core.sensors.payload_streams import (CHANNEL_KINDS, PREFIX, channel_of, default_streams,
                                                 payload_channels, payload_streams, stream_name)


class NamingRule(unittest.TestCase):
    def test_a_channel_becomes_its_stream_and_back(self):
        for channel in ('rgb', 'thermal', 'swir'):
            self.assertEqual(channel_of(stream_name(channel)), channel)

    def test_the_names_are_the_ones_the_simulator_publishes(self):
        """sim/liveview/mission_phase.py publishes f'ptz_{key}'; sim/.../robot/payload.py names the prims."""
        self.assertEqual((stream_name('rgb'), stream_name('thermal')), ('ptz_rgb', 'ptz_thermal'))

    def test_a_stream_that_is_not_a_payload_stream_says_so(self):
        for stream in ('rgb_top', 'thermal_left', 'presentation', 'lidar_left', ''):
            self.assertIsNone(channel_of(stream), stream)

    def test_the_prim_naming_constants_agree_with_this_module(self):
        """sim/scene_builder/robot/payload.py keeps its own RGB / THERMAL (it needs pxr); they must match."""
        import ast
        from pathlib import Path
        src = (Path(__file__).resolve().parents[4] / 'sim' / 'scene_builder' / 'robot' / 'payload.py').read_text()
        consts = {t.id: n.value.value for n in ast.parse(src).body if isinstance(n, ast.Assign)
                  for t in n.targets if isinstance(t, ast.Name) and isinstance(n.value, ast.Constant)}
        self.assertEqual(consts.get('RGB'), stream_name('rgb'))
        self.assertEqual(consts.get('THERMAL'), stream_name('thermal'))


class FromConfiguration(unittest.TestCase):
    def ptz(self, **over):
        base = dict(enabled=True, mount_xyz_m=[0, 0, 0], preview=dict(width=640),
                    rgb=dict(resolution=[1920, 1080]), thermal=dict(resolution=[640, 512]))
        base.update(over)
        return base

    def test_the_shipped_configuration_declares_both_heads(self):
        cfg = load_config(environ={})
        self.assertEqual(payload_streams(cfg.sensors.ptz), ['ptz_rgb', 'ptz_thermal'])
        self.assertEqual(payload_channels(cfg.sensors.ptz), ['rgb', 'thermal'])

    def test_a_disabled_payload_declares_nothing(self):
        """The defect this replaced: a device registered for a head that cannot publish a frame."""
        self.assertEqual(payload_streams(self.ptz(enabled=False)), [])
        self.assertEqual(payload_streams(None), [])

    def test_a_head_without_a_frame_size_is_not_a_head(self):
        self.assertEqual(payload_streams(self.ptz(thermal=None)), ['ptz_rgb'])
        self.assertEqual(payload_streams(self.ptz(rgb=dict(hfov_deg=60.0))), ['ptz_thermal'])

    def test_the_order_is_the_declaration_order(self):
        """The robot page draws its tiles in this order, so it must not depend on dict iteration luck."""
        self.assertEqual(payload_channels(self.ptz()), list(CHANNEL_KINDS))

    def test_a_typed_config_object_and_its_dict_agree(self):
        cfg = load_config(environ={})
        self.assertEqual(payload_streams(cfg.sensors.ptz), payload_streams(cfg.as_dict()['sensors']['ptz']))

    def test_the_no_configuration_default_is_the_shipped_pair(self):
        """For a replayed manifest or a fixture, which have no sensors.ptz to read."""
        self.assertEqual(default_streams(), ['ptz_rgb', 'ptz_thermal'])
        self.assertTrue(all(s.startswith(PREFIX) for s in default_streams()))


if __name__ == '__main__':
    unittest.main()
