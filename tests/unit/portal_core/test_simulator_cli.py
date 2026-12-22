"""portal_core/simulator_cli.py: the command-line contract of sim/capture.py and sim/live.py."""
from __future__ import annotations

import unittest

from portal_core.config import load_config
from portal_core.simulator_cli import config_overrides, launch_schema, validate_launch_options
from sim.capture import parse_args
from tests.fixtures.repository import CFG


def cfg_loader(**kw):
    return load_config(environ={}, **kw)


class LaunchOptions(unittest.TestCase):
    def test_schema_comes_from_config(self):
        s = launch_schema(CFG)
        d = CFG.as_dict()
        self.assertEqual(s['speed_mps']['default'], d['capture']['pass']['speed_mps'])
        self.assertEqual(set(s['defects']['types']), set(d['temperatures']['faults']))
        self.assertEqual(s['defects']['axles'], list(d['temperatures']['batch']['axles']))

    def test_valid_options_become_whitelisted_flags(self):
        flags, norm = validate_launch_options(dict(empty=False, speed_mps=0.3, rgb=False,
                                            defects=[dict(type='hot_bearing', axle=1, side='left', delta_c=40)]), cfg_loader)
        self.assertEqual(flags, ['--speed', '0.3', '--rgb', 'off', '--defect', 'hot_bearing:1:left:40'])
        self.assertEqual(norm['defects'][0]['delta_c'], 40.0)
        self.assertEqual(validate_launch_options({}, cfg_loader)[0], [])

    def test_the_same_flags_parse_in_the_simulator(self):
        flags, _ = validate_launch_options(dict(empty=True, speed_mps=0.2,
                                         defects=[dict(type='hot_wheel', axle=2, side='right', delta_c=20.0)]), cfg_loader)
        ov = config_overrides(parse_args(flags))
        self.assertEqual(ov['capture']['pass'], dict(cart_present=False, speed_mps=0.2,
                                                     defects=[dict(type='hot_wheel', axle=2, side='right', delta_c=20.0)]))

    def test_a_sound_fault_reaches_the_simulator_as_it_was_chosen(self):
        fault = dict(type='noisy_bearing', axle=2, side='right', level_db=80.0)
        flags, norm = validate_launch_options(dict(sound_defects=[fault]), cfg_loader)
        self.assertEqual((flags, norm['sound_defects']), (['--sound-defect', 'noisy_bearing:2:right:80'], [fault]))
        self.assertEqual(config_overrides(parse_args(flags))['capture']['pass'], dict(sound_defects=[fault]))
        self.assertEqual(set(launch_schema(CFG)['sound_defects']['types']), set(CFG.as_dict()['sounds']['faults']))

    def test_invalid_options_are_rejected_before_launch(self):
        bad = [dict(x=1), dict(speed_mps=-1), dict(speed_mps='0.3'), dict(rgb='yes'), dict(empty=1),
               dict(defects=[dict(type='hot_bearing', axle=1, side='up', delta_c=40)]),
               dict(defects=[dict(type='rm -rf', axle=1, side='left', delta_c=40)]),
               dict(defects=[dict(type='hot_bearing', axle=1, side='left', delta_c=999)]),     # outside faults range
               dict(sound_defects=[dict(type='noisy_bearing', axle=1, side='left', level_db=300)]),
               dict(sound_defects=[dict(type='noisy_bearing', axle=3, side='left', level_db=80)]),
               dict(defects=[dict(type='squeak', axle=1, side='left', delta_c=30)])]
        for opt in bad:
            with self.assertRaises(ValueError, msg=opt):
                validate_launch_options(opt, cfg_loader)

    def test_profile_option(self):
        from portal_core.simulator_cli import config_overrides, launch_schema, validate_launch_options
        from sim.capture import parse_args

        def loader(**kw):
            return load_config(environ={}, **kw)
        # The viewer's 性能记录 switch starts on ([CHOICE 2026-12-19 user]): the schema default is
        # runtime.profiling.enabled, which now defaults to true.
        self.assertTrue(launch_schema(CFG)['profile']['default'])
        off = load_config(environ={}, overrides={'runtime': {'profiling': {'enabled': False}}})
        self.assertFalse(launch_schema(off)['profile']['default'])
        flags, norm = validate_launch_options(dict(profile=True), loader)
        self.assertEqual((flags, norm['profile']), (['--profile'], True))
        self.assertEqual(validate_launch_options(dict(profile=False), loader)[0], [])
        with self.assertRaises(ValueError):
            validate_launch_options(dict(profile='yes'), loader)
        self.assertEqual(config_overrides(parse_args(flags))['runtime'], {'profiling': {'enabled': True}})


class CaptureOverrides(unittest.TestCase):
    def test_cli_switches_and_live_namespace(self):
        import argparse
        from portal_core.simulator_cli import config_overrides
        from sim.capture import parse_args
        o = config_overrides(parse_args(['--motion', 'steps', '--rgb', 'off']))
        self.assertEqual(o['capture'], {'rgb_enabled': False, 'pass': {'motion': {'profile': 'steps'}}})
        self.assertEqual(load_config(environ={}, overrides=o).capture.pass_.motion.profile, 'steps')
        d = config_overrides(parse_args(['--defect', 'hot_bearing:1:left:40']))
        self.assertEqual(d['capture']['pass']['defects'], [dict(type='hot_bearing', axle=1, side='left', delta_c=40.0)])
        live = argparse.Namespace(empty=True, gpu_device=None, output_root=None, lidar_bodies=None)   # sim/live.py
        self.assertEqual(config_overrides(live), {'capture': {'pass': {'cart_present': False}}})

    def test_lidar_bodies_switch(self):
        from portal_core.simulator_cli import config_overrides
        from sim import capture
        self.assertEqual(config_overrides(capture.parse_args(['--empty', '--lidar-bodies', 'all_lidar_bodies'])),
                         {'capture': {'pass': {'cart_present': False}, 'lidar': {'lidar_bodies': 'all_lidar_bodies'}}})
        self.assertEqual(config_overrides(capture.parse_args([])), {})
        cfg = load_config(environ={}, overrides=config_overrides(capture.parse_args(['--lidar-bodies', 'all_lidar_bodies'])))
        self.assertEqual(cfg.capture.lidar.lidar_bodies, 'all_lidar_bodies')

    def test_profile_flag_maps_to_runtime_override(self):
        import argparse

        from portal_core.simulator_cli import config_overrides
        ns = argparse.Namespace(empty=False, gpu_device=None, output_root=None, lidar_bodies=None, profile=True)
        self.assertEqual(config_overrides(ns), {'runtime': {'profiling': {'enabled': True}}})
        ns.profile = False
        self.assertEqual(config_overrides(ns), {})
        cfg = load_config(environ={}, overrides={'runtime': {'profiling': {'enabled': True}}})
        self.assertTrue(cfg.runtime.profiling.enabled)
