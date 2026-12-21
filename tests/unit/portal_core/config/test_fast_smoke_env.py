"""config/env/fast_smoke.yaml: short enough to be useful, and provably geometry-free.

The overlay exists so a probe finishes in 1-2 minutes instead of ~20. That is only worth having if its
numbers transfer to a real run, which requires that it change DURATIONS and TRAVEL and nothing else. The
red line (the plan's, and docs/ENGINEERING_STANDARDS.md) is that it must never touch measured geometry or
sensor calibration.

Rather than list the fields it is allowed to change, these cases compare the whole resolved configuration
against the default and require every difference to be in the allowed set. A new measurement added
anywhere in the project is therefore covered without touching this file.
"""
from __future__ import annotations

import unittest


from portal_core.config import ConfigError, load_config
from tests.fixtures.repository import ROOT

OVERLAY = ROOT / 'config' / 'env' / 'fast_smoke.yaml'
ENV = {'PORTAL_SIM_ENV': 'fast_smoke'}

# Dotted paths fast_smoke may differ on: how long, how far, how fast, and which waypoints.
ALLOWED = {
    'capture.pass.x_start', 'capture.pass.x_end', 'capture.pass.speed_mps',
    'capture.pass.warmup_s', 'capture.pass.tail_s',
    'robot.mission.arrive_timeout_s', 'robot.mission.mission_timeout_s',
    'robot.mission.mission_wall_timeout_s', 'robot.mission.settle_s', 'robot.mission.return_to_dock',
}
# The waypoint list may be SHORTENED. Each waypoint that remains is compared field by field against the
# shipped one of the same id, which is what stops a 'short' overlay from quietly moving a measured pose.
WAYPOINTS = 'robot.waypoints'


def flatten(value, path: str = '') -> dict:
    """Resolved config -> {dotted path: scalar}. Lists are indexed, so a reorder shows up as a change."""
    if isinstance(value, dict):
        out = {}
        for key, child in value.items():
            out.update(flatten(child, f'{path}.{key}'.lstrip('.')))
        return out
    if isinstance(value, (list, tuple)):
        out = {}
        for i, child in enumerate(value):
            out.update(flatten(child, f'{path}.{i}'))
        return out
    return {path: value}


class FastSmokeOverlay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.default = load_config(environ={}).as_dict()
        cls.fast = load_config(environ=ENV).as_dict()

    def test_it_passes_every_cross_file_rule(self):
        """load_config validates the merged result, so loading it at all is the check."""
        cfg = load_config(environ=ENV)
        self.assertEqual(cfg.capture.pass_.x_start, 0.25)
        self.assertEqual(cfg.capture.pass_.x_end, -0.25)

    def test_only_duration_travel_and_waypoint_selection_differ(self):
        """The red line, checked against the whole configuration rather than a hand-written list."""
        base, fast = flatten(self.default), flatten(self.fast)
        changed = {k for k in set(base) | set(fast)
                   if base.get(k, '<absent>') != fast.get(k, '<absent>')}
        offenders = sorted(k for k in changed
                           if k not in ALLOWED and not k.startswith(f'{WAYPOINTS}.'))
        self.assertEqual(offenders, [], 'fast_smoke may only change durations, travel and waypoints')

    def test_every_sensor_and_scene_section_is_untouched(self):
        """Stated directly as well: these sections hold the measurements and the calibration."""
        for section in ('sensors', 'scene', 'portal', 'lab_room', 'cart_model', 'hit_classes',
                        'temperatures', 'fusion', 'evaluation', 'viewer', 'presentation',
                        'cart_validation', 'runtime'):
            with self.subTest(section=section):
                self.assertEqual(self.fast[section], self.default[section])

    def test_the_payload_resolutions_are_the_shipped_ones(self):
        """Named explicitly: these are what the ptz-video probe verifies, so they must not be overlaid."""
        ptz = self.fast['sensors']['ptz']
        self.assertEqual(list(ptz['rgb']['resolution']), [1920, 1080])
        self.assertEqual(list(ptz['thermal']['resolution']), [640, 512])

    def test_a_remaining_waypoint_keeps_its_measured_pose(self):
        """A waypoint may be dropped, never moved: its position and PTZ aim came from measurements."""
        shipped = {w['id']: w for w in self.default['robot']['waypoints']}
        fast = self.fast['robot']['waypoints']
        self.assertTrue(fast, 'a mission needs at least one waypoint')
        self.assertLessEqual(len(fast), len(shipped), 'the overlay shortens the route, it does not add to it')
        for waypoint in fast:
            with self.subTest(waypoint=waypoint['id']):
                self.assertIn(waypoint['id'], shipped, 'not a shipped waypoint')
                self.assertEqual(waypoint, shipped[waypoint['id']],
                                 'a selected waypoint must be the shipped one, unmodified')

    def test_it_really_is_shorter(self):
        """The whole point: if it does not shorten the run there is no reason to accept the divergence."""
        base, fast = self.default['capture']['pass'], self.fast['capture']['pass']
        base_s = abs(base['x_end'] - base['x_start']) / base['speed_mps']
        fast_s = abs(fast['x_end'] - fast['x_start']) / fast['speed_mps']
        self.assertLess(fast_s, base_s / 3, f'{fast_s:.2f} s of travel against {base_s:.2f} s')
        self.assertLessEqual(len(self.fast['robot']['waypoints']), 1)

    def test_the_overlay_names_no_section_outside_capture_and_robot(self):
        """Checked on the text, not by parsing it: tests/architecture/test_config_access.py forbids
        reading YAML anywhere but the loader, and that guard is right -- a second parser is how two
        readings of one file drift apart. A top-level key is a line starting in column 0, which is
        enough to see which sections the overlay touches at all."""
        top = {line.split(':')[0] for line in OVERLAY.read_text(encoding='utf-8-sig').splitlines()
               if line[:1].isalpha() and ':' in line}
        self.assertEqual(top, {'capture', 'robot'})

    def test_the_overlay_keeps_render_latency_measure_mode_runnable(self):
        """`tools/sim_probe.py --mode short-pass --render-latency measure` runs under this overlay, and the
        measure-mode probe needs 35 updates inside the warm-up; the overlay keeps 60.

        Asserted because it is the one duration that is NOT free to shrink: a future edit that trimmed it
        for speed would leave the configured render latency with no way to be checked.
        """
        measure = {'mode': 'measure'}
        load_config(environ=ENV, overrides={'capture': {'render_latency': measure}})
        with self.assertRaises(ConfigError):
            load_config(environ=ENV, overrides={'capture': {'pass': {'warmup_s': 0.3}, 'render_latency': measure}})


if __name__ == '__main__':
    unittest.main()
