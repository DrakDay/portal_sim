"""Free presentation view (2026-12-15): command 'camera' contract, gateway relay, replay rejection, calibration."""
import math
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from portal_core import Run, RunWriter  # noqa: E402
from portal_core.calibration.presentation import FREE_VIEW, free_presentation_camera_calibration  # noqa: E402
from portal_core.calibration.pinhole import project_point  # noqa: E402
from portal_core.config import load_config  # noqa: E402
from portal_core.live.control import (BROWSER_COMMANDS, COMMANDS, COMPLETED, IDLE, PAUSED, RUNNING,  # noqa: E402
                                      STOPPED, CommandRejected, free_camera_limits, next_state, parse_command)

CFG = load_config(environ={})
LIM = free_camera_limits(CFG.presentation.free_camera)
P = dict(presets=dict(CFG.presentation.presets), speed_choices=CFG.viewer.speed.choices, allow_unthrottled=True,
         free_camera=LIM)
OK = dict(eye=[2.0, 1.5, 1.2], target=[0.0, 0.0, 0.3], focal_mm=12, settle=False)


def msg(**args):
    return dict(id='a', cmd='camera', args=dict(OK, **args))


class CameraCommandContract(unittest.TestCase):
    def test_valid_camera_is_normalised(self):
        c = parse_command(msg(), **P)
        self.assertEqual(c.args, dict(eye=[2.0, 1.5, 1.2], target=[0.0, 0.0, 0.3], focal_mm=12.0, settle=False))
        self.assertIsInstance(c.args['focal_mm'], float)
        self.assertIn('camera', COMMANDS)
        self.assertIn('camera', BROWSER_COMMANDS)

    def test_bad_camera_is_rejected(self):
        lo_d, hi_d = LIM['distance_m_range']
        lo_f, hi_f = LIM['focal_mm_range']
        far = LIM['bounds_max_m'][0] + 1.0
        bad = [dict(eye=[1, 2]), dict(eye='1,2,3'), dict(eye=[1, 2, float('nan')]), dict(eye=[True, 0, 0]),
               dict(eye=[far, 0, 0]), dict(target=[0, 0, LIM['bounds_min_m'][2] - 1]),
               dict(eye=[0, 0, 0.3 + lo_d / 2]), dict(eye=[0, 0, 0.3 + hi_d + 1]) if 0.3 + hi_d + 1 <= LIM['bounds_max_m'][2]
               else dict(eye=[min(hi_d + 1, LIM['bounds_max_m'][0]), LIM['bounds_max_m'][1], 0.3]),
               dict(focal_mm=lo_f / 2), dict(focal_mm=hi_f * 2), dict(focal_mm=True), dict(settle=1)]
        for b in bad:
            with self.assertRaises(CommandRejected, msg=b):
                parse_command(msg(**b), **P)
        with self.assertRaises(CommandRejected):                     # missing / extra keys
            parse_command(dict(id='a', cmd='camera', args=dict(eye=OK['eye'], target=OK['target'])), **P)
        with self.assertRaises(CommandRejected):
            parse_command(dict(id='a', cmd='camera', args=dict(OK, roll=0)), **P)
        with self.assertRaisesRegex(CommandRejected, 'not configured'):
            parse_command(msg(), **dict(P, free_camera=None))

    def test_camera_keeps_the_state_and_is_refused_when_stopped(self):
        for s in (IDLE, RUNNING, PAUSED, COMPLETED):
            self.assertEqual(next_state(s, 'camera'), s)
        with self.assertRaises(CommandRejected):
            next_state(STOPPED, 'camera')

    def test_limits_must_be_increasing(self):
        fc = dict(focal_mm_range=[10, 5], distance_m_range=[0.1, 1], bounds_min_m=[0, 0, 0], bounds_max_m=[1, 1, 1])
        with self.assertRaises(ValueError):
            free_camera_limits(fc)


class FreeViewCalibration(unittest.TestCase):
    def test_pose_and_projection(self):
        pc = CFG.as_dict()['presentation']
        cal = free_presentation_camera_calibration(pc, OK['eye'], OK['target'], 12.0)
        self.assertEqual((cal['preset'], cal['instrument'], cal['follow_cart']), (FREE_VIEW, False, False))
        self.assertEqual(cal['pose']['eye'], OK['eye'])
        self.assertAlmostEqual(cal['intrinsics']['focal_mm'], 12.0)
        u, v, depth = project_point(OK['target'], cal)                  # the target is the image centre
        self.assertAlmostEqual(u, cal['intrinsics']['cx'], places=6)
        self.assertAlmostEqual(v, cal['intrinsics']['cy'], places=6)
        self.assertAlmostEqual(depth, math.dist(OK['eye'], OK['target']), places=6)


class GatewayRelay(unittest.TestCase):
    def test_gateway_forwards_valid_camera_and_rejects_without_limits(self):
        from backend.app import Gateway
        from tests.test_live_viewer import FakeSource, instruments
        src = FakeSource(dict(ok=True, state=PAUSED, epoch=1, pass_id='p'))
        g = Gateway('live', viewer_cfg=CFG.viewer, presets=P['presets'], instruments=instruments(), free_camera=LIM)
        g.source = src
        code, _ = g.control(dict(cmd='camera', args=OK))
        self.assertEqual(code, 200)
        self.assertEqual(src.calls[-1][0], 'camera')
        code, _ = g.control(dict(cmd='camera', args=dict(OK, focal_mm=-1)))
        self.assertEqual(code, 400)
        g2 = Gateway('live', viewer_cfg=CFG.viewer, presets=P['presets'], instruments=instruments())
        g2.source = FakeSource(dict(ok=True, state=PAUSED))
        self.assertEqual(g2.control(dict(cmd='camera', args=OK))[0], 400)

    def test_client_config_carries_the_limits(self):
        from backend.client_config import build_client_config
        cc = build_client_config(CFG, source_kind='live', bg_pass=None, replay_pass=None)
        self.assertEqual(cc['presentation']['free_camera']['distance_m_range'], list(LIM['distance_m_range']))

    def test_replay_has_no_presentation_camera(self):
        from backend.sources.replay import ReplaySource
        from tests.test_live_viewer import META, points
        with tempfile.TemporaryDirectory() as tmp:
            w = RunWriter(Path(tmp))
            w.write_lidar_scan('lidar_left', points(5, 0.0), 0.0, 0.1, {})
            w.finish(dict(streams=dict(lidar_left=dict(kind='lidar')), devices=META['devices'], calibration=META['calibration']))
            src = ReplaySource(Run(w.dir), lambda m: None, rate=None, status_hz=50, rtf_window_s=1)
            src.start()
            self.addCleanup(src.close)
            self.assertFalse(src.control('camera', dict(OK), 'r0')['ok'])


if __name__ == '__main__':
    unittest.main()
