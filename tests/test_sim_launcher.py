"""Viewer-driven simulator launch (gateway/sim_launcher.py): option validation, fixed command line, stop. No Isaac."""
from __future__ import annotations

import io
import sys
import tempfile
import threading
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gateway.sim_launcher import EXITED, STARTING, RUNNING, SimLauncher  # noqa: E402
from portal_core.config import load_config  # noqa: E402
from portal_core.simulator_cli import config_overrides, launch_schema, validate_launch_options  # noqa: E402
from sim.capture import parse_args  # noqa: E402

CFG = load_config(environ={})


def cfg_loader(**kw):
    return load_config(environ={}, **kw)


class FakeProc:
    def __init__(self, lines):
        self.stdout = io.StringIO(''.join(lines))
        self.pid, self._code, self.done = 4242, None, threading.Event()

    def poll(self):
        return self._code

    def wait(self, timeout=None):
        if not self.done.wait(timeout if timeout is not None else 5):
            import subprocess
            raise subprocess.TimeoutExpired('x', timeout)
        return self._code

    def exit(self, code=0):
        self._code = code
        self.done.set()


class ValidationTests(unittest.TestCase):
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

    def test_invalid_options_are_rejected_before_launch(self):
        bad = [dict(x=1), dict(speed_mps=-1), dict(speed_mps='0.3'), dict(rgb='yes'), dict(empty=1),
               dict(defects=[dict(type='hot_bearing', axle=1, side='up', delta_c=40)]),
               dict(defects=[dict(type='rm -rf', axle=1, side='left', delta_c=40)]),
               dict(defects=[dict(type='hot_bearing', axle=1, side='left', delta_c=999)]),     # outside faults range
               dict(defects=[dict(type='squeak', axle=1, side='left', delta_c=30)])]
        for opt in bad:
            with self.assertRaises(ValueError, msg=opt):
                validate_launch_options(opt, cfg_loader)


class LauncherTests(unittest.TestCase):
    def make(self, proc, **kw):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        isaac = Path(self.tmp.name) / 'isaac'
        isaac.mkdir()
        (isaac / 'python.bat').write_text('', encoding='utf-8')
        (isaac / 'python.sh').write_text('', encoding='utf-8')
        self.calls = []

        def popen(cmd, **k):
            self.calls.append((cmd, k))
            return proc
        settings = CFG.viewer.sim_launch
        return SimLauncher(root=ROOT, log_dir=Path(self.tmp.name) / 'logs', settings=settings, load_config=cfg_loader,
                           environ=dict(ISAAC_SIM_DIR=str(isaac)), popen=popen, **kw)

    def test_start_runs_live_py_logs_and_reports_exit(self):
        proc = FakeProc(['booting\n', '[live] ready: live 127.0.0.1:8765\n'])
        started = []
        ln = self.make(proc, on_started=lambda: started.append(1))
        st = ln.start(dict(defects=[dict(type='hot_bearing', axle=1, side='left', delta_c=40.0)]))
        self.assertIn(st['state'], (STARTING, RUNNING))
        cmd = self.calls[0][0]
        self.assertIn(str(Path('sim') / 'live.py'), cmd)
        self.assertEqual(cmd[-2:], ['--defect', 'hot_bearing:1:left:40'])
        self.assertEqual(started, [1])
        with self.assertRaises(RuntimeError):
            ln.start({})                                      # one simulator at a time
        proc.exit(0)
        ln_thread_done = proc.done.wait(1)
        self.assertTrue(ln_thread_done)
        import time
        for _ in range(100):
            if ln.status()['state'] == EXITED:
                break
            time.sleep(0.01)
        s = ln.status()
        self.assertEqual((s['state'], s['exit_code']), (EXITED, 0))
        self.assertIn('[live] ready: live 127.0.0.1:8765', s['log_tail'])
        self.assertIn('ready', Path(s['log']).read_text(encoding='utf-8'))

    def test_stop_sends_shutdown_first(self):
        proc = FakeProc([])
        sent = []
        ln = self.make(proc, shutdown=lambda: (sent.append('shutdown'), proc.exit(0)))
        ln.start({})
        ln.stop()
        self.assertEqual(sent, ['shutdown'])

    def test_missing_isaac_dir_is_reported(self):
        ln = self.make(FakeProc([]))
        ln.environ = {}
        with self.assertRaisesRegex(ValueError, 'ISAAC_SIM_DIR'):
            ln.start({})

    def test_gateway_routes(self):
        from gateway.app import Gateway
        g = Gateway('replay', viewer_cfg=CFG.viewer, presets={}, instruments=[])
        self.assertEqual(g.sim_action(dict(action='start'))[0], 409)          # launcher not configured
        g.launcher, g.launch_schema = self.make(FakeProc([])), launch_schema(CFG)
        self.assertEqual(g.sim_action(dict(action='fly'))[0], 400)
        self.assertEqual(g.sim_action(dict(action='start', options=dict(speed_mps=-1)))[0], 400)
        self.assertEqual(g.sim_status()['enabled'], True)


if __name__ == '__main__':
    unittest.main()
