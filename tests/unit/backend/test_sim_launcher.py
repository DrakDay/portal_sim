"""backend/sim_launcher.py: starting and stopping sim/live.py from the browser. No Isaac Sim is started."""
from __future__ import annotations

import io
import tempfile
import threading
import time
import unittest
from pathlib import Path

from backend.sim_launcher import EXITED, RUNNING, STARTING, SimLauncher
from portal_core.config import load_config
from portal_core.simulator_cli import launch_schema
from tests.fixtures.repository import CFG, ROOT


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


def cfg_loader(**kw):
    return load_config(environ={}, **kw)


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
        from backend.app import Gateway
        g = Gateway('replay', viewer_cfg=CFG.viewer, presets={}, instruments=[])
        self.assertEqual(g.sim_action(dict(action='start'))[0], 409)          # launcher not configured
        g.launcher, g.launch_schema = self.make(FakeProc([])), launch_schema(CFG)
        self.assertEqual(g.sim_action(dict(action='fly'))[0], 400)
        self.assertEqual(g.sim_action(dict(action='start', options=dict(speed_mps=-1)))[0], 400)
        self.assertEqual(g.sim_status()['enabled'], True)

    def test_launcher_environment_and_exit_hook(self):
        proc = FakeProc([])
        seen, exited = [], []
        ln = self.make(proc, env_for=lambda norm: (seen.append(norm), dict(A='1'))[1], on_exit=lambda: exited.append(1))
        ln.start(dict(profile=True))
        self.assertEqual(seen[0]['profile'], True)
        self.assertEqual(self.calls[0][1]['env'], dict(A='1'))
        self.assertIn('--profile', self.calls[0][0])
        proc.exit(0)
        for _ in range(200):
            if exited:
                break
            time.sleep(0.01)
        self.assertEqual(exited, [1])
