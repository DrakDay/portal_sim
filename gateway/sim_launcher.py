"""Start and stop the live simulator (sim/live.py) from the viewer (2026-12-15, user request).

The browser never runs code: it sends launch *options*; this module validates them against the typed configuration
(the same loader sim/live.py uses), builds a fixed command line and runs it as a child process of the gateway. The
command is always `$ISAAC_SIM_DIR/python.bat sim/live.py` with whitelisted flags; output goes to a log file under the
output root. Stop sends the simulator's own `shutdown` control command and, if it has not exited within
viewer.sim_launch.stop_timeout_s, ends the process tree. A click on 启动 in the viewer is the user's approval for that
Isaac run (ENGINEERING_STANDARDS §6).
"""
from __future__ import annotations

import logging
import os
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

from sim.live_options import launch_schema, validate_options  # noqa: F401  (Isaac-free CLI contract)

logger = logging.getLogger(__name__)

STOPPED, STARTING, RUNNING, STOPPING, EXITED = 'stopped', 'starting', 'running', 'stopping', 'exited'


class SimLauncher:
    """One simulator child process at a time; status for /api/sim."""

    def __init__(self, *, root: Path, log_dir: Path, settings, load_config, on_started=None, shutdown=None,
                 environ=None, popen=subprocess.Popen, env_for=None, on_exit=None):
        """env_for(normalised options) -> full environment of the simulator process, or None to inherit (profiling:
        the gateway's session, or profiling explicitly off). on_exit() runs after the simulator process ended."""
        self.root, self.log_dir, self.settings = Path(root), Path(log_dir), settings
        self.load_config, self.on_started, self.shutdown = load_config, on_started, shutdown
        self.environ = os.environ if environ is None else environ
        self.env_for, self.on_exit = env_for, on_exit
        self.popen = popen
        self.lock = threading.Lock()
        self.proc = None
        self.state, self.exit_code, self.error = STOPPED, None, None
        self.options, self.command, self.started_wall, self.log_path = None, None, None, None
        self.tail: deque[str] = deque(maxlen=int(settings.log_tail_lines))

    def command_for(self, flags: list[str]) -> list[str]:
        isaac = self.environ.get('ISAAC_SIM_DIR')
        if not isaac:
            raise ValueError('ISAAC_SIM_DIR is not set in the gateway environment; start Isaac Sim manually')
        bat = Path(isaac) / ('python.bat' if os.name == 'nt' else 'python.sh')
        if not bat.is_file():
            raise ValueError(f'{bat} not found (ISAAC_SIM_DIR)')
        cmd = [str(bat), str(Path('sim') / 'live.py'), *flags]
        return (['cmd', '/c', *cmd] if os.name == 'nt' else cmd)

    def start(self, options) -> dict:
        flags, norm = validate_options(options, self.load_config)
        with self.lock:
            if self.proc is not None and self.proc.poll() is None:
                raise RuntimeError('the simulator is already running; stop it first')
            cmd = self.command_for(flags)
            self.log_dir.mkdir(parents=True, exist_ok=True)
            self.log_path = self.log_dir / f"live_{datetime.now().strftime('%Y%m%d_%H%M%S')}.log"
            log = open(self.log_path, 'w', encoding='utf-8')
            kw = dict(creationflags=subprocess.CREATE_NEW_PROCESS_GROUP) if os.name == 'nt' else dict(start_new_session=True)
            env = self.env_for(norm) if self.env_for is not None else None
            if env is not None:
                kw['env'] = env
            self.proc = self.popen(cmd, cwd=str(self.root), stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   stdin=subprocess.DEVNULL, text=True, encoding='utf-8', errors='replace', **kw)
            self.state, self.exit_code, self.error = STARTING, None, None
            self.options, self.command, self.started_wall = norm, cmd, time.time()
            self.tail.clear()
            threading.Thread(target=self._pump, args=(self.proc, log), daemon=True, name='sim-log').start()
        logger.info('started simulator: %s', ' '.join(cmd))
        if self.on_started is not None:
            self.on_started()
        return self.status()

    def _pump(self, proc, log):
        with log:
            for line in proc.stdout:
                log.write(line)
                log.flush()
                with self.lock:
                    self.tail.append(line.rstrip('\n'))
                    if self.state == STARTING and line.startswith('[live] ready'):   # sim/live_session.py
                        self.state = RUNNING
        code = proc.wait()
        with self.lock:
            if proc is self.proc:
                self.state, self.exit_code = EXITED, code
        logger.info('simulator exited with code %s', code)
        if self.on_exit is not None:
            try:
                self.on_exit()
            except Exception:  # noqa: BLE001 - bookkeeping after the child ended must not kill the log thread
                logger.exception('simulator exit hook failed')

    def mark_connected(self) -> None:
        """The gateway saw the simulator's live channel: the launched process is up."""
        with self.lock:
            if self.state == STARTING:
                self.state = RUNNING

    def stop(self) -> dict:
        with self.lock:
            proc = self.proc
            if proc is None or proc.poll() is not None:
                return self.status_locked()
            self.state = STOPPING
        if self.shutdown is not None:
            try:
                self.shutdown()
            except Exception as exc:  # noqa: BLE001 - fall back to ending the process
                logger.info('shutdown command not acknowledged (%s); ending the process', exc)
        threading.Thread(target=self._reap, args=(proc,), daemon=True, name='sim-stop').start()
        return self.status()

    def _reap(self, proc):
        try:
            proc.wait(timeout=float(self.settings.stop_timeout_s))
        except subprocess.TimeoutExpired:
            logger.warning('simulator did not exit within %.0f s; ending the process tree', self.settings.stop_timeout_s)
            if os.name == 'nt':
                subprocess.run(['taskkill', '/T', '/F', '/PID', str(proc.pid)], capture_output=True, check=False)
            else:
                import signal
                os.killpg(proc.pid, signal.SIGTERM)

    def status_locked(self) -> dict:
        return dict(state=self.state, pid=None if self.proc is None else self.proc.pid, exit_code=self.exit_code,
                    options=self.options, command=None if self.command is None else ' '.join(self.command),
                    started_wall=self.started_wall, log=None if self.log_path is None else str(self.log_path),
                    log_tail=list(self.tail), error=self.error, platform=sys.platform)

    def status(self) -> dict:
        with self.lock:
            return self.status_locked()

    def close(self) -> None:
        """Gateway shutdown: a simulator this gateway started is stopped too."""
        with self.lock:
            proc = self.proc
        if proc is not None and proc.poll() is None:
            self.stop()
