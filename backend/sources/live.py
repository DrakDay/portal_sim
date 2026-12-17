"""The live simulator as a message source: live channel subscription with reconnect, and the control channel."""
from __future__ import annotations

import socket
import threading
import time

from portal_core.live import LiveSource, acquisition
from portal_core.live.control import ControlClient, REPLAY_COMMANDS


class LiveLink:
    """Subscribes to the simulator's live channel and reconnects whenever the simulator restarts."""

    def __init__(self, live_cfg, on_message, on_connection, *, ack_timeout_s: float):
        self.cfg, self.on_message, self.on_connection = live_cfg, on_message, on_connection
        self.ack_timeout_s = ack_timeout_s
        self.control_client = ControlClient(live_cfg.host, live_cfg.control_port, connect_timeout_s=live_cfg.connect_attempt_timeout_s)
        self.stopped = False
        self._src: LiveSource | None = None
        self.thread = threading.Thread(target=self._run, daemon=True, name='live-link')

    def start(self):
        self.thread.start()

    def _run(self):
        while not self.stopped:
            try:
                src = LiveSource(self.cfg.host, self.cfg.port, connect_timeout_s=self.cfg.connect_timeout_s, settings=self.cfg)
            except OSError as exc:
                if self.stopped:
                    return
                self.on_connection(False, f'simulator live channel unavailable: {exc}')
                time.sleep(self.cfg.connect_poll_s)
                continue
            if self.stopped:
                src.sock.close()
                return
            self._src = src
            self.on_connection(True, None)
            self.on_message(dict(type='meta', meta=src.manifest, epoch=src.epoch, generation=src.generation,
                                 acq=acquisition(src.generation, src.epoch), received_wall=time.time()))
            reason = 'simulator closed the live channel'
            try:
                for msg in src.iter_messages():
                    self.on_message(msg)
            except (OSError, ValueError) as exc:
                reason = f'live channel error: {exc}'
            self.on_connection(False, reason)

    def control(self, cmd: str, args: dict, request_id: str) -> dict:
        if cmd in REPLAY_COMMANDS:                     # never forwarded: the simulator cannot jump in time
            return dict(type='ack', id=request_id, cmd=cmd, ok=False, state=None, epoch=None, pass_id=None,
                        error=f'{cmd} is only available when replaying a recorded pass', applied={})
        return self.control_client.request(cmd, args, timeout_s=self.ack_timeout_s, request_id=request_id)

    def close(self):
        self.stopped = True
        self.control_client.close()
        src = self._src
        if src is not None:                            # unblock the reader thread of the live channel
            try:
                src.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
