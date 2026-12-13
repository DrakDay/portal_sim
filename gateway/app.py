"""Gateway composition: one source (live or replay) -> GatewayState + FusionWorker -> BrowserHub; browser control ->
source. Holds one lock around the state so the link, fusion and HTTP threads see a consistent view."""
from __future__ import annotations

import logging
import threading
import time

from portal_core.live_control import BROWSER_COMMANDS, CommandRejected, ack, parse_command

from .hub import BrowserHub
from .state import LIVE, GatewayState

logger = logging.getLogger(__name__)


class Gateway:
    def __init__(self, source_kind: str, *, viewer_cfg, presets: dict, instruments: list[dict], fusion_factory=None):
        self.cfg, self.presets = viewer_cfg, presets
        self.state = GatewayState(source_kind, instruments, viewer_cfg=viewer_cfg)
        self.hub = BrowserHub(viewer_cfg.browser.queues)
        self.lock = threading.RLock()
        self.source = None
        self.fusion = fusion_factory(self._on_fusion) if fusion_factory is not None and viewer_cfg.fusion.enabled else None
        self.counts = dict(scans=0, frames=0, status=0, meta=0, control=0)
        self._health_thread = threading.Thread(target=self._health_loop, daemon=True, name='health')
        self._stopped = False

    # ---- inbound ---------------------------------------------------------------------------------------------------
    def on_message(self, msg: dict) -> None:
        kind = msg['type']
        with self.lock:
            if kind == 'meta':
                self.counts['meta'] += 1
                events = self.state.on_meta(msg['meta'], msg.get('epoch'))
                if self.fusion is not None:
                    self.fusion.new_epoch(msg['meta'], msg.get('epoch'))
            elif kind == 'scan':
                self.counts['scans'] += 1
                if self.fusion is not None:
                    self.fusion.submit(msg, self.state.epoch)
                events = self.state.on_scan(msg)
            elif kind == 'frame':
                self.counts['frames'] += 1
                events = self.state.on_frame(msg)
            elif kind == 'status':
                self.counts['status'] += 1
                events = self.state.on_status(msg['status'])
            else:
                return
        self.hub.broadcast(events)

    def on_connection(self, connected: bool, reason: str | None) -> None:
        with self.lock:
            changed = connected != self.state.sim_connected or not connected
            events = self.state.on_connection(connected, reason) if changed else []
        if events and (connected or reason):
            self.hub.broadcast(events)

    def _on_fusion(self, result: dict, cloud: dict | None) -> None:
        with self.lock:
            events = self.state.on_fusion(result, cloud)
        self.hub.broadcast(events)

    # ---- browser ---------------------------------------------------------------------------------------------------
    def control(self, body: dict) -> tuple[int, dict]:
        """Validate a browser command, forward it, return (HTTP status, ack). Replies only after the source confirms."""
        self.counts['control'] += 1
        sp = self.cfg.speed
        request_id = f"browser-{self.counts['control']}-{time.time_ns()}"
        try:
            cmd = parse_command(dict(body, id=request_id) if isinstance(body, dict) else body, presets=self.presets,
                                speed_choices=sp.choices, allow_unthrottled=sp.allow_unthrottled, allowed=BROWSER_COMMANDS)
        except CommandRejected as exc:
            return 400, ack(None, ok=False, state=(self.state.status or {}).get('state'), epoch=self.state.epoch,
                            pass_id=self.state.pass_id, error=str(exc), request_id=request_id)
        try:
            result = self.source.control(cmd.cmd, cmd.args, request_id)
        except TimeoutError as exc:
            return 504, dict(ok=False, error=str(exc), id=request_id, cmd=cmd.cmd)
        except ConnectionError as exc:
            return 503, dict(ok=False, error=str(exc), id=request_id, cmd=cmd.cmd)
        self.hub.broadcast([('ack', result)])
        return (200 if result.get('ok') else 409), result

    def snapshot(self) -> dict:
        with self.lock:
            snap = self.state.snapshot()
        snap['gateway'] = self.stats()
        return snap

    def stats(self) -> dict:
        f = self.fusion
        return dict(counts=dict(self.counts), browsers=self.hub.stats(),
                    fusion=None if f is None else dict(processed=f.processed, backlog=f.backlog(), errors=f.errors,
                                                       background=f.background is not None))

    def _health_loop(self):
        period = 1.0 / self.cfg.status_hz
        while not self._stopped:
            time.sleep(period)
            with self.lock:
                health = self.state.health()
            health['gateway'] = self.stats()
            self.hub.broadcast([('health', health)])

    def start(self, source) -> None:
        self.source = source
        self._health_thread.start()
        source.start()

    def close(self) -> None:
        self._stopped = True
        if self.source is not None:
            self.source.close()
        if self.fusion is not None:
            self.fusion.close()

    @property
    def live(self) -> bool:
        return self.state.source == LIVE
