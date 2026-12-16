"""Gateway composition: one source (live or replay) -> GatewayState + FusionWorker -> BrowserHub; browser control ->
source.

One lock (self.lock) serialises every state mutation together with the broadcast of its events, and subscribe() takes a
browser's snapshot and registers its queue under the same lock. A browser therefore receives exactly the events that
happened after its snapshot: none twice (a replayed old meta would wipe valid cached samples), none missed.
Hub pushes never block (bounded per-browser queues), so holding the lock while broadcasting is cheap.
"""
from __future__ import annotations

import logging
import threading
import time

from portal_core.live import acquisition
from portal_core.live_control import BROWSER_COMMANDS, CommandRejected, ack, parse_command

from .hub import BrowserHub
from .state import LIVE, REPLAY, GatewayState

logger = logging.getLogger(__name__)


class Gateway:
    def __init__(self, source_kind: str, *, viewer_cfg, presets: dict, instruments: list[dict], fusion_factory=None,
                 free_camera: dict | None = None):
        """free_camera: live_control.free_camera_limits(presentation.free_camera); None rejects 'camera'."""
        self.cfg, self.presets, self.instruments = viewer_cfg, presets, instruments
        self.free_camera = free_camera
        self.state = GatewayState(source_kind, instruments, viewer_cfg=viewer_cfg)
        self.client_config: dict | None = None        # /api/config of the current source (set by the composer)
        self.replay_pass: str | None = None
        self._source_factory = None                   # (kind, pass, on_message, on_connection) -> (source, client_config)
        self._source_token = 0                        # callbacks of a replaced source are ignored
        self._switch_lock = threading.Lock()
        self.launcher = None                           # gateway/sim_launcher.SimLauncher (viewer.sim_launch)
        self.launch_schema: dict | None = None
        self.hub = BrowserHub(viewer_cfg.browser.queues)
        self.lock = threading.RLock()
        self.source = None
        self.removed_bg_requested = False
        self.fusion = fusion_factory(self._on_fusion) if fusion_factory is not None and viewer_cfg.fusion.enabled else None
        self.counts = dict(scans=0, frames=0, status=0, meta=0, control=0)
        self._health_thread = threading.Thread(target=self._health_loop, daemon=True, name='health')
        self._stopped = False

    def _publish(self, events) -> None:
        """Caller holds self.lock."""
        if events:
            self.hub.broadcast(events)

    # ---- inbound ---------------------------------------------------------------------------------------------------
    def on_message(self, msg: dict) -> None:
        kind = msg['type']
        with self.lock:
            if kind == 'meta':
                self.counts['meta'] += 1
                acq = msg.get('acq') or acquisition(msg.get('generation'), msg.get('epoch'))
                events = self.state.on_meta(msg['meta'], acq)
                if self.fusion is not None:
                    self.fusion.new_epoch(msg['meta'], acq)
            elif kind == 'scan':
                self.counts['scans'] += 1
                is_cur = self.state.is_current(msg.get('acq')) and msg.get('stream') in self.state.devices
                events = self.state.on_scan(msg, include_preview=self.hub.any_wants_scans())
                if is_cur and self.fusion is not None:      # fusion always receives every current scan regardless of browser subs
                    self.fusion.submit(msg, msg['acq'])
            elif kind == 'frame':
                self.counts['frames'] += 1
                entry = msg.get('entry') or {}
                stream = entry.get('stream', 'presentation')
                inst_flag = bool(entry.get('instrument'))
                is_cur = self.state.is_current(msg.get('acq')) and stream in self.state.devices
                events = self.state.on_frame(msg, include_jpeg=self.hub.any_wants_frame(stream, inst_flag, kind=entry.get('kind')))
                if is_cur and self.fusion is not None and inst_flag and msg.get('jpeg') is not None:
                    self.fusion.submit_frame(msg, msg.get('acq'))   # current instrument frames always feed fusion
            elif kind == 'status':
                self.counts['status'] += 1
                events = self.state.on_status(msg['status'])
            else:
                return
            self._publish(events)

    def on_connection(self, connected: bool, reason: str | None) -> None:
        if connected and self.launcher is not None and self.state.source == LIVE:
            self.launcher.mark_connected()
        with self.lock:
            changed = connected != self.state.sim_connected or not connected
            if changed and (connected or reason):
                self._publish(self.state.on_connection(connected, reason))

    def _on_fusion(self, result: dict, cloud: dict | None, acq: dict) -> None:
        with self.lock:                                       # obsolete results are rejected under the state lock
            self._publish(self.state.on_fusion(result, cloud, acq))

    # ---- browser ---------------------------------------------------------------------------------------------------
    def subscribe(self):
        """(snapshot, client) taken atomically: the client's queue holds exactly the events after the snapshot."""
        with self.lock:
            client = self.hub.connect()
            snap = self.state.snapshot()
            snap['client_id'] = client.client_id
            snap['gateway'] = self.stats()
            return snap, client

    ALLOWED_DISPLAY_KEYS = frozenset({'removed_bg', 'max_points_per_scan', 'client_id', 'subscriptions'})
    ALLOWED_SUBSCRIPTION_KEYS = frozenset({'presentation', 'scans', 'rgb_streams', 'thermal_streams'})

    def set_display_options(self, body: dict) -> tuple[int, dict]:
        """Update display-only gateway preferences & per-client SSE stream subscriptions (never alters fusion)."""
        if not isinstance(body, dict) or not body:
            return 400, dict(ok=False, error='expected non-empty JSON object with display options')
        unknown = sorted(set(body) - self.ALLOWED_DISPLAY_KEYS)
        if unknown:
            return 400, dict(ok=False, error=f'unknown display option(s): {", ".join(unknown)}')
        if 'removed_bg' in body and not isinstance(body['removed_bg'], bool):
            return 400, dict(ok=False, error='removed_bg must be a boolean')
        if 'max_points_per_scan' in body:
            val = body['max_points_per_scan']
            lo = int(self.cfg.browser.min_points_per_scan)
            hi = int(self.cfg.browser.max_points_per_scan_cap)
            if type(val) is not int or not (lo <= val <= hi):
                return 400, dict(ok=False, error=f'max_points_per_scan must be an integer in [{lo}, {hi}]')
        sub_spec = None
        client_id = None
        if 'client_id' in body and 'subscriptions' not in body:
            return 400, dict(ok=False, error='client_id requires subscriptions')
        if 'subscriptions' in body:
            cid = body.get('client_id')
            if not isinstance(cid, str) or not cid:
                return 400, dict(ok=False, error='subscriptions requires a non-empty string client_id')
            sub = body['subscriptions']
            if not isinstance(sub, dict) or not sub:
                return 400, dict(ok=False, error='subscriptions must be a non-empty JSON object')
            bad_sub = sorted(set(sub) - self.ALLOWED_SUBSCRIPTION_KEYS)
            if bad_sub:
                return 400, dict(ok=False, error=f'unknown subscription key(s): {", ".join(bad_sub)}')
            if 'presentation' in sub and not isinstance(sub['presentation'], bool):
                return 400, dict(ok=False, error='subscriptions.presentation must be a boolean')
            if 'scans' in sub and not isinstance(sub['scans'], bool):
                return 400, dict(ok=False, error='subscriptions.scans must be a boolean')
            if 'rgb_streams' in sub:
                rs = sub['rgb_streams']
                if rs is not None and (not isinstance(rs, list) or not all(isinstance(s, str) and s for s in rs)):
                    return 400, dict(ok=False, error='subscriptions.rgb_streams must be a list of non-empty strings or null')
            if 'thermal_streams' in sub:
                ts = sub['thermal_streams']
                if ts is not None and (not isinstance(ts, list) or not all(isinstance(s, str) and s for s in ts)):
                    return 400, dict(ok=False, error='subscriptions.thermal_streams must be a list of non-empty strings or null')
            client_id, sub_spec = cid, sub
        with self.lock:
            client = None
            if client_id is not None:
                client = self.hub.get_client(client_id)
                if client is None:
                    return 400, dict(ok=False, error=f'unknown client_id: {client_id}')
            if 'removed_bg' in body:
                self.removed_bg_requested = body['removed_bg']
                if not self.removed_bg_requested:
                    self.state.last_removed_bg.clear()
            if 'max_points_per_scan' in body:
                events = self.state.set_max_points_per_scan(body['max_points_per_scan'])
                self._publish(events)
            subs_out = None
            if client is not None and sub_spec is not None:
                prev = client.set_subscription(
                    presentation=sub_spec.get('presentation'),
                    scans=sub_spec.get('scans'),
                    rgb_streams=(sub_spec['rgb_streams'] if 'rgb_streams' in sub_spec else ...),
                    thermal_streams=(sub_spec['thermal_streams'] if 'thermal_streams' in sub_spec else ...),
                )
                subs_out = client.subscriptions()
                # Immediately backfill cached latest frames/scans for streams this client just enabled.
                if subs_out['presentation'] and not prev['presentation']:
                    p = self.state.latest_frame_payload('presentation')
                    if p is not None:
                        client.push('frame', p)
                if subs_out['scans'] and not prev['scans']:
                    for s in sorted(set(self.state.last_scans) | set(self.state._last_raw_scans)):
                        p = self.state.latest_scan_payload(s)
                        if p is not None:
                            client.push('scan', p)
                all_frame_streams = sorted(set(self.state.last_frames) | set(self.state._last_raw_frames))
                is_thermal = lambda st: (self.state.devices.get(st) and self.state.devices[st].kind == 'thermal')  # noqa: E731
                new_rs = subs_out['rgb_streams']
                prev_rs = prev['rgb_streams']
                if new_rs is None:
                    rgb_cands = ([s for s in all_frame_streams if s != 'presentation' and not is_thermal(s) and s not in prev_rs]
                                 if prev_rs is not None else [])
                else:
                    rgb_cands = [s for s in new_rs if prev_rs is not None and s not in prev_rs]
                for s in rgb_cands:
                    p = self.state.latest_frame_payload(s)
                    if p is not None:
                        client.push('frame', p)
                new_ts = subs_out.get('thermal_streams')
                prev_ts = prev['thermal_streams']
                if new_ts is None:
                    th_cands = ([s for s in all_frame_streams if is_thermal(s) and s not in prev_ts]
                                if prev_ts is not None else [])
                else:
                    th_cands = [s for s in new_ts if prev_ts is not None and s not in prev_ts]
                for s in th_cands:
                    p = self.state.latest_frame_payload(s)
                    if p is not None:
                        client.push('frame', p)
            cur_budget = self.state.max_points_per_scan
        resp = dict(ok=True, removed_bg=self.removed_bg_requested, max_points_per_scan=cur_budget)
        if subs_out is not None:
            resp['subscriptions'] = subs_out
        return 200, resp

    def control(self, body: dict) -> tuple[int, dict]:
        """Validate a browser command, forward it, return (HTTP status, ack). Replies only after the source confirms."""
        self.counts['control'] += 1
        sp = self.cfg.speed
        request_id = f"browser-{self.counts['control']}-{time.time_ns()}"
        try:
            cmd = parse_command(dict(body, id=request_id) if isinstance(body, dict) else body, presets=self.presets,
                                speed_choices=sp.choices, allow_unthrottled=sp.allow_unthrottled, allowed=BROWSER_COMMANDS,
                                free_camera=self.free_camera)
        except CommandRejected as exc:
            return 400, ack(None, ok=False, state=(self.state.status or {}).get('state'), epoch=self.state.epoch,
                            pass_id=self.state.pass_id, error=str(exc), request_id=request_id)
        try:
            result = self.source.control(cmd.cmd, cmd.args, request_id)
        except TimeoutError as exc:
            return 504, dict(ok=False, error=str(exc), id=request_id, cmd=cmd.cmd)
        except ConnectionError as exc:
            return 503, dict(ok=False, error=str(exc), id=request_id, cmd=cmd.cmd)
        with self.lock:
            self._publish([('ack', result)])
        return (200 if result.get('ok') else 409), result

    def snapshot(self) -> dict:
        with self.lock:
            snap = self.state.snapshot()
            snap['gateway'] = self.stats()
            return snap

    def stats(self) -> dict:
        f = self.fusion
        return dict(counts=dict(self.counts), browsers=self.hub.stats(), rejected_obsolete=dict(self.state.rejected),
                    fusion=None if f is None else dict(processed=f.processed, backlog=f.backlog(), errors=f.errors,
                                                       background=f.background is not None))

    def _health_loop(self):
        period = 1.0 / self.cfg.status_hz
        while not self._stopped:
            time.sleep(period)
            with self.lock:
                health = self.state.health()
                health['gateway'] = self.stats()
                self._publish([('health', health)])

    def start(self, source) -> None:
        self.source = source
        self._health_thread.start()
        source.start()

    # ---- source selection (browser: live <-> replay of a recorded pass) ------------------------------------------
    def set_source_factory(self, factory) -> None:
        """factory(kind, replay_pass, on_message, on_connection) -> (source, client_config); raises ValueError /
        FileNotFoundError for an unusable choice. Callbacks it receives are bound to that source only."""
        self._source_factory = factory

    def bound_callbacks(self):
        """(on_message, on_connection) for a new source: once it is replaced, its late messages are dropped."""
        with self.lock:
            self._source_token += 1
            token = self._source_token

        def on_message(msg):
            if token == self._source_token:
                self.on_message(msg)

        def on_connection(connected, reason):
            if token == self._source_token:
                self.on_connection(connected, reason)
        return on_message, on_connection

    def set_run_lister(self, lister) -> None:
        self._run_lister = lister

    def list_runs(self) -> dict:
        lister = getattr(self, '_run_lister', None)
        return dict(runs=lister() if lister else [], source=self.state.source, replay_pass=self.replay_pass,
                    switchable=self._source_factory is not None)

    def switch_source(self, body) -> tuple[int, dict]:
        """POST /api/source {"kind": "live"} | {"kind": "replay", "pass": "<pass_id>"}. Stops the current source, starts
        the new one with a fresh state; browsers get a 'source' event and reload their configuration."""
        if self._source_factory is None:
            return 409, dict(ok=False, error='source switching is not available in this gateway')
        if not isinstance(body, dict) or set(body) - {'kind', 'pass'} or body.get('kind') not in (LIVE, REPLAY):
            return 400, dict(ok=False, error='expected {"kind": "live"} or {"kind": "replay", "pass": "<pass_id>"}')
        kind, pass_name = body['kind'], body.get('pass')
        if kind == REPLAY and (not isinstance(pass_name, str) or not pass_name):
            return 400, dict(ok=False, error='replay needs a recorded pass')
        if kind == LIVE and pass_name is not None:
            return 400, dict(ok=False, error='live takes no pass')
        with self._switch_lock:
            on_message, on_connection = self.bound_callbacks()
            try:
                source, client_config = self._source_factory(kind, pass_name, on_message, on_connection)
            except (ValueError, OSError) as exc:
                with self.lock:
                    self._source_token -= 1               # keep the running source's callbacks valid
                return 400, dict(ok=False, error=str(exc))
            old, self.source = self.source, None
            if old is not None:
                old.close()
            with self.lock:
                self.state = GatewayState(kind, self.instruments, viewer_cfg=self.cfg)
                self.client_config, self.replay_pass = client_config, (pass_name if kind == REPLAY else None)
                self.removed_bg_requested = False
                self._publish([('source', dict(source=kind, replay_pass=self.replay_pass))])
            self.source = source
            source.start()
            if kind == REPLAY:
                self.on_connection(True, None)
        logger.info('source switched to %s%s', kind, f' {pass_name}' if pass_name else '')
        return 200, dict(ok=True, source=kind, replay_pass=self.replay_pass)

    # ---- live simulator process (viewer 启动 / 停止) ----------------------------------------------------------------
    def sim_status(self) -> dict:
        if self.launcher is None:
            return dict(enabled=False)
        return dict(enabled=True, schema=self.launch_schema, process=self.launcher.status(),
                    sim_connected=self.state.sim_connected if self.state.source == LIVE else None)

    def sim_action(self, body) -> tuple[int, dict]:
        """POST /api/sim {"action": "start", "options": {...}} | {"action": "stop"}."""
        if self.launcher is None:
            return 409, dict(ok=False, error='starting the simulator from the viewer is disabled (viewer.sim_launch.enabled)')
        if not isinstance(body, dict) or body.get('action') not in ('start', 'stop') or set(body) - {'action', 'options'}:
            return 400, dict(ok=False, error='expected {"action": "start", "options": {...}} or {"action": "stop"}')
        try:
            if body['action'] == 'start':
                return 200, dict(ok=True, process=self.launcher.start(body.get('options') or {}))
            return 200, dict(ok=True, process=self.launcher.stop())
        except ValueError as exc:
            return 400, dict(ok=False, error=str(exc))
        except (RuntimeError, OSError) as exc:
            return 409, dict(ok=False, error=str(exc))

    def close(self) -> None:
        self._stopped = True
        if self.launcher is not None:
            self.launcher.close()
        if self.source is not None:
            self.source.close()
        if self.fusion is not None:
            self.fusion.close()

    @property
    def live(self) -> bool:
        return self.state.source == LIVE
