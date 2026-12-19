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

from portal_core.profiling import live_stats
from portal_core import profiling
from portal_core.live import acquisition
from portal_core.live.control import BROWSER_COMMANDS, CommandRejected, ack, parse_command

from backend.api.hub import BrowserHub
from backend.state import LIVE, REPLAY, GatewayState

logger = logging.getLogger(__name__)


def message_origin(msg: dict) -> dict | None:
    """Where a message's end-to-end delays start (profiling): tag (cumulative delay names '<tag>_to_gateway' /
    '<tag>_to_sse'), the wall stamps start / published / received, and paths {browser event: segment path}
    (live_stats.LATENCY_PATHS). Scans and status start at their publish time, frames at their render time (rgb,
    presentation) or synthesis (thermal)."""
    kind = msg.get('type')
    pub, rec = msg.get('published_wall'), msg.get('received_wall')
    if kind in ('scan', 'status'):
        if pub is None:
            return None
        return dict(tag=f'{kind}.publish', start=pub, published=pub, received=rec, paths={kind: kind})
    if kind == 'frame':
        entry = msg.get('entry') or {}
        start = entry.get('rendered_wall', pub)
        label = (entry.get('kind') or 'rgb') if entry.get('instrument') else 'presentation'
        if start is None:
            return None
        return dict(tag=f'frame.{label}.render', start=start, published=pub, received=rec, paths={'frame': label})
    return None


class Gateway:
    def __init__(self, source_kind: str, *, viewer_cfg, presets: dict, instruments: list[dict], fusion_factory=None,
                 free_camera: dict | None = None):
        """free_camera: portal_core.live.control.free_camera_limits(presentation.free_camera); None rejects 'camera'."""
        self.cfg, self.presets, self.instruments = viewer_cfg, presets, instruments
        self.free_camera = free_camera
        self.state = GatewayState(source_kind, instruments, viewer_cfg=viewer_cfg)
        self.client_config: dict | None = None        # /api/config of the current source (set by the composer)
        self.replay_pass: str | None = None
        self._source_factory = None                   # (kind, pass, on_message, on_connection) -> (source, client_config)
        self._source_token = 0                        # callbacks of a replaced source are ignored
        self._switch_lock = threading.Lock()
        self.launcher = None                           # backend/sim_launcher.py SimLauncher (viewer.sim_launch)
        self.profile_history = None                    # backend/profile_history.py ProfileHistory (性能 page history)
        self.launch_schema: dict | None = None
        self.hub = BrowserHub(viewer_cfg.browser.queues)
        self.lock = threading.RLock()
        self.source = None
        self.removed_bg_requested = False
        self.fusion = fusion_factory(self._on_fusion) if fusion_factory is not None and viewer_cfg.fusion.enabled else None
        # Automatic dispatch of the inspection robot (robot.mission.trigger). Set by the composer with
        # enable_auto_dispatch(); None leaves every dispatch to the operator.
        self.robot_trigger: str | None = None
        self._dispatched_pass: str | None = None      # the pass a dispatch was last issued for
        self._dispatch_thread: threading.Thread | None = None
        self.counts = dict(scans=0, frames=0, status=0, meta=0, control=0)
        self.profile_panel = viewer_cfg.profile_panel
        self.sim_profile: tuple[dict, float] | None = None    # latest simulator profile snapshot, monotonic receive time
        self._last_profile_pub = None
        self._health_thread = threading.Thread(target=self._health_loop, daemon=True, name='health')
        self._stopped = False

    def _publish(self, events, origin: dict | None = None) -> None:
        """Caller holds self.lock. origin: message_origin() stamps for the profiler's end-to-end delays."""
        if events:
            self.hub.broadcast(events, origin)

    # ---- inbound ---------------------------------------------------------------------------------------------------
    def on_message(self, msg: dict) -> None:
        prof = profiling.get()
        if not prof.enabled:
            self._on_message(msg, None)
            return
        kind, t_wait = msg['type'], prof.now_ns()
        origin = message_origin(msg)
        if origin is not None:
            tag = origin['tag']
            prof.latency_since_wall(f'{tag}_to_gateway', origin['start'], msg.get('received_wall'))
            if kind == 'frame':               # render -> gateway includes encoding; publish -> gateway is transport only
                prof.latency_since_wall(f"{tag.rsplit('.', 1)[0]}.publish_to_gateway", msg.get('published_wall'),
                                        msg.get('received_wall'))
        with prof.span(f'gw.message.{kind}', cat='gateway'):
            self._on_message(msg, origin, t_wait)

    def _on_message(self, msg: dict, origin: tuple | None, t_wait: int | None = None) -> None:
        kind = msg['type']
        with self.lock:
            if t_wait is not None:
                profiling.get().interval('gw.lock_wait', t_wait, cat='gateway', kind=kind)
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
                # Every current instrument frame feeds fusion. A thermal frame published between
                # previews carries its radiometric grid and NO palette JPEG, so the JPEG cannot be the
                # test: requiring one fed fusion only the 15 Hz preview subsample, which halved its
                # thermal observations and made the injected hot bearing a coin flip (measured
                # 2026-12-18: live saw 194 frames and reported 41.2 C where an offline replay of the
                # same recording saw 402 and reported 70.6 C). An RGB frame has nothing to offer
                # without its pixels, so that one still needs a JPEG.
                has_payload = msg.get('jpeg') is not None or entry.get('radiometric') is not None
                if is_cur and self.fusion is not None and inst_flag and has_payload:
                    self.fusion.submit_frame(msg, msg.get('acq'))
            elif kind == 'status':
                self.counts['status'] += 1
                block = msg['status'].pop('profile', None)       # 性能 page data travels in 'profile' events only
                if isinstance(block, dict):
                    self.sim_profile = (block, time.monotonic())
                events = self.state.on_status(msg['status'])
            else:
                return
            self._publish(events, origin)

    def on_connection(self, connected: bool, reason: str | None) -> None:
        if connected and self.launcher is not None and self.state.source == LIVE:
            self.launcher.mark_connected()
        with self.lock:
            changed = connected != self.state.sim_connected or not connected
            if changed and (connected or reason):
                self._publish(self.state.on_connection(connected, reason))

    def _on_fusion(self, result: dict, cloud: dict | None, acq: dict) -> None:
        wall = result.pop('_origin_wall', None) if result is not None else None     # profiling only (FusionWorker)
        received = result.pop('_received_wall', None) if result is not None else None
        origin = None if wall is None else dict(tag='fusion.scan_publish', start=wall, published=wall, received=received,
                                                paths={'fusion': 'fusion', 'fusion_cloud': 'fusion_cloud'})
        with self.lock:                                       # obsolete results are rejected under the state lock
            self._publish(self.state.on_fusion(result, cloud, acq), origin)
        # The alert goes out to whoever acts on it, and here that is the dispatch decision. Outside the
        # lock and on a thread of its own: source.control blocks until the simulator acks, and the
        # simulator spends a second or two building the physics and planning the route.
        self._maybe_dispatch_robot(result)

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
    ALLOWED_SUBSCRIPTION_KEYS = frozenset({'presentation', 'scans', 'rgb_streams', 'thermal_streams', 'robot'})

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
            for key in ('presentation', 'scans'):
                if key in sub and not isinstance(sub[key], bool):
                    return 400, dict(ok=False, error=f'subscriptions.{key} must be a boolean')
            for key in ('rgb_streams', 'thermal_streams'):
                names = sub.get(key)
                if names is not None and (not isinstance(names, list) or not all(isinstance(s, str) and s for s in names)):
                    return 400, dict(ok=False, error=f'subscriptions.{key} must be a list of non-empty strings or null')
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
                    robot=sub_spec.get('robot'),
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
                frame_streams = sorted(set(self.state.last_frames) | set(self.state._last_raw_frames))
                thermal = [s for s in frame_streams if self.state.devices.get(s) and self.state.devices[s].kind == 'thermal']
                rgb = [s for s in frame_streams if s != 'presentation' and s not in thermal]

                def newly_enabled(key: str, available: list) -> list:
                    """Streams this request turned on. A subscription of None means every stream of that kind."""
                    new, old = subs_out.get(key), prev[key]
                    if old is None:                       # already received every stream of this kind
                        return []
                    return [s for s in (available if new is None else new) if s not in old]

                for s in newly_enabled('rgb_streams', rgb) + newly_enabled('thermal_streams', thermal):
                    p = self.state.latest_frame_payload(s)
                    if p is not None:
                        client.push('frame', p)
            cur_budget = self.state.max_points_per_scan
        resp = dict(ok=True, removed_bg=self.removed_bg_requested, max_points_per_scan=cur_budget)
        if subs_out is not None:
            resp['subscriptions'] = subs_out
        return 200, resp

    def _maybe_dispatch_robot(self, result: dict | None) -> None:
        """Send the inspection robot out when fusion's alert says to. Never raises.

        This is the operator's decision taken automatically, and the gateway is where it belongs: the
        simulator must not dispatch on its own alert (it would be deciding something that is not its to
        decide -- the user's architecture, 2026-12-18), and fusion runs here rather than in the
        simulator, so this is the first place that both sees an alert and can send a command.

        Alerts arrive once per LiDAR scan while the cart is still passing, so `dispatch_once` keeps one
        cart to one dispatch. Dispatching mid-pass is deliberate: every instrument keeps recording
        through the mission, so the whole demonstration lands in one pass rather than two (user's
        decision, 2026-12-18).
        """
        if self.robot_trigger is None or not isinstance(result, dict):
            return
        alert = result.get('alert')
        if not alert:
            return
        from portal_core.robot import dispatch_once

        with self.lock:
            go, reason = dispatch_once(alert, self.robot_trigger,
                                       already_dispatched_pass=self._dispatched_pass)
            if not go:
                return
            busy = self._dispatch_thread is not None and self._dispatch_thread.is_alive()
            if busy:
                return
            # Claimed before the thread starts, so the next scan's alert does not dispatch again while
            # this one is still waiting for the simulator's ack.
            self._dispatched_pass = alert.get('pass_id')
            thread = threading.Thread(target=self._dispatch_robot, args=(alert, reason), daemon=True,
                                      name='robot-dispatch')
            self._dispatch_thread = thread
        logger.info('robot dispatch: %s (pass %s)', reason, alert.get('pass_id'))
        thread.start()

    def _dispatch_robot(self, alert: dict, reason: str) -> None:
        """Issue the mission command and broadcast its ack. Runs on its own thread; never raises."""
        request_id = f'auto-dispatch-{time.time_ns()}'
        try:
            result = self.source.control('mission', {'save': True}, request_id)
        except Exception as exc:  # noqa: BLE001 - a failed dispatch must not take the gateway down
            logger.warning('robot dispatch failed: %s: %s', type(exc).__name__, exc)
            with self.lock:
                # Let a later alert of this pass try again: nothing was dispatched.
                if self._dispatched_pass == alert.get('pass_id'):
                    self._dispatched_pass = None
            return
        if not result.get('ok'):
            logger.warning('robot dispatch rejected by the simulator: %s', result.get('error'))
            with self.lock:
                if self._dispatched_pass == alert.get('pass_id'):
                    self._dispatched_pass = None
        else:
            logger.info('robot dispatched for %s: %s', alert.get('pass_id'), reason)
        with self.lock:
            self._publish([('ack', result)])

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
            prof = profiling.get()
            if prof.enabled:
                st = health['gateway']
                prof.counter('gateway.queues', dict(browsers=st['browsers']['browsers'],
                                                    fusion_backlog=(st['fusion'] or {}).get('backlog', 0)), cat='gateway')
            self.maybe_publish_profile()

    # ---- 性能 page (viewer.profile_panel) -------------------------------------------------------------------------
    def profile_payload(self, now: float | None = None) -> dict | None:
        """'profile' event: the gateway's own rolling statistics and the simulator's latest snapshot (relayed as
        received), or None when neither process is profiling."""
        now = time.monotonic() if now is None else now
        session = profiling.current_session()
        live = live_stats.attach(session, self.profile_panel)
        sim = self.sim_profile
        if sim is not None and now - sim[1] > self.profile_panel.window_s + self.profile_panel.stale_after_s:
            sim = None                                       # older than any update it describes
        if live is None and sim is None:
            return None
        gw = None
        if live is not None:
            gw = dict(live.snapshot(), process='gateway')
            gw['segments'] = live_stats.latency_segments(gw['latency'])     # 端到端延迟 rows (computed here)
        return dict(recording=session is not None, session=None if session is None else session.session,
                    output=None if session is None else str(session.dir), window_s=self.profile_panel.window_s,
                    wall=time.time(), gateway=gw,
                    sim=None if sim is None else dict(sim[0], received_age_s=round(now - sim[1], 3)))

    def maybe_publish_profile(self, now: float | None = None) -> bool:
        now = time.monotonic() if now is None else now
        if self._last_profile_pub is not None and now - self._last_profile_pub < 1.0 / self.profile_panel.publish_hz:
            return False
        payload = self.profile_payload(now)
        if payload is None:
            return False
        self._last_profile_pub = now
        with self.lock:
            self._publish([('profile', payload)])
        return True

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
        session = profiling.current_session()
        return dict(enabled=True, schema=self.launch_schema, process=self.launcher.status(),
                    sim_connected=self.state.sim_connected if self.state.source == LIVE else None,
                    profiling=dict(recording=session is not None, session=None if session is None else session.session,
                                   output=None if session is None else str(session.dir)))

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
