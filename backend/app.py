"""Gateway composition: one source (live or replay) -> GatewayState + FusionWorker -> BrowserHub; browser control ->
source.

One lock (self.lock) serialises every state mutation together with the broadcast of its events, and subscribe() takes a
browser's snapshot and registers its queue under the same lock. A browser therefore receives every event that happened
after its snapshot once: none twice (a replayed old meta would wipe valid cached samples), none missed.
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
from backend.subscriptions import SUBSCRIPTION_KEYS, newly_enabled, validate_subscription_request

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
                 free_camera: dict | None = None, robot_streams: list[str] | None = None):
        """free_camera: portal_core.live.control.free_camera_limits(presentation.free_camera); None rejects 'camera'.
        robot_streams: payload heads to report health for, from payload_streams(sensors.ptz)."""
        self.cfg, self.presets, self.instruments = viewer_cfg, presets, instruments
        self.free_camera = free_camera
        self.robot_streams = robot_streams
        self.state = GatewayState(source_kind, instruments, viewer_cfg=viewer_cfg, robot_streams=robot_streams)
        self.client_config: dict | None = None        # /api/config of the current source (set by the composer)
        self.replay_pass: str | None = None
        self._source_factory = None                   # (kind, pass, on_message, on_connection) -> (source, client_config)
        self._source_token = 0                        # callbacks of a replaced source are ignored
        self._switch_lock = threading.Lock()
        self.launcher = None                           # backend/sim_launcher.py SimLauncher (viewer.sim_launch)
        self.profile_history = None                    # backend/profile_history.py ProfileHistory (Performance page history)
        self.inspection_history = None                 # backend/inspection_history.py InspectionHistory
        self.launch_schema: dict | None = None
        self.hub = BrowserHub()
        self.lock = threading.RLock()
        self.source = None
        self.removed_bg_requested = False
        self.fusion = fusion_factory(self._on_fusion) if fusion_factory is not None and viewer_cfg.fusion.enabled else None
        # The inspection orchestrator's host (backend/inspection_host.py), attached by the composer with
        # attach_inspections(); None runs the gateway without inspections (tests, a viewer-only gateway).
        # It is only ever called OUTSIDE self.lock: it publishes through the lock from its own threads.
        self.inspections = None
        self.counts = dict(scans=0, frames=0, audio=0, status=0, meta=0, control=0)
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
                # `robot` travels with the probe: the robot's payload cameras are neither an instrument
                # nor the presentation camera, and the hub cannot tell them apart by stream name
                # (sim/liveview/mission_phase.py publishes them with instrument=False, robot=True).
                events = self.state.on_frame(msg, include_jpeg=self.hub.any_wants_frame(
                    stream, inst_flag, kind=entry.get('kind'), robot=bool(entry.get('robot'))))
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
            elif kind == 'audio':
                self.counts['audio'] += 1
                events = self.state.on_audio(msg)            # health only: the browser gets fusion's sound image
                if (self.fusion is not None and self.state.is_current(msg.get('acq'))
                        and msg.get('stream') in self.state.devices):
                    self.fusion.submit_audio(msg, msg['acq'])
            elif kind == 'status':
                self.counts['status'] += 1
                block = msg['status'].pop('profile', None)       # Performance page data travels in 'profile' events only
                if isinstance(block, dict):
                    self.sim_profile = (block, time.monotonic())
                events = self.state.on_status(msg['status'])
            else:
                return
            self._publish(events, origin)
        if kind == 'status' and self.inspections is not None:
            self.inspections.on_status(msg['status'])

    def on_connection(self, connected: bool, reason: str | None) -> None:
        if connected and self.launcher is not None and self.state.source == LIVE:
            self.launcher.mark_connected()
        with self.lock:
            changed = connected != self.state.sim_connected or not connected
            if changed and (connected or reason):
                self._publish(self.state.on_connection(connected, reason))
        if not connected and self.inspections is not None and self.state.source == LIVE:
            self.inspections.on_disconnect(reason)

    def _on_fusion(self, result: dict, cloud: dict | None, acq: dict) -> None:
        wall = result.pop('_origin_wall', None) if result is not None else None     # profiling only (FusionWorker)
        received = result.pop('_received_wall', None) if result is not None else None
        origin = None if wall is None else dict(tag='fusion.scan_publish', start=wall, published=wall, received=received,
                                                paths={'fusion': 'fusion', 'fusion_cloud': 'fusion_cloud'})
        with self.lock:                                       # obsolete results are rejected under the state lock
            current = self.state.is_current(acq)
            self._publish(self.state.on_fusion(result, cloud, acq), origin)
        # Perception's output goes to the orchestrator, which decides when the sealed window has been
        # judged (backend/inspection_host.py). Outside the lock: the host publishes through it.
        if current and self.inspections is not None:
            self.inspections.on_fusion(result)

    def publish_event(self, kind: str, payload) -> None:
        """Broadcast one event under the state lock (the inspection host's acks and summaries)."""
        with self.lock:
            self._publish([(kind, payload)])

    def attach_inspections(self, host) -> None:
        """Attach the orchestrator's host; from now on every pass of a live source is an inspection."""
        self.inspections = host

    # ---- browser ---------------------------------------------------------------------------------------------------
    def subscribe(self):
        """(snapshot, client) taken atomically: the client's queue holds only the events after the snapshot."""
        with self.lock:
            client = self.hub.connect()
            snap = self.state.snapshot()
            snap['client_id'] = client.client_id
            snap['gateway'] = self.stats()
            return snap, client

    ALLOWED_DISPLAY_KEYS = frozenset({'removed_bg', 'max_points_per_scan', 'client_id', 'subscriptions'})
    ALLOWED_SUBSCRIPTION_KEYS = SUBSCRIPTION_KEYS      # backend/subscriptions.py; kept as an alias

    def _validate_display_body(self, body: dict) -> str | None:
        """Why this POST /api/display body cannot be applied, or None when it can.

        The messages are the ones the API returned before Commit 4.1 (2026-12-20) word for word; the
        subscription half now comes from backend/subscriptions.py, so the gateway and the hub cannot
        disagree about which keys exist.
        """
        if not isinstance(body, dict) or not body:
            return 'expected non-empty JSON object with display options'
        unknown = sorted(set(body) - self.ALLOWED_DISPLAY_KEYS)
        if unknown:
            return f'unknown display option(s): {", ".join(unknown)}'
        if 'removed_bg' in body and not isinstance(body['removed_bg'], bool):
            return 'removed_bg must be a boolean'
        if 'max_points_per_scan' in body:
            val = body['max_points_per_scan']
            lo = int(self.cfg.browser.min_points_per_scan)
            hi = int(self.cfg.browser.max_points_per_scan_cap)
            if type(val) is not int or not (lo <= val <= hi):
                return f'max_points_per_scan must be an integer in [{lo}, {hi}]'
        if 'client_id' in body and 'subscriptions' not in body:
            return 'client_id requires subscriptions'
        if 'subscriptions' in body:
            cid = body.get('client_id')
            if not isinstance(cid, str) or not cid:
                return 'subscriptions requires a non-empty string client_id'
            return validate_subscription_request(body['subscriptions'])
        return None

    def set_display_options(self, body: dict) -> tuple[int, dict]:
        """Update display-only gateway preferences & per-client SSE stream subscriptions (never alters fusion)."""
        error = self._validate_display_body(body)
        if error is not None:
            return 400, dict(ok=False, error=error)
        sub_spec = body.get('subscriptions')
        client_id = body.get('client_id') if sub_spec is not None else None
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
                for s in (newly_enabled('rgb_streams', rgb, subs_out, prev)
                          + newly_enabled('thermal_streams', thermal, subs_out, prev)):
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
        if cmd.cmd == 'mission' and self.inspections is not None:
            # The dispatch button is the operator answering the decision seat, checked like any answer
            # (budget, parked cart, live source). It never reaches the simulator around the orchestrator.
            result = dict(self.inspections.operator_request(cmd.args), id=request_id)
            with self.lock:
                self._publish([('ack', result)])
            return (200 if result.get('ok') else 409), result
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
        # `robot` and `fusion.previews_dropped` are here because the L2 acceptance of 2026-12-20 could not
        # read either at runtime: RobotDispatcher.stats() was written but never called, so a replay refusing
        # to dispatch (refused_not_live) and the sealed gantry's intercepted previews (previews_dropped)
        # could only be shown from unit tests. Diagnostics, not an API contract.
        return dict(counts=dict(self.counts), browsers=self.hub.stats(), rejected_obsolete=dict(self.state.rejected),
                    inspection=None if self.inspections is None else self.inspections.stats(),
                    fusion=None if f is None else dict(processed=f.processed, backlog=f.backlog(), errors=f.errors,
                                                       # getattr: `fusion` is duck-typed, and a stand-in
                                                       # that only relays need not count previews.
                                                       previews_dropped=getattr(f, 'previews_dropped', 0),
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
            if self.inspections is not None:
                self.inspections.tick()

    # ---- Performance page (viewer.profile_panel) -------------------------------------------------------------------------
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
            gw['segments'] = live_stats.latency_segments(gw['latency'])     # End-to-end delay rows (computed here)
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
                self.state = GatewayState(kind, self.instruments, viewer_cfg=self.cfg,
                                          robot_streams=self.robot_streams)
                self.client_config, self.replay_pass = client_config, (pass_name if kind == REPLAY else None)
                self.removed_bg_requested = False
                self._publish([('source', dict(source=kind, replay_pass=self.replay_pass))])
            self.source = source
            if self.inspections is not None:
                # An open inspection belongs to the old source; the host aborts it with the reason.
                self.inspections.switch_source(kind)
            source.start()
            if kind == REPLAY:
                self.on_connection(True, None)
        logger.info('source switched to %s%s', kind, f' {pass_name}' if pass_name else '')
        return 200, dict(ok=True, source=kind, replay_pass=self.replay_pass)

    # ---- live simulator process (viewer Start / Stop) -----------------------------------------------------------------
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
