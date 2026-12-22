"""Hosting the inspection orchestrator in the gateway: events in, actions carried out.

The gateway is the one process that sees both what the simulator reports (status, with the pass's lifecycle) and
what perception concludes (fusion results), so the orchestrator (orchestration/) runs here. This module owns no
inspection logic: it turns the simulator's lifecycle level into events, decides when perception has caught up
with the sealed window, asks the decision seat (decision/), sends the robot, and writes the record.

It replaces backend/robot_dispatch.py (2026-12-21). That module dispatched on the first alert of every pass,
while the cart was still passing; now the seat is asked once the window is sealed and perception has reached the
seal time, and the orchestrator checks every request against the budget and the robot's limits (AMIP §8, §10).

Written per inspection, under runtime.runs_root / inspection.output_dir / <inspection_id>/:
    decisions.jsonl   every view put to the seat and every round's decision and verdict, in order
    report.json       the archived report (portal_core/inspection REPORT_SCHEMA)
    images/           the robot's photographs, written by the simulator when the pass itself is not saved
All are small and written whether or not the pass itself is saved (a saved pass keeps its photographs in robot/).

Nothing here raises into the gateway: a failure is logged and, where it concerns the inspection, ends it with the
reason (AMIP §14), because a gateway that dies on a robot command takes the demonstration with it.
"""
from __future__ import annotations

import json
import logging
import math
import threading
import time
from pathlib import Path

from decision import Policy, operator_dispatch
from orchestration import AWAITING_DECISION, AWAITING_PERCEPTION, MISSION, OPEN, RECORDING, Inspection
from portal_core.inspection import inspection_id_for

from backend.state import LIVE

logger = logging.getLogger(__name__)


def capabilities(robot_cfg) -> dict:
    """What the robot can do, as the seat sees it. A waypoint whose coverage is not configured says so."""
    return dict(robot_enabled=bool(robot_cfg.enabled), payload=robot_cfg.payload,
                waypoints=[dict(id=w.id, position_xyz_m=list(w.position_xyz_m), yaw_deg=w.yaw_deg,
                                covers=dict(rgb=list(w.covers.rgb), thermal=list(w.covers.thermal))
                                if w.covers else 'not configured') for w in robot_cfg.waypoints])


def last_boundary(t: float, period: float | None) -> float:
    """The last scan boundary at or before t on the pass clock (scans end on multiples of the period)."""
    if not period:
        return t
    return math.floor(t / period + 1e-6) * period


class InspectionHost:
    def __init__(self, *, limits, policy: Policy, capabilities: dict, output_root: Path, control, publish,
                 lidar_streams, source: str = LIVE, clock=time.monotonic, wall=time.time):
        """limits: InspectionConfig. policy: the decision seat's occupant. control(cmd, args, id) reaches
        the simulator; publish(kind, payload) broadcasts to the browsers; lidar_streams() gives {stream: scan period s}
        for the LiDARs whose fused results must reach the seal."""
        self.limits, self.caps, self.root = limits, capabilities, Path(output_root)
        self.policy = policy
        self._control, self._publish, self._lidar_streams = control, publish, lidar_streams
        self.source, self._clock, self._wall = source, clock, wall
        self.lock = threading.RLock()
        self.current: Inspection | None = None
        self.done_passes: set[str] = set()       # an archived pass is never inspected twice
        self.missions_seen = 0                   # lifecycle.missions_finished already handed over
        self.saving = False                      # the pass's own choice, followed by its missions
        self.reached: dict[str, float] = {}      # LiDAR stream -> latest fused t_end
        # Every fused result of the current pass (t_end, evidence_t, alert, sidecar, thermal, acoustic). The judgement takes
        # the newest one whose evidence ends at or before the seal when it is made, so a result that arrives
        # before the seal is reported cannot leak in, and heat or sound that arrives late for a scan before it still counts.
        self.results: list[dict] = []
        self.catchup_deadline: float | None = None
        self.decision_deadline: float | None = None
        self.reports = 0
        self.last_report: str | None = None
        self.errors = 0

    # ---- inbound ---------------------------------------------------------------------------------------------------
    def on_status(self, status: dict) -> None:
        """One simulator status. Its `lifecycle` block is a level; this turns its changes into events."""
        lc = status.get('lifecycle')
        with self.lock:
            self.saving = bool(status.get('saving'))
            cur = self.current
            if cur is not None and cur.state in OPEN and (lc is None or lc.get('pass_id') != cur.pass_id):
                self._run(cur.abort('the pass ended before the inspection did (reset, a new pass, or shutdown)'))
                cur = self.current
            if lc is None or not lc.get('pass_id') or lc['pass_id'] in self.done_passes:
                return
            if cur is None or cur.pass_id != lc['pass_id']:
                cur = self._open(lc)
            if lc.get('cart_stopped_t') is not None:
                cur.cart_stopped(lc['cart_stopped_t'])
            if lc.get('window_closed_t') is not None and cur.state == RECORDING:
                self._run(cur.window_closed(lc['window_closed_t'], lc.get('coverage')))
                self.catchup_deadline = self._clock() + self.limits.perception_catchup_timeout_s
                self._try_perception()
            if lc.get('missions_finished', 0) > self.missions_seen:
                self.missions_seen = lc['missions_finished']
                self._run(cur.mission_finished(lc.get('last_mission') or {}))

    def on_fusion(self, result: dict | None) -> None:
        """One fused result of the current acquisition: track how far each LiDAR has reached."""
        if not isinstance(result, dict) or result.get('t_end') is None:
            return
        with self.lock:
            cur = self.current
            if cur is None or cur.state not in (RECORDING, AWAITING_PERCEPTION):
                return
            alert = result.get('alert')
            if alert and alert.get('pass_id') not in (None, cur.pass_id):
                return                                 # a late result of the previous pass
            t_end = float(result['t_end'])
            stream = result.get('stream')
            self.reached[stream] = max(t_end, self.reached.get(stream, float('-inf')))
            evidence_t = result.get('evidence_t')
            self.results.append(dict(t_end=t_end, evidence_t=t_end if evidence_t is None else float(evidence_t),
                                     alert=alert, sidecar=result.get('alert_diagnostics'),
                                     thermal=result.get('thermal_alignment'),
                                     acoustic=result.get('acoustic_coverage')))
            self._try_perception()

    def operator_request(self, args: dict) -> dict:
        """The interface's dispatch button: the operator answering the seat's pending question."""
        with self.lock:
            cur = self.current
            if self.policy.name != 'operator':
                # The button answers the operator's seat only. Under the rule or `off` it would be a second
                # occupant overriding the configured one (Codex review 2026-12-21).
                return dict(ok=False, cmd='mission', error=f'the decision seat is {self.policy.name}; the button '
                                                           'answers only the operator seat (robot.mission.trigger: '
                                                           'manual)')
            if cur is None or cur.state != AWAITING_DECISION:
                state = 'no inspection' if cur is None else f'inspection {cur.inspection_id} is {cur.state}'
                return dict(ok=False, cmd='mission', error=f'nothing is waiting for a decision ({state})')
            actions = cur.answer(operator_dispatch(cur.pending, args.get('waypoints')), by='operator')
            accepted = any(a[0] == 'dispatch' for a in actions)
            reason = None if accepted else (cur.rejections[-1]['reason'] if cur.rejections else cur.end_reason)
            self._run(actions)
            return dict(ok=accepted, cmd='mission', inspection_id=cur.inspection_id,
                        **({} if accepted else dict(error=f'refused: {reason}')))

    def on_disconnect(self, reason: str | None) -> None:
        """The simulator went away: an open inspection can no longer hear its window close or its robot return."""
        with self.lock:
            if self.current is not None and self.current.state in OPEN:
                self._run(self.current.abort(f'the simulator disconnected ({reason or "no reason given"})'))

    def switch_source(self, source: str) -> None:
        with self.lock:
            self.source = source
            if self.current is not None and self.current.state in OPEN:
                self._run(self.current.abort(f'the gateway switched its source to {source}'))

    def tick(self) -> None:
        """Called periodically (the gateway's health loop): the two waits that end by time."""
        with self.lock:
            cur, now = self.current, self._clock()
            if cur is None:
                return
            if cur.state == AWAITING_PERCEPTION and self.catchup_deadline is not None and now >= self.catchup_deadline:
                self._perceive(caught_up=self._lidars_reached())      # only heat or sound missing: said by its own gap
            elif cur.state == AWAITING_DECISION and self.decision_deadline is not None and now >= self.decision_deadline:
                self._run(cur.decision_timed_out())

    # ---- internals -------------------------------------------------------------------------------------------------
    def _open(self, lc: dict) -> Inspection:
        pass_id = lc['pass_id']
        insp = Inspection(inspection_id=inspection_id_for(pass_id), pass_id=pass_id,
                          source=self.source, limits=self.limits, capabilities=self.caps, started_wall=self._wall())
        self.current, self.missions_seen = insp, int(lc.get('missions_finished', 0))
        self.reached, self.results, self.catchup_deadline, self.decision_deadline = {}, [], None, None
        self._log(insp, dict(kind='opened', pass_id=pass_id, seat=self.policy.name, source=self.source))
        self._announce(insp)
        return insp

    def _try_perception(self) -> None:
        cur = self.current
        if cur is None or cur.state != AWAITING_PERCEPTION:
            return
        # Caught up = every LiDAR's fused results reach its last scan boundary at or before the seal. Not the
        # seal itself: the scan in flight at the seal ends one period later, after the pass has stopped
        # delivering, so waiting for it ran out the whole timeout on every pass (insp_20261221_065228:
        # fused to 7.7 s, sealed at 7.77 s, 10 Hz LiDAR).
        # The boundary is computed, not approximated as seal - period: a seal exactly on a boundary needs that
        # boundary's scan too (Codex review 2026-12-21).
        # And no scan may still wait for a thermal frame: one held back until after the stop belongs to this
        # window (AMIP §17), and so does a sound block. A dead camera or array is waited for until the timeout,
        # then named in the gaps.
        judged = self._judged()
        if self._lidars_reached() and not any(c.get('waiting') for kind in ('thermal', 'acoustic')
                                              for c in (judged.get(kind) or {}).values()):
            self._perceive(caught_up=True)

    def _lidars_reached(self) -> bool:
        streams, sealed = self._lidar_streams() or {}, self.current.times['sealed_t']
        return bool(streams) and all(self.reached.get(s, float('-inf')) >= last_boundary(sealed, period) - 1e-6
                                     for s, period in streams.items())

    def _judged(self) -> dict:
        """The result the judgement rests on; {} when none is inside the window. Of equal t_end the later one,
        which is the same scan's result sent again after late thermal was mapped."""
        sealed = self.current.times['sealed_t']
        before = [(r['t_end'], i) for i, r in enumerate(self.results) if r['evidence_t'] <= sealed + 1e-9]
        return self.results[max(before)[1]] if before else {}

    def _perceive(self, *, caught_up: bool) -> None:
        cur, r = self.current, self._judged()
        through_t = min(r['t_end'], cur.times['sealed_t']) if r else None
        self._run(cur.perception(alert=r.get('alert'), sidecar=r.get('sidecar'), through_t=through_t,
                                 caught_up=caught_up, thermal=r.get('thermal'), acoustic=r.get('acoustic')))

    def _run(self, actions: list) -> None:
        """Carry out the orchestrator's actions in order. Caller holds the lock."""
        insp = self.current
        for kind, payload in actions:
            try:
                if kind == 'log':
                    self._log(insp, payload)
                elif kind == 'ask':
                    self._log(insp, dict(kind='view', view=payload))
                    self.decision_deadline = self._clock() + self.limits.decision_timeout_s
                    threading.Thread(target=self._ask, args=(insp, payload), daemon=True,
                                     name='decision-seat').start()
                elif kind == 'dispatch':
                    self.decision_deadline = None
                    threading.Thread(target=self._dispatch, args=(insp, payload), daemon=True,
                                     name='inspection-dispatch').start()
                elif kind == 'archive':
                    self._archive(insp, payload)
            except Exception:  # noqa: BLE001 - the gateway must survive a failed action
                self.errors += 1
                logger.exception('inspection %s: carrying out %s failed', insp.inspection_id, kind)
        self._announce(insp)

    def _ask(self, insp: Inspection, view: dict) -> None:
        """Put the view to the seat on a thread of its own: a seat may take its time (an agent)."""
        try:
            # A copy: the seat must not be able to edit what the orchestrator checks its answer against.
            decision = self.policy.decide(json.loads(json.dumps(view, default=str)))
        except Exception as exc:  # noqa: BLE001 - a broken seat is a malformed answer, refused with the reason
            logger.exception('decision seat %s failed', self.policy.name)
            decision = dict(error=f'{type(exc).__name__}: {exc}')
        if decision is None:
            logger.info('inspection %s: waiting for the %s to answer (up to %g s)', insp.inspection_id,
                        self.policy.name, self.limits.decision_timeout_s)
            return
        with self.lock:
            if self.current is insp:
                self._run(insp.answer(decision, by=self.policy.name))

    def _dispatch(self, insp: Inspection, request: dict) -> None:
        """Send the robot as the seat asked. A refusal or a failure goes back to the orchestrator."""
        with self.lock:
            # Checked again at the moment of sending: a reset, a new pass or a source switch may have ended the
            # inspection since the orchestrator allowed this request (Codex review 2026-12-21).
            if self.current is not insp or insp.state != MISSION:
                logger.info('inspection %s: dispatch dropped, the inspection is %s', insp.inspection_id, insp.state)
                return
            args = dict(save=self.saving, waypoints=list(request['waypoints']))
        try:
            result = self._control('mission', args, f'inspection-{insp.inspection_id}-{time.time_ns()}')
            error = None if result.get('ok') else (result.get('error') or 'refused')
        except Exception as exc:  # noqa: BLE001 - reported to the orchestrator, not raised
            result, error = None, f'{type(exc).__name__}: {exc}'
        if result is not None:
            self._publish('ack', result)
        logger.info('inspection %s: dispatch %s', insp.inspection_id, 'sent' if error is None else f'failed: {error}')
        if error is not None:
            with self.lock:
                if self.current is insp:
                    self._run(insp.mission_refused(error))

    def _archive(self, insp: Inspection, report: dict) -> None:
        insp.finish_wall(self._wall())
        path = self._dir(insp) / 'report.json'
        tmp = path.with_suffix('.json.tmp')
        tmp.write_text(json.dumps(insp.report, indent=1, default=str), encoding='utf-8', newline='\n')
        tmp.replace(path)
        # Only once the report is on disk: a pass whose report failed to write is not marked inspected.
        self.done_passes.add(insp.pass_id)
        self.reports += 1
        self.last_report = str(path)
        self.decision_deadline = self.catchup_deadline = None
        logger.info('inspection %s %s: %s -> %s', insp.inspection_id, insp.state, insp.end_reason, path)

    def _log(self, insp: Inspection, entry: dict) -> None:
        with (self._dir(insp) / 'decisions.jsonl').open('a', encoding='utf-8', newline='\n') as f:
            f.write(json.dumps(dict(entry, wall=self._wall()), default=str) + '\n')

    def _dir(self, insp: Inspection) -> Path:
        d = self.root / insp.inspection_id
        d.mkdir(parents=True, exist_ok=True)
        return d

    def _announce(self, insp: Inspection | None) -> None:
        if insp is not None:
            self._publish('inspection', self.summary())

    def summary(self) -> dict | None:
        cur = self.current
        if cur is None:
            return None
        return dict(inspection_id=cur.inspection_id, pass_id=cur.pass_id, state=cur.state, seat=self.policy.name,
                    findings=len(cur.findings), missions=len(cur.missions), rejections=len(cur.rejections),
                    end_reason=cur.end_reason, conclusion=cur.conclusion)

    def stats(self) -> dict:
        """Diagnostics for /api/snapshot's `gateway` block and health; not an API contract."""
        return dict(seat=self.policy.name, source=self.source, current=self.summary(), reports=self.reports,
                    last_report=self.last_report, errors=self.errors)
