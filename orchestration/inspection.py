"""One inspection, from the gantry window to the archived report: a state machine with no I/O.

Every method takes one event and returns the actions it implies; the host (backend/inspection_host.py) carries
them out. Nothing here waits, writes, sends or reads a clock, so each path of AMIP §17 is a plain unit test.

    recording --cart_stopped / window_closed--> awaiting_perception --perception--> awaiting_decision
    awaiting_decision --answer: dispatch, allowed--> mission --mission_finished/refused--> awaiting_decision
    awaiting_decision --answer: conclude, or rounds exhausted, or timeout--> archived
    any open state --abort--> aborted

The decision seat says what it wants; this object decides whether it may be done (AMIP §8): the budget, the
cart being parked, the source being live, the robot and the waypoints existing. A refused request goes back to
the seat with the reason, and the number of rounds is bounded, so every inspection reaches exactly one end.

Actions (tuples, first element the kind):
    ('ask', view)                 put this view to the decision seat
    ('dispatch', request)         send the robot: request['waypoints'], as the seat asked
    ('log', entry)                append one entry to the inspection's decision log
    ('archive', report)           the inspection is over; write the report
"""
from __future__ import annotations

from portal_core.inspection.contracts import (CONCLUDE, DISPATCH, REPORT_SCHEMA, VIEW_SCHEMA, ContractError,
                                              validate_decision, validate_report, validate_view)

from orchestration import view as view_parts

RECORDING = 'recording'
AWAITING_PERCEPTION = 'awaiting_perception'
AWAITING_DECISION = 'awaiting_decision'
MISSION = 'mission'
ARCHIVED = 'archived'
ABORTED = 'aborted'
OPEN = (RECORDING, AWAITING_PERCEPTION, AWAITING_DECISION, MISSION)

LIVE = 'live'
NOT_PERCEIVED = 're-inspection images are not processed by perception; they do not change any finding'
NOT_KEPT = 'the images were not kept: nobody can examine them afterwards'
NO_IMAGE = 'no image was obtained'
LIMITATIONS = (view_parts.CONFIDENCE_DEFINITION,
               'measurement and association confidence are not computed; severity is unknown',
               NOT_PERCEIVED)


class Inspection:
    def __init__(self, *, inspection_id: str, pass_id: str, source: str, limits, capabilities: dict,
                 started_wall: float):
        """limits: InspectionConfig (max_missions, max_policy_calls, max_thermal_missing_share).
        capabilities: what the robot can do,
        {'robot_enabled', 'payload', 'waypoints': [{'id', ...}]}, shown to the seat as is."""
        self.inspection_id, self.pass_id, self.source = inspection_id, pass_id, source
        self.max_missions, self.max_calls = int(limits.max_missions), int(limits.max_policy_calls)
        self.max_thermal_missing_share = float(limits.max_thermal_missing_share)
        self.capabilities = capabilities
        self.state = RECORDING
        self.times = dict(clock='physics, s since the pass origin; *_wall keys are Unix wall seconds',
                          started_wall=started_wall, cart_stopped_t=None, sealed_t=None, perception_through_t=None,
                          archived_wall=None)
        self.coverage: dict | None = None
        self.alert = self.sidecar = None
        self.caught_up = False
        self.findings: list[dict] = []
        self.gaps: list[dict] = []
        self.calls = 0                       # views put to the seat
        self.missions: list[dict] = []       # one entry per dispatch the orchestrator allowed
        self.rejections: list[dict] = []     # requests the orchestrator refused, with the reason
        self.rounds: list[dict] = []         # round, decision, verdict -- the report's record of each decision
        self.pending: dict | None = None     # the view awaiting an answer
        self.end_reason: str | None = None
        self.conclusion: dict | None = None
        self.report: dict | None = None

    # ---- events from the simulator ----------------------------------------------------------------------------
    def cart_stopped(self, t: float) -> list:
        """The cart reached its parking position (the scene plan's end), at pass-clock time t."""
        if self.times['cart_stopped_t'] is None:
            self.times['cart_stopped_t'] = float(t)
        return []

    def window_closed(self, t: float, coverage: dict | None) -> list:
        """The gantry window closed at t and its recording is sealed. Perception is awaited next."""
        if self.state != RECORDING:
            return []
        self.times['sealed_t'] = float(t)
        self.coverage = coverage
        self.state = AWAITING_PERCEPTION
        return []

    # ---- perception ---------------------------------------------------------------------------------------------
    def perception(self, *, alert: dict | None, sidecar: dict | None, through_t: float | None,
                   caught_up: bool, thermal: dict | None = None, acoustic: dict | None = None) -> list:
        """Fusion has reached the seal time (or the wait ran out): form the first judgement's view."""
        if self.state != AWAITING_PERCEPTION:
            return []
        self.alert, self.sidecar, self.caught_up = alert, sidecar, bool(caught_up)
        self.times['perception_through_t'] = through_t
        self.findings = view_parts.findings(alert, sidecar)
        self.gaps = view_parts.gaps(alert=alert, sidecar=sidecar, caught_up=caught_up, through_t=through_t,
                                    sealed_t=self.times['sealed_t'], coverage=self.coverage, thermal=thermal,
                                    max_thermal_missing_share=self.max_thermal_missing_share, acoustic=acoustic)
        return self._ask()

    # ---- the decision seat --------------------------------------------------------------------------------------
    def answer(self, decision, *, by: str) -> list:
        """The seat's answer to the pending view. `by` names the seat (rule, operator, agent id) for the log."""
        if self.state != AWAITING_DECISION:
            return [('log', dict(kind='late_answer', by=by, decision=decision,
                                 note=f'arrived in state {self.state}; ignored'))]
        round_no = self.pending['round']
        try:
            validate_decision(decision)
        except ContractError as exc:
            return self._refuse(decision, round_no, by, f'malformed decision: {exc}')
        if decision['action'] == CONCLUDE:
            entry = self._round(round_no, by, decision, dict(accepted=True, outcome='concluded'))
            return [entry] + self._archive(ARCHIVED, 'the decision seat concluded', decision['conclusion'])
        reason = self._dispatch_refusal(decision['request'])
        if reason is not None:
            return self._refuse(decision, round_no, by, reason)
        self.state = MISSION
        self.missions.append(dict(n=len(self.missions) + 1, round=round_no, request=decision['request'],
                                  outcome=None))
        entry = self._round(round_no, by, decision, dict(accepted=True, outcome='dispatched',
                                                         mission=len(self.missions)))
        return [entry, ('dispatch', decision['request'])]

    def decision_timed_out(self) -> list:
        """The seat did not answer in time. Concluded, with the question recorded as unanswered."""
        if self.state != AWAITING_DECISION:
            return []
        self.rounds.append(dict(round=self.pending['round'], by=None, decision=None,
                                verdict=dict(accepted=False, outcome='no answer before the decision timeout')))
        return self._archive(ARCHIVED, 'the decision seat did not answer in time', self._default_conclusion(
            'no decision was made in time'))

    # ---- the robot ---------------------------------------------------------------------------------------------
    def mission_refused(self, reason: str) -> list:
        """The simulator would not start the mission it was sent. Back to the seat (AMIP §14)."""
        if self.state != MISSION:
            return []
        self.missions[-1]['outcome'] = dict(state='refused_by_simulator', failure=reason, waypoints={},
                                            captures={}, evidence_obtained=False, perception=NO_IMAGE)
        self.state = AWAITING_DECISION
        return self._ask()

    def mission_finished(self, summary: dict) -> list:
        """The robot is home (or gave up). Its outcome joins the history and the seat is asked again."""
        if self.state != MISSION:
            return []
        # {waypoint: {camera: what the simulator says of the photograph}}; a camera that reports an error took none.
        shots = {wp: {k: v for k, v in (taken or {}).items() if k != 'error' and not (isinstance(v, dict) and 'error' in v)}
                 for wp, taken in (summary.get('captures') or {}).items()}
        captures = {wp: sorted(taken) for wp, taken in shots.items()}
        # Coming home and bringing evidence are different things (AMIP §9 "到达观察点与取得有效证据分别记录"):
        # a mission whose every waypoint timed out still "finished".
        # The robot reports `captured` for having stood there and tried; without an image that is a failed capture, and a
        # seat told both would have to guess which is true.
        waypoints = {wp: 'capture_failed' if outcome == 'captured' and not captures.get(wp) else outcome
                     for wp, outcome in (summary.get('outcomes') or {}).items()}
        images = {wp: {k: v['path'] for k, v in taken.items() if isinstance(v, dict) and v.get('path')} for wp, taken in shots.items()}
        kept = any(captures.values()) and all(len(images[wp]) == len(taken) for wp, taken in captures.items())
        self.missions[-1]['images'] = images           # relative to the runs root; for the report, not for the seat
        meaning = NOT_PERCEIVED if kept else f'{NOT_PERCEIVED}; {NOT_KEPT}'
        self.missions[-1]['outcome'] = dict(
            state='finished' if summary.get('finished') and not summary.get('failure') else 'failed',
            failure=summary.get('failure'), waypoints=waypoints, captures=captures,
            evidence_obtained=any(captures.values()), recording_errors=list(summary.get('acquisition_errors') or []),
            images_kept=kept, perception=meaning if any(captures.values()) else NO_IMAGE)
        self.state = AWAITING_DECISION
        return self._ask()

    # ---- ending early ------------------------------------------------------------------------------------------
    def abort(self, reason: str) -> list:
        """The pass was reset, the simulator went away, or the source changed. Recorded, never retried."""
        if self.state not in OPEN:
            return []
        return self._archive(ABORTED, reason, self._default_conclusion(f'aborted: {reason}'))

    # ---- internals ---------------------------------------------------------------------------------------------
    def _ask(self) -> list:
        if self.calls >= self.max_calls:
            return self._archive(ARCHIVED, f'decision rounds exhausted ({self.max_calls})',
                                 self._default_conclusion('the decision rounds ran out'))
        self.calls += 1
        self.state = AWAITING_DECISION
        self.pending = self.view(round_no=self.calls - 1)
        return [('ask', self.pending)]

    def view(self, *, round_no: int) -> dict:
        used = len(self.missions)
        doc = dict(
            schema=VIEW_SCHEMA, inspection_id=self.inspection_id, pass_id=self.pass_id, source=self.source,
            round=round_no,
            cart=dict(stopped_t=self.times['cart_stopped_t'], sealed_t=self.times['sealed_t'],
                      parked=self.times['cart_stopped_t'] is not None),
            perception=dict(through_t=self.times['perception_through_t'], caught_up=self.caught_up),
            findings=self.findings, gaps=self.gaps, capabilities=self.capabilities,
            budget=dict(missions_max=self.max_missions, missions_used=used,
                        missions_left=max(0, self.max_missions - used),
                        decision_rounds_left=self.max_calls - self.calls),
            history=[{k: v for k, v in m.items() if k != 'images'} for m in self.missions], rejections=list(self.rejections))
        validate_view(doc)
        return doc

    def _dispatch_refusal(self, request: dict) -> str | None:
        """Why this request may not be carried out, or None. Checked in the order an operator would ask."""
        if self.source != LIVE:
            return f'source is {self.source}: there is no robot to send'
        if not self.capabilities.get('robot_enabled'):
            return 'the robot is not enabled'
        if len(self.missions) >= self.max_missions:
            return f'mission budget used ({len(self.missions)} of {self.max_missions})'
        if self.times['cart_stopped_t'] is None:
            return 'the cart has not been reported parked'
        known = {w['id'] for w in self.capabilities.get('waypoints') or []}
        unknown = [w for w in request['waypoints'] if w not in known]
        if unknown:
            return f'unknown waypoint(s) {unknown}; available {sorted(known)}'
        if len(set(request['waypoints'])) != len(request['waypoints']):
            return f"a waypoint is requested twice: {request['waypoints']}"
        ids = [f['id'] for f in self.findings]
        unknown = [t for t in request['targets'] if t not in ids]
        if unknown:
            return f'unknown target(s) {unknown}; findings {ids}'
        return None

    def _refuse(self, decision, round_no: int, by: str, reason: str) -> list:
        self.rejections.append(dict(round=round_no, by=by, reason=reason))
        entry = self._round(round_no, by, decision, dict(accepted=False, outcome='refused', reason=reason))
        return [entry] + self._ask()

    def _round(self, round_no: int, by: str, decision, verdict: dict) -> tuple:
        self.rounds.append(dict(round=round_no, by=by, decision=decision, verdict=verdict))
        self.pending = None
        return ('log', dict(kind='round', round=round_no, by=by, decision=decision, verdict=verdict))

    def _default_conclusion(self, why: str) -> dict:
        unresolved = [f"{f['id']} {f['type']} at {f['location']}: not confirmed ({why})" for f in self.findings]
        unresolved += [f"gap: {g['detail']}" for g in self.gaps]
        return dict(summary=f'{len(self.findings)} finding(s); {why}', unresolved=unresolved)

    def _archive(self, state: str, reason: str, conclusion: dict) -> list:
        self.state, self.end_reason, self.conclusion, self.pending = state, reason, conclusion, None
        self.report = dict(
            schema=REPORT_SCHEMA, inspection_id=self.inspection_id, pass_id=self.pass_id, source=self.source,
            state=state, end_reason=reason, times=dict(self.times),
            # The judgement the report rests on. Initial and final are the same findings until re-inspection
            # images reach perception (AMIP §9 keeps both; today they cannot differ).
            findings=dict(initial=self.findings, final=self.findings, gaps=self.gaps),
            rounds=list(self.rounds), missions=[dict(m) for m in self.missions], conclusion=conclusion,
            limitations=list(LIMITATIONS))
        validate_report(self.report)
        return [('archive', self.report)]

    def finish_wall(self, wall: float) -> None:
        """Stamp the archive time; the host calls it when it writes the report."""
        self.times['archived_wall'] = wall
        if self.report is not None:
            self.report['times'] = dict(self.times)
