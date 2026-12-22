"""Shapes of the inspection view, the policy decision and the inspection report, and their checks.

Three documents cross the decision seat's boundary, and each is plain JSON so an agent can read and write it:

* **view** (orchestrator -> seat): what the gantry found, what is missing, what the robot can do, how much budget
  is left, and what happened on earlier rounds. Built from perception's output only.
* **decision** (seat -> orchestrator): dispatch the robot with a request, or conclude. Checked strictly, because
  the seat may be an agent: an answer that does not parse is refused with the reason, never guessed at.
* **report** (orchestrator -> disk): every round's view reference, decision and verdict, the missions, the
  conclusion and its limits. One per inspection, whatever the outcome.

Times in a view are on the pass's physics clock (s since the pass origin) unless the key ends in `_wall`.
"""
from __future__ import annotations

VIEW_SCHEMA = 'portal_sim.inspection_view/2'
DECISION_SCHEMA = 'portal_sim.policy_decision/1'
REPORT_SCHEMA = 'portal_sim.inspection_report/2'

DISPATCH = 'dispatch'
CONCLUDE = 'conclude'
ACTIONS = (DISPATCH, CONCLUDE)

# Gap kind: a side's temperature was not measured, so no finding there means unknown, not healthy.
THERMAL_MISSING = 'thermal_missing'
# Gap kind: the sound of an axle end was not measured; the same reading.
ACOUSTIC_MISSING = 'acoustic_missing'

VIEW_KEYS = ('schema', 'inspection_id', 'pass_id', 'source', 'round', 'cart', 'perception', 'findings', 'gaps',
             'capabilities', 'budget', 'history', 'rejections')
# value and threshold are in `unit`: 'C' for heat, 'dB' (SPL at 1 m) for sound.
FINDING_KEYS = ('id', 'type', 'component', 'location', 'value', 'threshold', 'unit', 'defect_confidence',
                'measurement_confidence', 'association_confidence', 'severity', 'evidence')
DECISION_KEYS = {DISPATCH: ('schema', 'action', 'rationale', 'request'),
                 CONCLUDE: ('schema', 'action', 'rationale', 'conclusion')}
REQUEST_KEYS = ('waypoints', 'targets', 'question', 'completion')
CONCLUSION_KEYS = ('summary', 'unresolved')
REPORT_KEYS = ('schema', 'inspection_id', 'pass_id', 'source', 'state', 'end_reason', 'times', 'findings',
               'rounds', 'missions', 'conclusion', 'limitations')
REPORT_STATES = ('archived', 'aborted')


def inspection_id_for(pass_id: str) -> str:
    """The inspection of a pass; also the name of its directory, which the gateway and the simulator both write to."""
    return f"insp_{pass_id.removeprefix('pass_')}"


class ContractError(ValueError):
    """A document does not have the shape its schema promises. The message says which field and why."""


def _keys(doc, expected, what: str) -> None:
    if not isinstance(doc, dict):
        raise ContractError(f'{what}: expected an object, got {type(doc).__name__}')
    missing = [k for k in expected if k not in doc]
    extra = sorted(set(doc) - set(expected))
    if missing or extra:
        raise ContractError(f'{what}: missing {missing}, unexpected {extra}' if missing and extra else
                            f'{what}: missing {missing}' if missing else f'{what}: unexpected {extra}')


def _text(value, what: str) -> None:
    if not isinstance(value, str) or not value.strip():
        raise ContractError(f'{what}: expected a non-empty string')


def _string_list(value, what: str, *, allow_empty: bool) -> None:
    if not isinstance(value, list) or not all(isinstance(v, str) and v for v in value):
        raise ContractError(f'{what}: expected a list of non-empty strings')
    if not allow_empty and not value:
        raise ContractError(f'{what}: expected at least one entry')


def validate_view(view: dict) -> None:
    """The orchestrator's own output; checked so a builder bug fails where it is made, not in the seat."""
    _keys(view, VIEW_KEYS, 'view')
    if view['schema'] != VIEW_SCHEMA:
        raise ContractError(f"view: schema {view['schema']!r}, expected {VIEW_SCHEMA!r}")
    for i, finding in enumerate(view['findings']):
        _keys(finding, FINDING_KEYS, f'view.findings[{i}]')
    if not isinstance(view['round'], int) or view['round'] < 0:
        raise ContractError('view.round: expected a non-negative integer')


def validate_decision(decision) -> None:
    """Strict: the seat may be an agent, and a malformed answer is refused with this message, not repaired."""
    if not isinstance(decision, dict):
        raise ContractError(f'decision: expected an object, got {type(decision).__name__}')
    action = decision.get('action')
    if action not in ACTIONS:
        raise ContractError(f'decision.action: expected one of {list(ACTIONS)}, got {action!r}')
    _keys(decision, DECISION_KEYS[action], 'decision')
    if decision['schema'] != DECISION_SCHEMA:
        raise ContractError(f"decision.schema: {decision['schema']!r}, expected {DECISION_SCHEMA!r}")
    _text(decision['rationale'], 'decision.rationale')
    if action == DISPATCH:
        request = decision['request']
        _keys(request, REQUEST_KEYS, 'decision.request')
        _string_list(request['waypoints'], 'decision.request.waypoints', allow_empty=False)
        _string_list(request['targets'], 'decision.request.targets', allow_empty=True)
        _text(request['question'], 'decision.request.question')
        _text(request['completion'], 'decision.request.completion')
    else:
        conclusion = decision['conclusion']
        _keys(conclusion, CONCLUSION_KEYS, 'decision.conclusion')
        _text(conclusion['summary'], 'decision.conclusion.summary')
        _string_list(conclusion['unresolved'], 'decision.conclusion.unresolved', allow_empty=True)


def validate_report(report: dict) -> None:
    _keys(report, REPORT_KEYS, 'report')
    if report['schema'] != REPORT_SCHEMA:
        raise ContractError(f"report: schema {report['schema']!r}, expected {REPORT_SCHEMA!r}")
    if report['state'] not in REPORT_STATES:
        raise ContractError(f"report.state: expected one of {list(REPORT_STATES)}, got {report['state']!r}")
    _text(report['end_reason'], 'report.end_reason')
    _keys(report['conclusion'], CONCLUSION_KEYS, 'report.conclusion')
