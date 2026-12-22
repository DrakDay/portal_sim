"""The decision seat and its three occupants today: the rule, the operator, and a seat that never dispatches.

`decide(view)` returns a decision document (portal_core/inspection), or None when the answer will come later
from outside -- the operator pressing the button, later an agent working asynchronously. The host then waits
for it up to inspection.decision_timeout_s.
"""
from __future__ import annotations

from typing import Protocol

from portal_core.inspection import ACOUSTIC_MISSING, CONCLUDE, DECISION_SCHEMA, DISPATCH, THERMAL_MISSING


class Policy(Protocol):
    name: str

    def decide(self, view: dict) -> dict | None: ...


def conclude(rationale: str, summary: str, unresolved: list[str]) -> dict:
    return dict(schema=DECISION_SCHEMA, action=CONCLUDE, rationale=rationale,
                conclusion=dict(summary=summary, unresolved=unresolved))


def dispatch(rationale: str, *, waypoints: list[str], targets: list[str], question: str, completion: str) -> dict:
    return dict(schema=DECISION_SCHEMA, action=DISPATCH, rationale=rationale,
                request=dict(waypoints=waypoints, targets=targets, question=question, completion=completion))


def _label(finding: dict) -> str:
    value = '' if finding.get('value') is None else f" ({finding['value']} {finding['unit']})"
    return f"{finding['id']} {finding['type']} at {finding['location']}{value}"


def _question(finding: dict) -> str:
    asked = f"is {finding['type']} at {finding['location']}"
    if finding.get('unit') == 'dB':          # the robot carries cameras, no microphone
        return f'{asked} explained by visible damage or heat at the wheel or the bearing?'
    return f'{asked} confirmed by a closer look and a second thermal reading?'


def _gap_lines(view: dict) -> list[str]:
    return [f"gap: {g['detail']}" for g in view['gaps']]


def unresolved_lines(view: dict, why: str) -> list[str]:
    """Every finding, with why it stands, and every gap."""
    return [f'{_label(f)}: {why}' for f in view['findings']] + _gap_lines(view)


class RulePolicy:
    """The baseline seat, equal to the behaviour before the orchestrator: send the robot once whenever the
    gantry reported a defect, to every configured waypoint; conclude otherwise.

    It reads nothing an agent could not: the view alone. Its answers are deliberately plain, so an agent's
    can be compared against it on the same recording.
    """
    name = 'rule'

    def decide(self, view: dict) -> dict:
        findings, budget, caps = view['findings'], view['budget'], view['capabilities']
        if view['rejections'] and view['rejections'][-1]['round'] == view['round'] - 1:
            last = view['rejections'][-1]['reason']
            return conclude(f'the last request was refused ({last}); the rule has no alternative',
                            f'{len(findings)} finding(s); re-inspection refused: {last}',
                            unresolved_lines(view, f'not re-inspected ({last})'))
        if not findings:
            gaps = _gap_lines(view)
            summary = ('the gantry reported no defect' if not gaps else
                       'the gantry reported no defect, but the evidence is incomplete: health cannot be stated')
            kinds = {g['kind'] for g in view['gaps']}
            unknown = [what for kind, what in ((THERMAL_MISSING, 'temperature'), (ACOUSTIC_MISSING, 'sound'))
                       if kind in kinds]
            if unknown:
                summary = (f"no defect was reported, but {' and '.join(unknown)} is unknown for at least part of the "
                           'cart: health cannot be stated')
            return conclude('no finding to re-inspect', summary, gaps)
        if view['history']:
            last = view['history'][-1]['outcome'] or {}
            shots = ', '.join(f"{wp}: {len(names)} image(s)" for wp, names in sorted((last.get('captures') or {})
                                                                                      .items())) or 'no image'
            summary = (f"{len(findings)} finding(s) from the gantry; re-inspection {last.get('state')} ({shots}); "
                       'the images are not processed by perception, so the findings stand as the gantry made them')
            return conclude('re-inspection done; nothing left the rule can do',
                            summary, unresolved_lines(view, 'not confirmed by re-inspection'))
        waypoints = [w['id'] for w in caps.get('waypoints') or []]
        if budget['missions_left'] <= 0 or not caps.get('robot_enabled') or not waypoints:
            why = ('no mission budget' if budget['missions_left'] <= 0 else
                   'the robot is not enabled' if not caps.get('robot_enabled') else 'no waypoint configured')
            return conclude(f'a defect was reported but the robot cannot go: {why}',
                            f'{len(findings)} finding(s); not re-inspected ({why})',
                            unresolved_lines(view, f'not re-inspected ({why})'))
        targets = [f['id'] for f in findings]
        question = '; '.join(_question(f) for f in findings)
        return dispatch(f"{len(findings)} defect(s) reported by the gantry: {', '.join(_label(f) for f in findings)}",
                        waypoints=waypoints, targets=targets, question=question,
                        completion='every waypoint photographed (RGB and thermal) or given up with a reason')


class OperatorPolicy:
    """manual: the operator answers from the interface; until then the inspection waits."""
    name = 'operator'

    def decide(self, view: dict) -> None:
        return None


class OffPolicy:
    """off: the robot is never sent; every inspection concludes on the gantry's findings."""
    name = 'off'

    def decide(self, view: dict) -> dict:
        findings = view['findings']
        return conclude('robot.mission.trigger is off', f'{len(findings)} finding(s); re-inspection is switched off',
                        unresolved_lines(view, 'not re-inspected (switched off)'))


def policy_for(trigger: str) -> Policy:
    """The seat's occupant for robot.mission.trigger."""
    seats = {'on_alert': RulePolicy, 'manual': OperatorPolicy, 'off': OffPolicy}
    if trigger not in seats:
        raise ValueError(f'robot.mission.trigger {trigger!r}: expected one of {sorted(seats)}')
    return seats[trigger]()


def operator_dispatch(view: dict, waypoints: list[str] | None = None) -> dict:
    """The decision the interface's dispatch button stands for: every configured waypoint unless it names some."""
    ids = waypoints or [w['id'] for w in view['capabilities'].get('waypoints') or []]
    return dispatch('the operator pressed dispatch', waypoints=ids, targets=[f['id'] for f in view['findings']],
                    question='operator-requested look at the parked cart',
                    completion='every waypoint photographed or given up with a reason')
