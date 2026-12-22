"""The agent's seat: one question to a language model per view, one decision back.

The model judges; this module keeps the facts. It answers a small JSON object (ANSWER_KEYS), and the decision
document is assembled here: every finding and every gap of the view is listed as unresolved whatever the model wrote,
because nothing after the gantry changes a finding yet. The orchestrator then checks the request like any other
seat's (budget, robot, waypoints, targets).

When the model fails, takes longer than `timeout_s`, answers something unusable, or has had MAX_REFUSED requests refused,
the rule answers instead and the rationale says so, starting with FALLBACK.

No model client lives here: `ask(system, prompt) -> str` is handed in, so this module does no network I/O.
"""
from __future__ import annotations

import json
import logging
import queue
import threading
from typing import Callable

from decision.policy import RulePolicy, conclude, dispatch, unresolved_lines
from portal_core.inspection import CONCLUDE, DISPATCH, ContractError, validate_decision

logger = logging.getLogger(__name__)

FALLBACK = 'answered by the rule, not the agent'
MAX_REFUSED = 2                  # after this many refused requests in one inspection the rule takes over
# action -> the fields of the model's answer, all required, no others.
ANSWER_KEYS = {DISPATCH: ('action', 'rationale', 'waypoints', 'targets', 'question', 'completion'),
               CONCLUDE: ('action', 'rationale', 'summary', 'open_points')}

SYSTEM = """You decide on re-inspection for a gantry that inspects rail carts. The cart has passed the gantry and is \
parked. You read one JSON view and answer with one JSON object and nothing else.

Either send the robot:
{"action": "dispatch", "rationale": "...", "waypoints": ["<id>"], "targets": ["<finding id>"], "question": "...", \
"completion": "..."}
or end the inspection:
{"action": "conclude", "rationale": "...", "summary": "...", "open_points": ["..."]}

How to judge:
- Send the robot only to waypoints that can add evidence about a finding or a gap. `capabilities.waypoints[].covers` \
lists what each camera sees there, as <component>@<location>. Heat needs `thermal`; visible damage needs `rgb`.
- A finding at an axle (component `axle`) may come from the bearing or the wheel of that axle end; consider both.
- The robot has cameras and no microphone. It cannot repeat a sound measurement.
- When no waypoint covers a part you would want to see, name it as <component>@<location> in open_points when you \
conclude.
- `budget.missions_left` is how often the robot may still go. One mission can visit several waypoints. `rejections` lists your refused requests and why; do not \
repeat them. If `source` is not "live" there is no robot to send.
- `history[].outcome.captures` lists the images obtained per waypoint; an empty list means none, and then say so. \
Images that were obtained have not been examined by anybody. They neither confirm nor clear a finding; do not claim either. When `history[].outcome.saved` is false they were not \
kept: say so, and do not ask anybody to review them.
- A gap means unknown, never healthy. Use only facts in the view. defect_confidence is not a probability.
"""


class AnswerError(ValueError):
    """The model's answer cannot be used. The message says why."""


class AgentPolicy:
    name = 'agent'

    def __init__(self, ask: Callable[[str, str], str], *, timeout_s: float):
        """timeout_s must be shorter than inspection.decision_timeout_s, or the host gives up before the rule answers."""
        self._model, self._timeout_s, self._rule = ask, float(timeout_s), RulePolicy()

    def decide(self, view: dict) -> dict:
        refused = len(view['rejections'])
        if refused >= MAX_REFUSED:
            return self._fall_back(view, f'{refused} requests were refused')
        try:
            return decision_from(self._ask(json.dumps(view, ensure_ascii=False)), view)
        except Exception as exc:  # noqa: BLE001 - whatever a model client raises, the inspection still needs an answer
            logger.warning('agent seat: no usable answer, the rule answers', exc_info=True)
            return self._fall_back(view, f'{type(exc).__name__}: {exc}')

    def _ask(self, prompt: str) -> str:
        """The model's answer, or its exception, or TimeoutError. A call that hangs is left behind on its thread."""
        box: queue.Queue = queue.Queue(maxsize=1)

        def call():
            try:
                box.put((self._model(SYSTEM, prompt), None))
            except Exception as exc:  # noqa: BLE001 - raised again on the asking thread
                box.put((None, exc))
        threading.Thread(target=call, daemon=True, name='agent-model').start()
        try:
            answer, error = box.get(timeout=self._timeout_s)
        except queue.Empty:
            raise TimeoutError(f'no answer within {self._timeout_s:g} s') from None
        if error is not None:
            raise error
        return answer

    def _fall_back(self, view: dict, why: str) -> dict:
        # The rule concludes on seeing a refusal, taking it for its own. Up to MAX_REFUSED they are the agent's, so the
        # rule gets its one try; a further one is the rule's.
        seen = view if len(view['rejections']) > MAX_REFUSED else dict(view, rejections=[])
        decision = self._rule.decide(seen)
        return dict(decision, rationale=f"{FALLBACK} ({why}): {decision['rationale']}")


def _missing_images(view: dict) -> list[str]:
    """Over all missions: the requested waypoints that brought back no image, and images that were not kept."""
    not_kept = [f"mission {m['n']}: its images were not kept (the pass is not saved)" for m in view['history']
                if m['outcome'] and any(m['outcome'].get('captures', {}).values()) and not m['outcome'].get('saved')]
    return not_kept + [f"mission {m['n']}, {wp}: no image was obtained" for m in view['history'] if m['outcome']
            for wp in m['request'].get('waypoints', []) if not m['outcome'].get('captures', {}).get(wp)]


def decision_from(text: str, view: dict) -> dict:
    """The decision document for a model's answer to this view; AnswerError when it cannot be used."""
    try:
        answer = json.loads(text)
    except (TypeError, ValueError) as exc:
        raise AnswerError(f'not JSON: {exc}') from exc
    action = answer.get('action') if isinstance(answer, dict) else None
    if action not in (DISPATCH, CONCLUDE):
        raise AnswerError(f'action must be {DISPATCH!r} or {CONCLUDE!r}')
    if set(answer) != set(ANSWER_KEYS[action]):
        raise AnswerError(f'{action} needs exactly {list(ANSWER_KEYS[action])}, got {sorted(answer)}')
    if action == DISPATCH:
        decision = dispatch(answer['rationale'], waypoints=answer['waypoints'], targets=answer['targets'],
                            question=answer['question'], completion=answer['completion'])
    else:
        if not isinstance(answer['open_points'], list):
            raise AnswerError('open_points must be a list')
        decision = conclude(answer['rationale'], answer['summary'],
                            unresolved_lines(view, 'not confirmed') + _missing_images(view) + answer['open_points'])
    try:
        validate_decision(decision)
    except ContractError as exc:
        raise AnswerError(str(exc)) from exc
    return decision
