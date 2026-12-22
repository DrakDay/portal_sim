"""Decision (AMIP §8): the seat that reads an inspection view and answers dispatch or conclude.

The seat is replaceable. robot.mission.trigger picks the occupant. `policy_for(trigger)` builds those that need nothing else: the rule
(`on_alert`), the operator (`manual`), or a seat that never dispatches (`off`). An agent takes the same seat
(`agent`: `AgentPolicy`, built by backend/__main__.py, which owns the model client): it reads only the view (portal_core/inspection) and answers a decision document; the
orchestrator checks every answer, so a seat can propose but never bypass the budget or the robot's limits.
"""
from decision.agent import AgentPolicy
from decision.policy import OffPolicy, OperatorPolicy, Policy, RulePolicy, operator_dispatch, policy_for

__all__ = ['AgentPolicy', 'OffPolicy', 'OperatorPolicy', 'Policy', 'RulePolicy', 'operator_dispatch', 'policy_for']
