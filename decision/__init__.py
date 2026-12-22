"""Decision (AMIP §8): the seat that reads an inspection view and answers dispatch or conclude.

The seat is replaceable. `policy_for(trigger)` picks today's occupant from robot.mission.trigger: the rule
(`on_alert`), the operator (`manual`), or a seat that never dispatches (`off`). An agent takes the same seat
(`AgentPolicy`, not selectable by configuration until it has a model client): it reads only the view (portal_core/inspection) and answers a decision document; the
orchestrator checks every answer, so a seat can propose but never bypass the budget or the robot's limits.
"""
from decision.agent import AgentPolicy
from decision.policy import OffPolicy, OperatorPolicy, Policy, RulePolicy, operator_dispatch, policy_for

__all__ = ['AgentPolicy', 'OffPolicy', 'OperatorPolicy', 'Policy', 'RulePolicy', 'operator_dispatch', 'policy_for']
