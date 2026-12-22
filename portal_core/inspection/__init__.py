"""The inspection contracts: what the decision seat reads, what it answers, and the archived report.

Pure JSON-shaped dicts, checked where they cross a boundary. The decision seat (`decision/`) may be a rule, an
operator or an agent; it sees only these shapes, never fusion internals, the simulator or truth. The orchestrator
(`orchestration/`) builds the view, checks every answer and writes the report. AMIP system design §8-§9.
"""
from portal_core.inspection.contracts import (
    ACOUSTIC_MISSING,
    CONCLUDE,
    ContractError,
    DECISION_SCHEMA,
    DISPATCH,
    REPORT_SCHEMA,
    THERMAL_MISSING,
    VIEW_SCHEMA,
    inspection_id_for,
    validate_decision,
    validate_report,
    validate_view,
)

__all__ = ['ACOUSTIC_MISSING', 'CONCLUDE', 'ContractError', 'DECISION_SCHEMA', 'DISPATCH', 'REPORT_SCHEMA',
           'THERMAL_MISSING', 'VIEW_SCHEMA', 'inspection_id_for', 'validate_decision', 'validate_report', 'validate_view']
