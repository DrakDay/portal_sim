"""Orchestration (AMIP §7-§8): one inspection from the gantry window to the archived report.

Pure: the state machine (inspection.py) and the view it shows the decision seat (view.py). No Isaac Sim, no
fusion, no truth, no I/O. The backend hosts it (backend/inspection_host.py) and carries out its actions.
"""
from orchestration.inspection import (ABORTED, ARCHIVED, AWAITING_DECISION, AWAITING_PERCEPTION, MISSION, OPEN,
                                      RECORDING, Inspection)

__all__ = ['ABORTED', 'ARCHIVED', 'AWAITING_DECISION', 'AWAITING_PERCEPTION', 'MISSION', 'OPEN', 'RECORDING',
           'Inspection']
