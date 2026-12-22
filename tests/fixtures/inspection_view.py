"""An inspection view as the orchestrator puts it to a decision seat."""
from __future__ import annotations

from portal_core.inspection import VIEW_SCHEMA


def view(*, findings=1, missions_left=1, history=(), rejections=(), round_no=0, gaps=()):
    return dict(schema=VIEW_SCHEMA, inspection_id='insp_1', pass_id='pass_1', source='live', round=round_no,
                cart=dict(stopped_t=6.4, sealed_t=7.4, parked=True), perception=dict(through_t=7.4, caught_up=True),
                findings=[dict(id=f'f{i + 1}', type='bearing_overheat', component='bearing',
                               location=f'axle_{i + 1}_left', value=70.7, threshold=38.7, unit='C', defect_confidence=1.0,
                               measurement_confidence='not computed', association_confidence='not computed',
                               severity='unknown', evidence={}) for i in range(findings)],
                gaps=list(gaps), capabilities=dict(robot_enabled=True, payload='ptz',
                                                   waypoints=[{'id': 'wp_1'}, {'id': 'wp_2'}]),
                budget=dict(missions_max=1, missions_used=1 - missions_left, missions_left=missions_left,
                            decision_rounds_left=3),
                history=list(history), rejections=list(rejections))
