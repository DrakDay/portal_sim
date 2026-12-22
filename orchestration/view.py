"""What the decision seat is shown: findings and gaps built from perception's output, nothing else.

Perception (fusion/) hands over its Alert JSON and the alert's diagnostics sidecar; both are its own output and
neither contains truth. This module turns them into the view's `findings` and `gaps` (portal_core/inspection).
It never reads a recording, the simulator or a label.
"""
from __future__ import annotations

from portal_core.inspection.contracts import ACOUSTIC_MISSING, THERMAL_MISSING

UNCALIBRATED = 'not computed'
SEVERITY_UNKNOWN = 'unknown'
CONFIDENCE_DEFINITION = ('defect_confidence is the alert score: how far the measured value (median temperature, or '
                         'sound level) exceeds its detection threshold, scaled and clipped to [0, 1]. It is not a '
                         'probability.')


def findings(alert: dict | None, sidecar: dict | None) -> list[dict]:
    """One finding per alert defect, with the measured value and the threshold it crossed.

    The alert says what and where; the sidecar says how hot or how loud and over which interval, keyed by the same
    (type, location). A defect with no sidecar entry keeps None for those, rather than inventing them.
    """
    if not alert:
        return []
    detail = {(d.get('type'), d.get('location')): d for d in (sidecar or {}).get('defects') or []}
    out = []
    for i, defect in enumerate(alert.get('defects') or []):
        d = detail.get((defect['type'], defect['location']), {})
        value, threshold, unit = _measured(d)
        out.append(dict(
            id=f'f{i + 1}', type=defect['type'], component=defect['component'], location=defect['location'],
            value=value, threshold=threshold, unit=unit,
            defect_confidence=defect['confidence'],
            measurement_confidence=UNCALIBRATED, association_confidence=UNCALIBRATED,
            severity=SEVERITY_UNKNOWN,
            evidence=dict(streams=list(defect['evidence']), part=d.get('part'),
                          part_candidates=d.get('part_candidates') or [],
                          t_first=d.get('t_first'), t_last=d.get('t_last'),
                          alert_timestamp=alert.get('timestamp'))))
    return out


def _measured(detail: dict) -> tuple[float | None, float | None, str | None]:
    """(value, threshold, unit) of one sidecar entry."""
    for key, excess_key, unit in (('t_stat_c', 'excess_c', 'C'), ('level_db', 'excess_db', 'dB')):
        value, excess = detail.get(key), detail.get(excess_key)
        if value is not None:
            return round(float(value), 2), None if excess is None else round(float(value) - float(excess), 2), unit
    return None, None, None


def gaps(*, alert: dict | None, sidecar: dict | None, caught_up: bool, through_t: float | None,
         sealed_t: float | None, coverage: dict | None, thermal: dict | None = None,
         max_thermal_missing_share: float = 0.0, acoustic: dict | None = None) -> list[dict]:
    """What the seat should know is missing, each with a kind and a sentence. Empty when nothing is.

    A missing piece is stated, never silently read as "nothing found" (AMIP §14: a failed check is not a
    normal result).

    thermal: per thermal camera {scans, with_frame, newest_t}, fusion's own count. A camera whose share of scans
    without a frame exceeds max_thermal_missing_share, or that scans still waited for, leaves its side's
    temperature unknown.

    acoustic: per array, the axle ends it measured and did not, fusion's own coverage.
    """
    out = []
    if not caught_up:
        out.append(dict(kind='perception_incomplete',
                        detail=f'fusion had reached t={through_t} s of a window sealed at t={sealed_t} s when the '
                               'wait ran out; anything after that was not judged'))
    if alert is None:
        out.append(dict(kind='no_perception_output',
                        detail='perception produced no alert document for this pass (fusion off, no scan fused, '
                               'or the decision stage disabled); absence of findings is not evidence of health'))
    for item in (sidecar or {}).get('abstained') or []:
        out.append(dict(kind='unattributed_candidate',
                        detail=f"candidate {item.get('hotspot')} on part {item.get('part')!r} was not reported: "
                               f"{item.get('reason')}"))
    if alert is not None:                 # with no output at all, no_perception_output already says it
        out += _thermal_gaps(thermal, max_thermal_missing_share) + _acoustic_gaps(acoustic)
    for stream, scans in sorted((coverage or {}).get('scans_published', {}).items()):
        if not scans:
            out.append(dict(kind='stream_silent', detail=f'{stream} delivered no scan inside the window'))
    return out


def _acoustic_gaps(acoustic: dict | None) -> list[dict]:
    if not acoustic:
        return [dict(kind=ACOUSTIC_MISSING, detail='sound unknown: no acoustic array took part in fusion')]
    out = []
    for stream, c in sorted(acoustic.items()):
        if c['unmeasured'] or c.get('waiting'):
            what = f"no measurement of {', '.join(c['unmeasured'])}" if c['unmeasured'] else 'its last blocks are missing'
            last = 'it delivered nothing' if c.get('newest_t') is None else f"its newest block ends at t={c['newest_t']:.2f} s"
            out.append(dict(kind=ACOUSTIC_MISSING, detail=f"sound unknown for {stream}: {what}; {c['missing']} block(s) "
                                                          f'lost, {last}'))
    return out


def _thermal_gaps(thermal: dict | None, max_missing_share: float) -> list[dict]:
    if not thermal:
        return [dict(kind=THERMAL_MISSING, detail='temperature unknown: no thermal camera took part in fusion')]
    out = []
    for stream, c in sorted(thermal.items()):
        scans, missing = c['scans'], c['scans'] - c['with_frame']
        if not scans:
            out.append(dict(kind=THERMAL_MISSING, detail=f'temperature unknown for {stream}: no scan was mapped'))
        elif missing / scans > max_missing_share or c.get('waiting'):
            newest = c.get('newest_t')
            waiting = f", {c['waiting']} of them still waiting when the wait ran out" if c.get('waiting') else ''
            last = 'it delivered no frame' if newest is None else f'its newest frame is from t={newest:.2f} s'
            out.append(dict(kind=THERMAL_MISSING,
                            detail=f'temperature unknown for {stream}: {missing} of {scans} scans had no thermal '
                                   f'frame{waiting}; {last}'))
    return out
