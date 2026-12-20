"""Decision-level fusion (M4 thin slice, 2026-12-15): candidate anomalies -> Alert JSON.

Input is fusion's own output only (a candidate anomaly with its nominal-part association and evidence streams); no
truth, labels or injected defect parameters. Today every candidate is a thermal hotspot, which is why the parameter
is still called `hotspots` and `hotspot_cfg` -- renaming them would reach into every caller for no gain. What the
rules below actually require of a candidate is `CANDIDATE_KEYS`: an id, a part name, a statistic, the temperature it
had to exceed, and the streams that observed it. A second modality producing those is decided on by the same rules,
with no edit here.

Rules come from config/fusion/fusion.yaml `decision`:

  * a hotspot whose associated part name is <component>_<axle>_<side> and whose component has a rule becomes a defect
    {type, component, location: axle_<axle>_<side>, confidence, evidence};
  * hotspots without a part, with an unparsable part name or with a component without a rule are not reported (abstain);
    they are listed with the reason in the diagnostics sidecar;
  * several hotspots on the same (type, location) are one defect (the highest score; evidence is the union);
  * a rule's `requires` modality must be among the evidence streams (temperature evidence for overheating);
  * evidence lists the streams that observed the hotspot's voxels (thermal cameras that measured them and LiDARs that
    located them; SENSOR_FUSION §5 step 5).

Score (`confidence` in the contract) is NOT a probability. It is the apparent excess of the hotspot's median statistic
over the temperature it had to exceed, scaled by `score.full_excess_c` and clipped to [0, 1]:
    threshold_c = min(abs_threshold_c, t_reference_c + apparent_rise_c)
    score       = clip((t_stat_c - threshold_c) / full_excess_c, 0, 1)
"""
from __future__ import annotations

import re

PART_NAME = re.compile(r'(?P<component>[a-z]+)_(?P<axle>\d+)_(?P<side>left|right)')
ALERT_KEYS = ('pass_id', 'cart_id', 'timestamp', 'defects')
DEFECT_KEYS = ('type', 'component', 'location', 'confidence', 'evidence')

# What the RULES need from a candidate anomaly, whatever modality produced it: who it is, which part it
# sits on, how far past its threshold it reached, and who saw it. Nothing here is thermal-specific
# except the units.
CANDIDATE_KEYS = ('id', 'part', 't_stat_c', 't_reference_c', 'evidence')
# What the DIAGNOSTICS sidecar reports beside them. A candidate without these is still decided on; the
# sidecar simply records None, because a diagnostic that is merely absent must not cost a real defect
# its alert. A thermal hotspot always carries all three.
DETAIL_KEYS = ('t_peak_c', 'delta_c', 'n_voxels')


def missing_candidate_keys(candidate: dict) -> list[str]:
    """Which of CANDIDATE_KEYS a candidate does not carry; empty when the rules can be applied to it.

    `part` may legitimately be None (no nominal part within range), so presence is what is checked, not
    truthiness: a candidate whose part is missing abstains with a reason, which is different from a
    candidate the rules cannot read at all.
    """
    return [k for k in CANDIDATE_KEYS if k not in candidate]


def hotspot_threshold_c(hotspot: dict, hotspot_cfg: dict) -> float:
    """Temperature the candidate had to exceed (fusion/thermal/hotspots.py detect_hotspots: abs OR relative rule)."""
    return min(float(hotspot_cfg['abs_threshold_c']),
               float(hotspot['t_reference_c']) + float(hotspot_cfg['apparent_rise_c']))


def hotspot_score(hotspot: dict, hotspot_cfg: dict, full_excess_c: float) -> tuple[float, float]:
    """(score in [0, 1], excess_c) of one hotspot; see the module docstring."""
    excess = float(hotspot['t_stat_c']) - hotspot_threshold_c(hotspot, hotspot_cfg)
    return min(1.0, max(0.0, excess / float(full_excess_c))), excess


def decide(hotspots: list[dict], *, pass_id: str, timestamp: float, decision_cfg: dict, hotspot_cfg: dict,
           modalities: dict[str, str]) -> tuple[dict, dict]:
    """Alert JSON (contract ALERT_KEYS / DEFECT_KEYS) and a diagnostics sidecar for one cart.

    modalities: stream id -> instrument type ('thermal', 'lidar', ...) from the run manifest devices.
    timestamp: simulation time (s, pass clock) of the fused state the decision is based on."""
    rules = {r['component']: r for r in decision_cfg['rules']}
    full_excess = float(decision_cfg['score']['full_excess_c'])
    min_score = float(decision_cfg['min_score'])
    best: dict[tuple[str, str], dict] = {}
    abstained = []
    for h in hotspots:
        # A candidate the rules cannot read abstains with a reason rather than failing the pass. It was
        # previously a KeyError on the first missing field, which would have cost every LATER candidate
        # its decision too -- including ones that were perfectly readable.
        incomplete = missing_candidate_keys(h)
        if incomplete:
            abstained.append(dict(hotspot=h.get('id'), part=h.get('part'),
                                  reason=f'candidate is missing {incomplete}'))
            continue
        part = h.get('part')
        m = PART_NAME.fullmatch(part) if isinstance(part, str) else None
        if m is None:
            abstained.append(dict(hotspot=h['id'], part=part, reason='no part' if part is None else 'part name'))
            continue
        rule = rules.get(m['component'])
        if rule is None:
            abstained.append(dict(hotspot=h['id'], part=part, reason='no rule for component'))
            continue
        streams = sorted(set((h.get('evidence') or {}).get('streams') or []))
        if not any(modalities.get(s) == rule['requires'] for s in streams):
            abstained.append(dict(hotspot=h['id'], part=part, reason=f"no {rule['requires']} evidence"))
            continue
        score, excess = hotspot_score(h, hotspot_cfg, full_excess)
        if score < min_score:
            abstained.append(dict(hotspot=h['id'], part=part, reason='score below min_score', score=score))
            continue
        location = f"axle_{int(m['axle'])}_{m['side']}"
        key = (rule['type'], location)
        ev = (h.get('evidence') or {})
        detail = dict(hotspot_ids=[h['id']], part=part, part_candidates=[c['name'] for c in h.get('part_candidates') or []],
                      score=score, excess_c=excess, t_stat_c=float(h['t_stat_c']),
                      t_peak_c=None if h.get('t_peak_c') is None else float(h['t_peak_c']),
                      delta_c=None if h.get('delta_c') is None else float(h['delta_c']),
                      n_voxels=None if h.get('n_voxels') is None else int(h['n_voxels']),
                      t_first=float(ev.get('t_first', 0.0)), t_last=float(ev.get('t_last', 0.0)), streams=streams)
        cur = best.get(key)
        if cur is None:
            best[key] = dict(type=rule['type'], component=m['component'], location=location, detail=detail)
            continue
        merged = sorted(set(cur['detail']['streams']) | set(streams))
        ids = cur['detail']['hotspot_ids'] + [h['id']]
        if score > cur['detail']['score']:
            cur['detail'] = detail
        cur['detail']['streams'], cur['detail']['hotspot_ids'] = merged, sorted(ids)
    ordered = sorted(best.values(), key=lambda d: (-d['detail']['score'], d['type'], d['location']))
    defects = [dict(type=d['type'], component=d['component'], location=d['location'],
                    confidence=round(d['detail']['score'], 4), evidence=d['detail']['streams']) for d in ordered]
    alert = dict(pass_id=pass_id, cart_id=decision_cfg['cart_id_format'].format(pass_id=pass_id, index=0),
                 timestamp=float(timestamp), defects=defects)
    sidecar = dict(score_definition='clip((t_stat_c - min(abs_threshold_c, t_reference_c + apparent_rise_c)) '
                                    f'/ {full_excess:g}, 0, 1); not a probability',
                   defects=[dict(type=d['type'], location=d['location'], **d['detail']) for d in ordered],
                   abstained=abstained, hotspots=len(hotspots))
    return alert, sidecar


def validate_alert(alert: dict) -> None:
    """Contract check of one Alert JSON (PROJECT_SPEC 告警输出)."""
    if set(alert) != set(ALERT_KEYS):
        raise ValueError(f'alert: expected keys {ALERT_KEYS}, got {sorted(alert)}')
    for d in alert['defects']:
        if set(d) != set(DEFECT_KEYS):
            raise ValueError(f'alert defect: expected keys {DEFECT_KEYS}, got {sorted(d)}')
        if not 0.0 <= d['confidence'] <= 1.0:
            raise ValueError('alert defect: confidence outside [0, 1]')
        if not d['evidence']:
            raise ValueError('alert defect: empty evidence')
