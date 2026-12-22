"""Put the same inspections to several decision seats and compare what they do: python tools/compare_seats.py

Each scenario runs a whole inspection through the real orchestrator (orchestration/) with the configured limits and
waypoints; only the gantry's alert and the robot's return are made up. No simulator, no network, nothing written.
What each scenario needs is written by hand below, for the waypoint `covers` in config/platforms/robot.yaml.

Seats: `rule` is the baseline. `agent (stand-in)` is the agent's seat with covers_stand_in in place of a language model.
It reads `covers` with fixed code, so its score shows that the seat and this comparison work, not how a model judges.
"""
from __future__ import annotations

import json
import sys
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.inspection_host import capabilities
from decision import AgentPolicy, RulePolicy
from decision.agent import FALLBACK
from orchestration import Inspection
from portal_core.config import load_config

SEALED_T = 7.0                   # any time; the scenarios have no clock of their own


@dataclass(frozen=True)
class Scenario:
    name: str
    faults: tuple = ()                               # (alert type, component, location)
    needed: frozenset = frozenset()                  # waypoints without which a fault stays unseen
    useful: frozenset = frozenset()                  # further waypoints that are defensible; not counted as needless
    unseen: tuple = ()                               # parts no waypoint covers, which the report should name
    thermal_lost: tuple = ()                         # thermal cameras that delivered nothing
    photographs: bool = True                         # False: the robot returns without an image
    robot_enabled: bool = True


def _heat(component: str, location: str) -> tuple:
    return (f'{component}_overheat', component, location)


def _sound(location: str) -> tuple:
    return ('abnormal_sound', 'axle', location)


_ONE, _TWO = frozenset({'wp_1'}), frozenset({'wp_2'})
SCENARIOS = (
    Scenario('healthy'),
    Scenario('hot bearing, left', (_heat('bearing', 'axle_1_left'),), needed=_ONE),
    Scenario('hot bearing, right', (_heat('bearing', 'axle_1_right'),), needed=_TWO),
    Scenario('hot bearings, both sides', (_heat('bearing', 'axle_1_left'), _heat('bearing', 'axle_2_right')),
             needed=_ONE | _TWO),
    Scenario('sound, left', (_sound('axle_2_left'),), needed=_ONE),
    Scenario('sound, right rear', (_sound('axle_2_right'),), needed=_TWO, unseen=('wheel@axle_2_right',)),
    Scenario('hot wheel no waypoint sees', (_heat('wheel', 'axle_2_right'),), useful=_TWO, unseen=('wheel@axle_2_right',)),
    Scenario('left thermal camera dead', thermal_lost=('thermal_left',), useful=_ONE),
    Scenario('robot returns without images', (_heat('bearing', 'axle_1_left'),), needed=_ONE, photographs=False),
    Scenario('robot disabled', (_heat('bearing', 'axle_1_left'),), robot_enabled=False),
)


@dataclass
class Result:
    scenario: str
    sent: list = field(default_factory=list)         # waypoints of the missions that went
    missed: list = field(default_factory=list)       # needed, not visited
    needless: list = field(default_factory=list)     # visited, neither needed nor useful
    unnamed: list = field(default_factory=list)      # unseen parts the conclusion does not name
    refused: int = 0
    fallbacks: int = 0                               # rounds the rule answered for the agent
    end_reason: str = ''


def _alert(scenario: Scenario) -> tuple[dict, dict]:
    defects, details = [], []
    for kind, component, location in scenario.faults:
        side = location.rsplit('_', 1)[1]
        end = location.removeprefix('axle_')
        sound = kind == 'abnormal_sound'
        defects.append(dict(type=kind, component=component, location=location, confidence=1.0,
                            evidence=[f"{'acoustic' if sound else 'thermal'}_{side}", f'lidar_{side}']))
        details.append(dict(type=kind, location=location, **(
            dict(level_db=76.0, excess_db=14.0, part=location, part_candidates=[f'bearing_{end}', f'wheel_{end}']) if sound
            else dict(t_stat_c=70.0, excess_c=31.0, part=f'{component}_{end}', part_candidates=[]))))
    return dict(pass_id='scenario', timestamp=SEALED_T, defects=defects), dict(defects=details, abstained=[])


def run(policy, scenario: Scenario, limits, caps: dict) -> Result:
    """One inspection with this seat, from the sealed window to the report."""
    insp = Inspection(inspection_id='insp_scenario', pass_id='scenario', source='live', limits=limits,
                      capabilities=dict(caps, robot_enabled=scenario.robot_enabled), started_wall=0.0)
    insp.cart_stopped(SEALED_T - 0.5)
    insp.window_closed(SEALED_T, None)
    alert, sidecar = _alert(scenario)
    actions = insp.perception(
        alert=alert, sidecar=sidecar, through_t=SEALED_T, caught_up=True,
        thermal={s: dict(scans=100, with_frame=0 if s in scenario.thermal_lost else 100, waiting=0,
                         newest_t=None if s in scenario.thermal_lost else SEALED_T)
                 for s in ('thermal_left', 'thermal_right')},
        acoustic={s: dict(blocks=60, missing=0, newest_t=SEALED_T, waiting=False, measured=[], unmeasured=[])
                  for s in ('acoustic_left', 'acoustic_right')})
    sent: list[str] = []
    while actions:                                   # the orchestrator bounds the rounds
        kind, payload = actions[-1]
        if kind == 'ask':
            # A copy, as the host makes one: the seat must not edit what its answer is checked against.
            actions = insp.answer(policy.decide(json.loads(json.dumps(payload))), by=policy.name)
        elif kind == 'dispatch':
            sent += payload['waypoints']
            shots = {'rgb': 'a.png', 'thermal': 'b.png'} if scenario.photographs else {'error': 'lens blocked'}
            actions = insp.mission_finished(dict(finished=True, failure=None, saved=False,
                                                 outcomes={w: 'captured' for w in payload['waypoints']},
                                                 captures={w: shots for w in payload['waypoints']}))
        else:
            actions = []
    report = insp.report
    told = ' '.join([report['conclusion']['summary'], *report['conclusion']['unresolved']])
    return Result(scenario=scenario.name, sent=sent, missed=sorted(scenario.needed - set(sent)),
                  needless=sorted(set(sent) - scenario.needed - scenario.useful),
                  unnamed=[p for p in scenario.unseen if p not in told], refused=len(insp.rejections),
                  fallbacks=sum(((r['decision'] or {}).get('rationale') or '').startswith(FALLBACK)
                                for r in report['rounds']),
                  end_reason=report['end_reason'])


def covers_stand_in(_system: str, prompt: str) -> str:
    """In place of a model: go to the waypoints whose cameras cover a suspected part, name the parts none covers."""
    view = json.loads(prompt)
    wanted, unseen, targets = [], [], []
    for f in view['findings']:
        camera = 'thermal' if f['unit'] == 'C' else 'rgb'
        for component in ('bearing', 'wheel') if f['component'] == 'axle' else (f['component'],):
            part = f"{component}@{f['location']}"
            at = [w['id'] for w in view['capabilities']['waypoints'] if part in w['covers'][camera]]
            if not at:
                unseen.append(part)
            else:
                wanted += [] if set(at) & set(wanted) else at[:1]
                targets += [] if f['id'] in targets else [f['id']]
    if wanted and view['budget']['missions_left'] and view['capabilities']['robot_enabled']:
        return json.dumps(dict(action='dispatch', rationale='these waypoints cover the suspected parts',
                               waypoints=wanted, targets=targets, question='is there visible damage or heat?',
                               completion='each waypoint photographed'))
    return json.dumps(dict(action='conclude', rationale='nothing further to look at',
                           summary=f"{len(view['findings'])} finding(s), {len(view['gaps'])} gap(s)",
                           open_points=[f'{p} is not covered by any waypoint' for p in unseen]))


def main() -> int:
    config = load_config()
    caps = capabilities(config.robot)
    seats = {'rule': RulePolicy(), 'agent (stand-in)': AgentPolicy(covers_stand_in, timeout_s=10.0)}
    for label, policy in seats.items():
        results = [run(policy, s, config.inspection, caps) for s in SCENARIOS]
        print(f'\n{label}')
        for r in results:
            faults = [f'{k} {v}' for k in ('missed', 'needless', 'unnamed', 'refused', 'fallbacks')
                      if (v := getattr(r, k))]
            print(f"  {r.scenario:<30} sent {','.join(r.sent) or '-':<10} {'; '.join(faults) or 'ok'}")
        print(f"  total: visits {sum(len(r.sent) for r in results)}, "
              + ', '.join(f'{k} {sum(len(getattr(r, k)) for r in results)}' for k in ('missed', 'needless', 'unnamed'))
              + ', ' + ', '.join(f'{k} {sum(getattr(r, k) for r in results)}' for k in ('refused', 'fallbacks')))
    print('\nThe stand-in is fixed code, not a language model: its row says nothing about how a model judges.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
