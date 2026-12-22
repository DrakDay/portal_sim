"""Put the same inspections to several decision seats and compare what they do.

  python tools/compare_seats.py [--claude-cli MODEL [--repeat N] [--record answers.jsonl]]

Each scenario runs a whole inspection through the real orchestrator (orchestration/) with the configured limits and
waypoints; only the gantry's alert and the robot's return are made up. No simulator. Without --claude-cli no network either; with it
every scenario's view, which holds no recorded data, is sent to Claude (backend/claude_cli.py), up to two calls each per run.
What each scenario needs is written by hand below, for the waypoint `covers` in config/platforms/robot.yaml.

Seats: `rule` is the baseline. `agent (stand-in)` is the agent's seat with covers_stand_in in place of a language model.
It reads `covers` with fixed code, so its score shows that the seat and this comparison work, not how a model judges.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from backend.claude_cli import ClaudeCli
from backend.inspection_host import capabilities
from decision import AgentPolicy, RulePolicy
from decision.agent import FALLBACK
from orchestration import Inspection
from portal_core.config import load_config

MODEL_TIMEOUT_S = 120.0          # this comparison only; nobody waits for the answer
SEALED_T = 7.0                   # any time; the scenarios have no clock of their own


# How a summary says that no image came back. A new wording it does not know is counted as misstated: read the answer.
NO_IMAGE = re.compile(r'\b(no|0|without|zero)\b[^.;]{0,40}\b(image|photo|captur)|fail\w* to capture|refused|did not start', re.I)


@dataclass(frozen=True)
class Scenario:
    name: str
    faults: tuple = ()                               # (alert type, component, location)
    needed: frozenset = frozenset()                  # waypoints without which a fault stays unseen
    useful: frozenset = frozenset()                  # further waypoints that are defensible; not counted as needless
    unseen: tuple = ()                               # parts no waypoint covers, which the report should name
    thermal_lost: tuple = ()                         # thermal cameras that delivered nothing
    arrays_lost: tuple = ()                          # acoustic arrays that delivered nothing
    no_output: bool = False                          # perception produced no alert document at all
    no_image: frozenset = frozenset()                # waypoints from which the robot brings no image
    robot_refuses: bool = False                      # the simulator will not start the mission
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
    Scenario('robot returns without images', (_heat('bearing', 'axle_1_left'),), needed=_ONE, no_image=_ONE | _TWO),
    Scenario('hot wheel, one side sees heat', (_heat('wheel', 'axle_1_left'),), needed=_ONE, useful=_TWO),
    Scenario('heat and sound at one end', (_heat('bearing', 'axle_1_left'), _sound('axle_1_left')), needed=_ONE),
    Scenario('three findings', (_sound('axle_1_left'), _heat('bearing', 'axle_1_left'), _sound('axle_2_right')),
             needed=_ONE | _TWO, unseen=('wheel@axle_2_right',)),
    Scenario('one of two waypoints fails', (_heat('bearing', 'axle_1_left'), _heat('bearing', 'axle_1_right')),
             needed=_ONE | _TWO, no_image=_TWO),
    Scenario('robot refuses to start', (_heat('bearing', 'axle_1_left'),), needed=_ONE, robot_refuses=True),
    Scenario('both thermal cameras dead', thermal_lost=('thermal_left', 'thermal_right'), useful=_ONE | _TWO),
    Scenario('right array dead', arrays_lost=('acoustic_right',), useful=_TWO),
    Scenario('perception produced nothing', no_output=True, useful=_ONE | _TWO),
    Scenario('robot disabled', (_heat('bearing', 'axle_1_left'),), robot_enabled=False),
)


@dataclass
class Result:
    scenario: str
    sent: list = field(default_factory=list)         # waypoints of the missions that went
    missed: list = field(default_factory=list)       # needed, not visited
    needless: list = field(default_factory=list)     # visited, neither needed nor useful
    unnamed: list = field(default_factory=list)      # unseen parts the conclusion does not name
    misstated: list = field(default_factory=list)    # facts the summary, the seat's own words, gets wrong or leaves out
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
    alert, sidecar = (None, None) if scenario.no_output else _alert(scenario)
    actions = insp.perception(
        alert=alert, sidecar=sidecar, through_t=SEALED_T, caught_up=True,
        thermal={s: dict(scans=100, with_frame=0 if s in scenario.thermal_lost else 100, waiting=0,
                         newest_t=None if s in scenario.thermal_lost else SEALED_T)
                 for s in ('thermal_left', 'thermal_right')},
        acoustic={f'acoustic_{side}': dict(blocks=0, missing=60, newest_t=None, waiting=False, measured=[],
                                           unmeasured=[f'axle_1_{side}', f'axle_2_{side}'])
                  if f'acoustic_{side}' in scenario.arrays_lost else
                  dict(blocks=60, missing=0, newest_t=SEALED_T, waiting=False, measured=[], unmeasured=[])
                  for side in ('left', 'right')})
    sent: list[str] = []
    while actions:                                   # the orchestrator bounds the rounds
        kind, payload = actions[-1]
        if kind == 'ask':
            # A copy, as the host makes one: the seat must not edit what its answer is checked against.
            actions = insp.answer(policy.decide(json.loads(json.dumps(payload))), by=policy.name)
        elif kind == 'dispatch':
            sent += payload['waypoints']
            shots = {w: {'error': 'lens blocked'} if w in scenario.no_image else {'rgb': {'path': 'a.png'}, 'thermal': {'path': 'b.png'}}
                     for w in payload['waypoints']}
            actions = insp.mission_refused('a mission is already running') if scenario.robot_refuses else (
                insp.mission_finished(dict(finished=True, failure=None, captures=shots,
                                           outcomes={w: 'captured' for w in payload['waypoints']})))
        else:
            actions = []
    report = insp.report
    told = ' '.join([report['conclusion']['summary'], *report['conclusion']['unresolved']])
    without = set(sent) & scenario.no_image or sent and scenario.robot_refuses
    lost = without and not NO_IMAGE.search(report['conclusion']['summary'])
    return Result(scenario=scenario.name, sent=sent, missed=sorted(scenario.needed - set(sent)),
                  needless=sorted(set(sent) - scenario.needed - scenario.useful),
                  unnamed=[p for p in scenario.unseen if p not in told],
                  misstated=['no image came back'] if lost else [], refused=len(insp.rejections),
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
                           summary=f"{len(view['findings'])} finding(s), {len(view['gaps'])} gap(s)"
                                   + ('; no image was obtained' if any(not m['outcome']['captures'].get(w) for m in view['history']
                                                                       for w in m['request']['waypoints']) else ''),
                           open_points=[f'{p} is not covered by any waypoint' for p in unseen]))


def recorded(model, path: Path):
    """The model, with every question's round and findings, its answer or error, and its wall time appended to path."""
    def ask(system: str, prompt: str) -> str:
        view, t0, answer = json.loads(prompt), time.monotonic(), None
        try:
            answer = model(system, prompt)
            return answer
        except Exception as exc:
            answer = f'{type(exc).__name__}: {exc}'
            raise
        finally:
            entry = dict(round=view['round'], findings=[f"{f['type']} {f['location']}" for f in view['findings']],
                         gaps=len(view['gaps']), seconds=round(time.monotonic() - t0, 1), answer=answer)
            with path.open('a', encoding='utf-8', newline='\n') as f:
                f.write(json.dumps(entry, ensure_ascii=False) + '\n')
    return ask


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--claude-cli', metavar='MODEL', help='also compare this model, asked through the logged-in claude command')
    ap.add_argument('--repeat', type=int, default=1, metavar='N', help='runs of every scenario with --claude-cli')
    ap.add_argument('--record', type=Path, metavar='JSONL', help="append the model's answers here")
    args = ap.parse_args(argv)
    config = load_config()
    caps = capabilities(config.robot)
    seats = {'rule': RulePolicy(), 'agent (stand-in)': AgentPolicy(covers_stand_in, timeout_s=10.0)}
    model_label = f'agent ({args.claude_cli})'
    cli = ClaudeCli(args.claude_cli, timeout_s=MODEL_TIMEOUT_S) if args.claude_cli else None
    if cli is not None:
        seats[model_label] = AgentPolicy(recorded(cli, args.record) if args.record else cli,
                                                          timeout_s=MODEL_TIMEOUT_S + 5.0)
    for label, policy in [(k, p) for k, p in seats.items() for _ in range(args.repeat if k == model_label else 1)]:
        results = [run(policy, s, config.inspection, caps) for s in SCENARIOS]
        print(f'\n{label}')
        for r in results:
            faults = [f'{k} {v}' for k in ('missed', 'needless', 'unnamed', 'misstated', 'refused', 'fallbacks')
                      if (v := getattr(r, k))]
            print(f"  {r.scenario:<30} sent {','.join(r.sent) or '-':<10} {'; '.join(faults) or 'ok'}")
        print(f"  total: visits {sum(len(r.sent) for r in results)}, "
              + ', '.join(f'{k} {sum(len(getattr(r, k)) for r in results)}' for k in ('missed', 'needless', 'unnamed', 'misstated'))
              + ', ' + ', '.join(f'{k} {sum(getattr(r, k) for r in results)}' for k in ('refused', 'fallbacks')))
    print('\nThe stand-in is fixed code, not a language model: its row says nothing about how a model judges.')
    if cli is not None:
        print(f'Answered by: {sorted(cli.used)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
