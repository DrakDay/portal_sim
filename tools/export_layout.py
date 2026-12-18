r"""Export the measured floor plan the waypoint picker draws on: obstacles, floor, rules -> JSON.

Everything here is measured or configured, never sketched. The obstacle footprint comes from the unified
room mesh through `sim/scene_builder/robot/occupancy.py`, the same map the mission plans its routes on, so
what the page shows as blocked is what the planner refuses to cross. The rules mirror
`portal_core/config/validation.py`, so a point the page marks red is one the configuration loader would
reject.

Run (from the repository root):

    & "$env:ISAAC_SIM_DIR\python.bat" tools\export_layout.py
    & "$env:ISAAC_SIM_DIR\python.bat" -m http.server 8800 --directory .
    # then open http://127.0.0.1:8800/tools/waypoint_picker.html

The page has to be served: a file:// page cannot fetch the JSON beside it.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', help='where to write layout.json (default: <output_root>/layout/layout.json)')
    ap.add_argument('--cell', type=float, help='grid resolution in metres (default: robot.mission.route_cell_m)')
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    # Configuration first, so a bad config fails before Kit starts.
    from portal_core.config import load_config
    from sim import runtime

    cfg = load_config(ROOT, overrides={'robot': {'enabled': True}})
    app = runtime.start_app()
    return runtime.run_and_close(app, lambda: export(cfg, args))


def export(cfg, args) -> None:
    d = cfg.as_dict()
    portal, robot, lab, cap = d['portal'], d['robot'], d['lab_room'], d['capture']

    from pxr import Usd
    from sim.scene_builder.robot import occupancy

    cell = args.cell if args.cell else robot['mission']['route_cell_m']
    asset = ROOT / lab['room_unified']['source']
    if not asset.is_file():
        raise SystemExit(f'{asset} is missing: the room asset is not in the repository')
    stage = Usd.Stage.Open(str(asset))
    tris = occupancy.room_triangles(stage, lab)
    print(f'[mesh] {len(tris)} triangles from {asset.name}')

    ground_z, body = portal['ground_z'], robot['body_size_xyz_m']
    # What the robot collides with, and separately where there is any floor to stand on at all.
    obstacles = occupancy.build_grid(tris, ground_z=ground_z, body_height_m=body[2], cell_m=cell)
    floor = occupancy.build_grid(tris, ground_z=ground_z - 0.25, body_height_m=0.28 - 0.0, cell_m=cell,
                                 foot_clearance_m=0.0)
    if (floor.nx, floor.ny) != (obstacles.nx, obstacles.ny):
        raise SystemExit('the two layers disagree on extent; they must share one grid')
    print(f'[grid] {obstacles.nx} x {obstacles.ny} cells of {cell} m; '
          f'obstacles {obstacles.blocked.count("1")}, floor {floor.blocked.count("1")}')

    # The rules, mirrored from portal_core/config/validation.py so the page refuses what the loader does.
    m = robot['mission']
    sweep = math.radians(m['arrive_yaw_tolerance_deg'])
    half_toward = 0.5 * (body[1] * math.cos(sweep) + body[0] * math.sin(sweep))
    tol = m['arrive_tolerance_m']
    corridor_y = portal['cart']['width_y'] / 2 + portal['envelope']['lateral_tolerance']
    cart = portal['cart']
    x_end = cap['pass']['x_end']

    layout = {
        'generated_by': 'tools/export_layout.py',
        'frame': 'portal: +X along track (cart travel), +Y left, metres, z=0 at rail top',
        'cell_m': cell,
        'extent': {'x0': obstacles.x0, 'y0': obstacles.y0, 'nx': obstacles.nx, 'ny': obstacles.ny},
        'ground_z': ground_z,
        'occupancy': obstacles.blocked,
        'floor': floor.blocked,
        'rules': {
            'min_abs_y': corridor_y + half_toward + tol,
            'corridor_y': corridor_y,
            'half_toward': half_toward,
            'arrive_tolerance_m': tol,
            'arrive_yaw_tolerance_deg': m['arrive_yaw_tolerance_deg'],
            'clearance_radius': half_toward + tol,
            'track_bed_x': list(lab['measured']['track_bed_x']),
            'rail_x': [float(obstacles.x0), float(obstacles.x0 + obstacles.nx * cell)],
            'why': (f'Beside the track bed (x {lab["measured"]["track_bed_x"]}) a waypoint needs '
                    f'|y| >= {corridor_y + half_toward + tol:.3f} = corridor {corridor_y:.3f} + body '
                    f'half-extent toward the track {half_toward:.3f} + gait error {tol}. Past the ends of '
                    'the bed the centreline is bare floor and the rule does not apply.'),
        },
        'cart': {
            'x_start': cap['pass']['x_start'], 'x_end': x_end,
            'length_x': cart['length_x'], 'width_y': cart['width_y'],
            'parked_x0': x_end - cart['length_x'] / 2, 'parked_x1': x_end + cart['length_x'] / 2,
        },
        'body_size_xyz_m': list(body),
        'current': {
            'dock': {'position_xyz_m': list(robot['dock']['position_xyz_m']),
                     'yaw_deg': robot['dock']['yaw_deg']},
            'waypoints': [{'id': w['id'], 'position_xyz_m': list(w['position_xyz_m']),
                           'yaw_deg': w['yaw_deg'], 'ptz': dict(w['ptz'])} for w in robot['waypoints']],
        },
    }

    out = Path(args.out) if args.out else cfg.resources.writable(cfg.resources.output / 'layout' / 'layout.json')
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(layout, indent=1), encoding='utf-8', newline='\n')
    print(f'[out] {out}  ({out.stat().st_size / 1024:.0f} KB)')
    print(f'[rule] a waypoint beside the bed needs |y| >= {layout["rules"]["min_abs_y"]:.3f} m; '
          f'clearance radius {layout["rules"]["clearance_radius"]:.3f} m')
    print('\nServe the repository root and open the picker:')
    print('    & "$env:ISAAC_SIM_DIR\\python.bat" -m http.server 8800 --directory .')
    print('    http://127.0.0.1:8800/tools/waypoint_picker.html')


if __name__ == '__main__':
    raise SystemExit(main())
