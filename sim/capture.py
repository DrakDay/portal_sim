"""Single Pass capture (M1: both LiDARs) -> runs/<pass_id>/.

One Isaac Sim process, one stage (assets/portal_scene.usd), one continuous timeline. Before every update the cart
translate is set (session layer) to the planned pose at the next timeline step: hold at x_start for warmup_s, then
constant speed to x_end. LiDAR scans arrive in a replicator writer callback; points are
stored in the sensor frame with pass-relative float64 times. Nothing is saved back to the scene file.

Run:  & "$env:ISAAC_SIM_DIR\\python.bat" sim\\capture.py [--empty]      (--empty: cart invisible, empty-track baseline)
Truth (generation / evaluation only) goes to runs/<pass_id>/truth/: cart trajectory and per-point hit prims.

Layout (P3, audits A4/A5): sim/capture_plan.py (pass timing, pure), sim/lidar_returns.py (return processing chain,
pure), sim/capture_session.py (CaptureSession: stage, sensors, writer callbacks; needs Isaac Sim).
Importing this file has no side effects.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--empty', action='store_true', help='empty-track pass: cart invisible to every sensor')
    ap.add_argument('--live', action='store_true', help='also publish each scan to the live channel (runtime.yaml live)')
    ap.add_argument('--gpu-device', help='override runtime.gpu_device')
    ap.add_argument('--output-root', help='override runtime.output_root')
    ap.add_argument('--lidar-bodies', choices=['only_self', 'all_lidar_bodies'],
                    help='override capture.lidar.lidar_bodies (A9; all_lidar_bodies = pre-A9 behaviour)')
    ap.add_argument('--rgb', choices=['on', 'off'], help='override capture.rgb_enabled (off = LiDAR-only pass)')
    ap.add_argument('--render-latency', choices=['on', 'off'],
                    help='override capture.render_latency.enabled (off = raw RTX stamps, A/B comparison only)')
    ap.add_argument('--defect', action='append', metavar='TYPE:AXLE:SIDE:DELTA_C',
                    help='inject a thermal fault (capture.pass.defects), e.g. hot_bearing:1:left:40; repeatable')
    ap.add_argument('--speed', type=float, metavar='MPS', help='override capture.pass.speed_mps (cart speed, m/s)')
    ap.add_argument('--motion', choices=['constant', 'steps'],
                    help='override capture.pass.motion.profile (steps: render-state time check, tools/check_render_latency.py)')
    ap.add_argument('--profile', action='store_true',
                    help='record a timeline profile (runtime.profiling, default off; report: tools/profile_report.py)')
    args, _ = ap.parse_known_args(argv)
    return args


def parse_defect(text: str) -> dict:
    """TYPE:AXLE:SIDE:DELTA_C -> capture.pass.defects item (validated by the config loader)."""
    parts = text.split(':')
    if len(parts) != 4:
        raise SystemExit(f'--defect {text!r}: expected TYPE:AXLE:SIDE:DELTA_C')
    return dict(type=parts[0], axle=int(parts[1]), side=parts[2], delta_c=float(parts[3]))


def config_overrides(args: argparse.Namespace) -> dict:
    runtime = {k: v for k, v in dict(gpu_device=args.gpu_device, output_root=args.output_root).items() if v is not None}
    if getattr(args, 'profile', False):
        runtime['profiling'] = {'enabled': True}
    overrides = {'runtime': runtime} if runtime else {}
    capture = {}
    if args.empty:
        capture['pass'] = {'cart_present': False}
    if getattr(args, 'rgb', None) is not None:
        capture['rgb_enabled'] = args.rgb == 'on'
    if getattr(args, 'render_latency', None) is not None:
        capture['render_latency'] = {'enabled': args.render_latency == 'on'}
    if getattr(args, 'defect', None):
        capture.setdefault('pass', {})['defects'] = [parse_defect(d) for d in args.defect]
    if getattr(args, 'speed', None) is not None:
        capture.setdefault('pass', {})['speed_mps'] = float(args.speed)
    if getattr(args, 'motion', None) is not None:
        capture.setdefault('pass', {})['motion'] = {'profile': args.motion}
    if args.lidar_bodies is not None:
        capture['lidar'] = {'lidar_bodies': args.lidar_bodies}
    if capture:
        overrides['capture'] = capture
    return overrides


def main(argv=None) -> int:
    args = parse_args(argv)
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    # Configuration and output locations are validated before Isaac Sim starts.
    from portal_core import profiling
    from portal_core.config import load_config
    from sim import runtime

    config = load_config(overrides=config_overrides(args))
    app = runtime.start_app()

    def body():
        from sim.capture_session import CaptureSession      # needs Kit: import after the app has started
        profile = profiling.start_from_config('sim', config)
        try:
            CaptureSession(app, config, ROOT, live=args.live).run()
        finally:
            if profile is not None:                         # before app.close(), which ends the process
                profile.close()

    return runtime.run_and_close(app, body)


if __name__ == '__main__':
    sys.exit(main())
