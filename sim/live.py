"""Live simulation for the Web Viewer (V1): load the stage once, then run passes on command.

Run (PowerShell, repository root):
  & "$env:ISAAC_SIM_DIR\\python.bat" sim\\live.py [--scene <usd>] [--empty]
then start the gateway (python -m gateway --live) and open the viewer. Ports: runtime.live (port, control_port).
--scene opens another copy of the production stage read-only (e.g. a checkout whose derived lab assets live elsewhere);
default is scene.output. Each pass writes runs/<pass_id>/ like sim/capture.py; presentation frames are live only.
The process ends on the control command 'shutdown' (operator / test harness) or Ctrl+C.
Importing this file has no side effects.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scene', help='stage to open (default: scene.output)')
    ap.add_argument('--empty', action='store_true', help='empty-track passes: cart invisible to every sensor')
    ap.add_argument('--gpu-device', help='override runtime.gpu_device')
    ap.add_argument('--output-root', help='override runtime.output_root')
    ap.add_argument('--defect', action='append', metavar='TYPE:AXLE:SIDE:DELTA_C',
                    help='inject a thermal fault in every pass (capture.pass.defects), e.g. hot_bearing:1:left:40')
    ap.add_argument('--speed', type=float, metavar='MPS', help='override capture.pass.speed_mps (cart speed, m/s)')
    ap.add_argument('--rgb', choices=['on', 'off'], help='override capture.rgb_enabled (off = no RGB instruments)')
    ap.add_argument('--profile', action='store_true',
                    help='record a timeline profile (runtime.profiling, default off; also on when the gateway that launched '
                         'this simulator profiles; report: tools/profile_report.py)')
    args, _ = ap.parse_known_args(argv)
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    from portal_core import profiling
    from portal_core.config import load_config
    from sim import runtime
    from sim.capture import config_overrides

    config = load_config(overrides=config_overrides(argparse.Namespace(
        empty=args.empty, gpu_device=args.gpu_device, output_root=args.output_root, lidar_bodies=None,
        defect=args.defect, speed=args.speed, rgb=args.rgb, profile=args.profile)))
    scene = Path(args.scene) if args.scene else ROOT / config.scene.output
    if not scene.is_file():
        raise FileNotFoundError(f'scene not found: {scene}')
    app = runtime.start_app()

    def body():
        from sim.live_session import LiveSession            # needs Kit: import after the app has started
        profile = profiling.start_from_config('sim', config)
        try:
            LiveSession(app, config, ROOT, scene).run()
        finally:
            if profile is not None:                         # before app.close(), which ends the process
                profile.close()

    return runtime.run_and_close(app, body)


if __name__ == '__main__':
    sys.exit(main())
