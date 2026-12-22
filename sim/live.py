"""Live simulation for the Web Viewer (V1): load the stage once, then run passes on command.

Run (PowerShell, repository root):
  & "$env:ISAAC_SIM_DIR\\python.bat" sim\\live.py [--scene <usd>] [--empty]
then start the backend (python -m backend --live) and open the viewer. Ports: runtime.live (port, control_port).
--scene opens another copy of the production stage read-only (e.g. a checkout whose derived lab assets live elsewhere);
default is scene.output. Each pass writes runs/<pass_id>/ like sim/capture.py; presentation frames are live only.
The process ends on the control command 'shutdown' (operator / test harness) or Ctrl+C.
Importing this file has no side effects.
"""
from __future__ import annotations

import argparse
import sys
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def parse_args(argv=None) -> argparse.Namespace:
    # The path guard and the import live here, not at module level: this file is a scene-layer entry script,
    # and tests/architecture/test_isaac_isolation.py requires its top level to define things and do nothing.
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    from portal_core.config.cli import add_output_root

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scene', help='stage to open (default: scene.output)')
    ap.add_argument('--empty', action='store_true', help='empty-track passes: cart invisible to every sensor')
    ap.add_argument('--gpu-device', help='override runtime.gpu_device')
    add_output_root(ap)
    ap.add_argument('--defect', action='append', metavar='TYPE:AXLE:SIDE:DELTA_C',
                    help='inject a thermal fault in every pass (capture.pass.defects), e.g. hot_bearing:1:left:40')
    ap.add_argument('--sound-defect', action='append', metavar='TYPE:AXLE:SIDE:LEVEL_DB',
                    help='inject an abnormal sound in every pass (capture.pass.sound_defects), e.g. noisy_bearing:1:left:80; repeatable')
    ap.add_argument('--speed', type=float, metavar='MPS', help='override capture.pass.speed_mps (cart speed, m/s)')
    ap.add_argument('--rgb', choices=['on', 'off'], help='override capture.rgb_enabled (off = no RGB instruments)')
    # runtime.profiling.enabled defaults to true (user 2026-12-19), so recording is the default and this
    # flag only re-asserts it. The gateway turns it off for one run with PORTAL_SIM_PROFILING_ENABLED=0.
    ap.add_argument('--profile', action='store_true',
                    help='record a timeline profile (the default; runtime.profiling. Off for one run with '
                         'PORTAL_SIM_PROFILING_ENABLED=0; report: tools/profile_report.py)')
    args, _ = ap.parse_known_args(argv)
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    from portal_core import profiling
    from portal_core.config import load_config
    from portal_core.simulator_cli import config_overrides
    from sim import runtime

    config = load_config(overrides=config_overrides(args))
    scene = Path(args.scene) if args.scene else ROOT / config.scene.output
    if not scene.is_file():
        raise FileNotFoundError(f'scene not found: {scene}')
    # Kit's own log, beside the launcher's stdout log of the same session. Until 2026-12-20 only
    # tools/sim_probe.py asked for one, so the L2 demonstration -- the run that matters most -- left Kit's
    # errors, its 3DGS splat count and its PhysX warnings in the user profile, overwritten by the next run.
    kit_log = (config.resources.runs / 'sim_live_logs'
               / f'kit_{datetime.now().strftime("%Y%m%d_%H%M%S")}.log')
    app = runtime.start_app(kit_log_path=kit_log)

    def body():
        from portal_core.diagnostics import format_kit_log_summary, scan_kit_log
        from sim.liveview.session import LiveSession  # needs Kit: import after the app has started
        profile = profiling.start_from_config('sim', config)
        try:
            LiveSession(app, config, ROOT, scene).run()
        finally:
            if profile is not None:                         # before app.close(), which ends the process
                profile.close()
            # Kit is still running, so its log is not flushed in full; the categories that matter
            # (asset loads, RTX, PhysX) are written as they happen, and this is the only chance to
            # print them -- runtime.run_and_close ends the process when it closes Kit.
            print(format_kit_log_summary(scan_kit_log(kit_log)), flush=True)

    return runtime.run_and_close(app, body)


if __name__ == '__main__':
    sys.exit(main())
