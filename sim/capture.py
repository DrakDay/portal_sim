"""Single Pass capture (M1: both LiDARs) -> runs/<pass_id>/.

One Isaac Sim process, one stage (assets/portal_scene.usd), one clock: physics time (sim/runtime.py sim_now), which
RTX stamps every sample on. Before every update the cart translate is set (session layer) to the planned pose at
simulation time now + one update step: hold at x_start for warmup_s, then constant speed to x_end. LiDAR scans
arrive in a replicator writer callback; points are stored in the sensor frame with pass-relative float64 times.
Nothing is saved back to the scene file.

Run:  & "$env:ISAAC_SIM_DIR\\python.bat" sim\\capture.py [--empty]      (--empty: cart invisible, empty-track baseline)
Truth (generation / evaluation only) goes to runs/<pass_id>/truth/: cart trajectory and per-point hit prims.

Layout (P3, audits A4/A5): sim/acquisition/plan.py (pass timing, pure), sim/acquisition/lidar/returns.py (return processing chain,
pure), sim/acquisition/session.py (CaptureSession: stage, sensors, writer callbacks; needs Isaac Sim).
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
    ap.add_argument('--empty', action='store_true', help='empty-track pass: cart invisible to every sensor')
    ap.add_argument('--live', action='store_true', help='also publish each scan to the live channel (runtime.yaml live)')
    ap.add_argument('--gpu-device', help='override runtime.gpu_device')
    add_output_root(ap)
    ap.add_argument('--lidar-bodies', choices=['only_self', 'all_lidar_bodies'],
                    help='override capture.lidar.lidar_bodies (A9; all_lidar_bodies = pre-A9 behaviour)')
    ap.add_argument('--rgb', choices=['on', 'off'], help='override capture.rgb_enabled (off = LiDAR-only pass)')
    ap.add_argument('--render-latency', choices=['apply', 'measure'],
                    help='override capture.render_latency.mode (measure = warm-up probe; the pass fails if the '
                         'measured latency differs from the configured one)')
    ap.add_argument('--defect', action='append', metavar='TYPE:AXLE:SIDE:DELTA_C',
                    help='inject a thermal fault (capture.pass.defects), e.g. hot_bearing:1:left:40; repeatable')
    ap.add_argument('--speed', type=float, metavar='MPS', help='override capture.pass.speed_mps (cart speed, m/s)')
    ap.add_argument('--motion', choices=['constant', 'steps'],
                    help='override capture.pass.motion.profile (steps: render-state time check, tools/check_render_latency.py)')
    ap.add_argument('--profile', action='store_true',
                    help='record a timeline profile (runtime.profiling, default off; report: tools/profile_report.py)')
    args, _ = ap.parse_known_args(argv)
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    # Configuration and output locations are validated before Isaac Sim starts.
    from portal_core import profiling
    from portal_core.config import load_config
    from portal_core.simulator_cli import config_overrides
    from sim import runtime

    config = load_config(overrides=config_overrides(args))
    # Kit's own log. The pass id is minted inside CaptureSession.run(), after Kit has started, so this is
    # named by the wall clock like sim/live.py's -- see the note there [USER 2026-12-20].
    kit_log = (config.resources.runs / 'sim_live_logs'
               / f'kit_capture_{datetime.now().strftime("%Y%m%d_%H%M%S")}.log')
    app = runtime.start_app(kit_log_path=kit_log)

    def body():
        from portal_core.diagnostics import format_kit_log_summary, scan_kit_log
        from sim.acquisition.session import CaptureSession  # needs Kit: import after the app has started
        profile = profiling.start_from_config('sim', config)
        try:
            CaptureSession(app, config, ROOT, live=args.live).run()
        finally:
            if profile is not None:                         # before app.close(), which ends the process
                profile.close()
            print(format_kit_log_summary(scan_kit_log(kit_log)), flush=True)

    return runtime.run_and_close(app, body)


if __name__ == '__main__':
    sys.exit(main())
