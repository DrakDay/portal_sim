"""Run the web backend: the local viewer gateway between the simulator (or a recorded pass) and the browser.

  live:    python -m backend --live [--background pass_0004]     (sim/live.py running or started later)
  replay:  python -m backend --replay pass_0005 [--rate 1.0] [--background pass_0004]
The viewer can switch between live and any recorded pass at runtime (POST /api/source); the flag picks the start.
A timeline profile is recorded under runtime.profiling.output_dir by default (tools/profile_report.py reports it);
--no-profile turns it off for this process.
Then open http://<runtime.gateway.host>:<runtime.gateway.port>/ in a browser on this machine.
No Isaac Sim is needed.
"""
from __future__ import annotations

import argparse
import dataclasses
import logging
import os
import sys
from pathlib import Path

from backend.api.server import make_server
from backend.app import Gateway
from backend.claude_cli import ClaudeCli
from backend.client_config import build_client_config
from backend.fusion_worker import FusionWorker
from backend.inspection_history import InspectionHistory
from backend.inspection_host import InspectionHost
from backend.inspection_host import capabilities as inspection_capabilities
from backend.profile_history import ProfileHistory
from backend.sim_launcher import SimLauncher
from backend.sources.discovery import discover_runs
from backend.sources.live import LiveLink
from backend.sources.replay import ReplaySource
from backend.state import LIVE, REPLAY
from decision import AgentPolicy, policy_for
from fusion.lidar.background import Background
from portal_core import Run, profiling
from portal_core.config import display_path, load_config
from portal_core.config.views import fusion_portal_config
from portal_core.live.control import ControlClient, free_camera_limits
from portal_core.profiling import live_stats
from portal_core.sensors.payload_streams import live_payload_streams, payload_streams
from portal_core.simulator_cli import launch_schema

ROOT = Path(__file__).resolve().parents[1]
FRONTEND_DIR = ROOT / 'frontend'
PROCESS = 'gateway'             # this process in profiler sessions and logs; a recorded name, saved sessions use it


def parse_args(argv=None) -> tuple[argparse.ArgumentParser, argparse.Namespace]:
    ap = argparse.ArgumentParser(prog='python -m backend', description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--live', action='store_true')
    src.add_argument('--replay', help='recorded pass under runtime.runs_root')
    ap.add_argument('--rate', type=float, help='replay: initial rate (sim s per wall s; one of viewer.speed.choices); omit = paused at start')
    ap.add_argument('--background', help='empty-track pass for fusion background removal (overrides viewer.fusion.background_pass)')
    ap.add_argument('--no-fusion', action='store_true', help='do not run online fusion in the gateway')
    ap.add_argument('--port', type=int, help='override runtime.gateway.port')
    # Profiling is on by default (runtime.profiling.enabled, user 2026-12-19), so --profile is the
    # default rather than a request; it is kept because scripts and the documented commands pass it.
    prof = ap.add_mutually_exclusive_group()
    prof.add_argument('--profile', action='store_true',
                      help='record a timeline profile (the default; runtime.profiling. The simulator launched from the '
                           'viewer joins the same session); report: tools/profile_report.py')
    prof.add_argument('--no-profile', action='store_true',
                      help='do not record a timeline profile in this process, whatever runtime.profiling says')
    return ap, ap.parse_args(argv)


def config_overrides(a: argparse.Namespace) -> dict:
    overrides = {}
    if a.port is not None:
        overrides['runtime'] = {'gateway': {'port': a.port}}
    if a.no_fusion:
        overrides['viewer'] = {'fusion': {'enabled': False}}
    if a.profile or a.no_profile:
        overrides.setdefault('runtime', {})['profiling'] = {'enabled': bool(a.profile)}
    return overrides


def build_fusion_factory(app_cfg, background_pass: str | None, *, want_removed_bg=None):
    """(factory(on_result) -> FusionWorker, Background | None); the background is built once from the empty-track pass."""
    cfg, resources = app_cfg.as_dict(), app_cfg.resources
    lidar_cfg, fc = cfg['sensors']['lidar'], cfg['fusion']['lidar_online']
    portal_cfg = fusion_portal_config(cfg['portal'])
    background = None
    if background_pass:
        background = Background.from_empty_run(Run(resources.run_input(background_pass)), lidar_cfg, fc['background_voxel_m'],
                                               fc['background_dilate_voxels'], resources=resources)
    vf = app_cfg.viewer.fusion
    max_bg = app_cfg.viewer.display.max_background_points

    def factory(on_result):
        return FusionWorker(lidar_cfg, cfg['fusion'], portal_cfg, background, cloud_every_scans=vf.cloud_every_scans,
                            cloud_max_points=vf.cloud_max_points, cloud_max_hz=vf.cloud_max_hz,
                            max_background_points=max_bg, want_removed_bg=want_removed_bg, on_result=on_result,
                            compute_device=app_cfg.runtime.gpu_device)
    return factory, background


def source_factory(app_cfg, *, rate: float | None, background_pass: str | None):
    """make_source(kind, pass_name, on_message, on_connection) -> (data source, browser configuration).

    Used for the source chosen on the command line and for every switch from the viewer (POST /api/source)."""
    viewer, live = app_cfg.viewer, app_cfg.runtime.live

    def make_source(kind, pass_name, on_message, on_connection):
        if kind == LIVE:
            source = LiveLink(live, on_message, on_connection, ack_timeout_s=viewer.control_ack_timeout_s)
            return source, build_client_config(app_cfg, source_kind=LIVE, bg_pass=background_pass, replay_pass=None)
        run_dir = app_cfg.resources.run_input(pass_name)
        if not (run_dir / 'manifest.json').is_file():
            raise FileNotFoundError(f'{pass_name}: no recorded pass with a manifest under runtime.runs_root')
        run = Run(run_dir)
        if not run.lidar_streams:
            raise ValueError(f'{pass_name}: the recording has no LiDAR streams')
        source = ReplaySource(run, on_message, rate=rate, status_hz=viewer.status_hz,
                              rtf_window_s=viewer.rtf_window_s,
                              thermal_palettes=app_cfg.as_dict()['sensors']['thermal']['palettes'],
                              prepare_threads=viewer.replay.prepare_threads, lookahead_items=viewer.replay.lookahead_items)
        return source, build_client_config(app_cfg, source_kind=REPLAY, bg_pass=background_pass, replay_pass=pass_name,
                                           replay_manifest=run.manifest)
    return make_source


class LaunchProfiling:
    """性能记录 for a simulator started from the viewer.

    On: this process profiles (starting a session now if it does not yet) and the simulator joins the same session; the
    session started here ends when the simulator exits. Off: the simulator does not profile, whatever the environment
    of this process says."""

    def __init__(self, app_cfg):
        self.app_cfg = app_cfg
        self.session = None             # the session started for the current launch, if this object started one

    def environment(self, options: dict) -> dict | None:
        """Environment of the simulator process for the normalised launch options."""
        if not options.get('profile'):
            return dict(os.environ, PORTAL_SIM_PROFILING_ENABLED='0')
        session = profiling.current_session()
        if session is None:
            settings = dataclasses.replace(self.app_cfg.runtime.profiling, enabled=True)
            session = profiling.start(PROCESS, settings, self.app_cfg.resources.writable(settings.output_dir))
            live_stats.attach(session, self.app_cfg.viewer.profile_panel)
            self.session = session
        return profiling.child_environment(os.environ, session)

    def simulator_exited(self) -> None:
        if self.session is not None:
            self.session.close()
            self.session = None


def enable_sim_launch(gateway: Gateway, app_cfg) -> None:
    """Let the viewer start and stop sim/live.py through this process (viewer.sim_launch)."""
    viewer, live = app_cfg.viewer, app_cfg.runtime.live

    def shutdown_sim():
        client = ControlClient(live.host, live.control_port, connect_timeout_s=live.connect_attempt_timeout_s)
        try:
            client.request('shutdown', {}, timeout_s=viewer.control_ack_timeout_s)
        finally:
            client.close()

    def to_live():
        if gateway.state.source != LIVE:
            gateway.switch_source(dict(kind=LIVE))

    launch_profiling = LaunchProfiling(app_cfg)
    gateway.launcher = SimLauncher(root=ROOT, log_dir=app_cfg.resources.writable(app_cfg.resources.output / 'sim_live_logs'),
                                   settings=viewer.sim_launch, load_config=load_config, on_started=to_live,
                                   shutdown=shutdown_sim, env_for=launch_profiling.environment,
                                   on_exit=launch_profiling.simulator_exited)
    gateway.launch_schema = launch_schema(app_cfg)


def decision_seat(app_cfg):
    """Who decides on re-inspection: robot.mission.trigger. `agent` asks the machine's own `claude` command."""
    if app_cfg.robot.mission.trigger != 'agent':
        return policy_for(app_cfg.robot.mission.trigger)
    limits = app_cfg.inspection
    return AgentPolicy(ClaudeCli(limits.agent_model, timeout_s=limits.agent_timeout_s), timeout_s=limits.agent_timeout_s)


def recording_session() -> str | None:
    """Name of the profiler session this process is recording, if any."""
    session = profiling.current_session()
    return None if session is None else session.session


def main(argv=None) -> int:
    ap, a = parse_args(argv)
    app_cfg = load_config(overrides=config_overrides(a) or None)
    profile = profiling.start_from_config(PROCESS, app_cfg)
    viewer, gw = app_cfg.viewer, app_cfg.runtime.gateway
    live_stats.attach(profile, viewer.profile_panel)
    if a.rate is not None and a.rate not in viewer.speed.choices:
        ap.error(f'--rate must be one of {list(viewer.speed.choices)}')
    bg_pass = a.background or viewer.fusion.background_pass
    gateway = None                      # the fusion worker asks the gateway (created below) what the browsers want
    factory, background = (build_fusion_factory(app_cfg, bg_pass,
                                                want_removed_bg=lambda: gateway is not None and bool(gateway.removed_bg_requested))
                           if viewer.fusion.enabled else (None, None))
    instruments = [dict(id=i.id, type=i.type, frame=i.frame) for i in app_cfg.sensors.instances]
    presets = {k: dict(label=v.label, follow_cart=v.follow_cart,
                       follow_robot=getattr(v, 'follow_robot', False))
               for k, v in app_cfg.presentation.presets.items()}
    source_kind = LIVE if a.live else REPLAY
    # Which payload heads report health, from config rather than a literal pair: a disabled payload
    # registers no device at all, and a head added to sensors.ptz appears without touching the gateway.
    ptz = app_cfg.sensors.ptz
    robot_streams = payload_streams(ptz) + live_payload_streams(ptz) if app_cfg.robot.enabled else []
    gateway = Gateway(source_kind, viewer_cfg=viewer, presets=presets, instruments=instruments, fusion_factory=factory,
                      free_camera=free_camera_limits(app_cfg.presentation.free_camera),
                      robot_streams=robot_streams)
    # Every live pass is an inspection (orchestration/, hosted by backend/inspection_host.py). The decision
    # seat is chosen by robot.mission.trigger; the orchestrator refuses any dispatch on a replay itself, so
    # the host is attached whatever the source is.
    gateway.attach_inspections(InspectionHost(
        limits=app_cfg.inspection, policy=decision_seat(app_cfg),
        capabilities=inspection_capabilities(app_cfg.robot),
        output_root=app_cfg.resources.writable(app_cfg.resources.output / app_cfg.inspection.output_dir),
        control=lambda *a: gateway.source.control(*a), publish=gateway.publish_event,
        lidar_streams=lambda: {s: d.nominal_period_s for s, d in gateway.state.devices.items() if d.kind == 'lidar'},
        source=source_kind))
    print(f'[inspection] decision seat: {gateway.inspections.policy.name} '
          f'(robot.mission.trigger {app_cfg.robot.mission.trigger}); budget {app_cfg.inspection.max_missions} '
          f'mission(s); reports under {display_path(gateway.inspections.root, ROOT)}')
    make_source = source_factory(app_cfg, rate=a.rate, background_pass=bg_pass if background else None)
    gateway.set_source_factory(make_source)
    if viewer.sim_launch.enabled:
        enable_sim_launch(gateway, app_cfg)
    gateway.set_run_lister(lambda: discover_runs(app_cfg.resources.runs))
    gateway.profile_history = ProfileHistory(app_cfg.resources.writable(app_cfg.runtime.profiling.output_dir),
                                             current_session=recording_session)
    gateway.inspection_history = InspectionHistory([app_cfg.resources.output, app_cfg.resources.runs],
                                                   app_cfg.inspection.output_dir)
    on_message, on_connection = gateway.bound_callbacks()
    source, client_config = make_source(source_kind, a.replay, on_message, on_connection)
    gateway.client_config, gateway.replay_pass = client_config, a.replay
    if not a.live:
        gateway.on_connection(True, None)
    server = make_server(gateway, gw.host, gw.port, FRONTEND_DIR, client_config, keepalive_s=viewer.browser.keepalive_s)
    gateway.start(source)
    if a.replay and a.rate is not None:
        gateway.control(dict(cmd='start'))
    logging.getLogger(__name__).info('gateway %s on http://%s:%s/ (fusion %s, background %s)', source_kind, gw.host,
                                     server.server_address[1], 'on' if factory else 'off', bg_pass if background else None)
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        gateway.close()
        if profile is not None:
            profile.close()
    return 0


def configure_logging() -> None:
    """Console logging of the backend process (stdout)."""
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(name)s: %(message)s', stream=sys.stdout)


if __name__ == '__main__':
    configure_logging()
    sys.exit(main())
