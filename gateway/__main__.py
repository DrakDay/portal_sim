"""Run the local viewer gateway (no Isaac Sim needed).

  live:    python -m gateway --live [--background pass_0002]     (sim/live.py running or started later)
  replay:  python -m gateway --replay pass_0003 [--rate 1.0] [--background pass_0002]
Then open http://<runtime.gateway.host>:<runtime.gateway.port>/ in a browser on this machine.
"""
from __future__ import annotations

import argparse
import logging
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def build_fusion_factory(app_cfg, background_pass: str | None):
    from fusion.background import Background
    from portal_core import Run
    from .fusion_worker import FusionWorker
    cfg, resources = app_cfg.as_dict(), app_cfg.resources
    lidar_cfg, fc = cfg['sensors']['lidar'], cfg['fusion']['lidar_online']
    cart, envelope = cfg['portal']['cart'], cfg['portal']['envelope']
    portal_cfg = dict(cart=dict(width_y=cart['width_y'], height=cart['height']), envelope=envelope)
    background = None
    if background_pass:
        background = Background.from_empty_run(Run(resources.run_input(background_pass)), lidar_cfg, fc['background_voxel_m'],
                                               fc['background_dilate_voxels'], resources=resources)
    vf = app_cfg.viewer.fusion

    def factory(on_result):
        return FusionWorker(lidar_cfg, cfg['fusion'], portal_cfg, background, cloud_every_scans=vf.cloud_every_scans,
                            cloud_max_points=vf.cloud_max_points, on_result=on_result)
    return factory, background


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--live', action='store_true')
    src.add_argument('--replay', help='recorded pass under runtime.runs_root')
    ap.add_argument('--rate', type=float, help='replay: initial rate (sim s per wall s; one of viewer.speed.choices); omit = paused at start')
    ap.add_argument('--background', help='empty-track pass for fusion background removal (overrides viewer.fusion.background_pass)')
    ap.add_argument('--no-fusion', action='store_true', help='do not run online fusion in the gateway')
    ap.add_argument('--port', type=int, help='override runtime.gateway.port')
    a = ap.parse_args(argv)
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    from portal_core import Run
    from portal_core.config import load_config
    from .app import Gateway
    from .server import make_server
    from .sources import LiveLink, ReplaySource
    from .state import LIVE, REPLAY

    overrides = {}
    if a.port is not None:
        overrides['runtime'] = {'gateway': {'port': a.port}}
    if a.no_fusion:
        overrides['viewer'] = {'fusion': {'enabled': False}}
    app_cfg = load_config(overrides=overrides or None)
    viewer, live, gw = app_cfg.viewer, app_cfg.runtime.live, app_cfg.runtime.gateway
    if a.rate is not None and a.rate not in viewer.speed.choices:
        ap.error(f'--rate must be one of {list(viewer.speed.choices)}')
    bg_pass = a.background or viewer.fusion.background_pass
    factory, background = build_fusion_factory(app_cfg, bg_pass) if viewer.fusion.enabled else (None, None)
    instruments = [dict(id=i.id, type=i.type, frame=i.frame) for i in app_cfg.sensors.instances]
    presets = {k: dict(label=v.label, follow_cart=v.follow_cart) for k, v in app_cfg.presentation.presets.items()}
    source_kind = LIVE if a.live else REPLAY
    gateway = Gateway(source_kind, viewer_cfg=viewer, presets=presets, instruments=instruments, fusion_factory=factory)
    if a.live:
        source = LiveLink(live, gateway.on_message, gateway.on_connection, ack_timeout_s=viewer.control_ack_timeout_s)
    else:
        run = Run(app_cfg.resources.run_input(a.replay))
        source = ReplaySource(run, gateway.on_message, rate=a.rate, status_hz=viewer.status_hz, rtf_window_s=viewer.rtf_window_s)
        gateway.on_connection(True, None)
    client_config = dict(source=source_kind, instruments=instruments, presets=presets,
                         default_preset=app_cfg.presentation.default_preset,
                         speed=dict(choices=list(viewer.speed.choices), allow_unthrottled=viewer.speed.allow_unthrottled),
                         stale_after_s=viewer.stale_after_s, rate_window_s=viewer.rate_window_s,
                         fusion=dict(enabled=viewer.fusion.enabled, background_pass=bg_pass if background else None),
                         replay_pass=a.replay)
    server = make_server(gateway, gw.host, gw.port, ROOT / 'viewer', client_config, keepalive_s=viewer.browser.keepalive_s)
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
    return 0


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(name)s: %(message)s', stream=sys.stdout)
    sys.exit(main())
