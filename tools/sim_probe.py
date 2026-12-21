"""Fast, isolated Isaac probes: check one subsystem in 1-3 minutes instead of a ~20 minute full run.

Every simulation-side question used to be answered the same way: start a full live mission, wait about
twenty minutes at RTF ~0.017, and read the result off the output -- or fail to, because the interesting
warning was in Kit's own log, which lands in the user profile and nobody opened. Checking that
`ptz_rgb.mp4` really is 1920x1080 cost a mission. So did finding out whether stopping the gantry cameras
helps, or why the 3DGS went grey.

This is the L1 tier of the three-tier scheme (ENGINEERING_STANDARDS, the refactoring plan):

    L0  ~10 s    the non-Isaac unittest suite; run before every commit
    L1  1-3 min  this tool; run when touching sim/ or the render path
    L2  ~20 min  the full demo; run once at a milestone

Modes:
  --mode ptz-video    (~30-60 s)  bare stage, PTZ pair only. Records both videos, writes one lossless
                                  frame each, and checks the resolutions ARE 1920x1080 and 640x512,
                                  that no frame was dropped, that nothing is black, and that the
                                  thermal frame is not flat.
  --mode render-load  (~2-3 min)  bare stage, render products added group by group, reporting ms/update
                                  and whether the 3DGS survived. --verify-pause measures what
                                  set_rendering(False) actually saves and that resuming is clean.
  --mode short-pass   (~1-2 min)  a very short Single Pass under PORTAL_SIM_ENV=fast_smoke.
                                  --render-latency measure: the "measure once" lever -- the warm-up
                                  probe runs and the pass fails unless it matches
                                  capture.render_latency writer_updates / get_data_updates.
  --mode mission-short(~2-3 min)  one near waypoint, for PhysX, the dock hold and PTZ aiming.

Output goes to wip/data/probes/<timestamp>/ (see the user's rule on intermediate files). It NEVER writes
to runs/: a probe is not a recording, and nothing downstream should be able to mistake one for a pass.

Kit's own log is directed into that directory and summarised on exit, every mode, always.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

MODES = ('ptz-video', 'render-load', 'short-pass', 'mission-short')
RENDER_GROUPS = ('presentation', 'rgb', 'thermal', 'lidar', 'ptz')
# Probes write here, never to runs/. A recording is produced by sim/capture.py and sim/live.py alone.
PROBE_ROOT = Path('wip') / 'data' / 'probes'


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        prog='sim_probe.py',
        description='Fast isolated Isaac probes (L1): one subsystem in 1-3 minutes, not a 20 minute run.',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='Output: wip/data/probes/<timestamp>/ . Never runs/.')
    ap.add_argument('--mode', required=True, choices=MODES, help='which probe to run')
    ap.add_argument('--updates', type=int, default=None,
                    help='timeline updates to run (default: per mode)')
    ap.add_argument('--out', default=None,
                    help='output directory (default: wip/data/probes/<timestamp>)')
    ap.add_argument('--include', nargs='*', choices=RENDER_GROUPS,
                    help='render-load: which render product groups to add')
    ap.add_argument('--bisect', action='store_true',
                    help='render-load: add the groups one at a time and report each step')
    ap.add_argument('--verify-pause', action='store_true',
                    help='render-load: measure set_rendering(False) and that resuming is clean')
    # capture.seal.pause_camera_rendering defaults to false [USER 2026-12-20]: every instrument keeps
    # running and streaming through a dispatch, which is what an operator watching one expects. The
    # probe turns it on deliberately when it is the thing being measured, rather than fast_smoke
    # turning it on behind the measurement's back (that overlay changes durations only).
    ap.add_argument('--pause-gantry', dest='pause_gantry', action='store_true', default=None,
                    help='mission-short: seal with capture.seal.pause_camera_rendering on (performance A/B)')
    ap.add_argument('--no-pause-gantry', dest='pause_gantry', action='store_false',
                    help='mission-short: seal without pausing the cameras (the configured default)')
    ap.add_argument('--no-seal', dest='seal', action='store_false', default=None,
                    help='mission-short: capture.seal.enabled off -- all seven gantry streams keep recording')
    ap.add_argument('--render-latency', dest='render_latency', choices=('apply', 'measure'), default=None,
                    help='short-pass / mission-short: capture.render_latency.mode (measure = run the warm-up '
                         'probe and fail the pass unless it matches the configured latency)')
    ap.add_argument('--json', default=None, help='also write the result JSON here')
    ap.add_argument('--keep-going', action='store_true',
                    help='report failed checks instead of exiting non-zero')
    return ap.parse_args(argv)


def probe_dir(out: str | None, mode: str) -> Path:
    if out is not None:
        return Path(out)
    stamp = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S')
    return ROOT / PROBE_ROOT / f'{stamp}_{mode}'


# --------------------------------------------------------------------------- checks

class Checks:
    """Named pass/fail results, so a probe reports findings rather than just printing numbers."""

    def __init__(self) -> None:
        self.results: list[dict] = []

    def check(self, name: str, ok: bool, detail: str = '') -> bool:
        self.results.append({'check': name, 'ok': bool(ok), 'detail': detail})
        print(f'  [{"PASS" if ok else "FAIL"}] {name}' + (f' -- {detail}' if detail else ''), flush=True)
        return bool(ok)

    @property
    def failed(self) -> list[dict]:
        return [r for r in self.results if not r['ok']]


# --------------------------------------------------------------------------- ptz-video

def probe_ptz_video(app, config, out: Path, updates: int, checks: Checks) -> dict:
    """Mount the PTZ pair on a bare stage, record both videos, verify what came out.

    Deliberately NOT a mission: no gantry instruments, no walking, no physics. The question is only what
    the payload's own cameras produce, and that is answered in about a second of simulated time.
    """
    import numpy as np
    from PIL import Image

    from portal_core.config.video import resolve_video_mapping
    from sim import runtime
    from sim.liveview.session import robot_context
    from sim.scene_builder.authoring.prim_paths import ScenePaths
    from sim.scene_builder.robot import capture as robot_capture
    from sim.scene_builder.robot import payload

    cfg = config.as_dict()
    paths = ScenePaths.from_config(cfg['scene']['paths'])
    ptz = cfg['sensors']['ptz']
    expected = {payload.RGB: tuple(ptz['rgb']['resolution']),
                payload.THERMAL: tuple(ptz['thermal']['resolution'])}
    print(f'ptz-video: expecting {payload.RGB} {expected[payload.RGB]}, '
          f'{payload.THERMAL} {expected[payload.THERMAL]}', flush=True)

    # The PRODUCTION scene, not an empty stage. An empty one is faster to open but gives the annotators
    # nothing: measured 2026-12-20, every buffer came back empty (0 of 30 frames) and Kit logged
    # "InstanceSegmentation : missing RenderVar InstanceMapSD". The semantics the segmentation annotator
    # reads, the lights the RGB camera needs and the geometry both look at all live in the built scene.
    # It is still isolated: no gantry instrument, no walking, no mission -- only this stage and the two
    # payload cameras.
    from pxr import UsdGeom
    scene = ROOT / cfg['scene']['output']
    if not scene.is_file():
        checks.check('scene asset present', False, f'{scene} (build it: sim/scene.py)')
        return dict(scene=str(scene))
    load = cfg['scene']['stage_load']
    stage = runtime.open_stage(app, scene, warmup_updates=load['warmup_updates'],
                               timeout_s=load.get('timeout_s'))
    if not stage.GetPrimAtPath(paths.robot):
        UsdGeom.Xform.Define(stage, paths.robot)
    ctx = robot_context(config, cfg, paths)
    info = payload.add_payload(stage, ctx)
    checks.check('payload cameras defined', set(info) == {payload.RGB, payload.THERMAL},
                 f'got {sorted(info)}')
    for which, size in expected.items():
        checks.check(f'{which} camera resolution {size[0]}x{size[1]}',
                     tuple(info[which]['resolution']) == size,
                     f"stage says {tuple(info[which]['resolution'])}")

    # Aim it at something: the payload looks along the body heading from the dock pose.
    dock = cfg['robot']['dock']
    rate = max(float(ptz[c]['video'].get('rate_hz') or 0.0) for c in ('rgb', 'thermal'))
    cap = robot_capture.PayloadCapture(ctx, video_rate_hz=rate)
    payload.aim(stage, ctx, body_xyz=dock['position_xyz_m'], body_yaw_deg=dock['yaw_deg'],
                pan_deg=0.0, tilt_deg=-10.0, zoom=1.0)
    # The timeline must PLAY: the payload renders on an RTX multi-tick product (tick_rate = the video
    # rate), and the renderer only honours a per-sensor tick while the timeline is running. Without it
    # the products never deliver -- which is what the first run of this probe measured.
    import omni.timeline
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    runtime.update(app, 20)                    # let the products deliver their first frames

    encoding = cfg['sensors']['video_encoding']
    updates_hz = float(cfg['capture']['timeline']['updates_hz'])
    channel_cfg = {
        payload.RGB: resolve_video_mapping(ptz['rgb']['video'], encoding,
                                          native_resolution=ptz['rgb']['resolution'],
                                          native_rate_hz=updates_hz),
        payload.THERMAL: resolve_video_mapping(ptz['thermal']['video'], encoding,
                                              native_resolution=ptz['thermal']['resolution'],
                                              native_rate_hz=updates_hz),
    }
    for which, resolved in channel_cfg.items():
        checks.check(f'{which} video resolves to {expected[which][0]}x{expected[which][1]}',
                     tuple(resolved['resolution']) == expected[which],
                     f"resolved {tuple(resolved['resolution'])} at {resolved['rate_hz']:g} Hz")

    thermal_cfg = None
    synth = _thermal_synthesizer(cfg, rate or updates_hz)
    if synth is not None:
        cap.video_synth = synth
        preview = ptz['thermal']['preview']
        thermal_cfg = dict(range_c=list(preview['range_c']),
                           palette_stops=ptz['thermal']['palettes'][preview['palette']],
                           palette=preview['palette'])
    video_dir = out / 'video'
    started = cap.start_video(video_dir, channel_cfg, thermal_cfg)
    checks.check('both videos opened', set(started) == {payload.RGB, payload.THERMAL},
                 f'started {sorted(started)}')

    every = max(1, round(updates_hz / rate)) if rate else 1
    for i in range(updates):
        app.update()
        if i % every == 0:
            cap.record_video_frame(dict(probe=True, update=i))
    summaries = cap.close_video()
    delivery = cap.video_diagnostics()

    # One lossless frame per camera, read straight from the annotators.
    frames = {}
    for which in sorted(cap.channels):
        raw = cap.channels[which]['annotator'].get_data()
        array = np.asarray(raw.get('data') if isinstance(raw, dict) else raw)
        if not array.size:
            checks.check(f'{which} still frame delivered', False, 'annotator buffer empty')
            continue
        picture = cap._video_rgb(which, array, seq=0)
        if picture is None:
            checks.check(f'{which} still frame renderable', False, 'no palette for the thermal frame')
            continue
        path = out / f'{which}.png'
        Image.fromarray(picture).save(path)
        frames[which] = dict(path=str(path), shape=list(picture.shape),
                             mean=float(np.mean(picture)), std=float(np.std(picture)))
        checks.check(f'{which} still frame is not black', float(np.mean(picture)) > 1.0,
                     f'mean {np.mean(picture):.2f}')

    for which, counters in delivery.items():
        checks.check(f'{which} recorded every sampled frame', counters.get('empty_buffer', 0) == 0,
                     f"recorded {counters.get('recorded')} of {counters.get('attempted')} "
                     f"(empty {counters.get('empty_buffer')}, rejected {counters.get('rejected')})")
        checks.check(f'{which} recorded at least one frame', counters.get('recorded', 0) > 0)

    for which, summary in (summaries or {}).items():
        mp4 = video_dir / f'{which}.mp4'
        checks.check(f'{which}.mp4 exists', mp4.is_file(), str(mp4))
        if mp4.is_file():
            checks.check(f'{which}.mp4 is not empty', mp4.stat().st_size > 1024,
                         f'{mp4.stat().st_size} bytes')
        # Unconditional: an unreadable file must FAIL, not vanish. `if shape is not None` would have
        # skipped this check -- the only one that reads the recorded bytes -- exactly when the recording
        # was broken, which is the case it exists to catch.
        shape = _mp4_resolution(mp4)
        checks.check(f'{which}.mp4 is {expected[which][0]}x{expected[which][1]}',
                     shape == expected[which],
                     f'file says {shape[0]}x{shape[1]}' if shape is not None
                     else 'could not read a track header from the file')

    thermal_frame = frames.get(payload.THERMAL)
    if thermal_frame is not None:
        checks.check('thermal frame is not flat', thermal_frame['std'] > 0.5,
                     f"std {thermal_frame['std']:.3f}")

    timeline.stop()
    cap.close()
    return dict(expected={k: list(v) for k, v in expected.items()},
                stage_resolutions={k: v['resolution'] for k, v in info.items()},
                resolved_video={k: v for k, v in channel_cfg.items()},
                started=started, summaries=summaries, delivery=delivery, frames=frames,
                sampled_every_updates=every, updates=updates)


def _thermal_synthesizer(cfg: dict, fps: float):
    """The payload's own thermal synthesiser, or None when thermal is not configured."""
    ptz = cfg['sensors']['ptz']
    if not ptz.get('thermal'):
        return None
    from synth.thermal import ThermalSynthesizer
    return ThermalSynthesizer(temperatures=cfg['temperatures'], scene_paths=cfg['scene']['paths'],
                              thermal=ptz['thermal'], seed=cfg['runtime']['seed'], stream='ptz_thermal',
                              defects=cfg['capture']['pass']['defects'], fps=fps)


def _mp4_resolution(path: Path):
    """(width, height) of a recorded MP4, read out of the container, or None if it cannot be read.

    Reading the FILE rather than trusting the configuration is the whole point of this probe: the
    configuration said 1920x1080 all along while the encoder was being handed another device's size.

    Parsed here rather than with OpenCV: cv2.VideoCapture cannot open these files in this Isaac build
    (measured 2026-12-20 -- isOpened() False, dimensions 0x0, because the H.264 decoder is absent), so
    using it would silently skip the one check this probe exists for. The track header is plain bytes
    and needs no codec: ISO/IEC 14496-12 `tkhd`, whose last two 16.16 fixed-point fields are the track's
    display width and height.
    """
    if not path.is_file():
        return None
    data = path.read_bytes()
    best = None
    offset = 0
    while True:
        offset = data.find(b'tkhd', offset)
        if offset < 0:
            break
        # tkhd payload starts after the 4-byte type: version(1) flags(3) then the fields.
        body = offset + 4
        if body >= len(data):
            break
        version = data[body]
        # v0: creation(4) modification(4) track_id(4) reserved(4) duration(4)   = 24 after version+flags
        # v1: creation(8) modification(8) track_id(4) reserved(4) duration(8)   = 32
        head = 4 + (32 if version == 1 else 20)
        # ... then reserved(8) layer(2) alternate_group(2) volume(2) reserved(2) matrix(36)
        fixed = head + 8 + 2 + 2 + 2 + 2 + 36
        end = body + fixed + 8
        if end <= len(data):
            width = int.from_bytes(data[body + fixed:body + fixed + 4], 'big') >> 16
            height = int.from_bytes(data[body + fixed + 4:body + fixed + 8], 'big') >> 16
            if width and height:
                best = (width, height)      # the video track; a file here has exactly one
        offset += 4
    return best


# --------------------------------------------------------------------------- render-load

def _group_products(cfg, paths, groups, ctx=None):
    """(group, stream, camera prim path, resolution, tick_rate_hz) for each product a group owns.

    Resolutions AND tick rates are the configured ones, so a timing is a timing of what the project
    actually renders. The tick matters as much as the resolution: a multi-tick camera renders on its own
    grid (3 RGB at 20 Hz + 2 thermal at 30 Hz = 120 renders/s) while an every-update product renders 60
    times a second each (300 for the same five). Timing the wrong shape overstated the gantry's cost by a
    factor of nearly three -- measured 2026-12-20, see wip/explore/FINDINGS_render_product_pause.md.
    """
    import itertools
    instances = cfg['sensors']['instances']
    from sim.acquisition.camera_common import tick_rate
    rgb = cfg['sensors']['rgb']
    rgb_live = rgb['profiles']['live']
    rgb_tick = tick_rate(rgb.get('render_mode', 'every_update'), rgb_live['fps'])
    th = cfg['sensors']['thermal']
    th_tick = tick_rate(th['render_mode'], th['fps'])
    ptz = cfg['sensors']['ptz']
    # Both payload heads share one tick: the faster of the two enabled video channels, exactly as
    # sim/liveview/mission_phase.py computes it before handing it to PayloadCapture.
    ptz_rates = [float(ptz[ch]['video'].get('rate_hz') or 0.0) for ch in ('rgb', 'thermal')
                 if ptz[ch]['video']['enabled']]
    ptz_tick = max(ptz_rates) if ptz_rates else 0.0
    wanted = []
    for group in groups:
        if group == 'presentation':
            # The presentation camera has no tick: sim/liveview/session.py creates a plain Replicator
            # product for it, rendering every update.
            wanted.append((group, 'presentation', cfg['presentation']['camera_path'],
                           tuple(cfg['presentation']['resolution']), 0.0))
        elif group in ('rgb', 'thermal'):
            res = tuple(rgb_live['resolution']) if group == 'rgb' else tuple(th['resolution'])
            tick = rgb_tick if group == 'rgb' else th_tick
            for inst in instances:
                if inst['type'] == group:
                    wanted.append((group, inst['id'], paths.sensor_camera(inst['id']), res, tick))
        elif group == 'lidar':
            # LiDAR is not a render product in this sense: its returns come from the RTX sensor path,
            # not a camera texture. Reported so the omission is visible rather than silent.
            continue
        elif group == 'ptz':
            from sim.scene_builder.robot import payload
            if ctx is None:
                continue                      # the payload is not on this stage
            for which, block in ((payload.RGB, ptz['rgb']), (payload.THERMAL, ptz['thermal'])):
                # payload.camera_path, not a path spelled out here: the payload mount is a SIBLING of
                # the robot, not a child of it, and guessing that wrong is how a camera ends up
                # inheriting the dock pose for a whole run (2026-12-18).
                wanted.append((group, which, payload.camera_path(ctx, which),
                               tuple(block['resolution']), ptz_tick))
    return list(itertools.chain(wanted))


def _attach_probe_camera(rep, cam_path: str, res, tick: float) -> dict:
    """One camera built the way production builds it, as a camera_common channel.

    `tick > 0` means `rtx_multitick`: an `RtxCamera` + `CameraSensor`, whose annotator goes on the
    sensor's render product PATH (a writer or annotator on the wrapper object receives nothing). `tick
    == 0` is a plain Replicator product. Returned in the shape `camera_common.channel_texture` reads, so
    the probe pauses exactly what a capture would.
    """
    annotator = rep.AnnotatorRegistry.get_annotator('rgb')
    if tick > 0:
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
        camera = RtxCamera(cam_path, tick_rate=float(tick))
        sensor = CameraSensor(camera, resolution=(int(res[1]), int(res[0])))
        annotator.attach([str(sensor.render_product.GetPath())])
        return dict(camera=camera, sensor=sensor, annotator=annotator, tick_rate=float(tick))
    product = rep.create.render_product(cam_path, (int(res[0]), int(res[1])))
    annotator.attach(product)
    return dict(product=product, sensor=None, annotator=annotator, tick_rate=0.0)


def probe_render_load(app, config, out: Path, updates: int, checks: Checks, *,
                      include=None, bisect: bool = False, verify_pause: bool = False) -> dict:
    """Add render products group by group on the production stage, timing each step.

    Answers "what does each group cost" and "did the 3DGS survive" without a pass, and with
    --verify-pause measures what set_rendering(False) saves -- the saving commit 2.3 is built on.
    """
    import numpy as np
    import omni.replicator.core as rep
    import omni.timeline

    from sim import runtime
    from sim.acquisition.camera_common import detach_and_destroy
    from sim.scene_builder.authoring.prim_paths import ScenePaths

    cfg = config.as_dict()
    scene = ROOT / cfg['scene']['output']
    if not scene.is_file():
        checks.check('scene asset present', False, f'{scene} (build it: sim/scene.py)')
        return dict(scene=str(scene), steps=[])
    paths = ScenePaths.from_config(cfg['scene']['paths'])
    load = cfg['scene']['stage_load']
    stage = runtime.open_stage(app, scene, warmup_updates=load['warmup_updates'],
                               timeout_s=load.get('timeout_s'))
    # Playing, or a multi-tick product never delivers and every timing would be of nothing.
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    runtime.update(app, 20)

    groups = list(include or RENDER_GROUPS)
    ctx = None
    if 'ptz' in groups:
        from pxr import UsdGeom

        from sim.liveview.session import robot_context
        from sim.scene_builder.robot import payload
        ctx = robot_context(config, cfg, paths)
        if not stage.GetPrimAtPath(paths.robot):
            UsdGeom.Xform.Define(stage, paths.robot)
        payload.add_payload(stage, ctx)
        dock = cfg['robot']['dock']
        payload.aim(stage, ctx, body_xyz=dock['position_xyz_m'], body_yaw_deg=dock['yaw_deg'],
                    pan_deg=0.0, tilt_deg=-10.0, zoom=1.0)

    steps = [dict(step='baseline', groups=[], products=0,
                  ms_per_update=_time_updates(app, updates))]
    print(f"  baseline (stage only, no render product): {steps[0]['ms_per_update']:.2f} ms/update",
          flush=True)
    checks.check('baseline is plausible', 0.0 < steps[0]['ms_per_update'] < 10_000.0,
                 f"{steps[0]['ms_per_update']:.2f} ms/update")

    channels: dict[str, dict] = {}
    added: list[str] = []
    # bisect: one group at a time, each timed on top of the previous -- so a group's own cost is the
    # difference between consecutive rows. Without it, everything is added and timed once.
    stages = [[g] for g in groups] if bisect else [groups]
    for stage_groups in stages:
        for group, stream, cam_path, res, tick in _group_products(cfg, paths, stage_groups, ctx):
            if not stage.GetPrimAtPath(cam_path).IsValid():
                checks.check(f'{group}/{stream} camera on stage', False, cam_path)
                continue
            channels[stream] = _attach_probe_camera(rep, cam_path, res, tick)
            print(f'  + {group:12s} {stream:16s} {res[0]}x{res[1]}'
                  f"{f' @ {tick:g} Hz tick' if tick else ' every update'}", flush=True)
        added.extend(stage_groups)
        runtime.update(app, 15)
        ms = _time_updates(app, updates)
        splat = _splat_alive(channels, np)
        steps.append(dict(step='+'.join(stage_groups), groups=list(added), products=len(channels),
                          ms_per_update=ms, splat_alive=splat))
        delta = ms - steps[-2]['ms_per_update']
        print(f"  = after {'+'.join(stage_groups):22s} {ms:7.2f} ms/update  ({delta:+.2f})"
              f"   3DGS {'alive' if splat else 'NOT VISIBLE'}", flush=True)
        # The 3DGS going grey or vanishing under load is the failure this mode was asked to watch for.
        checks.check(f"3DGS still rendering after {'+'.join(stage_groups)}", splat is not False,
                     'no camera reported a non-flat frame' if splat is False else '')

    result = dict(scene=str(scene), groups=groups, bisect=bisect, steps=steps,
                  products=sorted(channels),
                  tick_rates={s: c['tick_rate'] for s, c in channels.items()})
    if verify_pause:
        result['pause'] = _verify_pause(app, channels, updates, checks, np, runtime)
    timeline.stop()
    for channel in channels.values():
        detach_and_destroy(channel)
    return result


def _channel_frame(channel: dict, np):
    """One channel's current frame as an array, however it was built; empty when nothing was delivered."""
    array = channel['annotator'].get_data()
    if hasattr(array, 'numpy'):
        array = array.numpy()
    return np.asarray(array)


def _splat_alive(channels: dict, np) -> bool | None:
    """Is anything actually being rendered? None when no annotator has delivered yet.

    A flat frame is the signature of the 3DGS background disappearing: the room IS the 3DGS, so a camera
    looking at it returns an almost constant image when the splats are gone.
    """
    seen = False
    for channel in channels.values():
        array = _channel_frame(channel, np)
        if not array.size:
            continue
        seen = True
        if float(np.std(array[..., :3])) > 1.0:
            return True
    return False if seen else None


def _verify_pause(app, channels: dict, updates: int, checks: Checks, np, runtime) -> dict:
    """Measure what pausing every render product saves, and that resuming comes back clean.

    This is the measurement the gantry pause of commit 2.3 rests on, taken on the real stage with the
    cameras built as the captures build them -- which is the whole point, because the same five cameras
    measured as every-update Replicator products looked nearly three times as expensive.
    """
    from sim.acquisition.camera_common import set_channels_rendering

    if not channels:
        checks.check('pause measured', False, 'no render products to pause')
        return {}
    before = _time_updates(app, updates)
    # set_channels_rendering raises if any channel's switch is unreachable or disagrees with what was
    # asked, so reaching the next line IS the "every product reports paused" check.
    states_off = set_channels_rendering(channels, False, label='probe')
    checks.check('every product reports paused', not any(states_off.values()),
                 f'{sum(1 for v in states_off.values() if v)} still enabled')
    runtime.update(app, 10)
    paused = _time_updates(app, updates)
    states_on = set_channels_rendering(channels, True, label='probe')
    checks.check('every product reports resumed', all(states_on.values()))
    runtime.update(app, 20)
    resumed = _time_updates(app, updates)
    black = []
    for stream, channel in channels.items():
        array = _channel_frame(channel, np)
        if not array.size or float(np.mean(array[..., :3])) <= 1.0:
            black.append(stream)
    checks.check('no black frame after resuming', not black, f'black: {black}' if black else '')
    saved = before - paused
    print(f'  pause: {before:.2f} -> {paused:.2f} ms/update ({saved:+.2f}, '
          f'{100 * saved / before:+.1f} %), resumed {resumed:.2f}', flush=True)
    checks.check('pausing saves measurable time', saved > 0.0, f'{saved:+.2f} ms/update')
    return dict(enabled_ms=before, paused_ms=paused, resumed_ms=resumed, saved_ms=saved,
                saved_fraction=saved / before if before else None,
                black_after_resume=black, products=sorted(channels))


def _gantry_deliveries(session) -> dict:
    """Frames each gantry camera has had DELIVERED this pass, from the captures' own gate counters.

    The counter the gate increments first, before any decision about keeping the frame: a paused camera
    stops advancing it, and a resumed one starts again. That makes it the record of whether the renderer
    is actually producing for that camera, which no switch state can tell you.
    """
    out = {}
    for capture in (session.cap.rgb_capture, session.cap.thermal_capture):
        if capture is None:
            continue
        for stream, channel in capture.channels.items():
            gate = channel.get('gate')
            if gate is not None:
                out[stream] = int(gate.counters['delivered'])
    return out


def _step_many(session, count: int, *, mission: bool = False) -> float:
    """Drive the live session's OWN step `count` times; returns ms per update.

    A bare `app.update()` renders and delivers, but it does not advance the pass: the cart's pose, the
    warm-up latency probe and `cap.timed_update` (which is where every writer callback fires) all live
    inside `_step`/`_step_mission`. Timing the app directly measures the render and nothing else, and
    leaves the pass unable to finish its warm-up.
    """
    step = session._step_mission if mission else session._step
    start = time.perf_counter()
    ran = 0
    for _ in range(count):
        step()
        ran += 1
        if mission and session.mission is None:
            break                 # the robot came home early; divide by what actually ran
    return (time.perf_counter() - start) * 1e3 / max(ran, 1)


def _time_updates(app, count: int) -> float:
    start = time.perf_counter()
    for _ in range(count):
        app.update()
    return (time.perf_counter() - start) * 1e3 / max(count, 1)


# --------------------------------------------------------------------------- pass modes

def probe_short_pass(app, config, out: Path, updates: int, checks: Checks) -> dict:
    """A very short Single Pass: every instrument delivers, the configured render latency is applied (or, with
    --render-latency measure, measured and matched), nothing fails.

    Requires PORTAL_SIM_ENV=fast_smoke, which shortens the travel to 0.25 m each way. Without it this
    would be the ordinary ~20 minute pass and there would be no point running it here.

    The pass is a real one -- the same CaptureSession the project records with -- so its manifest is
    read back rather than its log believed. It writes into the probe directory, never runs/.
    """
    import os

    cfg = config.as_dict()
    if abs(cfg['capture']['pass']['x_end'] - cfg['capture']['pass']['x_start']) > 1.0:
        checks.check('fast_smoke overlay active', False,
                     f"travel is {abs(cfg['capture']['pass']['x_end'] - cfg['capture']['pass']['x_start'])} m; "
                     'run with PORTAL_SIM_ENV=fast_smoke')
        return {}
    checks.check('fast_smoke overlay active', True,
                 f"travel {cfg['capture']['pass']['x_start']} -> {cfg['capture']['pass']['x_end']} m "
                 f"at {cfg['capture']['pass']['speed_mps']} m/s")
    checks.check('probe output is not the recordings root', 'PORTAL_SIM_RUNS_ROOT' in os.environ,
                 'set by main(); a probe pass must not land in runs/')

    # Imported here, immediately before use, exactly as sim/capture.py does it: that entry point exits
    # 0 on this same workload while an earlier version of this probe (importing CaptureSession at the
    # top of the function) came back with -1 from Kit's shutdown on an otherwise clean run.
    from sim.acquisition.session import CaptureSession
    started = time.perf_counter()
    CaptureSession(app, config, ROOT, live=False).run()
    elapsed = time.perf_counter() - started

    # The session writes under resources.OUTPUT, with resources.runs as a reserved root it refuses to
    # write into (sim/acquisition/session.py RunWriter). Both are redirected into the probe directory.
    passes = sorted(config.resources.output.glob('pass_*'))
    checks.check('the pass was recorded', bool(passes), str(config.resources.output))
    if not passes:
        return dict(elapsed_s=elapsed)
    recording = passes[-1]
    manifest = json.loads((recording / 'manifest.json').read_text(encoding='utf-8'))
    streams = manifest.get('streams') or {}
    # The acoustic arrays are configured GEOMETRY for hardware that is still TBD: there is no
    # synthesiser for them (synth/ holds thermal only) and sim/acquisition/session.py lists acoustic
    # among the kinds a pass is expected not to record. Demanding a stream from them made this probe
    # report a project defect that does not exist (measured 2026-12-20, first run of this mode).
    recording_types = {'rgb', 'thermal', 'lidar'}
    configured = {i['id'] for i in cfg['sensors']['instances'] if i['type'] in recording_types}
    recorded = {s for s in streams if s in configured}
    checks.check('every recording instrument produced a stream', recorded == configured,
                 f'missing {sorted(configured - recorded)}' if recorded != configured
                 else f'{len(recorded)} of {len(configured)} streams')
    for stream in sorted(recorded):
        frames = streams[stream].get('frames', streams[stream].get('scans'))
        checks.check(f'{stream} delivered frames', bool(frames), f'{frames} frames')
    latency = (manifest.get('time_base') or {}).get('render_latency') or {}
    _check_render_latency(cfg['capture']['render_latency'], latency, checks)
    print(f'  short pass recorded {recording.name} in {elapsed:.1f} s wall', flush=True)
    return dict(elapsed_s=round(elapsed, 2), recording=str(recording),
                streams={s: streams[s].get('frames', streams[s].get('scans')) for s in sorted(recorded)},
                render_latency=latency)


def _check_render_latency(configured: dict, recorded: dict, checks: Checks) -> None:
    """The pass applied the configured render latency; in measure mode the probe also measured and matched it."""
    paths = ('writer_updates', 'get_data_updates')
    applied = {k: recorded.get(k) for k in paths}
    checks.check('the configured render latency was applied', applied == {k: configured[k] for k in paths}
                 and recorded.get('mode') == configured['mode'],
                 f"mode {recorded.get('mode')}, {applied}; configured {configured['mode']}, "
                 f"{ {k: configured[k] for k in paths} }")
    if configured['mode'] == 'measure':
        measured = recorded.get('measured') or {}
        checks.check('measure mode: the probe matched the configured latency', recorded.get('check') == 'passed',
                     f"check {recorded.get('check')}; measured writer {measured.get('writer_updates')}, multi-tick "
                     f"{ {r: v['updates'] for r, v in (measured.get('multi_tick') or {}).items()} }, get_data "
                     f"{measured.get('get_data_updates')}")
    else:
        checks.check('apply mode: no probe measured or moved the cart', 'measured' not in recorded,
                     'a measurement is recorded' if 'measured' in recorded else '')


def probe_mission_short(app, config, out: Path, updates: int, checks: Checks) -> dict:
    """One near waypoint: PhysX, the dock hold, PTZ aiming, and the gantry pause at the seal.

    Drives a real `LiveSession` by calling the same methods its control loop calls, rather than talking
    to it over the control channel: the probe IS the operator here, and a socket in between would only
    add a way for the test to hang.

    What it is for, beyond "the robot walked": `capture.seal.pause_camera_rendering` stops the five
    gantry cameras when the robot is dispatched, and the contract is that the two LiDAR keep publishing
    to the viewer regardless. Both halves are measured here, on a real dispatch -- the saving
    (ms/update before and during the mission) and the point clouds that must keep arriving.
    """
    import os

    cfg = config.as_dict()
    robot = cfg['robot']
    if not robot['enabled']:
        checks.check('the robot is enabled', False,
                     'robot.enabled is false; it ships true (config/platforms/robot.yaml)')
        return {}
    waypoints = robot['waypoints']
    checks.check('fast_smoke shortened the mission', len(waypoints) == 1,
                 f'{len(waypoints)} waypoints; run with PORTAL_SIM_ENV=fast_smoke for one')
    checks.check('probe output is not the recordings root', 'PORTAL_SIM_RUNS_ROOT' in os.environ,
                 'set by main(); a probe dispatch must not land in runs/')

    from portal_core.live.control import IDLE, next_state
    from sim import runtime as sim_runtime
    from sim.liveview.session import LiveSession

    scene = ROOT / cfg['scene']['output']
    if not scene.is_file():
        checks.check('scene asset present', False, f'{scene} (build it: sim/scene.py)')
        return {}
    session = LiveSession(app, config, ROOT, scene)
    result: dict = {}
    try:
        session.setup()
        sealing = session.recording.enabled
        pausing = sealing and session.recording.pause_camera_rendering
        print(f'  capture.seal: enabled={sealing}, pause_camera_rendering='
              f'{session.recording.pause_camera_rendering}', flush=True)

        # A dispatch needs the timeline to have run (the articulation gets its physics views from
        # play()), so a short pass comes first -- exactly as the viewer requires of the operator.
        session._start_pass(save=False)
        # next_state takes a COMMAND, not a target state: 'start' and 'mission' are what the control
        # channel sends. Passing the state names raised CommandRejected("unknown command 'running'")
        # on the first run of this mode (2026-12-20).
        session.state = next_state(IDLE, 'start')
        # `session._step()`, NEVER a bare app.update(): the pass's pose, its warm-up latency probe and
        # every writer callback hang off `cap.timed_update` inside it. Driving the app directly left the
        # probe unmeasured and no scan processed, and the pass then failed with "render latency not
        # measured before the acquisition window" (measured 2026-12-20, second run of this mode).
        #
        # Long enough to clear warm-up and reach the acquisition window, so the cart is in frame and the
        # LiDAR is delivering before the robot is dispatched.
        warmup_updates = int(session.plan.warmup_s * session.plan.updates_hz) + 2
        _step_many(session, warmup_updates)
        before = _step_many(session, min(updates, 40))
        pass_scans = dict(session.cap.published)
        print(f'  pass running: {before:.2f} ms/update, '
              f'{sum(pass_scans.values())} scans published so far', flush=True)
        _check_render_latency(cfg['capture']['render_latency'], session.cap.render_latency, checks)
        checks.check('no probe is still moving the cart', session.cap.probe is None,
                     'still measuring; the pass would fail at the window' if session.cap.probe is not None else '')
        checks.check('the pass is publishing scans', sum(pass_scans.values()) > 0,
                     f'{pass_scans}')

        started = time.perf_counter()
        session._start_mission(save=True)
        session.state = next_state(session.state, 'mission')
        checks.check('the dispatch applied the configured seal',
                     session.recording.sealed is sealing,
                     f'sealed={session.recording.sealed} with capture.seal.enabled={sealing}'
                     + (f' ({session.recording.why})' if session.recording.why else ''))
        paused = session.recording.paused_cameras
        checks.check('the cameras were paused exactly when configured', bool(paused) is pausing,
                     f'paused {sorted(paused)}' if paused else 'none were paused')

        # Count what reaches the browser while the recording is sealed, per stream. [USER 2026-12-20]
        # the five gantry cameras keep streaming their preview through a dispatch even though nothing
        # they see is written, so "did the viewer go dark" is a question with a number behind it. Counted
        # by wrapping the real publish_frame rather than by a proxy: the question is whether a message
        # was actually sent.
        previews: dict = {}
        _publish_frame = session.publisher.publish_frame

        def _counting_publish_frame(entry, jpeg):
            stream = entry.get('stream')
            if stream:
                previews[stream] = previews.get(stream, 0) + 1
            return _publish_frame(entry, jpeg)

        session.publisher.publish_frame = _counting_publish_frame

        # The mission runs. Scans published DURING it are the contract: the browser's 3-D view must go
        # on showing the robot walk, with the cameras paused and nothing written to disk.
        at_dispatch = sum(session.cap.published.values()) + session.cap.sealed_scans
        timed = min(updates, 40)
        during = _step_many(session, timed, mission=True)
        # `self.mission is not None` is the loop's own condition for a dispatch still being out
        # (_step_mission clears it and moves the state on when the state machine ends).
        steps = timed
        while session.mission is not None and steps < updates:
            session._step_mission()
            steps += 1
        checks.check('the mission ended within the update budget', session.mission is None,
                     f'still out after {steps} steps')
        elapsed = time.perf_counter() - started
        published_during = sum(session.cap.published.values()) + session.cap.sealed_scans - at_dispatch
        checks.check('the LiDAR kept publishing through the mission', published_during > 0,
                     f'{published_during} scans published while sealed '
                     f'({session.cap.sealed_scans} of them withheld from disk)')
        # With the seal on, scans are published and deliberately not written; with it off they are
        # written like any other, so there is nothing withheld to count.
        checks.check('the seal withheld scans from disk exactly when configured',
                     (session.cap.sealed_scans > 0) is sealing,
                     f'{session.cap.sealed_scans} published and not written, '
                     f'capture.seal.enabled={sealing}')
        # Reported, not asserted: a mission update does different work from a pass update (PhysX
        # substeps, the policy, the payload) so the difference is not a measure of the pause. What the
        # pause did to RENDERING is measured below, the same way on both sides of the resume.
        saved = before - during
        print(f'  loop: {before:.2f} ms/update in the pass -> {during:.2f} during the mission '
              f'({saved:+.2f}); {published_during} scans published, {steps} mission steps '
              f'in {elapsed:.1f} s wall', flush=True)

        session.publisher.publish_frame = _publish_frame
        gantry = {i['id'] for i in cfg['sensors']['instances'] if i['type'] in ('rgb', 'thermal')}
        gantry_previews = {s: n for s, n in previews.items() if s in gantry}
        print(f'  previews published while sealed: {dict(sorted(previews.items()))}', flush=True)
        # With the cameras PAUSED there is nothing to preview -- that is the point of pausing them. With
        # the configured default (pause off) every gantry camera must keep reaching the browser, which
        # is the requirement that sent this check here: until 2026-12-20 the live JPEG sat after
        # `if kept is None: return` in both captures, so all five panels went dark the moment the cart
        # left its window, which is also when the recording seals.
        if sealing and not pausing:
            missing = sorted(gantry - set(gantry_previews))
            checks.check('every gantry camera kept previewing through the sealed dispatch', not missing,
                         f'nothing published for {missing}' if missing else f'{gantry_previews}')

        # The mission object is gone once its state machine ends (_step_mission closes it and keeps the
        # summary for the manifest), so the summary is what there is to read.
        status = session.last_mission_summary or {}
        checks.check('the mission reported no failure', not status.get('failure'),
                     str(status.get('failure')))
        captures = status.get('captures') or {}
        checks.check('the payload photographed a waypoint', bool(captures), f'{sorted(captures)}')
        outcomes = status.get('outcomes')
        checks.check('every waypoint reported an outcome', bool(outcomes), json.dumps(outcomes))

        # Resuming must be lossless: the next recording renders again.
        #
        # Measured here and NOT compared with a render cost. Two attempts to do that on 2026-12-20 both
        # measured something else: the mission's teardown has already removed the payload's two render
        # products (and, until 2026-12-21, the PhysicsScene), so the stacks differ, and it PAUSES the
        # timeline, without which a multi-tick product renders nothing at all -- which gave 23.48 ms/update
        # "paused" against 12.01 "resumed", and then 84.99 against 503.52 with the timeline played. What the pause saves
        # is measured properly by `--mode render-load --verify-pause`, which changes one thing at a time.
        session.timeline.play()
        sim_runtime.update(app, 10)
        session._unseal_recording()
        checks.check('rendering resumed for the next recording', not session.recording.sealed)
        if pausing:
            # Kit reporting the switch back on is necessary; it is not proof. The proof is a DELIVERY,
            # and the gate's counter is the delivery record.
            states = session.recording._set_rendering(True)
            checks.check('every gantry camera reports rendering again',
                         bool(states) and all(states.values()), json.dumps(states))
            delivered0 = _gantry_deliveries(session)
            sim_runtime.update(app, 30)
            delivered = _gantry_deliveries(session)
            stalled = sorted(s for s, n in delivered.items() if n <= delivered0.get(s, 0))
            # A capture the mission's teardown has already stopped accepts nothing, whatever its cameras
            # are doing: `_finish_mission_capture` calls `capture.stop()` for an unsaved dispatch, which
            # clears `accepting` and detaches the writers. Reported rather than failed in that case --
            # it is correct behaviour, and asking a closed capture for a frame is the probe's mistake,
            # which this check made twice before it was written down.
            accepting = [c.accepting for c in (session.cap.rgb_capture, session.cap.thermal_capture)
                         if c is not None]
            if all(accepting):
                checks.check('every gantry camera delivered a frame after the resume', not stalled,
                             f'no new delivery from {stalled}' if stalled
                             else f'{ {s: delivered[s] - delivered0.get(s, 0) for s in delivered} }')
            else:
                print('  (the captures were stopped with the dispatch, so no delivery is expected; '
                      'the resume itself is verified by --mode render-load --verify-pause)', flush=True)
        result = dict(elapsed_s=round(elapsed, 2), mission_steps=steps,
                      ms_per_update=dict(pass_running=before, mission=during,
                                         loop_difference=round(saved, 3),
                                         note='the pass and the mission do different work per update '
                                              '(PhysX substeps, the policy, the payload), so the '
                                              'difference is not a measure of the gantry pause; for '
                                              'that see --mode render-load --verify-pause'),
                      scans_published_during_mission=published_during,
                      scans_withheld_from_disk=int(session.cap.sealed_scans),
                      previews_published_while_sealed=dict(sorted(previews.items())),
                      paused_cameras=sorted(paused) if paused else [],
                      seal=session.recording.status(), mission_status=status)
    finally:
        try:
            session.close()
        except Exception as exc:  # noqa: BLE001 - report what was measured even if teardown complains
            print(f'  (closing the live session raised {type(exc).__name__}: {exc})', flush=True)
    return result


PROBES = {
    'ptz-video': (probe_ptz_video, 60),
    'render-load': (probe_render_load, 60),
    'short-pass': (probe_short_pass, 200),
    'mission-short': (probe_mission_short, 400),
}


# --------------------------------------------------------------------------- entry point

def main(argv=None) -> int:
    args = parse_args(argv)
    sys.path.insert(0, str(ROOT))
    from portal_core.config import load_config
    from portal_core.diagnostics.kit_log import format_kit_log_summary, scan_kit_log
    from sim import runtime

    out = probe_dir(args.out, args.mode)
    out.mkdir(parents=True, exist_ok=True)
    kit_log = out / 'kit.log'
    # A probe that records a pass writes it under the probe directory, never into runs/. Done by
    # pointing the resource root at it BEFORE the configuration is loaded, so every path the session
    # derives follows -- rather than by trusting the session not to write where it always writes.
    if args.mode in ('short-pass', 'mission-short'):
        import os
        os.environ['PORTAL_SIM_RUNS_ROOT'] = str(out / 'runs')
        os.environ.setdefault('PORTAL_SIM_OUTPUT_ROOT', str(out / 'output'))
    # capture.seal is a BEHAVIOUR switch, so a probe that measures it says so on the command line
    # rather than having fast_smoke turn it on (that overlay changes durations only, and a test
    # enforces the boundary). Omitted, the configured defaults stand.
    overrides = {}
    seal = {k: v for k, v in (('enabled', args.seal),
                              ('pause_camera_rendering', args.pause_gantry)) if v is not None}
    if seal:
        overrides.setdefault('capture', {})['seal'] = seal
    if args.render_latency is not None:
        overrides.setdefault('capture', {})['render_latency'] = {'mode': args.render_latency}
    config = load_config(overrides=overrides)
    # Guard the rule rather than trust it: a probe must never be mistaken for a recording. Checked the
    # other way round from the obvious -- the probe directory must not sit inside the PROJECT's runs
    # root, while the pass modes above deliberately put a runs root inside the probe directory.
    project_runs = (ROOT / 'runs').resolve()
    if out.resolve() == project_runs or project_runs in out.resolve().parents:
        raise SystemExit(f'refusing to write a probe into the recordings directory: {out}')

    probe, default_updates = PROBES[args.mode]
    updates = args.updates if args.updates is not None else default_updates
    print(f'sim_probe {args.mode}: {updates} updates -> {out}', flush=True)

    checks = Checks()
    started = time.perf_counter()
    app = runtime.start_app(kit_log_path=kit_log)
    result: dict = {}

    def body():
        """Everything, INCLUDING the report: runtime.run_and_close ends the process when it closes Kit,
        so anything written after it would never run (measured 2026-12-20: the first version of this
        probe produced no probe.json at all)."""
        failure = None
        try:
            result.update(probe(app, config, out, updates, checks,
                                **({'include': args.include, 'bisect': args.bisect,
                                    'verify_pause': args.verify_pause} if args.mode == 'render-load' else {})))
        except Exception as exc:  # noqa: BLE001 - recorded in the report, then re-raised for the exit code
            failure = f'{type(exc).__name__}: {exc}'
            checks.check('probe ran to completion', False, failure)
        elapsed = time.perf_counter() - started
        # Kit is still running, so its log is not flushed in full; what is there is still worth reading,
        # and the categories that matter (asset loads, RTX, PhysX) are written as they happen.
        summary = scan_kit_log(kit_log)
        report = dict(mode=args.mode, updates=updates, output=str(out), elapsed_s=round(elapsed, 2),
                      checks=checks.results, failed=len(checks.failed), result=result,
                      kit_log=summary, failure=failure)
        payload = json.dumps(report, indent=2, default=str)
        (out / 'probe.json').write_text(payload, encoding='utf-8')
        if args.json:
            Path(args.json).write_text(payload, encoding='utf-8')
        print('', flush=True)
        print(format_kit_log_summary(summary), flush=True)
        print(f'\n{args.mode}: {len(checks.results) - len(checks.failed)}/{len(checks.results)} checks '
              f'passed in {elapsed:.1f} s wall -> {out}', flush=True)
        if failure is not None:
            raise RuntimeError(failure)
        if checks.failed and not args.keep_going:
            raise RuntimeError(f'{len(checks.failed)} checks failed')

    return runtime.run_and_close(app, body)


if __name__ == '__main__':
    sys.exit(main())
