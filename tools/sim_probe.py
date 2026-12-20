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
        shape = _mp4_resolution(mp4)
        if shape is not None:
            checks.check(f'{which}.mp4 is {expected[which][0]}x{expected[which][1]}',
                         shape == expected[which], f'file says {shape[0]}x{shape[1]}')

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

def probe_render_load(app, config, out: Path, updates: int, checks: Checks, *,
                      include=None, bisect: bool = False, verify_pause: bool = False) -> dict:
    """Add render products group by group on the production stage, timing each step.

    Answers "what does each group cost" and "did the 3DGS survive" without a pass, and with
    --verify-pause measures what set_rendering(False) saves -- the question commit 2.3 exists to answer.
    """
    from sim import runtime

    cfg = config.as_dict()
    scene = ROOT / cfg['scene']['output']
    if not scene.is_file():
        checks.check('scene asset present', False, f'{scene} (build it: sim/scene.py)')
        return dict(scene=str(scene), steps=[])
    runtime.open_stage(app, scene, warmup_updates=cfg['scene']['stage_load']['warmup_updates'],
                       timeout_s=cfg['scene']['stage_load'].get('timeout_s'))
    groups = list(include or RENDER_GROUPS)
    steps = []
    baseline = _time_updates(app, updates)
    steps.append(dict(step='baseline', groups=[], ms_per_update=baseline))
    print(f'  baseline (stage only): {baseline:.2f} ms/update', flush=True)
    checks.check('baseline is plausible', 0.0 < baseline < 10_000.0, f'{baseline:.2f} ms/update')
    # Adding render products themselves belongs to commit 2.2's camera_common; until that lands this
    # mode reports the stage baseline and the groups it was asked for, so the timing harness is in place
    # and honest about what it did not measure.
    return dict(scene=str(scene), groups=groups, steps=steps, bisect=bisect,
                verify_pause=verify_pause,
                note='per-group render products need sim/acquisition/camera_common.py (commit 2.2); '
                     'this run measured the stage baseline only')


def _time_updates(app, count: int) -> float:
    start = time.perf_counter()
    for _ in range(count):
        app.update()
    return (time.perf_counter() - start) * 1e3 / max(count, 1)


# --------------------------------------------------------------------------- pass modes

def probe_short_pass(app, config, out: Path, updates: int, checks: Checks) -> dict:
    checks.check('short-pass implemented', False,
                 'needs the capture session split of commit 2.2; use sim/capture.py with '
                 'PORTAL_SIM_ENV=fast_smoke until then')
    return {}


def probe_mission_short(app, config, out: Path, updates: int, checks: Checks) -> dict:
    checks.check('mission-short implemented', False,
                 'needs the mission coordinator of commit 2.3; use sim/live.py with '
                 'PORTAL_SIM_ENV=fast_smoke until then')
    return {}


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
    config = load_config()
    # Guard the rule rather than trust it: a probe must never be mistaken for a recording.
    runs = config.resources.runs.resolve()
    if out.resolve() == runs or runs in out.resolve().parents:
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
