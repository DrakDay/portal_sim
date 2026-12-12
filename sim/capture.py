"""Single Pass capture (M1: both LiDARs) -> runs/<pass_id>/.

One Isaac Sim process, one stage (assets/portal_scene.usd), one continuous timeline. Before every update the cart
translate is set (session layer) to the planned pose at the next timeline step: hold at x_start for warmup_s, then
constant speed to x_end. LiDAR scans arrive in a replicator writer callback; points are
stored in the sensor frame with pass-relative float64 times. Nothing is saved back to the scene file.

Run:  & E:\\App\\isaacsim\\python.bat sim\\capture.py [--empty]      (--empty: cart invisible, empty-track baseline)
Truth (generation / evaluation only) goes to runs/<pass_id>/truth/: cart trajectory and per-point hit prims.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--empty', action='store_true', help='empty-track pass: cart invisible to every sensor')
ap.add_argument('--live', action='store_true', help='also publish each scan to the live channel (runtime.yaml live)')
ap.add_argument('--gpu-device', help='override runtime.gpu_device')
ap.add_argument('--output-root', help='override runtime.output_root')
args, _ = ap.parse_known_args()

sys.path.insert(0, str(ROOT))
from portal_core.config import display_path, load_config  # noqa: E402
from sim import runtime as sim_runtime  # noqa: E402  (capture already uses the name runtime)
from sim.lidar_settings import rtx_range_attributes  # noqa: E402
from sim.usd_paths import ScenePaths  # noqa: E402

runtime = {k: v for k, v in dict(gpu_device=args.gpu_device, output_root=args.output_root).items() if v is not None}
overrides = {'runtime': runtime} if runtime else {}
if args.empty:
    overrides['capture'] = {'pass': {'cart_present': False}}
APP_CONFIG = load_config(overrides=overrides)
CFG = APP_CONFIG.as_dict()
CAP, LIDAR = CFG['capture'], CFG['sensors']['lidar']
LIDAR['sim_attribute_overrides'] = rtx_range_attributes(LIDAR['sim_min_range_m'])
RESOURCES = APP_CONFIG.resources
SCENE, PATHS = CFG['scene'], ScenePaths.from_config(CFG['scene']['paths'])
# LiDAR instrument per capture side (sensors.yaml instances): prim id and frame_id.
LIDAR_IDS = {i['side']: i for i in CFG['sensors']['instances'] if i['type'] == 'lidar'}

app = sim_runtime.start_app()

import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from pxr import Gf, Usd, UsdGeom  # noqa: E402
from isaacsim.sensors.experimental.rtx import (Lidar, LidarSensor, parse_generic_model_output_data,  # noqa: E402
                                               parse_object_ids, parse_stable_id_map_data)

from portal_core import LIDAR_DTYPE, LivePublisher, RunWriter  # noqa: E402

GS_LABEL = '<unmapped: 3DGS or non-prim>'
REPLACED = ' [raycast]'          # truth suffix for 3DGS returns re-cast against meshes
# Set in run(); used from the writer callback (live) and from post-processing.
LIVE = dict(publisher=None, window=None, period_ns=None, raycaster=None, sensor_pose={}, cart_x=None, far_m=None,
            validation=[], replaced=0, replace_missed=0, gs_kept=0,
            rng={s: np.random.default_rng([int(APP_CONFIG.runtime.seed), k]) for k, s in enumerate(CAP['lidar']['sides'])})


def finalize(sc: dict, side: str, stable_ids: dict) -> tuple[np.ndarray, np.ndarray]:
    """GMO spherical scan -> LIDAR_DTYPE (sensor frame, time-sorted) and the hit prim path per point (truth).

    With capture.yaml lidar.gs_returns = replace, returns whose object ID maps to no prim (the 3DGS) are re-cast
    along the same ray against the LiDAR-visible meshes (sim/lidar_raycast.py); rays with no mesh hit are dropped."""
    valid = np.isfinite(sc['r']) & (sc['r'] > 0)
    az, el, r = np.radians(sc['az'][valid]), np.radians(sc['el'][valid]), sc['r'][valid].copy()
    inten = sc['intensity'][valid].astype(np.float32).copy()
    t = (sc['ts_ns'] + sc['off_ns'][valid]) * 1e-9
    d = np.c_[np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)]
    paths = np.array([stable_ids.get(o, GS_LABEL) for o in sc['obj'][valid]], dtype=object) if sc['obj'] is not None \
        else np.full(int(valid.sum()), GS_LABEL, dtype=object)
    keep = np.ones(len(r), bool)
    rc = LIVE['raycaster']
    if rc is not None:
        R, o = LIVE['sensor_pose'][side]
        dw = d @ R.T
        cx = (lambda tt: LIVE['cart_x'](tt)) if LIVE['cart_x'] else None
        gs = paths == GS_LABEL
        rng, nrm, hit = rc.cast(o, dw[gs], cx(t[gs]) if cx else None, LIVE['far_m'])
        ok = rng > 0
        gi = np.flatnonzero(gs)
        r[gi[ok]] = rng[ok]
        inten[gi[ok]] = CAP['lidar']['replaced_intensity'] * np.abs(np.einsum('ij,ij->i', nrm[ok], dw[gs][ok]))
        paths[gi[ok]] = np.array([h + REPLACED for h in hit[ok]], dtype=object)
        keep[gi[~ok]] = False
        LIVE['replaced'] += int(ok.sum()); LIVE['replace_missed'] += int((~ok).sum())
        if len(LIVE['validation']) < CAP['lidar']['validation_scans']:   # RTX mesh hits re-cast: should agree
            mi = np.flatnonzero(~gs)[:: max(1, int((~gs).sum()) // 2000)]
            vr, _, vh = rc.cast(o, dw[mi], cx(t[mi]) if cx else None, LIVE['far_m'])
            same = (vr > 0) & (vh == paths[mi])
            LIVE['validation'].append(dict(side=side, rays=int(len(mi)), same_prim=int(same.sum()),
                                           abs_dr_median_m=float(np.median(np.abs(vr[same] - r[mi][same]))) if same.any() else None,
                                           abs_dr_p95_m=float(np.percentile(np.abs(vr[same] - r[mi][same]), 95)) if same.any() else None))
    else:
        LIVE['gs_kept'] += int((paths == GS_LABEL).sum())
    nz = LIDAR['range_noise']
    if nz:                                          # device range noise (REV8 datasheet precision), seeded per LiDAR
        sig = nz['sigma_near_m'] + (nz['sigma_far_m'] - nz['sigma_near_m']) * \
            np.clip((r - nz['knee_m']) / (nz['far_m'] - nz['knee_m']), 0, None) ** 2
        r = np.maximum(r + LIVE['rng'][side].normal(0.0, 1.0, len(r)) * sig, 1e-3)
    pts = np.empty(int(keep.sum()), LIDAR_DTYPE)
    rr, dd = r[keep], d[keep]
    pts['x'], pts['y'], pts['z'] = (dd * rr[:, None]).T
    pts['intensity'], pts['ring'], pts['t'] = inten[keep], sc['ring'][valid][keep], t[keep]
    order = np.argsort(pts['t'], kind='stable')
    return pts[order], paths[keep][order]


def in_window(ts_ns: int) -> bool:
    t0, t1 = ts_ns * 1e-9, (ts_ns + LIVE['period_ns']) * 1e-9
    return t0 >= LIVE['window'][0] - 1e-9 and t1 <= LIVE['window'][1] + 1e-9


class ScanWriter(rep.Writer):
    """Keeps every non-empty GenericModelOutput scan in memory (raw arrays + object IDs)."""

    def __init__(self, side: str = '?'):
        self.data_structure = 'renderProduct'
        self.annotators = [rep.annotators.get('GenericModelOutput'), rep.annotators.get('StableIdMap')]
        self.side, self.scans, self.stable_ids, self.empty = side, [], {}, 0

    def write(self, data):
        tl = omni.timeline.get_timeline_interface()
        for d in data.get('renderProducts', {}).values():
            sid = d.get('StableIdMap')
            sid = sid.get('data') if isinstance(sid, dict) else sid
            if sid is not None:
                self.stable_ids.update(parse_stable_id_map_data(sid))
            raw = d.get('GenericModelOutput')
            raw = raw.get('data') if isinstance(raw, dict) else raw
            if raw is None:
                continue
            g = parse_generic_model_output_data(raw)
            n = int(g.numElements)
            if not n:
                self.empty += 1
                continue
            self.scans.append(dict(
                delivered_timeline_s=float(tl.get_current_time()), ts_ns=int(g.timestampNs),
                frame_start_ns=int(g.frameStart.timestampNs), frame_end_ns=int(g.frameEnd.timestampNs),
                coords=str(g.elementsCoordsType),
                az=np.array(g.x[:n], np.float64), el=np.array(g.y[:n], np.float64), r=np.array(g.z[:n], np.float64),
                intensity=np.array(g.scalar[:n], np.float32), ring=np.array(g.channelId[:n], np.uint16),
                off_ns=np.array(g.timeOffsetNs[:n], np.int64),
                obj=np.array(parse_object_ids(g.objId)[:n], dtype=object) if g.objId is not None else None))
            sc = self.scans[-1]
            if in_window(sc['ts_ns']):
                sc['final'] = finalize(sc, self.side, self.stable_ids)          # once; reused when writing files
            if LIVE['publisher'] is not None and 'final' in sc:
                pts = sc['final'][0]
                t0 = sc['ts_ns'] * 1e-9
                LIVE['publisher'].publish_scan(f'lidar_{self.side}', dict(t_start=t0, t_end=t0 + LIVE['period_ns'] * 1e-9,
                                                                          ts_ns=sc['ts_ns'], points=int(len(pts))), pts)


def sha16(p: Path) -> str:
    return hashlib.sha256(p.read_bytes().replace(b'\r\n', b'\n')).hexdigest()[:16]


def matrix_col(prim) -> list:
    """Sensor -> portal (world) 4x4 in column-vector convention."""
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return np.asarray(m, float).T.round(9).tolist()


def run():
    p = CAP['pass']
    duration_move = (p['x_end'] - p['x_start']) / p['speed_mps']
    t_move0, t_move1 = p['warmup_s'], p['warmup_s'] + duration_move
    t_total = t_move1 + p['tail_s']
    dt = 1.0 / CAP['timeline']['updates_hz']

    stage = sim_runtime.open_stage(app, ROOT / SCENE['output'], warmup_updates=SCENE['stage_load']['warmup_updates'],
                                   timeout_s=SCENE['stage_load']['timeout_s'])
    tcps = stage.GetTimeCodesPerSecond()

    session = stage.GetSessionLayer()

    def cart_x(t: float) -> float:
        """Planned cart centre: hold at x_start, constant speed to x_end, then hold."""
        return p['x_start'] + p['speed_mps'] * min(max(t - t_move0, 0.0), duration_move)

    with Usd.EditContext(stage, session):
        cart = stage.GetPrimAtPath(PATHS.cart)
        tr = cart.GetAttribute('xformOp:translate')
        # Pose is set explicitly before every update (default value, session layer). USD time samples authored
        # after stage load are not picked up by the renderer (2026-12-11: LiDAR saw the cart frozen at x_start).
        tr.Set(Gf.Vec3d(cart_x(0.0), 0, 0))
        if not p['cart_present']:
            UsdGeom.Imageable(cart).MakeInvisible()
        hidden = []
        if CAP['lidar']['hide_own_housing']:
            for side in CAP['lidar']['sides']:
                body = PATHS.sensor_body(LIDAR_IDS[side]['id'])
                UsdGeom.Imageable(stage.GetPrimAtPath(body)).MakeInvisible()
                hidden.append(body)

    rep.WriterRegistry.register(ScanWriter)
    sensors = {}
    for side in CAP['lidar']['sides']:
        lidar = Lidar.create(path=PATHS.sensor_child(LIDAR_IDS[side]['id'], CAP['lidar']['prim_name']), config=LIDAR['sim_config'],
                             variant=LIDAR['sim_variant'], aux_output_level=LIDAR['aux_output_level'],
                             attributes=LIDAR['sim_attribute_overrides'])
        if CAP['lidar']['hide_own_model']:          # the sensor's own visual mesh (os0_mesh) is hit at 5 cm otherwise
            # The asset is <prim_name>/sensor (OmniLidar, = lidar.prims[0]) next to <prim_name>/os0_mesh: hide from the parent.
            with Usd.EditContext(stage, session):
                for q in Usd.PrimRange(lidar.prims[0].GetParent()):
                    if q.IsA(UsdGeom.Gprim):
                        UsdGeom.Imageable(q).MakeInvisible()
                        hidden.append(str(q.GetPath()))
        runtime = LidarSensor(lidar, annotators=['generic-model-output'])
        sensors[side] = dict(prim=lidar.prims[0], runtime=runtime, writer=runtime.attach_writer('ScanWriter', side=side))

    # Observation metadata known before acquisition (also the live channel's meta message).
    writer = RunWriter(RESOURCES.output, reserved_root=RESOURCES.runs)
    devices, calibration = {}, {}
    for side, s in sensors.items():
        stream, prim = f'lidar_{side}', s['prim']
        s['attrs'] = attrs = {a.GetName(): a.Get() for a in prim.GetAttributes() if a.GetName().startswith('omni:sensor:Core:')}
        attr_el = attrs.get('omni:sensor:Core:emitterState:s001:elevationDeg')
        devices[stream] = dict(
            kind='lidar', sim_variant=LIDAR['sim_variant'], native_channels=int(attrs['omni:sensor:Core:numberOfChannels']),
            scan_period_ns=round(1e9 / float(attrs['omni:sensor:Core:scanRateBaseHz'])),
            emitter_elevation_deg_attr=[float(v) for v in attr_el] if attr_el is not None else None,
            resolved_attributes={k: (v if isinstance(v, (int, float, str, bool)) else str(v)[:120]) for k, v in attrs.items()
                                 if 'emitterState' not in k},
            hardware=dict(revision=LIDAR['hardware_revision'], channels=LIDAR['channels'], beam_spacing=LIDAR['beam_spacing'],
                          min_range_m=LIDAR['min_range_m'], horizontal_resolution=LIDAR['horizontal_resolution'],
                          rotation_hz=LIDAR['rotation_hz'], range_noise=LIDAR['range_noise']))
        calibration[stream] = dict(frame_id=LIDAR_IDS[side]['frame'], sensor_to_portal=matrix_col(prim),
                                   source='USD world transform of the simulated sensor prim (ideal mount)')
    time_base = dict(unit='s', dtype='float64', origin='timeline start (t = 0)', lidar_clock='GMO timestampNs + timeOffsetNs, same origin',
                     timeline_update_s=dt, timecodes_per_second=tcps)
    LIVE.update(window=(t_move0, t_total), period_ns=next(iter(devices.values()))['scan_period_ns'])
    if CAP['lidar']['gs_returns'] == 'replace':
        import lidar_raycast
        cart_on = p['cart_present']
        LIVE['raycaster'] = lidar_raycast.SceneRaycaster(stage, CAP['lidar']['replace_static_roots'],
                                                         PATHS.cart_component if cart_on else None, cart_x(0.0),
                                                         device=APP_CONFIG.runtime.gpu_device)
        LIVE['cart_x'] = (lambda tt: p['x_start'] + p['speed_mps'] * np.clip(np.asarray(tt) - t_move0, 0.0, duration_move)) \
            if cart_on else None
        LIVE['far_m'] = float(next(iter(sensors.values()))['attrs']['omni:sensor:Core:farRangeM'])
        for side in sensors:
            T = np.asarray(calibration[f'lidar_{side}']['sensor_to_portal'], float)
            LIVE['sensor_pose'][side] = (T[:3, :3], T[:3, 3])
        rc = LIVE['raycaster']
        print(f"[capture] 3DGS returns re-cast against {rc.static.n} static + {rc.cart.n} cart triangles "
              f"({len(rc.static_paths)} static prims)", flush=True)
    publisher = None
    if args.live:
        lv = APP_CONFIG.runtime.live
        publisher = LivePublisher(lv.host, lv.port, lv.queue_scans, settings=lv)
        publisher.set_meta(dict(pass_id=writer.pass_id, time_base=time_base, calibration=calibration, devices=devices,
                                streams={k: dict(kind='lidar') for k in devices}))
        print(f"[capture] live channel {lv.host}:{lv.port} ({writer.pass_id}); waiting up to {lv.wait_subscriber_s} s", flush=True)
        print(f"[capture] subscriber connected: {publisher.wait_for_subscriber(lv.wait_subscriber_s)}", flush=True)
        LIVE['publisher'] = publisher

    tl = omni.timeline.get_timeline_interface()
    tl.play()
    wall0 = time.perf_counter()
    traj = []
    n_updates = math.ceil(t_total / dt) + 3
    for _ in range(n_updates):
        t_next = float(tl.get_current_time()) + dt          # the update renders the next timeline step
        x = cart_x(t_next)
        with Usd.EditContext(stage, session):
            tr.Set(Gf.Vec3d(x, 0, 0))
        app.update()
        traj.append((float(tl.get_current_time()), x))
    for _ in range(3):                      # flush writers without advancing past the plan by much
        app.update()
    tl.stop()
    wall = time.perf_counter() - wall0
    live_dropped = None
    if publisher is not None:
        live_dropped = publisher.dropped
        publisher.close()

    stable_ids, diagnostics, streams = {}, {}, {}
    hit_paths = {GS_LABEL: 0}
    for side, s in sensors.items():
        stream = f'lidar_{side}'
        period_ns = devices[stream]['scan_period_ns']
        stable_ids.update(s['writer'].stable_ids)
        kept, dropped, last_t, monotonic = 0, 0, -1.0, True
        ring_el = {}
        for sc in s['writer'].scans:
            t0, t1 = sc['ts_ns'] * 1e-9, (sc['ts_ns'] + period_ns) * 1e-9
            if not in_window(sc['ts_ns']):                    # warm-up, boundary-spanning or post-plan scans
                dropped += 1
                continue
            pts, paths = sc['final'] if 'final' in sc else finalize(sc, side, stable_ids)
            monotonic &= bool(pts['t'][0] > last_t)
            last_t = float(pts['t'][-1])
            el = np.degrees(np.arcsin(np.clip(pts['z'] / np.maximum(np.sqrt(pts['x'].astype(float) ** 2 + pts['y'] ** 2 + pts['z'] ** 2), 1e-9), -1, 1)))
            for ring in np.unique(pts['ring']):
                ring_el.setdefault(int(ring), []).append(float(np.median(el[pts['ring'] == ring])))
            writer.write_lidar_scan(stream, pts, t0, t1, dict(
                ts_ns=sc['ts_ns'], frame_start_ns=sc['frame_start_ns'], frame_end_ns=sc['frame_end_ns'],
                delivered_timeline_s=round(sc['delivered_timeline_s'], 6)))
            idx = np.array([hit_paths.setdefault(q, len(hit_paths)) for q in paths], np.uint16)   # truth, same order
            writer.write_truth(f'{stream}_hits_{t0:010.6f}.npy', idx)
            kept += 1
        ring_elevation = [float(np.median(ring_el[k])) if k in ring_el else None for k in range(devices[stream]['native_channels'])]
        devices[stream].update(ring_elevation_deg=ring_elevation,
                               rings_without_returns=[k for k, v in enumerate(ring_elevation) if v is None])
        streams[stream] = dict(kind='lidar', scans=kept, directory=stream, dtype=str(LIDAR_DTYPE.descr), frame='sensor')
        diagnostics[stream] = dict(scans_received=len(s['writer'].scans), scans_kept=kept, scans_dropped_warmup_or_boundary=dropped,
                                   empty_outputs=s['writer'].empty, times_monotonic=monotonic,
                                   delivery_lag_s=[round(sc['delivered_timeline_s'] - sc['frame_end_ns'] * 1e-9, 4)
                                                   for sc in s['writer'].scans[:3]])

    traj = np.asarray(traj)
    writer.write_truth('cart_trajectory.csv', 't,cart_x\n' + '\n'.join(f'{t:.6f},{x:.6f}' for t, x in traj) + '\n')
    writer.write_truth('lidar_hit_prims.json', {str(v): k for k, v in hit_paths.items()})
    try:
        from isaacsim.core.version import get_version
        version = [str(v) for v in get_version()]
    except Exception as e:  # noqa: BLE001
        version = f'unavailable: {e}'
    scene = ROOT / SCENE['output']
    manifest = dict(
        created_utc=datetime.now(timezone.utc).isoformat(timespec='seconds'),
        time_base=time_base,
        streams=streams, calibration=calibration, devices=devices,
        scene=dict(usd=str(scene.relative_to(ROOT) if scene.is_relative_to(ROOT) else scene),
                   sha16=sha16(scene), cart_asset=CFG['portal']['cart']['asset'],
                   cart_asset_sha16=sha16(ROOT / CFG['portal']['cart']['asset']), mode=SCENE['architecture'],
                   session_overrides=dict(hidden_prims=hidden + ([] if p['cart_present'] else [PATHS.cart]),
                                          cart_translate=f'{PATHS.cart} xformOp:translate set before each update to the planned x at the next timeline step')),
        software=dict(isaac_sim=version, generator='sim/capture.py', config_sha16=APP_CONFIG.hashes('capture', 'sensors', 'portal', 'scene', 'runtime', length=16)),
        capture_diagnostics=dict(diagnostics, live_published=args.live, live_dropped=live_dropped,
                                 gs_returns=dict(mode=CAP['lidar']['gs_returns'], replaced=LIVE['replaced'],
                                                 dropped_no_mesh_hit=LIVE['replace_missed'], kept_unreplaced=LIVE['gs_kept'],
                                                 raycast_vs_rtx_on_mesh_hits=LIVE['validation']),
                                 wall_time_s=round(wall, 2), sim_time_s=round(traj[-1, 0], 4),
                                 realtime_factor=round(traj[-1, 0] / wall, 3), updates=n_updates),
        # Generation-only (outside OBSERVATION_MANIFEST_KEYS): never read by fusion.
        plan=dict(seed=APP_CONFIG.runtime.seed, cart_present=p['cart_present'], speed_mps=p['speed_mps'],
                  x_start=p['x_start'], x_end=p['x_end'], warmup_s=p['warmup_s'], tail_s=p['tail_s'],
                  motion_window_s=[t_move0, t_move1], defects=[]),
        resolved_config=CFG,
        truth_files=sorted(f.name for f in (writer.dir / 'truth').glob('*'))[:5] + ['...'],
    )
    path = writer.finish(manifest)
    print(f'[capture] {writer.pass_id}: wrote {display_path(path, ROOT)}', flush=True)
    for stream, dgn in diagnostics.items():
        scans = writer.index.get(stream, [])
        pts = [s['points'] for s in scans]
        print(f"[capture] {stream}: scans {dgn['scans_kept']} kept / {dgn['scans_dropped_warmup_or_boundary']} dropped, "
              f"t {scans[0]['t_start'] if scans else None}..{scans[-1]['t_end'] if scans else None} s, "
              f"points/scan {min(pts) if pts else 0}..{max(pts) if pts else 0}, monotonic {dgn['times_monotonic']}, "
              f"empty outputs {dgn['empty_outputs']}, rings without returns {devices[stream]['rings_without_returns']}", flush=True)
    print(f'[capture] sim {traj[-1, 0]:.2f} s in {wall:.1f} s wall. RGB, thermal, acoustic, presentation: NOT CAPTURED (M1).', flush=True)


sys.exit(sim_runtime.run_and_close(app, run))
