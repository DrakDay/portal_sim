"""RTX render-pipeline latency: the configured value every pass applies, and the probe that checks it
(SENSOR_FUSION "Time base: render-state time").

Recorded samples must describe what was rendered, so every RTX sample is stamped with its render-state time = stamped
time - latency. Every time here is on the simulation clock (sim/runtime.py sim_now): the stamps RTX writes and the
state times of the pose changes alike. The 2 updates measured on 2026-12-14 at 60 Hz were not render latency: the pose
changes were timed on the timeline clock, which trails the physics clock the stamps are on by 2 physics steps
(wip/explore/FINDINGS_z_phase_origin.md).

The latency is configured (capture.render_latency writer_updates / get_data_updates) and every pass applies it
(`configured_latency`). Measure mode (capture.render_latency.mode: measure) checks it: a temporary probe camera
(instance segmentation, optics copied from a configured instrument and recentred over the cart's start pose) watches
the cart while it is offset by a known step for a few warm-up updates, and the pass fails when any path differs from
the configuration (`latency_mismatches`). For each probe frame the cart mask is compared with the previous one; the
first frame showing the pose change gives the latency between the update that changed the pose and the stamp of the
frame that shows it. Two paths are measured: the Replicator writer path (stamp = payload reference_time, used by RGB and,
via the same clock, RTX LiDAR) and the annotator get_data path read after an update (stamp = simulation time after the
update, used by the presentation camera). The on and off events must agree; otherwise the run fails.

Module import is side-effect free and needs no Isaac Sim (the probe imports it inside its methods).
"""
from __future__ import annotations

from portal_core.sensors.image_stream import probe_event_updates as _probe_event_updates

_active = None         # the probe receiving writer frames (one at a time); the writer class is registered once
_registered = False


def latency_from_events(stamps, changed, event_times, dt: float, period: int = 1) -> int:
    """Latency in timeline updates from probe frames: stamps (sorted), changed[i] = the cart mask differs from the previous
    frame, event_times = state times of the pose changes. Each change frame must follow exactly one event.

    period = timeline updates between frames (1: a frame every update; k: a multi-tick sensor). The first frame showing a
    change at lag m bounds the latency to [m - k + 1, m]; the bounds of all events (at different update phases) must
    intersect in exactly one integer. Raises ValueError otherwise."""
    lags = []
    for t, ch in zip(stamps, changed):
        if not ch:
            continue
        prior = [e for e in event_times if e <= t + 1e-9]
        if not prior:
            raise ValueError(f'probe frame at {t:.6f} changed before any pose change')
        lags.append((t - prior[-1]) / dt)
    if len(lags) != len(event_times):
        raise ValueError(f'{len(lags)} probe changes for {len(event_times)} pose changes')
    updates = [round(x) for x in lags]
    if any(abs(x - u) > 1e-3 for x, u in zip(lags, updates)):
        raise ValueError(f'probe lags {lags} not on the update grid')
    lo, hi = max(u - period + 1 for u in updates), min(updates)
    lo = max(lo, 0)
    if lo != hi:
        raise ValueError(f'inconsistent render latency: lags {updates} updates with frames every {period} update(s) '
                         f'give {"no" if lo > hi else "no unique"} latency ([{lo}, {hi}]); place the pose changes at '
                         f'different update phases (capture.render_latency.hold_updates)')
    return int(lo)


def render_state_time(stamp_s: float, latency_s: float) -> float:
    return float(stamp_s) - float(latency_s)


def configured_latency(rl: dict, dt: float) -> dict:
    """The latency every pass applies, from the `capture.render_latency` mapping; dt = one timeline update (s).

    One value per delivery path: the writer path (RGB and thermal frames, multi-tick included, RTX LiDAR scans and
    per-point times) and the annotator get_data path (presentation frames). Measure mode proves the multi-tick
    writer paths equal the writer path rather than configuring each separately."""
    writer, get_data = int(rl['writer_updates']), int(rl['get_data_updates'])
    return dict(mode=rl['mode'], writer_updates=writer, writer_s=writer * dt, get_data_updates=get_data,
                get_data_s=get_data * dt, timeline_update_s=dt,
                source='configured: capture.render_latency (checked by --render-latency measure)',
                applies_to='writer path: RGB and thermal frames, RTX LiDAR scans and per-point times; '
                           'get_data path: presentation frames')


def latency_mismatches(configured: dict, measured: dict) -> list[str]:
    """Every delivery path whose measured latency differs from the configured one; empty when the configuration holds.

    `measured` is a RenderLatencyProbe result. Its get_data path is None when the probe could not pin it down, which
    is a difference too: measure mode exists to confirm the configuration, and an unconfirmed value is not confirmed."""
    out = []
    writer = configured['writer_updates']
    if measured['writer_updates'] != writer:
        out.append(f"writer path measured {measured['writer_updates']} updates, configured {writer}")
    for rate, path in sorted(measured['multi_tick'].items()):
        if path['updates'] != writer:
            out.append(f"multi-tick {rate} Hz writer path measured {path['updates']} updates, configured {writer}")
    if measured['get_data_updates'] != configured['get_data_updates']:
        got = measured['get_data_updates']
        out.append(f"get_data path measured {got if got is not None else 'nothing consistent'}"
                   f"{' updates' if got is not None else ''}, configured {configured['get_data_updates']}"
                   + (f" ({measured['get_data_error']})" if measured.get('get_data_error') else ''))
    return out


class RenderLatencyProbe:
    """Warm-up probe of one pass. Drive it from the loop: offset(update) before the update (added to the planned cart
    x), after_update(update, state_time, sim_after) after it. result is None until both events were seen."""

    WRITER = 'LatencyProbeWriter'

    def __init__(self, stage, cfg: dict, paths, plan, matrix_col, tick_rates=()):
        """tick_rates: render tick rates (Hz) of multi-tick sensors of this run (e.g. thermal rtx_multitick); one extra
        probe camera per rate measures that delivery path. 0 / every update is always measured."""
        import numpy as np
        import omni.replicator.core as rep
        from pxr import Gf, Usd, UsdGeom
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
        self.np, self.cfg, self.plan, self.dt = np, cfg['capture']['render_latency'], plan, plan.dt
        rl = self.cfg
        configured = {i['id'] for i in cfg['sensors']['instances'] if i['type'] in ('rgb', 'thermal')}
        self.camera_id = next((c for c in rl['probe_cameras'] if c in configured), None)
        if self.camera_id is None:
            raise RuntimeError(f"render latency probe: none of {rl['probe_cameras']} is a configured camera instrument")
        src_cam = UsdGeom.Camera(stage.GetPrimAtPath(paths.sensor_camera(self.camera_id)))
        if not src_cam.GetPrim().IsValid():
            raise RuntimeError(f"render latency probe: camera of {self.camera_id} missing from the scene")
        world = UsdGeom.Xformable(src_cam.GetPrim()).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        m = Gf.Matrix4d(world)
        t = m.ExtractTranslation()
        m.SetTranslateOnly(Gf.Vec3d(plan.cart_x(0.0), t[1], t[2]))      # recentred over the cart's start pose
        self.rates = [0.0] + sorted({float(r) for r in tick_rates if r and float(r) > 0})
        # Longest frame period of this run, in updates: it decides how many pose changes are needed
        # (event_updates). 0/every-update is period 1; a 30 Hz tick on 60 Hz is 2; 20 Hz is 3.
        self.max_period = max((max(1, round(1.0 / (r * self.dt))) for r in self.rates[1:]), default=1)
        self.paths = {r: f'{paths.world}/RenderLatencyProbe' + ('' if r == 0 else f'_tick{r:g}'.replace('.', 'p'))
                      for r in self.rates}
        self.path = self.paths[0.0]
        w, h = rl['probe_resolution']
        self.stage = stage
        self.cart_prefix = str(paths.cart).rstrip('/') + '/'
        self.frames: dict[float, list] = {r: [] for r in self.rates}   # writer path per tick rate: (reference time, mask)
        self.polled: list[tuple[float, object]] = []      # get_data path: (simulation time after the update, cart mask)
        self.events: list[float] = []                     # state times of the pose changes
        self.result: dict | None = None
        global _active, _registered
        if not _registered:

            class LatencyProbeWriter(rep.Writer):
                def __init__(self, tag=0.0):
                    self.tag = float(tag)
                    self.data_structure = 'renderProduct'
                    self.annotators = [rep.annotators.get('instance_id_segmentation_fast')]

                def write(self, data):
                    probe, ref = _active, data.get('reference_time')
                    if probe is None or not ref or not ref[1]:
                        return
                    for payload in data.get('renderProducts', {}).values():
                        probe.frames.setdefault(self.tag, []).append(
                            (ref[0] / ref[1], probe._mask(payload.get('instance_id_segmentation_fast'))))
            rep.WriterRegistry.register(LatencyProbeWriter)
            _registered = True
        _active = self
        self.sensors, self.writers = {}, []

        def attach(r: float, path: str) -> None:
            camera = RtxCamera(path, tick_rate=r)
            self.sensors[r] = CameraSensor(camera, resolution=(h, w), annotators=['instance_id_segmentation'])
            writer = rep.WriterRegistry.get(self.WRITER, init_params=dict(tag=r))
            writer.attach([str(self.sensors[r].render_product.GetPath())])
            self.writers.append(writer)
            if r == 0.0:
                self.annotator = rep.AnnotatorRegistry.get_annotator('instance_id_segmentation_fast')
                self.annotator.attach(str(self.sensors[0.0].render_product.GetPath()))
        place_probe_cameras(stage, self.paths, m, src_cam, w, h, attach)

    def _mask(self, seg):
        np = self.np
        if not isinstance(seg, dict):
            return None
        data = seg.get('data')
        data = data.numpy() if hasattr(data, 'numpy') else np.asarray(data)
        labels = seg.get('idToLabels') or (seg.get('info') or {}).get('idToLabels') or {}
        cart = [int(k) for k, v in labels.items() if str(v).startswith(self.cart_prefix)]
        return np.isin(data, cart) if data.ndim == 2 else None

    def event_updates(self) -> list[int]:
        """Updates at which the cart pose changes: the probe's events, in order.

        Two for every-update and period-2 sensors (offset on, offset off), which is what the on/off
        probe has always done. A sensor rendering every k updates needs its change frames to fall on k
        different update phases, because one change at lag m only bounds the latency to [m-k+1, m] and
        the bounds must intersect in exactly one integer: with k = 3, two events give lags differing by
        at most 1 and the intersection is empty or ambiguous (measured 2026-12-19 for every
        hold_updates: 8, 9, 10, 11 all fail). So for k >= 3 the offset is stepped k times, each hold a
        different length mod k, giving one event per phase.
        """
        return probe_event_updates(self.cfg, self.max_period)

    def offset(self, update: int) -> float:
        """The cart offset for this update: alternating on/off across the event boundaries."""
        ev = self.event_updates()
        # Boundaries already crossed; odd = offset applied. `u <= update` reproduces the original
        # `step_update <= update < step_update + hold_updates` exactly: the offset starts on
        # step_update and ends ON the second event's update, which is where it was switched off.
        passed = sum(1 for u in ev if u <= update)
        return float(self.cfg['step_m']) if passed % 2 else 0.0

    def after_update(self, update: int, state_time: float, sim_after: float) -> None:
        """update: index of the update just run; state_time: the simulation time whose state it set (t_next)."""
        if self.result is not None:
            return
        rl = self.cfg
        if update in self.event_updates():
            self.events.append(state_time)
        seg = self.annotator.get_data()
        self.polled.append((sim_after, self._mask(seg)))
        if update >= self.event_updates()[-1] + rl['max_latency_updates']:
            self._finish()

    def _changes(self, samples):
        """Frames stamped earlier than one update before the first pose change cannot show it; they are skipped so
        renderer warm-up (mask appearing) is not mistaken for a change. The last of them is the baseline."""
        np = self.np
        t_min = self.events[0] - self.dt - 1e-9
        stamps, changed, prev = [], [], None
        for t, m in samples:
            if m is None:
                continue
            if t < t_min:
                prev = m
                continue
            stamps.append(t)
            limit = self.cfg['min_changed_fraction'] * max(int(m.sum()), 1)
            changed.append(prev is not None and m.shape == prev.shape and np.count_nonzero(m != prev) > limit)
            prev = m
        return stamps, changed

    def _finish(self) -> None:
        want = len(self.event_updates())
        if len(self.events) != want:
            raise RuntimeError(f'render latency probe saw {len(self.events)} pose changes, expected {want}')
        multi = {}
        try:
            writer_updates = latency_from_events(*self._changes(sorted(self.frames[0.0], key=lambda x: x[0])), self.events, self.dt)
            for r in self.rates[1:]:
                period = max(1, round(1.0 / (r * self.dt)))
                u = latency_from_events(*self._changes(sorted(self.frames[r], key=lambda x: x[0])), self.events, self.dt,
                                        period)
                multi[f'{r:g}'] = dict(tick_rate_hz=r, frame_period_updates=period, updates=u, s=u * self.dt)
        except ValueError as exc:
            raise RuntimeError(f'render latency probe inconsistent (instrument path): {exc}; events {[round(e, 4) for e in self.events]}; '
                               f'writer {self._summary(self.frames[0.0])}; get_data {self._summary(self.polled)}; '
                               f'multi-tick {[(r, self._summary(self.frames[r])) for r in self.rates[1:]]}') from exc
        # get_data (presentation display only, not an instrument): the annotator returns whichever frame finished
        # last, so its age can vary with load (2026-12-14: 1 update usually, 2 and 3 in one batch pass). An
        # inconsistent measurement is recorded here as get_data_error; latency_mismatches reports it.
        get_data_error = None
        try:
            polled_updates = latency_from_events(*self._changes(self.polled), self.events, self.dt)
        except ValueError as exc:
            polled_updates, get_data_error = None, str(exc)
        self.result = dict(
            writer_updates=writer_updates, writer_s=writer_updates * self.dt,
            get_data_updates=polled_updates, get_data_s=None if polled_updates is None else polled_updates * self.dt,
            get_data_error=get_data_error, timeline_update_s=self.dt,
            multi_tick=multi,
            method=('warm-up probe: cart offset by {:g} m at warm-up update {} for {} updates, seen by a temporary '
                    'instance-segmentation camera ({} optics over x_start); latency = stamp of the first frame showing '
                    'each change minus the state time of that change (on and off agree)').format(
                        self.cfg['step_m'], self.cfg['step_update'], self.cfg['hold_updates'], self.camera_id),
            applies_to='RTX samples: writer path (RGB frames, RTX LiDAR scans and per-point times), get_data path '
                       '(presentation frames), multi_tick[rate] (multi-tick writer sensors, e.g. thermal rtx_multitick)')
        self.close()

    def _summary(self, samples) -> list:
        """(stamp, cart pixels, centroid row, centroid col) per sample, for a failure message."""
        out = []
        for t, m in samples:
            if m is None:
                out.append((round(t, 4), None))
                continue
            v, u = self.np.nonzero(m)
            out.append((round(t, 4), int(m.sum()), round(float(v.mean()), 1) if len(v) else None,
                        round(float(u.mean()), 1) if len(u) else None))
        return out

    def ready(self) -> bool:
        return self.result is not None

    def close(self) -> None:
        global _active
        if getattr(self, '_closed', False):
            return
        self._closed = True
        if _active is self:
            _active = None
        try:
            for writer in self.writers:
                writer.detach()
            if getattr(self, 'annotator', None) is not None:
                self.annotator.detach()
        finally:
            self.sensors = {}                    # render products released with the wrappers, not kept across passes
            remove_probe_cameras(self.stage, self.paths.values())


def place_probe_cameras(stage, paths: dict, m, src_cam, w: int, h: int, attach) -> None:
    """Define the probe cameras (pose m, optics of src_cam, aspect w x h) and run attach(rate, path) for each.

    Everything, including what attach authors through the RTX wrappers (schemas, the xform-op reset to
    translate/orient/scale on the current edit target), goes to the session layer, so remove_probe_cameras removes the
    probe completely. Authored on the root layer those ops outlived the probe: the next pass of a live session
    re-defined the camera over them and its pose was applied twice (2026-12-15: every pass after the first saw no
    cart and failed). A probe prim that already exists, or a camera off its placed pose, fails here."""
    from pxr import Usd, UsdGeom
    stale = [p for p in paths.values() if stage.GetPrimAtPath(p).IsValid()]
    if stale:
        raise RuntimeError(f'render latency probe: prims {stale} already on the stage (left by an earlier probe?)')
    try:
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for path in paths.values():
                cam = UsdGeom.Camera.Define(stage, path)
                cam.AddTransformOp().Set(m)
                cam.CreateFocalLengthAttr(src_cam.GetFocalLengthAttr().Get())
                ha = src_cam.GetHorizontalApertureAttr().Get()
                cam.CreateHorizontalApertureAttr(ha)
                cam.CreateVerticalApertureAttr(ha * h / w)
                cam.CreateClippingRangeAttr(src_cam.GetClippingRangeAttr().Get())
            for r, path in paths.items():
                attach(r, path)
        for path in paths.values():
            got = UsdGeom.Xformable(stage.GetPrimAtPath(path)).GetLocalTransformation(Usd.TimeCode.Default())
            err = max(abs(got[i][j] - m[i][j]) for i in range(4) for j in range(4))
            if err > 1e-6:
                raise RuntimeError(f'render latency probe camera {path} is not at its placed pose (max matrix '
                                   f'difference {err:.3g})')
    except BaseException:
        remove_probe_cameras(stage, paths.values())
        raise


def remove_probe_cameras(stage, paths) -> None:
    from pxr import Usd
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for path in paths:
            stage.RemovePrim(path)


def probe_event_updates(rl: dict, max_period: int = 1) -> list[int]:
    """Updates at which the probe changes the cart pose, from the `capture.render_latency` mapping.

    The rule itself lives in portal_core.sensors.image_stream, so the configuration validation can
    apply it without importing the simulator."""
    return _probe_event_updates(rl['step_update'], rl['hold_updates'], max_period)


def latency_window_check(rl: dict, warmup_updates: int, max_period: int = 1) -> None:
    """The probe must finish inside warm-up (before any sample is acquired).

    max_period: longest sensor frame period in updates of this run. Periods of 3 or more need extra
    pose changes (see RenderLatencyProbe.event_updates), so they need a longer warm-up."""
    need = probe_event_updates(rl, max_period)[-1] + rl['max_latency_updates']
    if need >= warmup_updates:
        raise ValueError(f'render latency probe needs {need} warm-up updates, warm-up has {warmup_updates}'
                         + (f' (frame period {max_period} updates needs {max_period + 1} pose changes)'
                            if max_period >= 3 else ''))
