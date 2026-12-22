"""Read one RGB and one thermal frame from the robot's PTZ payload. Needs Kit (Replicator).

R4, 2026-12-18. This is what turns a CAPTURE phase from a recorded pose into an actual image.

**Driven by `app.update()`, never by `rep.orchestrator.step()`.** That distinction is the whole design.
`orchestrator.step()` takes over the frame loop, and with the timeline playing it desynchronises the
physics: measured 2026-12-18, the first capture froze the robot where it stood and the mission ran on to
its timeout with 16 570 timeline updates against 2 960 physics steps, no policy error and no fall --
physics simply stopped. The same mistake in a different disguise as R5's "the policy must advance from
the physics callback". `sim/scene_builder/preview.py` does use `orchestrator.step()`, which is safe only
because it renders a static stage with the timeline stopped.

So the render products are created once and left attached, exactly as the nine portal instruments do
(`sim/acquisition/rgb.py`): the renderer fills their annotators during the ordinary `app.update()` that
the mission loop already runs, and a capture is just a read. Between captures this costs the price of
rendering two extra cameras per update, which is why the payload resolution is a one-shot cost worth
watching -- but it keeps one frame loop, and one frame loop is what keeps the gait alive.

Unlike the nine, which stream continuously through a pass, the payload writes only at an inspection
point: one frame each, while the robot stands still. The user chose that over continuous capture on
2026-12-18 ("otherwise the data is too big") -- 4K every update would be gigabytes per mission.

The thermal frame goes through the same `synth/thermal.py` the portal's A70 pair uses, so the physics is
one implementation: the same part temperatures, the same emissivities, the same injected defects. A hot
bearing looks hot to the robot because it looks hot to the gantry. Temperatures are still placeholders --
that caveat belongs to both.
"""
from __future__ import annotations

import logging
import math
from pathlib import Path

import numpy as np

from sim.acquisition.payload_accounting import VideoAccounting, new_counters

logger = logging.getLogger(__name__)

SEGMENTATION = 'instance_id_segmentation_fast'


# Updates between writing a camera pose and the first frame rendered from it, when that frame is delivered at once.
# [MEASURED 2026-12-21 wip/explore/settle_latency.py, Isaac 6.3] A count of updates, so it does not vary with speed.
RENDER_LATENCY_UPDATES = 3


def settle_updates(updates_hz: float, tick_hz: float) -> int:
    """How long to wait after aiming before a photograph shows the new aim, whatever the cameras' tick phase.

    A ticked camera delivers every `updates_hz / tick_hz` updates, so the new view can be ready and still wait for
    the next delivery. Waiting the bare latency photographed the old aim whenever the phase was unlucky (measured
    2026-12-21: both waypoints of one mission were off by the robot's 12-14 degree heading error). The second
    interval is one more delivery of the still view, which the renderer's accumulation needs to sharpen.
    """
    interval = math.ceil(updates_hz / tick_hz) if tick_hz > 0 else 1
    return RENDER_LATENCY_UPDATES + 2 * interval


class PayloadCapture:
    """The payload's render products, attached for the life of the run.

    Create once after the payload cameras exist, call `read()` at a capture, and `close()` at the end.
    """

    def __init__(self, ctx, *, updates_hz: float, video_rate_hz: float = 0.0):
        import omni.replicator.core as rep

        from sim.scene_builder.robot import payload

        self.ctx = ctx
        self.settle_updates = settle_updates(updates_hz, video_rate_hz)
        self.channels: dict[str, dict] = {}
        self.videos: dict[str, object] = {}       # set by start_video(); close() is safe without it
        self.video_frames = 0
        self.video_synth = None                   # thermal synthesiser for the palette video
        self.video_id_to_path: dict = {}
        self.video_thermal_cfg: dict = {}
        # Per camera, never one size for both: the RGB head is 1920x1080 and the thermal head 640x512
        # (set by start_video from each channel's own resolved block, 2026-12-19).
        self.channel_video_resolutions: dict[str, tuple[int, int]] = {}
        # Per-camera delivery tally (sim/acquisition/payload_accounting.py), reported by
        # video_diagnostics(). Its module docstring records why it counts gaps instead of hiding them.
        self.accounting = VideoAccounting()
        ptz = ctx.sensors['ptz']
        if not ptz['enabled']:
            return
        # Render the payload at the video's sampling rate instead of every update (RTX multi-tick, the
        # contract sensors.rgb/thermal already use). The RGB head is 4K: polling an every_update product
        # once per 2 updates meant the renderer usually had nothing ready, which is what emptied the
        # buffers above. A tick makes the renderer deliver ON the sampling grid instead.
        # Needs the renderer gates (sim/runtime.MULTITICK_ARGS) and a playing timeline, both of which a
        # dispatch already has: a mission only runs while the timeline plays.
        tick = float(video_rate_hz) if video_rate_hz and video_rate_hz > 0 else 0.0
        self.video_tick_rate = tick
        for which, prm, annotator in ((payload.RGB, ptz['rgb'], 'rgb'),
                                      (payload.THERMAL, ptz['thermal'], SEGMENTATION)):
            w, h = prm['resolution']
            camera = sensor = None
            if tick:
                from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
                camera = RtxCamera(payload.camera_path(ctx, which), tick_rate=tick)
                # Annotators are attached below, to the wrapper's own render product, so `read()` keeps
                # the plain Replicator pull it has always used -- CameraSensor.get_data() has a different
                # signature and returns warp arrays, and the 4K stills path is verified as it stands.
                sensor = CameraSensor(camera, resolution=(int(h), int(w)))
                product = sensor.render_product
            else:
                product = rep.create.render_product(payload.camera_path(ctx, which), (int(w), int(h)))
            ann = rep.AnnotatorRegistry.get_annotator(annotator)
            ann.attach([str(product.GetPath())] if tick else product)
            self.channels[which] = dict(product=product, annotator=ann, resolution=(int(w), int(h)),
                                        camera=camera, sensor=sensor, tick_rate=tick)
            self.accounting.counters[which] = new_counters()

    @property
    def enabled(self) -> bool:
        return bool(self.channels)

    def set_rendering(self, enabled: bool) -> dict:
        """Start or stop rendering the payload's cameras (sim/acquisition/camera_common.py).

        The payload is the one capture that must KEEP rendering while the gantry's five cameras are
        paused: during a mission its two heads are the only cameras anyone is looking at. The hook is
        here for symmetry and for the probe, not because a mission uses it.
        """
        from sim.acquisition.camera_common import set_channels_rendering
        return set_channels_rendering(self.channels, enabled, label='PTZ payload')

    def settle(self, app) -> None:
        """Let the renderer catch up with a pose just written, without touching the frame loop.

        A camera moved this update has not been rendered from its new pose yet; a few ordinary updates
        put that right. These updates also advance physics, which is correct -- the robot is standing
        still at a capture, and the alternative stepped the renderer behind physics' back.
        """
        for _ in range(self.settle_updates):
            app.update()

    def read(self, *, out_dir: Path, waypoint_id: str, pose: dict,
             synthesizer=None, seq: int = 0, write: bool = True) -> dict:
        """Read both cameras' current frames and write them under `out_dir`.

        `pose` is `payload.aim()`'s return value: where the cameras were put and what they were set to.
        It is recorded beside the images, because an image whose pose is unknown cannot be interpreted --
        the mission already refuses to capture from an unverified heading for the same reason.

        `synthesizer` is a `synth.thermal.ThermalSynthesizer`; without one the thermal camera's instance
        image is still read but no radiometric frame is written, so a caller with no temperature model
        does not silently get an image that looks radiometric and is not.

        `write=False` keeps the frames in memory only -- a live dispatch the operator did not ask to save
        still shows its photographs in the viewer. Each entry then carries `_image`, the array the caller
        previews and pops; the full-resolution file is simply not written.
        """
        from PIL import Image

        from portal_core.sensors.thermal import colourise, encode_png16
        from sim.scene_builder.robot import payload

        if not self.enabled:
            return {}
        if write:
            out_dir.mkdir(parents=True, exist_ok=True)
        written: dict[str, dict] = {}

        rgb_ch = self.channels[payload.RGB]
        img = np.asarray(rgb_ch['annotator'].get_data())
        if img.size:
            img = img[..., :3].astype('uint8')
            entry = dict(resolution=list(rgb_ch['resolution']),
                         hfov_deg=pose['cameras'][payload.RGB]['hfov_deg'],
                         mean_level=float(img.mean()),
                         anomalies=['black frame'] if img.mean() < 3 else [])
            if write:
                name = f'{waypoint_id}_rgb.png'
                Image.fromarray(img).save(out_dir / name)
                entry['file'] = name
            entry['_image'] = img            # popped by the caller after previewing it
            written['rgb'] = entry
        else:
            written['rgb'] = dict(error='the RGB annotator returned no data')

        th_ch = self.channels[payload.THERMAL]
        data = th_ch['annotator'].get_data()
        ids = np.asarray(data.get('data') if isinstance(data, dict) else data)
        info = (data.get('info') or {}) if isinstance(data, dict) else {}
        id_to_path = {int(k): v for k, v in (info.get('idToLabels') or {}).items()
                      if str(v).startswith('/')}
        entry = dict(resolution=list(th_ch['resolution']),
                     hfov_deg=pose['cameras'][payload.THERMAL]['hfov_deg'],
                     instances=int(len(id_to_path)))
        if not ids.size:
            entry['error'] = 'the segmentation annotator returned no data'
        elif synthesizer is None:
            entry['radiometric'] = False
            entry['note'] = 'no temperature model was supplied; only the instance image was read'
        else:
            frame = synthesizer.frame(ids, id_to_path, seq)
            if write:
                name = f'{waypoint_id}_thermal.png'
                # 16-bit radiometric PNG through the encoder the portal's thermal streams use. Its own
                # copy passed mode='I;16', which Pillow 13 (Isaac Sim 6.3) rejects for a uint16 array.
                (out_dir / name).write_bytes(encode_png16(frame.raw.astype(np.uint16)))
                entry['file'] = name
            entry.update(radiometric=True,
                         apparent_c=dict(min=float(frame.apparent_c.min()),
                                         max=float(frame.apparent_c.max()),
                                         mean=float(frame.apparent_c.mean())))
            # A viewer preview, since raw kelvin steps would render as near-black. Display only; the stored PNG
            # is the data. On the payload's configured range, never the frame's own: stretched to its own
            # maximum, a 33.6 C bearing was as white as a 70.6 C one (insp_20261222_010425).
            thermal = self.ctx.sensors['ptz']['thermal']
            preview = thermal['preview']
            entry['_image'] = colourise(frame.observed_c, preview['range_c'], thermal['palettes'][preview['palette']])
        written['thermal'] = entry
        written['pose'] = pose
        return written

    # ---------------------------------------------------------------- continuous video
    def start_video(self, out_dir: Path, channel_cfg: dict, thermal_cfg: dict | None) -> dict:
        """Begin recording both payload cameras to MP4. Returns {which: path} for what was started.

        The robot's own view of the inspection, continuously, for the whole dispatch -- the same rule the
        portal cameras follow: high-bitrate video is the main storage stream, and the stills taken at a
        waypoint stay lossless because they are the trigger evidence (the user's rule, 2026-12-18,
        PROJECT_SPEC "相机数据的两条流"). The stills written by `read()` are untouched.

        `channel_cfg` is {which: ResolvedVideoConfig-as-mapping}, one per camera: these are two different
        cameras (1920x1080 and 640x512), and until 2026-12-19 they shared a single block taken from the
        PORTAL's RGB trio, so both were written at the Basler 2x2 size. Each channel now carries its own
        resolution and rate, resolved by portal_core/config/video.py against that camera's own frames.

        `thermal_cfg` supplies the palette and range the thermal video is rendered with; without it only
        the RGB camera records, because an 8-bit thermal video needs a palette to mean anything.
        """
        from portal_core.sensors import video_stream

        from sim.scene_builder.robot import payload

        self.videos = {}
        self.video_frames = 0
        if not self.enabled or not any(c.get('enabled') for c in channel_cfg.values()):
            return {}
        ok, detail = video_stream.encoder_available()
        if not ok:
            logger.warning('robot payload video is configured but no encoder is available (%s)', detail)
            return {}
        out_dir.mkdir(parents=True, exist_ok=True)
        started = {}
        for which in self.channels:
            cfg = channel_cfg.get(which)
            if cfg is None or not cfg.get('enabled'):
                continue
            if which == payload.THERMAL and not thermal_cfg:
                continue
            codec, why = video_stream.resolve_codec(cfg['codec'], cfg['fallback_codec'])
            if why != 'configured':
                logger.warning('robot payload video %s: %s; recording with %s', which, why, codec)
            # `which` is already 'ptz_rgb' / 'ptz_thermal' (payload.RGB / payload.THERMAL), so the
            # name is used as it stands -- prefixing it again gave ptz_ptz_rgb.mp4 (measured 2026-12-18).
            path = out_dir / f'{which}{video_stream.SUFFIX}'
            self.videos[which] = video_stream.VideoStream(
                path, float(cfg['rate_hz']), quality=cfg['quality'], max_queue=cfg['max_queue'], codec=codec,
                output_params=list(cfg['nvenc_params']) if codec.endswith('nvenc') else None)
            self.channel_video_resolutions[which] = tuple(int(v) for v in cfg['resolution'])
            started[which] = str(path)
        self.video_thermal_cfg = dict(thermal_cfg or {})
        return started

    def record_video_frame(self, entry: dict | None = None) -> None:
        """Read both cameras once and append a frame to each video. Never raises.

        Called every update of a dispatch, so the video follows the robot rather than jumping between
        the two waypoints. Reading an annotator is the cost here, not the encode (which is on a worker),
        and it is the same read `read()` performs at a capture.
        """
        if not getattr(self, 'videos', None):
            return
        from sim.scene_builder.robot import payload
        for which, video in self.videos.items():
            try:
                # The segmentation annotator answers {'data': ids, 'info': {...}}, the RGB one a bare
                # array. Unwrapped the same way `read()` does: np.asarray on the dict itself makes a
                # 0-d object array, whose `.size` is 1, so it passed the emptiness guard below and then
                # failed in the synthesiser -- which lost ptz_thermal every frame of its video
                # (measured 2026-12-20, pass_20261219_203305: 607/607 rejected, "instance image must be
                # (H, W), got ()"). The stills were unaffected; only this path was wrong.
                data = self.channels[which]['annotator'].get_data()
                raw = np.asarray(data.get('data') if isinstance(data, dict) else data)
                if isinstance(data, dict):
                    # The instance ids are per frame and mean nothing without this frame's mapping: the
                    # synthesiser matches prim paths to decide what is hot. Taken from the same payload
                    # the ids came in, as read() does -- it was initialised empty here and never filled,
                    # so even once the ids had the right shape the bearing would not have been warm.
                    paths = {int(k): v for k, v in ((data.get('info') or {}).get('idToLabels') or {}).items()
                             if str(v).startswith('/')}
                    if paths:
                        self.video_id_to_path = paths
                if not raw.size:
                    # Counted, never silent: this is the drop that cost the 2026-12-19 mission 83 % of
                    # its video. A frame cannot be invented here (the renderer has not produced one), so
                    # the gap stays a gap -- but video_frames no longer advances past it and
                    # video_diagnostics() reports it.
                    self.accounting.count(which, 'empty_buffer')
                    continue
                # The synthesiser's sequence number is this camera's own recorded count, so a frame the
                # renderer never produced does not consume a sequence number (its noise model advances
                # per frame).
                frame = self._video_rgb(which, raw, seq=self.accounting.recorded(which))
                if frame is None:
                    self.accounting.count(which, 'not_renderable')
                    continue
                video.submit(self._video_scaled(which, frame), entry)
                self.accounting.count(which, 'recorded')
            except Exception:  # noqa: BLE001 - the video must never cost the mission its stills
                self.accounting.count(which, 'rejected')
                logger.exception('robot payload: %s video frame rejected; the dispatch continues', which)
        self.video_frames = self.accounting.frames

    def video_diagnostics(self) -> dict:
        """Per-camera delivery tally of the payload video: what was recorded and what was lost, and why."""
        return self.accounting.diagnostics(
            {which: ch.get('tick_rate', 0.0) for which, ch in self.channels.items()})

    def _video_rgb(self, which: str, raw: np.ndarray, *, seq: int | None = None):
        """One camera's frame as 8-bit RGB, or None when it cannot be rendered as a picture.

        The thermal camera delivers an instance image, not temperatures; it is synthesised and
        colourised with the configured palette, exactly as the portal's thermal video is. The radiometric
        frame is NOT produced here -- that belongs to a waypoint capture, where it is written losslessly.

        `seq` is the synthesiser's frame number; it defaults to the recorded count for callers that do
        not track one per camera.
        """
        from sim.scene_builder.robot import payload
        if which == payload.RGB:
            return raw[..., :3].astype('uint8')
        synth = getattr(self, 'video_synth', None)
        if synth is None:
            return None
        from portal_core.sensors.thermal import colourise
        frame = synth.frame(raw, getattr(self, 'video_id_to_path', {}) or {},
                            self.video_frames if seq is None else int(seq))
        cfg = self.video_thermal_cfg
        return colourise(frame.observed_c, cfg['range_c'], cfg['palette_stops'])

    def _video_scaled(self, which: str, frame: np.ndarray) -> np.ndarray:
        """THIS camera's own video resolution; the stills keep the acquisition resolution.

        Per camera since 2026-12-19: one size for both heads meant the 640x512 thermal frames were
        resized to the RGB head's width, and before that to the portal Baslers' 1224x1024.
        """
        size = self.channel_video_resolutions.get(which)
        if not size:
            return frame
        w, h = int(size[0]), int(size[1])
        if (frame.shape[1], frame.shape[0]) == (w, h):
            return frame
        import cv2
        return cv2.resize(frame, (w, h), interpolation=cv2.INTER_AREA)

    def close_video(self) -> dict:
        """Finish both videos and return what each recorded."""
        out = {}
        for which, video in (getattr(self, 'videos', None) or {}).items():
            out[which] = video.close()
        self.videos = {}
        return out

    def close(self) -> None:
        self.close_video()
        for channel in self.channels.values():
            channel['annotator'].detach()
            # A multi-tick render product is a Usd prim owned by the CameraSensor wrapper, not a
            # Replicator handle: it has no destroy() and is released with the wrapper (the same trap
            # as sim/acquisition/rgb.py, 2026-12-19).
            if channel.get('sensor') is None:
                channel['product'].destroy()
        self.channels = {}
