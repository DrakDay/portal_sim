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

from pathlib import Path

import numpy as np

SEGMENTATION = 'instance_id_segmentation_fast'


class PayloadCapture:
    """The payload's render products, attached for the life of the run.

    Create once after the payload cameras exist, call `read()` at a capture, and `close()` at the end.
    """

    def __init__(self, ctx, *, settle_updates: int = 3):
        import omni.replicator.core as rep

        from sim.scene_builder.robot import payload

        self.ctx = ctx
        self.settle_updates = settle_updates
        self.channels: dict[str, dict] = {}
        ptz = ctx.robot['ptz']
        if not ptz['enabled']:
            return
        for which, prm, annotator in ((payload.RGB, ptz['rgb'], 'rgb'),
                                      (payload.THERMAL, ptz['thermal'], SEGMENTATION)):
            w, h = prm['resolution']
            product = rep.create.render_product(payload.camera_path(ctx, which), (int(w), int(h)))
            ann = rep.AnnotatorRegistry.get_annotator(annotator)
            ann.attach(product)
            self.channels[which] = dict(product=product, annotator=ann, resolution=(int(w), int(h)))

    @property
    def enabled(self) -> bool:
        return bool(self.channels)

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
                # 16-bit radiometric PNG, the encoding the portal's thermal streams already record.
                Image.fromarray(frame.raw.astype('uint16'), mode='I;16').save(out_dir / name)
                entry['file'] = name
            entry.update(radiometric=True,
                         apparent_c=dict(min=float(frame.apparent_c.min()),
                                         max=float(frame.apparent_c.max()),
                                         mean=float(frame.apparent_c.mean())))
            # A viewer preview of a radiometric frame: the apparent temperatures scaled to 8 bit, since
            # raw kelvin steps would render as near-black. Display only; the stored PNG is the data.
            lo, hi = float(frame.apparent_c.min()), float(frame.apparent_c.max())
            span = max(hi - lo, 1e-6)
            grey = (((frame.apparent_c - lo) / span) * 255.0).astype(np.uint8)
            entry['_image'] = np.repeat(grey[:, :, None], 3, axis=2)
        written['thermal'] = entry
        written['pose'] = pose
        return written

    def close(self) -> None:
        for channel in self.channels.values():
            channel['annotator'].detach()
            channel['product'].destroy()
        self.channels = {}
