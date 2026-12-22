"""What the robot's payload cameras see while it walks, for the viewer. Display only: nothing here is recorded.

Until 2026-12-22 the browser received one still per inspection point and nothing in between; the walk existed only
as an MP4 on disk, and only when the dispatch was saved. The pictures go out on streams of their own
(portal_core/sensors/payload_streams.py `live_stream_name`), so the last photograph of an inspection point is not
replaced by the next step of the walk.

The renderer already fills these cameras during a dispatch, saved or not. The simulation thread only copies the
frame; the thermal synthesis, the reduction and the JPEG happen on a worker (sim/liveview/frame_encoder.py). On the
simulation thread they made the mission 7 % slower (measured 2026-12-22).
"""
from __future__ import annotations

import logging
import time
from functools import partial

from portal_core import profiling
from portal_core.sensors.payload_streams import channel_of, live_stream_name
from sim.liveview.frame_encoder import FrameEncoder

logger = logging.getLogger(__name__)


class PayloadLiveView:
    """The live pictures of one dispatch. Create when it starts, `step()` every update, `close()` at its end."""

    def __init__(self, session, capture, synthesizer, preview_cfg: dict):
        """synthesizer: this view's own, since the worker uses it while the simulation thread takes photographs with
        the dispatch's; None shows no thermal picture."""
        self.session, self.capture, self.synthesizer = session, capture, synthesizer
        rate = float(preview_cfg['live_rate_hz'])
        self.every = max(1, round(session.plan.updates_hz / rate)) if rate > 0 else 0
        self.updates = self.sent = 0
        self.failed: set[str] = set()
        # Room for one picture per head: a second round waiting means the worker is behind, and the older one goes.
        self.encoder = (FrameEncoder(session.publisher, int(preview_cfg['jpeg_quality']), len(capture.channels),
                                     max_width=int(preview_cfg['width'])) if self.every and capture.channels else None)

    def step(self) -> None:
        """Send one picture per head when one is due. Never raises: a picture must not cost the dispatch."""
        self.updates += 1
        if self.encoder is None or self.updates % self.every:
            return
        s = self.session
        with profiling.get().span('payload.live_view', cat='sim'):
            for which in self.capture.channels:
                grabbed = self._guarded(which, self.capture.grab, which)
                if grabbed is None:
                    continue                                # the renderer had nothing ready: missing, never repeated
                picture = partial(self._guarded, which, self._picture, which, *grabbed, self.sent)
                self.encoder.submit(picture, dict(stream=live_stream_name(channel_of(which)), instrument=False,
                                                  robot=True, live=True, seq=self.sent, sim_t=s._sim_t(),
                                                  pass_id=s.pass_id, epoch=s.epoch, generation=s.generation,
                                                  rendered_wall=time.time()))
        self.sent += 1

    def _picture(self, which: str, image, id_to_path: dict, seq: int):
        """One head's frame as a picture, on the worker. The thermal head delivers prim ids, not temperatures."""
        if channel_of(which) != 'thermal':
            return image
        if self.synthesizer is None:
            return None
        return self.capture.thermal_picture(self.synthesizer.frame(image, id_to_path, seq))

    def _guarded(self, which: str, fn, *args):
        """fn(*args), or None if it raises, which is logged once per head and dispatch, not ten times a second."""
        try:
            return fn(*args)
        except Exception:  # noqa: BLE001 - display only
            if which not in self.failed:
                self.failed.add(which)
                logger.exception('[live] mission: the live picture of %s failed', which)
            return None

    def close(self) -> None:
        if self.encoder is not None:
            self.encoder.close()
            self.encoder = None
