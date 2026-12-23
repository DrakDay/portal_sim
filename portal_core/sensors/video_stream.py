"""Continuous H.264 recording of a camera stream: the main storage stream of a pass.

The user's rule for camera data (2026-12-18, docs/PROJECT_SPEC.md "相机数据的两条流"):

    系统采集与主存储流用高码率 Video（或 RTSP 视频流），但触发缺陷抓拍（Trigger）以及送入
    训练/归档的样本必须用无损或近无损 Picture（PNG / 高质量 JPG）。

So this module records what happened, continuously, for as long as the pass runs -- including the whole
of a robot dispatch. It never replaces the lossless frames: a trigger capture, a thermal radiometric
frame and anything destined for training or archive stay PNG, written by image_stream.py beside the
video. Reading temperatures or evaluating colour accuracy from these files would be wrong, which is why
nothing here writes 16-bit data.

Why this costs what it costs, measured 2026-12-18 at the Basler's full 2448x2048: a PNG frame is
10.17 MB and an H.264 frame 47.6 kB, 214x smaller -- three RGB cameras over a 127 s mission fall from
87 GB to 0.41 GB. Encoding takes milliseconds per frame, which the acquisition thread does not have, so
every stream encodes on a worker of its own.

One worker per stream, not a pool: a video is an ordered sequence and two threads appending to one
encoder would interleave frames. The queue is bounded and `submit` blocks when it is full, so a slow
encoder slows the simulation instead of silently dropping frames -- a recording with holes in it that
nobody noticed is worse than a slow one.
"""
from __future__ import annotations

import importlib
import logging
import queue
import sys
import threading
import time
from pathlib import Path

import numpy as np

logger = logging.getLogger(__name__)

SUFFIX = '.mp4'
CODEC = 'h264'

# Per-frame fields indexed beside the video. Chosen to be what a capture box would stamp and an
# inference host would need: the acquisition clock, the raw device time it came from, and the
# sequence the camera itself counted.
INDEX_KEYS = ('seq', 'sim_t', 'raw_sim_t', 'rendered_wall', 'exposure_s')

_STOP = object()

# The H.264 encoder of each platform, by sys.platform. Each is one that ships with the platform, so a clone records
# without anything being installed by hand, and nothing outside this table knows which one is in use. A module has
#   available() -> (bool, str)
#   Mp4Writer(path, (width, height), fps, *, quality, hardware)  with  append(rgb), close(), encoder
# and Mp4Writer is created, used and closed on one thread.
PLATFORM_ENCODERS = {'win32': 'portal_core.sensors.media_foundation'}


def _platform_encoder():
    name = PLATFORM_ENCODERS.get(sys.platform)
    return None if name is None else importlib.import_module(name)


def encoder_available() -> tuple[bool, str]:
    """Whether H.264 can be encoded here, and with what or why not. Never raises: a pass without video says so in its
    manifest instead of failing."""
    encoder = _platform_encoder()
    if encoder is None:
        return False, f'no video encoder is implemented for {sys.platform} (PLATFORM_ENCODERS in {__name__})'
    return encoder.available()


class VideoStream:
    """One camera's video file, written on a worker thread in arrival order."""

    def __init__(self, path: Path, fps: float, *, quality: int, max_queue: int, hardware: bool = True):
        """quality: 0-100, constant quality. hardware: use the GPU's encoder where there is one."""
        self.path = Path(path)
        self.fps = float(fps)
        self.quality = int(quality)
        self.hardware = bool(hardware)
        self.encoder: str | None = None         # what encoded it, 'hardware' or 'software'; known once open
        self.frames = 0
        self.dropped = 0            # only ever non-zero after a writer failure; back-pressure never drops
        self.wait_s = 0.0
        self.failure: str | None = None
        self.shape: tuple[int, int] | None = None
        # One entry per submitted frame, in encode order: what a consumer needs to place a frame in
        # time. Written beside the video, never inside it.
        self.index: list[dict] = []
        self._q: queue.Queue = queue.Queue(maxsize=max(1, int(max_queue)))
        self._writer = None
        self._thread = threading.Thread(target=self._run, name=f'video-{self.path.stem}', daemon=True)
        self._thread.start()

    def _open(self, shape: tuple[int, int]) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        encoder, size = _platform_encoder(), (shape[1], shape[0])
        try:
            self._writer = encoder.Mp4Writer(self.path, size, self.fps, quality=self.quality, hardware=self.hardware)
        except OSError:
            if not self.hardware:
                raise
            # A GPU takes a limited number of streams at once. Slower on the CPU is better than not recorded.
            logger.warning('video %s: the GPU encoder could not be opened; using the CPU', self.path.name, exc_info=True)
            self._writer = encoder.Mp4Writer(self.path, size, self.fps, quality=self.quality, hardware=False)
        self.encoder = self._writer.encoder
        self.shape = shape

    def _run(self) -> None:
        while True:
            item = self._q.get()
            if item is _STOP:
                break
            if self.failure is not None:          # already broken: drain without writing
                self.dropped += 1
                continue
            try:
                if self._writer is None:
                    self._open(item.shape[:2])
                elif item.shape[:2] != self.shape:
                    raise ValueError(f'frame {item.shape[:2]} does not match the open video {self.shape}')
                self._writer.append(item)
                self.frames += 1
            except Exception as exc:  # noqa: BLE001 - a broken video must not end the pass
                self.failure = f'{type(exc).__name__}: {exc}'
                logger.exception('video %s failed after %d frames; the pass continues without it',
                                 self.path.name, self.frames)
        if self._writer is not None:              # here, on the thread that opened it
            try:
                self._writer.close()
            except Exception as exc:  # noqa: BLE001
                self.failure = self.failure or f'{type(exc).__name__}: {exc}'
                logger.exception('closing video %s failed', self.path.name)
            self._writer = None

    def submit(self, rgb: np.ndarray, entry: dict | None = None) -> None:
        """Queue one 8-bit RGB frame. Blocks while the queue is full (back-pressure, never drops).

        `entry` carries the frame's times and identity; they are indexed beside the video so a frame in
        the file can be located in time. The deployment this stands in for is a Jetson Orin doing the
        capture and a Jetson Thor the inference (the user's hardware, 2026-12-18), and an inference
        running on a video frame has to know when that frame was taken -- a frame number alone does not
        survive a dropped or re-encoded stream.
        """
        if self.failure is not None:
            self.dropped += 1
            return
        a = np.asarray(rgb)
        if a.ndim != 3 or a.shape[2] < 3:
            raise ValueError(f'video frame must be HxWx3 RGB, got {a.shape}')
        if a.dtype != np.uint8:
            raise TypeError(f'video frame must be uint8; {a.dtype} would be a lossy cast of real data')
        if entry is not None:
            self.index.append({k: entry[k] for k in INDEX_KEYS if k in entry})
        t0 = time.perf_counter()
        self._q.put(np.ascontiguousarray(a[:, :, :3]))
        self.wait_s += time.perf_counter() - t0

    def close(self) -> dict:
        """Finish the file and return what it recorded. Idempotent; never raises."""
        if self._thread.is_alive():
            self._q.put(_STOP)
            self._thread.join(timeout=120.0)
        return self.summary()

    def summary(self) -> dict:
        out = dict(file=self.path.name, frames=self.frames, fps=self.fps, codec=CODEC, encoder=self.encoder,
                   quality=self.quality, encode_wait_s=round(self.wait_s, 3))
        if self.shape is not None:
            out['resolution'] = [int(self.shape[1]), int(self.shape[0])]
        if self.path.is_file():
            out['bytes'] = self.path.stat().st_size
        if self.index:
            out['index'] = list(self.index)
            out['sim_t_range'] = [self.index[0].get('sim_t'), self.index[-1].get('sim_t')]
        if self.failure is not None:
            out.update(failure=self.failure, frames_dropped=self.dropped)
        return out
