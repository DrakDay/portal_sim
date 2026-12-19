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
87 GB to 0.41 GB. Encoding one frame takes about 30 ms, far more than the 43 ms budget of three cameras
at 23 fps allows on the acquisition thread, so every stream encodes on a worker of its own.

One worker per stream, not a pool: a video is an ordered sequence and two threads appending to one
encoder would interleave frames. The queue is bounded and `submit` blocks when it is full, so a slow
encoder slows the simulation instead of silently dropping frames -- a recording with holes in it that
nobody noticed is worse than a slow one.
"""
from __future__ import annotations

import logging
import queue
import threading
import time
from pathlib import Path

import numpy as np

logger = logging.getLogger(__name__)

SUFFIX = '.mp4'

# Per-frame fields indexed beside the video. Chosen to be what a capture box would stamp and an
# inference host would need: the acquisition clock, the raw device time it came from, the render
# latency already taken off, and the sequence the camera itself counted.
INDEX_KEYS = ('seq', 'sim_t', 'raw_sim_t', 'delivered_sim_t', 'render_latency_s', 'rendered_wall',
              'exposure_s')

_STOP = object()
_CODECS: set[str] | None = None        # ffmpeg's H.264 encoders, listed once


def encoder_available() -> tuple[bool, str]:
    """Whether an H.264 encoder can be used here, and what it is. Never raises.

    Checked rather than assumed: Isaac Sim's bundled OpenCV is built without video support (measured
    2026-12-18: cv2.VideoWriter would not open for mp4v or avc1), and imageio needs the ffmpeg binary
    from imageio-ffmpeg. A pass must say plainly that it recorded no video rather than fail.
    """
    try:
        import imageio_ffmpeg
        return True, f'imageio-ffmpeg {imageio_ffmpeg.get_ffmpeg_version()}'
    except Exception as exc:  # noqa: BLE001 - absence is a state to report, not an error to raise
        return False, f'{type(exc).__name__}: {exc}'


def available_codecs() -> set[str]:
    """H.264 encoder names this machine's ffmpeg offers. Empty when ffmpeg is unavailable.

    Used to fall back from the GPU encoder to the CPU one rather than failing a pass on a machine
    without an NVIDIA card. Queried once and cached: it shells out to ffmpeg.
    """
    global _CODECS
    if _CODECS is None:
        _CODECS = set()
        try:
            import subprocess

            import imageio_ffmpeg
            out = subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), '-hide_banner', '-encoders'],
                                 capture_output=True, text=True, timeout=30).stdout
            _CODECS = {w for line in out.splitlines() for w in line.split()[1:2]
                       if w.startswith(('h264', 'libx264'))}
        except Exception:  # noqa: BLE001 - an unknown encoder list is not an error, just no GPU path
            logger.debug('could not list ffmpeg encoders', exc_info=True)
    return _CODECS


def resolve_codec(preferred: str, fallback: str) -> tuple[str, str]:
    """(codec, why). `preferred` when this machine has it, else `fallback`.

    The GPU encoder is the default because it is both faster and smaller -- measured 2026-12-18 at
    2448x2048: libx264 32.9 ms and 37.8 kB a frame, h264_nvenc 11.8 ms and 13.4 kB. A machine without
    NVENC still records, on the CPU.
    """
    codecs = available_codecs()
    if not codecs or preferred in codecs:
        return preferred, 'configured'
    return fallback, f'{preferred} unavailable on this machine'


class VideoStream:
    """One camera's video file, written on a worker thread in arrival order."""

    def __init__(self, path: Path, fps: float, *, quality: int, max_queue: int, macro_block_size: int = 1,
                 codec: str = 'libx264', output_params: list[str] | None = None):
        self.path = Path(path)
        self.fps = float(fps)
        self.quality = int(quality)
        self.codec = codec
        self.output_params = list(output_params or ())
        self.frames = 0
        self.dropped = 0            # only ever non-zero after a writer failure; back-pressure never drops
        self.wait_s = 0.0
        self.failure: str | None = None
        self.shape: tuple[int, int] | None = None
        # One entry per submitted frame, in encode order: what a consumer needs to place a frame in
        # time. Written beside the video, never inside it.
        self.index: list[dict] = []
        self._q: queue.Queue = queue.Queue(maxsize=max(1, int(max_queue)))
        self._macro_block_size = int(macro_block_size)
        self._writer = None
        self._thread = threading.Thread(target=self._run, name=f'video-{self.path.stem}', daemon=True)
        self._thread.start()

    def _open(self, shape: tuple[int, int]) -> None:
        import imageio.v2 as iio
        self.path.parent.mkdir(parents=True, exist_ok=True)
        kw: dict = dict(fps=self.fps, codec=self.codec, macro_block_size=self._macro_block_size)
        if self.output_params:
            # The hardware encoder is driven by explicit rate-control flags; imageio's `quality` maps to
            # libx264's scale and means nothing to NVENC.
            kw['output_params'] = self.output_params
        else:
            kw['quality'] = self.quality
        self._writer = iio.get_writer(str(self.path), **kw)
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
                self._writer.append_data(item)
                self.frames += 1
            except Exception as exc:  # noqa: BLE001 - a broken video must not end the pass
                self.failure = f'{type(exc).__name__}: {exc}'
                logger.exception('video %s failed after %d frames; the pass continues without it',
                                 self.path.name, self.frames)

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
        if self._writer is not None:
            try:
                self._writer.close()
            except Exception as exc:  # noqa: BLE001
                self.failure = self.failure or f'{type(exc).__name__}: {exc}'
                logger.exception('closing video %s failed', self.path.name)
            self._writer = None
        return self.summary()

    def summary(self) -> dict:
        out = dict(file=self.path.name, frames=self.frames, fps=self.fps, codec=self.codec,
                   encode_wait_s=round(self.wait_s, 3))
        out['quality'] = self.output_params or self.quality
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
