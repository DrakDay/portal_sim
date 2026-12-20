"""Recent frames of one RGB camera, decoded once at reduced size (off the per-scan path when an executor is given)."""
from __future__ import annotations

import io
import logging
import threading
import time

import numpy as np

from fusion.frame_store import TimedFrameStore
from fusion.projection import validate_camera_calibration


logger = logging.getLogger(__name__)
_FAILED = object()


JPEG_DECODERS = ('pil', 'opencv')
_OPENCV_REDUCED = {1: 'IMREAD_COLOR', 2: 'IMREAD_REDUCED_COLOR_2', 4: 'IMREAD_REDUCED_COLOR_4', 8: 'IMREAD_REDUCED_COLOR_8'}


def decode_jpeg_reduced(jpeg: bytes, sample_width_px: int, decoder: str = 'pil') -> np.ndarray:
    """RGB uint8 image decoded at the smallest JPEG DCT scale (1, 1/2, 1/4, 1/8) whose width is still >= ceil(w / k),
    k = max(1, w // sample_width_px) (the size PIL's draft() picks).

    decoder 'opencv' uses cv2.imdecode with the matching IMREAD_REDUCED_COLOR_* flag (libjpeg-turbo scaled IDCT, the
    same pixels as PIL on the recorded frames, about 17 % faster on the desktop); it falls back to PIL when OpenCV is
    missing or cannot decode. A hardware decoder (Jetson NVJPG through nvJPEG) is a target, not implemented.
    """
    from PIL import Image
    with Image.open(io.BytesIO(jpeg)) as im:
        w, h = im.size
        k = max(1, w // sample_width_px)
        if decoder == 'opencv':
            img = _decode_opencv(jpeg, w, k)
            if img is not None:
                return img
        if k > 1:
            im.draft('RGB', (-(-w // k), -(-h // k)))
        return np.asarray(im.convert('RGB'))


def _decode_opencv(jpeg: bytes, w: int, k: int) -> np.ndarray | None:
    try:
        import cv2
    except ImportError:
        return None
    need = -(-w // k)
    factor = max(f for f in _OPENCV_REDUCED if -(-w // f) >= need)
    bgr = cv2.imdecode(np.frombuffer(jpeg, np.uint8), getattr(cv2, _OPENCV_REDUCED[factor]))
    if bgr is None:
        return None
    return np.ascontiguousarray(bgr[:, :, ::-1])


def _validate_calibration(calib: dict | None, stream: str) -> dict | None:
    """Validate camera intrinsics and pose once; log and return None if malformed."""
    return validate_camera_calibration(calib, stream, label='RGB', log=logger)


class FrameStore(TimedFrameStore):
    """Recent frames of one RGB camera (current acquisition only).

    The time buffer, the refusal of out-of-order frames and the keep_s eviction are
    fusion.frame_store.TimedFrameStore, shared with the thermal store. What is RGB's own is the
    decoding: images are decoded once at reduced size, JPEG frames at the smallest DCT scale
    (1, 1/2, 1/4, 1/8) whose width is still >= sample_width_px; raw (lossless PNG) arrays by integer box
    reduction k = max(1, w // lossless_width_px) (lossless_width_px defaults to sample_width_px). With an
    executor, decoding starts when the frame arrives (off the per-scan path) and image()/nearest_ready()
    never block on unfinished futures; without an executor, decoding happens on first use. Failed
    decodes are marked permanently and never retried.
    """

    def __init__(self, stream: str, calibration: dict | None, keep_s: float, sample_width_px: int, executor=None,
                 *, decode_on_arrival: bool = True, jpeg_decoder: str = 'pil', lossless_width_px: int | None = None):
        super().__init__(stream, keep_s)
        self.decode_on_arrival = decode_on_arrival
        self.jpeg_decoder = jpeg_decoder
        self.calibration = _validate_calibration(calibration, stream)
        self.sample_width_px = sample_width_px
        self.lossless_width_px = int(lossless_width_px or sample_width_px)
        self.executor = executor
        # self.frames items: (sim_t, entry, jpeg | None, rgb | None)
        self._decoded: dict = {}                # sim_t -> ndarray, Future, or _FAILED
        self._lock = threading.Lock()
        self._decode_s = 0.0
        self._decoded_count = 0
        self._decode_errors = 0
        self._buffered: set[float] = set()       # timestamps currently in self.frames
        self.evicted_requests = 0

    @property
    def decoded(self) -> int:
        with self._lock:
            return self._decoded_count

    @property
    def decode_s(self) -> float:
        with self._lock:
            return self._decode_s

    @property
    def decode_errors(self) -> int:
        with self._lock:
            return self._decode_errors

    def set_calibration(self, calib: dict | None) -> bool:
        if calib == self.calibration:
            return self.calibration is not None
        validated = _validate_calibration(calib, self.stream)
        self.calibration = validated
        return validated is not None

    def _on_evict(self, item) -> None:
        """Forget an aged-out frame's timestamp and cancel a decode still queued for it."""
        self._buffered.discard(item[0])
        fut = self._decoded.pop(item[0], None)
        if fut is not None and hasattr(fut, 'cancel'):
            fut.cancel()

    def add(self, entry: dict, *, jpeg: bytes | None = None, rgb: np.ndarray | None = None) -> None:
        t = self._accept_time(entry)
        if t is None:
            return                                       # out of order or repeated: keep the first delivery
        item = (t, entry, jpeg, rgb)
        self._buffered.add(t)
        if self.executor is not None and self.decode_on_arrival:
            # Submitted before _append, so the decode is already under way when the frame becomes
            # visible to nearest()/image(); _append can evict this very frame only if keep_s is 0.
            self._decoded[t] = self.executor.submit(self._decode, item)
        self._append(item)

    def _decode(self, item) -> np.ndarray:
        t0 = time.perf_counter()
        _, _, jpeg, rgb = item
        from PIL import Image
        if jpeg is not None:
            img = decode_jpeg_reduced(jpeg, self.sample_width_px, self.jpeg_decoder)
        else:
            arr = np.asarray(rgb, np.uint8)
            k = max(1, arr.shape[1] // self.lossless_width_px)
            img = np.asarray(Image.fromarray(arr).reduce(k)) if k > 1 else arr
        elapsed = time.perf_counter() - t0
        with self._lock:
            self._decode_s += elapsed
            self._decoded_count += 1
        return img

    def _mark_failed(self, t: float) -> None:
        self._decoded[t] = _FAILED
        with self._lock:
            self._decode_errors += 1
        logger.warning('RGB decode failed for %s at sim_t=%.6f; marking frame failed', self.stream, t, exc_info=True)

    def image(self, item) -> np.ndarray | None:
        """Already-decoded RGB uint8 image of a buffered frame, or None if async decode is pending or failed.

        Never blocks on an unfinished Future; when decode_threads == 0 (no executor), decodes synchronously on first
        use.
        """
        t = item[0]
        cached = self._decoded.get(t)
        if cached is _FAILED:
            return None
        if isinstance(cached, np.ndarray):
            return cached
        if cached is None:
            if self.executor is not None:
                return None
            try:
                img = self._decode(item)
            except Exception:  # noqa: BLE001 - corrupt/truncated frame must not fail fusion or be retried
                self._mark_failed(t)
                return None
            self._decoded[t] = img
            return img
        if not cached.done():
            return None
        try:
            img = cached.result()
        except Exception:  # noqa: BLE001 - corrupt/truncated frame must not fail fusion or be retried
            self._mark_failed(t)
            return None
        self._decoded[t] = img
        return img

    def request(self, item) -> tuple[np.ndarray | None, str]:
        """Decoded image of one buffered frame for on-demand decoding: (img, 'ok'), (None, 'pending') after starting or
        while running a background decode, or (None, 'failed'). Never blocks with an executor; decodes synchronously
        without one. Only frames actually requested are ever decoded."""
        t = item[0]
        if t not in self._buffered:              # evicted (frame_buffer_s): never decode or re-cache it again
            self.evicted_requests += 1
            return None, 'evicted'
        state = self._decoded.get(t)
        if state is None and self.executor is not None:
            self._decoded[t] = self.executor.submit(self._decode, item)
            return None, 'pending'
        if hasattr(state, 'done') and not state.done():
            return None, 'pending'
        img = self.image(item)
        return (img, 'ok') if img is not None else (None, 'failed')

    def wait(self, item, timeout_s: float | None = None) -> None:
        """Block until a requested background decode of this frame has finished (end-of-pass flush only)."""
        if item[0] not in self._buffered:
            return
        state = self._decoded.get(item[0])
        if hasattr(state, 'done'):
            try:
                state.exception(timeout=timeout_s)
            except Exception:  # noqa: BLE001 - timeout/cancel: the frame is reported as failed or pending by request()
                pass

    def nearest_ready(self, t: float, max_offset_s: float) -> tuple[tuple | None, np.ndarray | None, str]:
        """Nearest already-decoded frame within max_offset_s without blocking on pending futures.

        Returns (item, img, status) where status is 'ok', 'no_frame', 'pending', or 'failed'.
        """
        candidates = [item for item in self.frames if abs(item[0] - t) <= max_offset_s]
        if not candidates:
            return None, None, 'no_frame'
        candidates.sort(key=lambda item: abs(item[0] - t))
        saw_pending = False
        for item in candidates:
            state = self._decoded.get(item[0])
            if state is _FAILED:
                continue
            if hasattr(state, 'done') and not state.done():
                saw_pending = True
                continue
            img = self.image(item)
            if img is not None:
                return item, img, 'ok'
        return None, None, ('pending' if saw_pending else 'failed')
