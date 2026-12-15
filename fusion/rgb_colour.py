"""Data-level RGB-to-LiDAR fusion: colour motion-compensated LiDAR returns from the RGB instrument cameras.

Per LiDAR scan (all parameters from config/fusion.yaml rgb_colour):
  1. For each RGB camera take the recorded frame nearest in simulation time to the scan's mean point time, if it lies
     within max_frame_offset_s. Frames are never interpolated or reused across acquisitions.
  2. Motion compensation: a return acquired at t_i is where the cart surface was at t_i. At the frame time t_f that
     surface sits v_est * (t_f - t_i) further along +X (estimated along-track motion, never truth).
  3. Project through the frame's recorded intrinsics, extrinsics and OpenCV distortion (portal_core.camera.project_points).
  4. Occlusion: a per-camera depth buffer (zbuffer_width_cells across, aspect from the image) of the accumulated cart
     model plus this scan's returns, both at frame time. Each occluder's dilation radius in cells is derived from its
     projected voxel footprint (zbuffer_dilate_voxels * accumulate_voxel_m at that depth, capped by
     zbuffer_max_dilate_cells) so side and top cameras both close 1 cm voxel gaps without fixed cell tuning. A return
     farther than the buffer depth + occlusion_tolerance_m is hidden from that camera.
  5. Camera choice per return (selection rule): 'nearest' = smallest depth (finest pixel footprint), 'centre' = smallest
     normalized radius from the principal point (least distortion), 'weighted' = mean over all visible cameras with
     weights 1 / depth^2.
  6. Sampling ('sampling'): nearest pixel or bilinear interpolation of the reduced frame (JPEG at sample_width_px,
     lossless PNG arrays at lossless_sample_width_px).
  7. Returns seen by no camera stay uncoloured; nothing is invented. Colour is accumulated per cart-frame voxel (same
     keys as the geometry accumulator) with an exact observation count, as a running mean ('accumulation: mean') or a
     robust per-channel median / trimmed mean over a bounded ring of the most recent accumulation_samples
     observations per voxel.
"""
from __future__ import annotations

import importlib.util
import io
import logging
import math
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from portal_core.camera import DISTORTION_KEYS, project_points

from .background import voxel_keys

logger = logging.getLogger(__name__)
SELECTION_RULES = ('nearest', 'centre', 'weighted')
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
    if calib is None:
        return None
    try:
        if not isinstance(calib, dict):
            raise TypeError(f'expected dict, got {type(calib).__name__}')
        intr, pose = calib['intrinsics'], calib['pose']
        if not isinstance(intr, dict) or not isinstance(pose, dict):
            raise TypeError('intrinsics and pose must be dicts')
        w, h = int(intr['width']), int(intr['height'])
        fx, fy = float(intr['fx']), float(intr['fy'])
        cx, cy = float(intr['cx']), float(intr['cy'])
        if w <= 0 or h <= 0 or not (math.isfinite(fx) and fx > 0 and math.isfinite(fy) and fy > 0):
            raise ValueError(f'invalid image size/focal length: {w}x{h}, fx={fx}, fy={fy}')
        if not (math.isfinite(cx) and math.isfinite(cy)):
            raise ValueError(f'non-finite principal point: ({cx}, {cy})')
        dist = intr.get('distortion')
        if dist is not None:
            for k in DISTORTION_KEYS:
                if not math.isfinite(float(dist[k])):
                    raise ValueError(f'non-finite distortion.{k}')
        for axis in ('eye', 'forward', 'right', 'up'):
            vec = np.asarray(pose[axis], np.float64)
            if vec.shape != (3,) or not np.isfinite(vec).all():
                raise ValueError(f'invalid pose.{axis}')
    except Exception:  # noqa: BLE001 - malformed calibration disables that camera instead of failing scans
        logger.warning('Invalid RGB calibration for %s; camera disabled until valid calibration arrives',
                       stream, exc_info=True)
        return None
    return calib


class FrameStore:
    """Recent frames of one RGB camera (current acquisition only).

    Images are decoded once at reduced size: JPEG frames at the smallest DCT scale (1, 1/2, 1/4, 1/8) whose width is
    still >= sample_width_px; raw (lossless PNG) arrays by integer box reduction k = max(1, w // lossless_width_px)
    (lossless_width_px defaults to sample_width_px). With an executor, decoding starts when the frame arrives (off the
    per-scan path) and image()/nearest_ready() never block on unfinished futures; without an executor, decoding
    happens on first use. Failed decodes are marked permanently and never retried.
    """

    def __init__(self, stream: str, calibration: dict | None, keep_s: float, sample_width_px: int, executor=None,
                 *, decode_on_arrival: bool = True, jpeg_decoder: str = 'pil', lossless_width_px: int | None = None):
        self.stream = stream
        self.decode_on_arrival = decode_on_arrival
        self.jpeg_decoder = jpeg_decoder
        self.calibration = _validate_calibration(calibration, stream)
        self.keep_s, self.sample_width_px = keep_s, sample_width_px
        self.lossless_width_px = int(lossless_width_px or sample_width_px)
        self.executor = executor
        self.frames: deque = deque()            # (sim_t, entry, jpeg | None, rgb | None)
        self._decoded: dict = {}                # sim_t -> ndarray, Future, or _FAILED
        self._lock = threading.Lock()
        self._decode_s = 0.0
        self._decoded_count = 0
        self._decode_errors = 0
        self.received = 0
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

    def add(self, entry: dict, *, jpeg: bytes | None = None, rgb: np.ndarray | None = None) -> None:
        t = float(entry['sim_t'])
        if self.frames and t <= self.frames[-1][0]:
            return                                       # out of order or repeated: keep the first delivery
        item = (t, entry, jpeg, rgb)
        self.frames.append(item)
        self._buffered.add(t)
        self.received += 1
        if self.executor is not None and self.decode_on_arrival:
            self._decoded[t] = self.executor.submit(self._decode, item)
        while self.frames and self.frames[0][0] < t - self.keep_s:
            old = self.frames.popleft()
            self._buffered.discard(old[0])
            fut = self._decoded.pop(old[0], None)
            if fut is not None and hasattr(fut, 'cancel'):
                fut.cancel()

    def nearest(self, t: float, max_offset_s: float):
        best = None
        for item in self.frames:
            dt = abs(item[0] - t)
            if dt <= max_offset_s and (best is None or dt < abs(best[0] - t)):
                best = item
        return best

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


def _min_filter_2d(grid: np.ndarray, radius: int) -> np.ndarray:
    """Separable 2D square min-filter of radius cells (inf outside image); identical to full (2r+1)^2 box min."""
    if radius <= 0:
        return grid
    h, w = grid.shape
    pad_x = np.pad(grid, ((0, 0), (radius, radius)), constant_values=np.inf)
    horiz = pad_x[:, radius:radius + w].copy()
    for dx in range(-radius, radius + 1):
        if dx != 0:
            np.minimum(horiz, pad_x[:, radius + dx:radius + dx + w], out=horiz)
    pad_y = np.pad(horiz, ((radius, radius), (0, 0)), constant_values=np.inf)
    out = pad_y[radius:radius + h, :].copy()
    for dy in range(-radius, radius + 1):
        if dy != 0:
            np.minimum(out, pad_y[radius + dy:radius + dy + h, :], out=out)
    return out


def dilate_cells_for_depth(depth: np.ndarray, fx: float, fy: float, scale: float, radius_m: float,
                           max_dilate: int) -> np.ndarray:
    """Per-point z-buffer dilation radius (cells) from the projected metric radius at each point's depth."""
    d = np.asarray(depth, np.float64)
    if radius_m <= 0.0 or max_dilate <= 0:
        return np.zeros(len(d), np.int64)
    f_cell = max(float(fx), float(fy)) * float(scale)
    radii = np.ceil(f_cell * (float(radius_m) / np.maximum(d, 1e-9))).astype(np.int64)
    return np.clip(radii, 0, int(max_dilate))


def depth_buffer(u: np.ndarray, v: np.ndarray, depth: np.ndarray, width: int, height: int, cells_w: int,
                 dilate: int | np.ndarray) -> tuple[np.ndarray, float]:
    """Minimum depth per cell of a cells_w-wide grid over the image (inf = empty), min-filtered by +-dilate cells
    (either a uniform scalar radius or a per-point integer radius array derived from projected voxel footprint)."""
    scale = cells_w / float(width)
    cells_h = max(1, int(math.ceil(height * scale)))
    grid = np.full((cells_h, cells_w), np.inf)
    cu = np.floor(u * scale).astype(np.int64)
    cv = np.floor(v * scale).astype(np.int64)
    ok = (cu >= 0) & (cu < cells_w) & (cv >= 0) & (cv < cells_h)
    if not ok.any():
        return grid, scale
    if np.ndim(dilate) == 0:
        np.minimum.at(grid, (cv[ok], cu[ok]), depth[ok])
        return _min_filter_2d(grid, int(dilate)), scale
    radii = np.asarray(dilate, np.int64)[ok]
    cv_ok, cu_ok, d_ok = cv[ok], cu[ok], depth[ok]
    for r in np.unique(radii).tolist():
        m = radii == r
        if r <= 0:
            np.minimum.at(grid, (cv_ok[m], cu_ok[m]), d_ok[m])
        else:
            layer = np.full((cells_h, cells_w), np.inf)
            np.minimum.at(layer, (cv_ok[m], cu_ok[m]), d_ok[m])
            np.minimum(grid, _min_filter_2d(layer, int(r)), out=grid)
    return grid, scale


def visible_in_camera(points: np.ndarray, occluders: np.ndarray, calib: dict, cfg: dict, *,
                      voxel_m: float) -> dict:
    """Project points (at frame time) into one camera; visibility against the depth buffer of occluders (+ points).

    Returns u, v (full-resolution pixels), depth, normalized radius and a visible mask.
    """
    intr = calib['intrinsics']
    w, h = int(intr['width']), int(intr['height'])
    u, v, depth, valid = project_points(points, calib, min_depth_m=cfg['min_depth_m'])
    m = float(cfg['image_margin_px'])
    inside = valid & (u >= m) & (u < w - m) & (v >= m) & (v < h - m)
    visible = inside.copy()
    if cfg['occlusion'] and inside.any():
        ou, ov, od, ovalid = project_points(occluders, calib, min_depth_m=cfg['min_depth_m'])
        all_u = np.concatenate([ou[ovalid], u[inside]])
        all_v = np.concatenate([ov[ovalid], v[inside]])
        all_d = np.concatenate([od[ovalid], depth[inside]])
        cells_w = int(cfg['zbuffer_width_cells'])
        scale = cells_w / float(w)
        radius_m = float(cfg['zbuffer_dilate_voxels']) * float(voxel_m)
        dilate = dilate_cells_for_depth(all_d, intr['fx'], intr['fy'], scale, radius_m,
                                        int(cfg['zbuffer_max_dilate_cells']))
        grid, scale = depth_buffer(all_u, all_v, all_d, w, h, cells_w, dilate)
        idx = np.flatnonzero(inside)
        zb = grid[np.floor(v[idx] * scale).astype(np.int64), np.floor(u[idx] * scale).astype(np.int64)]
        visible[idx] = depth[idx] <= zb + float(cfg['occlusion_tolerance_m'])
    radius = np.full(len(points), np.inf)
    radius[inside] = np.hypot((u[inside] - intr['cx']) / intr['fx'], (v[inside] - intr['cy']) / intr['fy'])
    return dict(u=u, v=v, depth=depth, radius=radius, visible=visible)


SAMPLING_METHODS = ('nearest', 'bilinear')


def sample_colours(image: np.ndarray, u: np.ndarray, v: np.ndarray, width: int, height: int,
                   method: str = 'nearest') -> np.ndarray:
    """Colour at full-resolution pixel coordinates (u, v) from an image possibly reduced in size.

    Pixel (i, j) covers [i, i+1) x [j, j+1) in its own image, so its centre is (i + 0.5, j + 0.5).
    'nearest' takes the pixel containing (u, v); 'bilinear' interpolates the four surrounding pixel centres
    (clamp to edge), in the image's sRGB values.
    """
    if method not in SAMPLING_METHODS:
        raise ValueError(f'rgb_colour.sampling: expected one of {SAMPLING_METHODS}, got {method!r}')
    ih, iw = image.shape[:2]
    sx, sy = iw / float(width), ih / float(height)
    if method == 'nearest':
        x = np.clip(np.floor(u * sx).astype(np.int64), 0, iw - 1)
        y = np.clip(np.floor(v * sy).astype(np.int64), 0, ih - 1)
        return image[y, x, :3].astype(np.float64)
    x = np.clip(np.asarray(u, np.float64) * sx - 0.5, 0.0, iw - 1.0)
    y = np.clip(np.asarray(v, np.float64) * sy - 0.5, 0.0, ih - 1.0)
    x0, y0 = np.floor(x).astype(np.int64), np.floor(y).astype(np.int64)
    x1, y1 = np.minimum(x0 + 1, iw - 1), np.minimum(y0 + 1, ih - 1)
    wx, wy = (x - x0)[:, None], (y - y0)[:, None]
    img = image[..., :3]
    top = (1.0 - wx) * img[y0, x0] + wx * img[y0, x1]
    bottom = (1.0 - wx) * img[y1, x0] + wx * img[y1, x1]
    return (1.0 - wy) * top + wy * bottom


def select_colours(views: list[dict], colours: list[np.ndarray], rule: str, n: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Combine per-camera visibility into one colour per point by the configured rule.

    Returns (rgb float (N, 3), coloured bool (N,), chosen camera index (N,), -1 = none; 'weighted' reports the
    highest-weight camera).
    """
    if rule not in SELECTION_RULES:
        raise ValueError(f'rgb_colour.selection: expected one of {SELECTION_RULES}, got {rule!r}')
    rgb = np.zeros((n, 3))
    if not views:
        return rgb, np.zeros(n, bool), np.full(n, -1)
    vis = np.stack([vw['visible'] for vw in views])                  # (C, N)
    coloured = vis.any(axis=0)
    if rule == 'weighted':
        w = np.where(vis, 1.0 / np.square(np.stack([vw['depth'] for vw in views])), 0.0)
        tot = w.sum(axis=0)
        cols = np.stack(colours)                                     # (C, N, 3)
        rgb[coloured] = (np.einsum('cn,cnk->nk', w, cols)[coloured] / tot[coloured, None])
        chosen = np.where(coloured, np.argmax(w, axis=0), -1)
        return rgb, coloured, chosen
    key = 'depth' if rule == 'nearest' else 'radius'
    score = np.where(vis, np.stack([vw[key] for vw in views]), np.inf)
    chosen = np.where(coloured, np.argmin(score, axis=0), -1)
    cols = np.stack(colours)
    idx = np.flatnonzero(coloured)
    rgb[idx] = cols[chosen[idx], idx]
    return rgb, coloured, chosen


ACCUMULATORS = ('mean', 'median', 'trimmed_mean')


def robust_colour(samples: np.ndarray, n: np.ndarray, estimator: str, trim_fraction: float = 0.0) -> np.ndarray:
    """Per-channel robust colour of bounded per-voxel samples.

    samples (M, K, 3) uint8, of which the first n[i] slots (1 <= n[i] <= K) of row i hold observations.
    'median': per-channel median (mean of the two middle values for even n). 'trimmed_mean': per-channel mean after
    dropping floor(trim_fraction * n) lowest and highest values. 'mean': plain mean of the samples.
    Returns float (M, 3).
    """
    if estimator not in ACCUMULATORS:
        raise ValueError(f'rgb_colour.accumulation: expected one of {ACCUMULATORS}, got {estimator!r}')
    m, k = samples.shape[:2]
    n = np.asarray(n, np.int64)
    if m == 0:
        return np.zeros((0, 3))
    slot = np.arange(k)[None, :]
    valid = slot < n[:, None]                                          # (M, K)
    s = np.where(valid[..., None], samples.astype(np.float64), np.inf)
    s.sort(axis=1)                                                     # observations first, ascending per channel
    rows = np.arange(m)
    if estimator == 'median':
        lo, hi = (n - 1) // 2, n // 2
        return 0.5 * (s[rows, lo] + s[rows, hi])
    t = np.floor(float(trim_fraction) * n).astype(np.int64) if estimator == 'trimmed_mean' else np.zeros(m, np.int64)
    keep = (slot >= t[:, None]) & (slot < (n - t)[:, None])            # rank window [t, n - t) per channel
    total = np.where(keep[..., None], s, 0.0).sum(axis=1)
    return total / keep.sum(axis=1)[:, None]


class VoxelColours:
    """Per cart-frame voxel: colour estimate, colour observation count, and the smallest LiDAR range observed.

    accumulation 'mean' keeps an exact running sum (no per-observation memory). 'median' / 'trimmed_mean' keep a
    bounded ring of the last `samples` colour observations per voxel (uint8, 3 * samples bytes per voxel) and evaluate
    the robust estimator only for voxels changed since the last lookup. The observation count stays exact.
    Rows are in first-observation order; voxel keys are found by binary search in a sorted copy (no per-key Python).
    """

    def __init__(self, accumulation: str = 'mean', samples: int = 32, trim_fraction: float = 0.25):
        if accumulation not in ACCUMULATORS:
            raise ValueError(f'rgb_colour.accumulation: expected one of {ACCUMULATORS}, got {accumulation!r}')
        if not 0.0 <= float(trim_fraction) < 0.5:
            raise ValueError(f'rgb_colour.trim_fraction must be in [0, 0.5), got {trim_fraction!r}')
        if int(samples) < 1:
            raise ValueError(f'rgb_colour.accumulation_samples must be >= 1, got {samples!r}')
        self.accumulation, self.k, self.trim_fraction = accumulation, int(samples), float(trim_fraction)
        self.robust = accumulation != 'mean'
        self.keys = np.zeros(0, np.int64)
        self.sum = np.zeros((0, 3))
        self.count = np.zeros(0, np.int64)
        self.range_m = np.zeros(0)
        self._samples = np.zeros((0, self.k, 3), np.uint8) if self.robust else None   # capacity rows >= len(keys)
        self._estimate = np.zeros((0, 3))
        self._dirty = np.zeros(0, bool)
        self._sorted: tuple[np.ndarray, np.ndarray] | None = None

    def _find(self, keys: np.ndarray) -> np.ndarray:
        """Row of each key, -1 when the voxel is unknown."""
        if not len(self.keys) or not len(keys):
            return np.full(len(keys), -1, np.int64)
        if self._sorted is None:
            order = np.argsort(self.keys, kind='stable')
            self._sorted = (self.keys[order], order)
        sk, sr = self._sorted
        pos = np.minimum(np.searchsorted(sk, keys), len(sk) - 1)
        return np.where(sk[pos] == keys, sr[pos], -1)

    def _rows(self, keys: np.ndarray) -> np.ndarray:
        rows = self._find(keys)
        miss = rows < 0
        if miss.any():
            new, inv = np.unique(keys[miss], return_inverse=True)
            rows[miss] = len(self.keys) + inv
            grow = len(new)
            self.keys = np.concatenate([self.keys, new])
            self.sum = np.vstack([self.sum, np.zeros((grow, 3))])
            self.count = np.concatenate([self.count, np.zeros(grow, np.int64)])
            self.range_m = np.concatenate([self.range_m, np.full(grow, np.inf)])
            if self.robust:
                need = len(self.keys)
                if need > len(self._samples):                    # amortised growth of the sample ring store
                    cap = max(need, 2 * len(self._samples), 1024)
                    grown = np.zeros((cap, self.k, 3), np.uint8)
                    grown[:len(self._samples)] = self._samples
                    self._samples = grown
                self._estimate = np.vstack([self._estimate, np.zeros((grow, 3))])
                self._dirty = np.concatenate([self._dirty, np.zeros(grow, bool)])
            self._sorted = None
        return rows

    def _store_samples(self, rows: np.ndarray, rgb: np.ndarray) -> None:
        """Write this scan's colour observations into each voxel's ring of K slots (before count is updated).

        Observation j (0-based, in scan order) of a voxel that already holds c observations goes to slot (c + j) % K,
        so the ring always holds the most recent K observations. When one scan brings more than K observations of a
        voxel, only its last K are written (unique slots, deterministic)."""
        order = np.argsort(rows, kind='stable')
        r = rows[order]
        _, start, size = np.unique(r, return_index=True, return_counts=True)
        rank = np.arange(len(r)) - np.repeat(start, size)
        keep = rank >= np.repeat(size, size) - self.k
        slot = (self.count[r] + rank) % self.k
        vals = np.clip(np.rint(rgb[order]), 0, 255).astype(np.uint8)
        self._samples[r[keep], slot[keep]] = vals[keep]
        self._dirty[r] = True

    def add(self, keys: np.ndarray, ranges: np.ndarray, rgb: np.ndarray, coloured: np.ndarray) -> None:
        rows = self._rows(np.asarray(keys, np.int64))
        np.minimum.at(self.range_m, rows, ranges)
        if coloured.any():
            if self.robust:
                self._store_samples(rows[coloured], rgb[coloured])
            np.add.at(self.sum, rows[coloured], rgb[coloured])
            np.add.at(self.count, rows[coloured], 1)

    def _robust_estimates(self) -> np.ndarray:
        """Robust colour per row, re-evaluated only for rows changed since the last call."""
        dirty = np.flatnonzero(self._dirty)
        if len(dirty):
            n = np.minimum(self.count[dirty], self.k)
            self._estimate[dirty] = robust_colour(self._samples[dirty], n, self.accumulation, self.trim_fraction)
            self._dirty[dirty] = False
        return self._estimate

    def lookup(self, keys: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(rgb uint8 (N, 3), observation count (N,), range m (N,)) for voxel keys; unknown voxels are uncoloured."""
        rows = self._find(np.asarray(keys, np.int64))
        known = rows >= 0
        count = np.zeros(len(keys), np.int64)
        count[known] = self.count[rows[known]]
        rgb = np.zeros((len(keys), 3), np.uint8)
        c = count > 0
        if c.any():
            est = (self._robust_estimates()[rows[c]] if self.robust else self.sum[rows[c]] / count[c, None])
            rgb[c] = np.clip(np.rint(est), 0, 255).astype(np.uint8)
        rng = np.full(len(keys), np.nan)
        rng[known] = self.range_m[rows[known]]
        return rgb, count, rng

    def counts(self, keys: np.ndarray) -> np.ndarray:
        """Colour observation count per voxel key (0 when unknown), without evaluating colours."""
        rows = self._find(np.asarray(keys, np.int64))
        out = np.zeros(len(keys), np.int64)
        out[rows >= 0] = self.count[rows[rows >= 0]]
        return out


DECODE_POLICIES = ('on_demand', 'on_arrival')


class _ColourJob:
    """Inputs of one scan's colouring plus the frame chosen per camera (None = camera abstains)."""

    __slots__ = ('stream', 'xyz', 'times', 'displacement', 'v_est', 'model_xyz', 't_ref', 'items', 'images',
                 'pending_skips', 't_submit')

    def __init__(self, stream, xyz, times, displacement, v_est, model_xyz, t_ref):
        self.stream, self.xyz, self.times, self.displacement = stream, xyz, times, displacement
        self.v_est, self.model_xyz, self.t_ref = v_est, model_xyz, t_ref
        self.items: dict[str, tuple | None] = {}
        self.images: dict[str, np.ndarray | None] = {}
        self.pending_skips = 0
        self.t_submit = time.perf_counter()


class RgbColouriser:
    """Online RGB colouring of the cart-frame fused cloud (one instance per acquisition, owned by OnlineLidarFusion).

    decode_policy (config rgb_colour.decode_policy):
      on_demand   per scan and camera the frame nearest in time is chosen; only chosen frames are decoded (in the
                  background with decode_threads > 0). A scan whose frames are still decoding is queued and coloured on
                  a later call once they are ready (FIFO, never blocking the LiDAR path); flush() completes the queue.
                  Result equals synchronous decoding (decode_threads 0).
      on_arrival  every frame is decoded in the background when it arrives; a scan uses the nearest frame whose decode
                  has finished (or skips the camera and counts pending_skips).
    stable_count > 0: returns whose voxel already holds that many colour observations are not re-projected (their
    colour is stable); they still update the voxel's observation range and are counted as skipped_stable.
    """

    def __init__(self, manifest: dict, cfg: dict, voxel_m: float, sensor_origins: dict[str, np.ndarray]):
        self.c = cfg
        if cfg['selection'] not in SELECTION_RULES:
            raise ValueError(f'rgb_colour.selection: expected one of {SELECTION_RULES}, got {cfg["selection"]!r}')
        self.policy = cfg.get('decode_policy', 'on_arrival')
        if self.policy not in DECODE_POLICIES:
            raise ValueError(f'rgb_colour.decode_policy: expected one of {DECODE_POLICIES}, got {self.policy!r}')
        self.stable_count = int(cfg.get('stable_count', 0))
        self.max_pending = max(1, int(cfg.get('max_pending_scans', 8)))
        self.voxel_m = voxel_m
        self.sensor_origins = sensor_origins
        calib = manifest.get('calibration') or {}
        self.cameras = sorted(s for s, v in (manifest.get('streams') or {}).items() if v.get('kind') == 'rgb')
        threads = int(cfg['decode_threads'])
        self._executor = (ThreadPoolExecutor(threads, thread_name_prefix='rgb-decode')
                          if threads > 0 and self.cameras else None)
        decoder = cfg.get('jpeg_decoder', 'pil')
        if decoder not in JPEG_DECODERS:
            raise ValueError(f'rgb_colour.jpeg_decoder: expected one of {JPEG_DECODERS}, got {decoder!r}')
        if decoder == 'opencv' and importlib.util.find_spec('cv2') is None:
            logger.warning('rgb_colour.jpeg_decoder opencv requested but cv2 is not installed; using PIL')
            decoder = 'pil'
        self.jpeg_decoder = decoder
        self.sampling = cfg.get('sampling', 'nearest')
        if self.sampling not in SAMPLING_METHODS:
            raise ValueError(f'rgb_colour.sampling: expected one of {SAMPLING_METHODS}, got {self.sampling!r}')
        self.lossless_width_px = int(cfg.get('lossless_sample_width_px') or cfg['sample_width_px'])
        self.stores = {s: FrameStore(s, calib.get(s), cfg['frame_buffer_s'], cfg['sample_width_px'], self._executor,
                                     decode_on_arrival=self.policy == 'on_arrival', jpeg_decoder=decoder,
                                     lossless_width_px=self.lossless_width_px)
                       for s in self.cameras}
        self.voxels = VoxelColours(cfg.get('accumulation', 'mean'), int(cfg.get('accumulation_samples', 32)),
                                   float(cfg.get('trim_fraction', 0.25)))
        self._jobs: deque[_ColourJob] = deque()
        self._t_ref: dict[str, tuple[float, float | None]] = {}   # LiDAR stream -> (last t_ref, last period)
        self.last: dict | None = None
        self.totals = dict(scans=0, points=0, coloured=0, no_frame=0, pending_skips=0, skipped_stable=0,
                           deferred=0, max_queue=0, prefetched=0, dropped_overflow=0, dropped_reset=0,
                           evicted=0, per_camera={})

    def close(self) -> None:
        if self._executor is not None:
            self._executor.shutdown(wait=False, cancel_futures=True)

    def add_frame(self, stream: str, entry: dict, *, jpeg: bytes | None = None, rgb: np.ndarray | None = None) -> bool:
        store = self.stores.get(stream)
        if store is None or (jpeg is None and rgb is None):
            return False
        if entry.get('camera') is not None:
            store.set_calibration(entry['camera'])
        received = store.received
        store.add(entry, jpeg=jpeg, rgb=rgb)
        if store.received > received:
            self._prefetch(store)
        return True

    def _predicted_t_ref(self) -> list[float]:
        """Next scan reference time per LiDAR stream, extrapolated from its last two (period ~ 1 / rotation rate)."""
        return [t + dt for t, dt in self._t_ref.values() if dt is not None and dt > 0]

    def _prefetch(self, store: FrameStore) -> None:
        """on_demand: start decoding a just-arrived frame when it is the frame a coming scan will most likely choose
        (within half this camera's measured frame interval of a predicted scan time). Only affects latency: scans
        still select the exact nearest frame and wait for it if the prediction missed."""
        if self.policy != 'on_demand' or self._executor is None or len(store.frames) < 2 or store.calibration is None:
            return
        item = store.frames[-1]
        half = 0.5 * (item[0] - store.frames[-2][0])
        if any(abs(item[0] - p) <= half for p in self._predicted_t_ref()):
            store.request(item)
            self.totals['prefetched'] += 1

    @property
    def pending_jobs(self) -> int:
        return len(self._jobs)

    def colour_scan(self, stream: str, xyz: np.ndarray, times: np.ndarray, displacement: np.ndarray, v_est: float,
                    model_xyz: np.ndarray) -> dict:
        """Colour one accumulated scan. xyz: portal-frame returns, times: their acquisition times, displacement: cart
        displacement at each return's time, model_xyz: cart-frame voxel positions (occluders).

        Returns this call's colouring statistics: with on_demand, 'deferred' tells whether this scan was queued, and
        'coloured' / 'per_camera' cover every scan completed during the call (queued earlier scans included).
        """
        t0 = time.perf_counter()
        n = len(xyz)
        job = _ColourJob(stream, xyz, times, displacement, v_est, model_xyz, float(times.mean()) if n else 0.0)
        if n:
            last = self._t_ref.get(stream)
            self._t_ref[stream] = (job.t_ref, None if last is None else job.t_ref - last[0])
        self._select_frames(job)
        self._jobs.append(job)
        done = self._drain(block=False)
        while len(self._jobs) > self.max_pending:                # bounded backlog: drop the oldest, keep its ranges
            self._abstain(self._jobs.popleft())
            self.totals['dropped_overflow'] += 1
        self.totals['max_queue'] = max(self.totals['max_queue'], len(self._jobs))
        deferred = job in self._jobs
        if deferred:
            self.totals['deferred'] += 1
        stats = self._merge(done)
        own = next((d for j, d in done if j is job), None)
        self.last = dict(available=True, points=n, coloured=stats['coloured'], per_camera=stats['per_camera'],
                         frame_offset_s=own['frame_offset_s'] if own else
                         {c: (None if it is None else it[0] - job.t_ref) for c, it in job.items.items()},
                         pending_skips=job.pending_skips, deferred=deferred, completed_scans=len(done),
                         pending_scans=len(self._jobs), skipped_stable=stats['skipped_stable'],
                         colour_s=time.perf_counter() - t0)
        return self.last

    def flush(self, timeout_s: float | None = None) -> int:
        """Wait for queued scans' frame decodes and colour them (end of pass). Returns the number completed; their
        statistics are kept in the pass totals (summary per_camera / coloured_points)."""
        return len(self._drain(block=True, timeout_s=timeout_s))

    def drain(self) -> int:
        """Colour queued scans whose frames have finished decoding, without blocking (call when no new scan arrives,
        e.g. a stationary tail or an idle gateway). Returns the number completed."""
        return len(self._drain(block=False))

    def discard_pending(self) -> int:
        """Drop queued scans without colouring them (acquisition reset / shutdown): their returns still record the
        observation range, never colour. Returns the number dropped (also counted as dropped_reset)."""
        n = len(self._jobs)
        while self._jobs:
            self._abstain(self._jobs.popleft())
        self.totals['dropped_reset'] += n
        return n

    def _abstain(self, job: _ColourJob) -> None:
        """Account a scan that will not be coloured: ranges only, every camera abstains."""
        job.images = {cam: None for cam in job.items}
        self._run_job(job)

    # Stage-8 steps ----------------------------------------------------------------------------------------------

    def _select_frames(self, job: _ColourJob) -> None:
        """Choose the frame per camera: nearest in time (on_demand) or nearest already decoded (on_arrival)."""
        for cam in self.cameras:
            store = self.stores[cam]
            if not len(job.xyz) or store.calibration is None:
                job.items[cam] = None
                continue
            if self.policy == 'on_arrival':
                item, img, status = store.nearest_ready(job.t_ref, self.c['max_frame_offset_s'])
                if status == 'pending':
                    job.pending_skips += 1
                job.items[cam], job.images[cam] = (item, img) if img is not None else (None, None)
            else:
                item = store.nearest(job.t_ref, self.c['max_frame_offset_s'])
                job.items[cam] = item
                if item is not None:
                    store.request(item)                       # starts the background decode if not cached

    def _ready(self, job: _ColourJob) -> bool:
        for cam, item in job.items.items():
            if item is None or cam in job.images:
                continue
            img, status = self.stores[cam].request(item)
            if status == 'pending':
                return False
            if status == 'evicted':
                self.totals['evicted'] += 1
            job.images[cam] = img                             # None when failed or evicted: camera abstains
        return True

    def _drain(self, *, block: bool, timeout_s: float | None = None) -> list[tuple[_ColourJob, dict]]:
        """Colour queued scans whose frames are decoded, in FIFO order; stop at the first not ready unless block."""
        done = []
        while self._jobs:
            job = self._jobs[0]
            if not self._ready(job):
                if not block:
                    break
                for cam, item in job.items.items():
                    if item is not None and cam not in job.images:
                        self.stores[cam].wait(item, timeout_s)
                if not self._ready(job):
                    for cam, item in job.items.items():   # timed out: those cameras abstain for this scan
                        job.images.setdefault(cam, None)
            self._jobs.popleft()
            done.append((job, self._run_job(job)))
        return done

    @staticmethod
    def _merge(done: list[tuple[_ColourJob, dict]]) -> dict:
        per_cam: dict[str, int] = {}
        for _, d in done:
            for cam, k in d['per_camera'].items():
                per_cam[cam] = per_cam.get(cam, 0) + k
        return dict(coloured=sum(d['coloured'] for _, d in done), per_camera=per_cam,
                    skipped_stable=sum(d['skipped_stable'] for _, d in done))

    def _stable_mask(self, keys: np.ndarray) -> np.ndarray:
        """Returns whose voxel colour is already stable (>= stable_count colour observations); none when disabled."""
        if self.stable_count <= 0:
            return np.zeros(len(keys), bool)
        return self.voxels.counts(keys) >= self.stable_count

    def _run_job(self, job: _ColourJob) -> dict:
        """Project, occlusion-test, sample and select colour for one scan, then accumulate it per voxel."""
        xyz, times, displacement, v_est, n = job.xyz, job.times, job.displacement, job.v_est, len(job.xyz)
        cart = xyz.copy()
        cart[:, 0] -= displacement
        keys = voxel_keys(cart, self.voxel_m)
        stable = self._stable_mask(keys)
        active = np.flatnonzero(~stable)
        views, colours, used, offsets = [], [], [], {}
        for cam in self.cameras:
            item, img = job.items.get(cam), job.images.get(cam)
            if item is None or img is None or not len(active):
                offsets[cam] = None
                continue
            store = self.stores[cam]
            t_f = item[0]
            pts = xyz[active].copy()
            pts[:, 0] += v_est * (t_f - times[active])                # cart surface at frame time
            s_f = float(displacement[0] + v_est * (t_f - times[0]))   # cart displacement at frame time
            occ = job.model_xyz.copy()
            occ[:, 0] += s_f
            view = visible_in_camera(pts, occ, store.calibration, self.c, voxel_m=self.voxel_m)
            intr = store.calibration['intrinsics']
            col = np.zeros((len(active), 3))
            if view['visible'].any():
                idx = np.flatnonzero(view['visible'])
                col[idx] = sample_colours(img, view['u'][idx], view['v'][idx], int(intr['width']), int(intr['height']),
                                          self.sampling)
            views.append(view)
            colours.append(col)
            used.append(cam)
            offsets[cam] = t_f - job.t_ref
        rgb_a, coloured_a, chosen_a = select_colours(views, colours, self.c['selection'], len(active))
        rgb, coloured, chosen = np.zeros((n, 3)), np.zeros(n, bool), np.full(n, -1)
        rgb[active], coloured[active], chosen[active] = rgb_a, coloured_a, chosen_a
        if not views:
            self.totals['no_frame'] += 1
        origin = self.sensor_origins.get(job.stream)
        ranges = (np.linalg.norm(xyz - origin, axis=1) if origin is not None else np.full(n, np.nan))
        self.voxels.add(keys, ranges, rgb, coloured)
        per_cam = {cam: int((chosen == i).sum()) for i, cam in enumerate(used)}
        for cam, k in per_cam.items():
            self.totals['per_camera'][cam] = self.totals['per_camera'].get(cam, 0) + k
        self.totals['scans'] += 1
        self.totals['points'] += n
        self.totals['coloured'] += int(coloured.sum())
        self.totals['pending_skips'] += job.pending_skips
        self.totals['skipped_stable'] += int(stable.sum())
        return dict(coloured=int(coloured.sum()), per_camera=per_cam, frame_offset_s=offsets,
                    skipped_stable=int(stable.sum()))

    def cloud_colours(self, keys: np.ndarray) -> dict:
        rgb, count, rng = self.voxels.lookup(keys)
        coloured = count > 0
        n = len(keys)
        return dict(rgb=rgb, count=count, range_m=rng, coloured=coloured,
                    summary=dict(available=True, voxels=n, coloured=int(coloured.sum()),
                                 coverage=float(coloured.mean()) if n else None,
                                 selection=self.c['selection'], cameras=list(self.cameras),
                                 sampling=self.sampling, accumulation=self.voxels.accumulation,
                                 accumulation_samples=self.voxels.k if self.voxels.robust else None,
                                 trim_fraction=(self.voxels.trim_fraction
                                                if self.voxels.accumulation == 'trimmed_mean' else None),
                                 sample_width_px=self.c['sample_width_px'],
                                 lossless_sample_width_px=self.lossless_width_px,
                                 frames_decoded=sum(st.decoded for st in self.stores.values()),
                                 decode_s_total=sum(st.decode_s for st in self.stores.values()),
                                 decode_pending_skips=self.totals['pending_skips'],
                                 decode_policy=self.policy, jpeg_decoder=self.jpeg_decoder, frames_received=sum(st.received for st in self.stores.values()),
                                 deferred_scans=self.totals['deferred'], pending_scans=len(self._jobs),
                                 max_queued_scans=self.totals['max_queue'], frames_prefetched=self.totals['prefetched'],
                                 stable_count=self.stable_count, skipped_stable=self.totals['skipped_stable'],
                                 scans_accounted=self.totals['scans'], coloured_points=self.totals['coloured'],
                                 per_camera=dict(self.totals['per_camera']), max_pending_scans=self.max_pending,
                                 dropped_overflow=self.totals['dropped_overflow'],
                                 dropped_reset=self.totals['dropped_reset'], evicted_frames=self.totals['evicted'],
                                 decode_errors=sum(st.decode_errors for st in self.stores.values()),
                                 max_frame_offset_s=self.c['max_frame_offset_s']))
