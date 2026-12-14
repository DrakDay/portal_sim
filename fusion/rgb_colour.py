"""Data-level RGB-to-LiDAR fusion: colour motion-compensated LiDAR returns from the RGB instrument cameras.

Per LiDAR scan (all parameters from config/fusion.yaml rgb_colour):
  1. For each RGB camera take the recorded frame nearest in simulation time to the scan's mean point time, if it lies
     within max_frame_offset_s. Frames are never interpolated or reused across acquisitions.
  2. Motion compensation: a return acquired at t_i is where the cart surface was at t_i. At the frame time t_f that
     surface sits v_est * (t_f - t_i) further along +X (estimated along-track motion, never truth).
  3. Project through the frame's recorded intrinsics, extrinsics and OpenCV distortion (portal_core.camera.project_points).
  4. Occlusion: a per-camera depth buffer (zbuffer_width_cells across, aspect from the image) of the accumulated cart
     model plus this scan's returns, both at frame time, min-filtered by zbuffer_dilate_cells to close gaps between
     voxels. A return farther than the buffer depth + occlusion_tolerance_m is hidden from that camera.
  5. Camera choice per return (selection rule): 'nearest' = smallest depth (finest pixel footprint), 'centre' = smallest
     normalized radius from the principal point (least distortion), 'weighted' = mean over all visible cameras with
     weights 1 / depth^2.
  6. Returns seen by no camera stay uncoloured; nothing is invented. Colour is accumulated per cart-frame voxel (same
     keys as the geometry accumulator) as a running mean with an observation count.
"""
from __future__ import annotations

import io
import math
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from portal_core.camera import project_points

from .background import voxel_keys

SELECTION_RULES = ('nearest', 'centre', 'weighted')


class FrameStore:
    """Recent frames of one RGB camera (current acquisition only).

    Images are decoded once at reduced size: the smallest JPEG DCT scale (1, 1/2, 1/4, 1/8) or integer box reduction
    whose width is still >= sample_width_px. With an executor, decoding starts when the frame arrives (off the per-scan
    path); without, it happens on first use.
    """

    def __init__(self, stream: str, calibration: dict | None, keep_s: float, sample_width_px: int, executor=None):
        self.stream, self.calibration = stream, calibration
        self.keep_s, self.sample_width_px = keep_s, sample_width_px
        self.executor = executor
        self.frames: deque = deque()            # (sim_t, entry, jpeg | None, rgb | None)
        self._decoded: dict = {}                # sim_t -> image array or Future
        self.decode_s = 0.0
        self.decoded = 0

    def add(self, entry: dict, *, jpeg: bytes | None = None, rgb: np.ndarray | None = None) -> None:
        t = float(entry['sim_t'])
        if self.frames and t <= self.frames[-1][0]:
            return                                       # out of order or repeated: keep the first delivery
        item = (t, entry, jpeg, rgb)
        self.frames.append(item)
        if self.executor is not None:
            self._decoded[t] = self.executor.submit(self._decode, item)
        while self.frames and self.frames[0][0] < t - self.keep_s:
            old = self.frames.popleft()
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
            with Image.open(io.BytesIO(jpeg)) as im:
                w, h = im.size
                k = max(1, w // self.sample_width_px)
                if k > 1:
                    im.draft('RGB', (-(-w // k), -(-h // k)))
                img = np.asarray(im.convert('RGB'))
        else:
            arr = np.asarray(rgb, np.uint8)
            k = max(1, arr.shape[1] // self.sample_width_px)
            img = np.asarray(Image.fromarray(arr).reduce(k)) if k > 1 else arr
        self.decode_s += time.perf_counter() - t0
        self.decoded += 1
        return img

    def image(self, item) -> np.ndarray:
        """RGB uint8 image of a buffered frame (possibly reduced; sample with full-resolution pixel coordinates)."""
        img = self._decoded.get(item[0])
        if img is None:
            img = self._decode(item)
        elif hasattr(img, 'result'):
            img = img.result()
        self._decoded[item[0]] = img
        return img


def depth_buffer(u: np.ndarray, v: np.ndarray, depth: np.ndarray, width: int, height: int, cells_w: int,
                 dilate: int) -> tuple[np.ndarray, float]:
    """Minimum depth per cell of a cells_w-wide grid over the image (inf = empty), min-filtered by +-dilate cells."""
    scale = cells_w / float(width)
    cells_h = max(1, int(math.ceil(height * scale)))
    grid = np.full((cells_h, cells_w), np.inf)
    cu = np.floor(u * scale).astype(np.int64)
    cv = np.floor(v * scale).astype(np.int64)
    ok = (cu >= 0) & (cu < cells_w) & (cv >= 0) & (cv < cells_h)
    np.minimum.at(grid, (cv[ok], cu[ok]), depth[ok])
    if dilate > 0:
        padded = np.pad(grid, dilate, constant_values=np.inf)
        out = grid.copy()
        for dy in range(-dilate, dilate + 1):
            for dx in range(-dilate, dilate + 1):
                out = np.minimum(out, padded[dilate + dy:dilate + dy + cells_h, dilate + dx:dilate + dx + cells_w])
        grid = out
    return grid, scale


def visible_in_camera(points: np.ndarray, occluders: np.ndarray, calib: dict, cfg: dict) -> dict:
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
        grid, scale = depth_buffer(all_u, all_v, all_d, w, h, int(cfg['zbuffer_width_cells']), int(cfg['zbuffer_dilate_cells']))
        idx = np.flatnonzero(inside)
        zb = grid[np.floor(v[idx] * scale).astype(np.int64), np.floor(u[idx] * scale).astype(np.int64)]
        visible[idx] = depth[idx] <= zb + float(cfg['occlusion_tolerance_m'])
    radius = np.full(len(points), np.inf)
    radius[inside] = np.hypot((u[inside] - intr['cx']) / intr['fx'], (v[inside] - intr['cy']) / intr['fy'])
    return dict(u=u, v=v, depth=depth, radius=radius, visible=visible)


def sample_colours(image: np.ndarray, u: np.ndarray, v: np.ndarray, width: int, height: int) -> np.ndarray:
    """Nearest-pixel colour at full-resolution pixel coordinates (u, v) from an image possibly reduced in size."""
    ih, iw = image.shape[:2]
    x = np.clip(np.floor(u * (iw / float(width))).astype(np.int64), 0, iw - 1)
    y = np.clip(np.floor(v * (ih / float(height))).astype(np.int64), 0, ih - 1)
    return image[y, x, :3].astype(np.float64)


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


class VoxelColours:
    """Per cart-frame voxel: running-mean colour, colour observation count, and the smallest LiDAR range observed.

    Rows are in first-observation order; voxel keys are found by binary search in a sorted copy (no per-key Python).
    """

    def __init__(self):
        self.keys = np.zeros(0, np.int64)
        self.sum = np.zeros((0, 3))
        self.count = np.zeros(0, np.int64)
        self.range_m = np.zeros(0)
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
            self._sorted = None
        return rows

    def add(self, keys: np.ndarray, ranges: np.ndarray, rgb: np.ndarray, coloured: np.ndarray) -> None:
        rows = self._rows(np.asarray(keys, np.int64))
        np.minimum.at(self.range_m, rows, ranges)
        if coloured.any():
            np.add.at(self.sum, rows[coloured], rgb[coloured])
            np.add.at(self.count, rows[coloured], 1)

    def lookup(self, keys: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(rgb uint8 (N, 3), observation count (N,), range m (N,)) for voxel keys; unknown voxels are uncoloured."""
        rows = self._find(np.asarray(keys, np.int64))
        known = rows >= 0
        count = np.zeros(len(keys), np.int64)
        count[known] = self.count[rows[known]]
        rgb = np.zeros((len(keys), 3), np.uint8)
        c = count > 0
        if c.any():
            rgb[c] = np.clip(np.rint(self.sum[rows[c]] / count[c, None]), 0, 255).astype(np.uint8)
        rng = np.full(len(keys), np.nan)
        rng[known] = self.range_m[rows[known]]
        return rgb, count, rng


class RgbColouriser:
    """Online RGB colouring of the cart-frame fused cloud (one instance per acquisition, owned by OnlineLidarFusion)."""

    def __init__(self, manifest: dict, cfg: dict, voxel_m: float, sensor_origins: dict[str, np.ndarray]):
        self.c = cfg
        if cfg['selection'] not in SELECTION_RULES:
            raise ValueError(f'rgb_colour.selection: expected one of {SELECTION_RULES}, got {cfg["selection"]!r}')
        self.voxel_m = voxel_m
        self.sensor_origins = sensor_origins
        calib = manifest.get('calibration') or {}
        self.cameras = sorted(s for s, v in (manifest.get('streams') or {}).items() if v.get('kind') == 'rgb')
        threads = int(cfg['decode_threads'])
        self._executor = (ThreadPoolExecutor(threads, thread_name_prefix='rgb-decode')
                          if threads > 0 and self.cameras else None)
        self.stores = {s: FrameStore(s, calib.get(s), cfg['frame_buffer_s'], cfg['sample_width_px'], self._executor)
                       for s in self.cameras}
        self.voxels = VoxelColours()
        self.last: dict | None = None
        self.totals = dict(scans=0, points=0, coloured=0, no_frame=0)

    def close(self) -> None:
        if self._executor is not None:
            self._executor.shutdown(wait=False, cancel_futures=True)

    def add_frame(self, stream: str, entry: dict, *, jpeg: bytes | None = None, rgb: np.ndarray | None = None) -> bool:
        store = self.stores.get(stream)
        if store is None or (jpeg is None and rgb is None):
            return False
        if entry.get('camera'):
            store.calibration = entry['camera']
        store.add(entry, jpeg=jpeg, rgb=rgb)
        return True

    def colour_scan(self, stream: str, xyz: np.ndarray, times: np.ndarray, displacement: np.ndarray, v_est: float,
                    model_xyz: np.ndarray) -> dict:
        """Colour one accumulated scan. xyz: portal-frame returns, times: their acquisition times, displacement: cart
        displacement at each return's time, model_xyz: cart-frame voxel positions (occluders)."""
        t0 = time.perf_counter()
        n = len(xyz)
        t_ref = float(times.mean()) if n else 0.0
        views, colours, used, offsets = [], [], [], {}
        for cam in self.cameras:
            store = self.stores[cam]
            item = store.nearest(t_ref, self.c['max_frame_offset_s']) if n else None
            if item is None or store.calibration is None:
                offsets[cam] = None
                continue
            t_f = item[0]
            pts = xyz.copy()
            pts[:, 0] += v_est * (t_f - times)                       # cart surface at frame time
            s_f = float(displacement[0] + v_est * (t_f - times[0]))  # cart displacement at frame time
            occ = model_xyz.copy()
            occ[:, 0] += s_f
            view = visible_in_camera(pts, occ, store.calibration, self.c)
            intr = store.calibration['intrinsics']
            col = np.zeros((n, 3))
            if view['visible'].any():
                img = store.image(item)
                idx = np.flatnonzero(view['visible'])
                col[idx] = sample_colours(img, view['u'][idx], view['v'][idx], int(intr['width']), int(intr['height']))
            views.append(view)
            colours.append(col)
            used.append(cam)
            offsets[cam] = t_f - t_ref
        rgb, coloured, chosen = select_colours(views, colours, self.c['selection'], n)
        if not views:
            self.totals['no_frame'] += 1
        cart = xyz.copy()
        cart[:, 0] -= displacement
        keys = voxel_keys(cart, self.voxel_m)
        origin = self.sensor_origins.get(stream)
        ranges = (np.linalg.norm(xyz - origin, axis=1) if origin is not None else np.full(n, np.nan))
        self.voxels.add(keys, ranges, rgb, coloured)
        per_cam = {cam: int((chosen == i).sum()) for i, cam in enumerate(used)}
        self.totals['scans'] += 1
        self.totals['points'] += n
        self.totals['coloured'] += int(coloured.sum())
        self.last = dict(points=n, coloured=int(coloured.sum()), per_camera=per_cam, frame_offset_s=offsets,
                         colour_s=time.perf_counter() - t0)
        return self.last

    def cloud_colours(self, keys: np.ndarray) -> dict:
        rgb, count, rng = self.voxels.lookup(keys)
        coloured = count > 0
        n = len(keys)
        return dict(rgb=rgb, count=count, range_m=rng, coloured=coloured,
                    summary=dict(voxels=n, coloured=int(coloured.sum()),
                                 coverage=float(coloured.mean()) if n else None,
                                 selection=self.c['selection'], cameras=list(self.cameras),
                                 frames_decoded=sum(st.decoded for st in self.stores.values()),
                                 decode_s_total=sum(st.decode_s for st in self.stores.values()),
                                 max_frame_offset_s=self.c['max_frame_offset_s']))
