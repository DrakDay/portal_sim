"""Shared camera projection, motion compensation, z-buffer occlusion and sampling helpers for fusion (stages 8 & 9).

Pure NumPy (no Isaac Sim, no truth access). Used by both RGB colouring (fusion/rgb/colouring.py) and thermal mapping
(fusion/thermal/mapping.py) so both modalities apply the exact same recorded intrinsics/extrinsics/OpenCV distortion,
along-track motion compensation, depth-scaled z-buffer occlusion and multi-camera selection rules.
"""
from __future__ import annotations

import logging
import math

import numpy as np

from portal_core.calibration.pinhole import DISTORTION_KEYS, project_compact, project_points

logger = logging.getLogger(__name__)

SELECTION_RULES = ('nearest', 'centre', 'weighted')
SAMPLING_METHODS = ('nearest', 'bilinear')
PROJECTION_KEYS = ('selection', 'min_depth_m', 'image_margin_px', 'occlusion', 'zbuffer_width_cells',
                   'zbuffer_dilate_voxels', 'zbuffer_max_dilate_cells', 'occlusion_tolerance_m')


def resolve_projection(shared: dict, override: dict | None) -> dict:
    """The projection geometry one modality uses: `fusion.projection`, with its own non-null overrides.

    `shared` is fusion.projection and is required: a caller that does not pass it gets no projection at
    all rather than another modality's. Until 2026-12-19 ThermalMapper was handed `fusion.rgb_colour`
    here, so the thermal projection inherited the RGB colouriser's settings with nothing in the
    configuration to show for it.
    """
    missing = [k for k in PROJECTION_KEYS if k not in shared]
    if missing:
        raise KeyError(f'fusion.projection is missing {missing}')
    out = {k: shared[k] for k in PROJECTION_KEYS}
    for k in PROJECTION_KEYS:
        value = (override or {}).get(k)
        if value is not None:
            out[k] = value
    if out['selection'] not in SELECTION_RULES:
        raise ValueError(f'projection selection: expected one of {SELECTION_RULES}, got {out["selection"]!r}')
    return out


def validate_camera_calibration(calib: dict | None, stream: str, *, label: str = 'camera',
                                log: logging.Logger | None = None) -> dict | None:
    """Validate camera intrinsics and pose once; log and return None if malformed."""
    if calib is None:
        return None
    target_log = logger if log is None else log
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
        target_log.warning('Invalid %s calibration for %s; camera disabled until valid calibration arrives',
                           label, stream, exc_info=True)
        return None
    return calib


def _min_filter_r1(grid: np.ndarray, buf: np.ndarray | None = None) -> np.ndarray:
    """Separable 2D min-filter of radius 1 (3x3 box min, inf outside image) with optional scratch buffer."""
    h, w = grid.shape
    horiz = grid.copy() if buf is None else buf
    if buf is not None:
        np.copyto(horiz, grid)
    if w > 1:
        np.minimum(horiz[:, 1:], grid[:, :-1], out=horiz[:, 1:])
        np.minimum(horiz[:, :-1], grid[:, 1:], out=horiz[:, :-1])
    out = horiz.copy() if buf is None else grid
    if buf is not None:
        np.copyto(out, horiz)
    if h > 1:
        np.minimum(out[1:, :], horiz[:-1, :], out=out[1:, :])
        np.minimum(out[:-1, :], horiz[1:, :], out=out[:-1, :])
    return out


def _min_filter_2d(grid: np.ndarray, radius: int) -> np.ndarray:
    """Separable 2D square min-filter of radius cells (inf outside image); identical to full (2r+1)^2 box min."""
    if radius <= 0:
        return grid
    if radius <= 4:
        out = grid
        for _ in range(radius):
            out = _min_filter_r1(out)
        return out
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
        np.minimum.at(grid.ravel(), cv[ok] * cells_w + cu[ok], depth[ok])
        return _min_filter_2d(grid, int(dilate)), scale
    radii = np.asarray(dilate, np.int64)[ok]
    flat_ok = cv[ok] * cells_w + cu[ok]
    d_ok = depth[ok]
    for r in np.unique(radii).tolist():
        m = radii == r
        if r <= 0:
            np.minimum.at(grid.ravel(), flat_ok[m], d_ok[m])
        else:
            layer = np.full((cells_h, cells_w), np.inf)
            np.minimum.at(layer.ravel(), flat_ok[m], d_ok[m])
            np.minimum(grid, _min_filter_2d(layer, int(r)), out=grid)
    return grid, scale


def _dilated_zbuffer(all_u: np.ndarray, all_v: np.ndarray, all_d: np.ndarray, w: int, h: int, cells_w: int,
                     fx: float, fy: float, radius_m: float, max_dil: int, *,
                     roi: tuple[int, int, int, int] | None = None) -> tuple[np.ndarray, float]:
    """Depth buffer with exact per-cell depth-scaled dilation via a single cascading radius-1 pass.

    When roi = (u0, u1, v0, v1) is given (already padded by max_dil around query cells), only that sub-grid is
    allocated and filtered; values at every query cell are bit-identical to filtering the full grid.
    """
    scale = cells_w / float(w)
    cells_h = max(1, int(math.ceil(h * scale)))
    u0, u1, v0, v1 = (0, cells_w, 0, cells_h) if roi is None else roi
    rw, rh = u1 - u0, v1 - v0
    cu = np.floor(all_u * scale).astype(np.int64)
    cv = np.floor(all_v * scale).astype(np.int64)
    ok = (cu >= u0) & (cu < u1) & (cv >= v0) & (cv < v1)
    raw = np.full((rh, rw), np.inf)
    if not ok.any():
        return raw, scale
    np.minimum.at(raw.ravel(), (cv[ok] - v0) * rw + (cu[ok] - u0), all_d[ok])
    if radius_m <= 0.0 or max_dil <= 0:
        return raw, scale
    fin = np.isfinite(raw)
    if not fin.any():
        return raw, scale
    # dilate_cells_for_depth(d) is monotonically non-increasing in d, so each cell's minimum depth dominates all
    # deeper points in that cell in both depth and dilation radius. Cascading r_max -> 0 via radius-1 steps gives the
    # bit-identical min-filter in r_max steps (no per-radius padding allocations).
    cell_r = np.full((rh, rw), -1, np.int16)
    cell_r[fin] = dilate_cells_for_depth(raw[fin], fx, fy, scale, radius_m, max_dil)
    r_max = int(cell_r.max())
    if r_max <= 0:
        return raw, scale
    acc = np.where(cell_r == r_max, raw, np.inf)
    buf = np.empty_like(acc)
    for r in range(r_max - 1, -1, -1):
        acc = _min_filter_r1(acc, buf)
        m = cell_r == r
        if m.any():
            acc[m] = np.minimum(acc[m], raw[m])
    return acc, scale


def visible_in_camera(points: np.ndarray, occluders: np.ndarray, calib: dict, cfg: dict, *,
                      voxel_m: float, occ_shift_x: float = 0.0) -> dict:
    """Project points (at frame time) into one camera; visibility against the depth buffer of occluders (+ points).

    occ_shift_x optionally translates occluders along +X without copying all rows before depth pruning (exact).
    Returns u, v (full-resolution pixels), depth, normalized radius and a visible mask.
    """
    intr = calib['intrinsics']
    w, h = int(intr['width']), int(intr['height'])
    min_d = float(cfg['min_depth_m'])
    u, v, depth, valid = project_points(points, calib, min_depth_m=min_d)
    m = float(cfg['image_margin_px'])
    inside = valid & (u >= m) & (u < w - m) & (v >= m) & (v < h - m)
    visible = inside.copy()
    if cfg['occlusion'] and inside.any():
        tol = float(cfg['occlusion_tolerance_m'])
        idx = np.flatnonzero(inside)
        d_in = depth[idx]
        min_dq = float(d_in.min())
        max_dq = float(d_in.max())
        cells_w = int(cfg['zbuffer_width_cells'])
        radius_m = float(cfg['zbuffer_dilate_voxels']) * float(voxel_m)
        max_dil = int(cfg['zbuffer_max_dilate_cells'])
        fx, fy = float(intr['fx']), float(intr['fy'])
        scale = cells_w / float(w)
        cells_h = max(1, int(math.ceil(h * scale)))
        q_cu = np.floor(u[idx] * scale).astype(np.int64)
        q_cv = np.floor(v[idx] * scale).astype(np.int64)
        pad = max_dil if (radius_m > 0.0 and max_dil > 0) else 0
        u0 = max(0, int(q_cu.min()) - pad)
        u1 = min(cells_w, int(q_cu.max()) + pad + 1)
        v0 = max(0, int(q_cv.min()) - pad)
        v1 = min(cells_h, int(q_cv.max()) + pad + 1)
        roi = (u0, u1, v0, v1)
        q_cu_r, q_cv_r = q_cu - u0, q_cv - v0

        occ = np.asarray(occluders, np.float64).reshape(-1, 3)
        near_mask = far_mask = None
        if len(occ):
            pose = calib['pose']
            fwd = np.asarray(pose['forward'], np.float64)
            eye = np.asarray(pose['eye'], np.float64)
            # Exact depth pruning: occluders deeper than max_dq - tol cannot make depth[i] <= zb + tol fail.
            od_approx = occ @ fwd + (float(occ_shift_x) * float(fwd[0]) - float(eye @ fwd))
            keep = (od_approx >= min_d - 1e-6) & (od_approx <= max_dq - tol + 1e-6)
            if keep.any():
                # Two-stage exact pruning: occluders strictly nearer than every query point can occlude the entire
                # far side on their own; lazily slice deeper occluders only if any query point survives.
                cand_near = keep & (od_approx < min_dq - tol - 1e-6)
                n_near = int(cand_near.sum())
                n_keep = int(keep.sum())
                if 0 < n_near < n_keep and n_keep > 2000:
                    near_mask = cand_near
                    far_mask = keep & ~cand_near
                else:
                    far_mask = keep

        surv = np.ones(len(idx), bool)
        if near_mask is not None:
            ou, ov, od = project_compact(occ[near_mask], calib, min_depth_m=min_d, shift_x=occ_shift_x,
                                         depths=od_approx[near_mask])
            grid_n, _ = _dilated_zbuffer(ou, ov, od, w, h, cells_w, fx, fy, radius_m, max_dil, roi=roi)
            surv = d_in <= grid_n[q_cv_r, q_cu_r] + tol
            if not surv.any():
                visible[idx] = False
        if surv.any():
            if far_mask is not None:
                ou, ov, od = project_compact(occ[far_mask], calib, min_depth_m=min_d, shift_x=occ_shift_x,
                                             depths=od_approx[far_mask])
                all_u = np.concatenate([ou, u[idx]])
                all_v = np.concatenate([ov, v[idx]])
                all_d = np.concatenate([od, d_in])
            else:
                all_u, all_v, all_d = u[idx], v[idx], d_in
            grid_f, _ = _dilated_zbuffer(all_u, all_v, all_d, w, h, cells_w, fx, fy, radius_m, max_dil, roi=roi)
            surv &= d_in <= grid_f[q_cv_r, q_cu_r] + tol
            visible[idx] = surv
    radius = np.full(len(points), np.inf)
    if visible.any():
        vis_idx = np.flatnonzero(visible)
        radius[vis_idx] = np.hypot((u[vis_idx] - intr['cx']) / intr['fx'], (v[vis_idx] - intr['cy']) / intr['fy'])
    return dict(u=u, v=v, depth=depth, radius=radius, visible=visible)


def motion_compensate_to_frame(xyz: np.ndarray, times: np.ndarray, displacement0: float, t0: float, v_est: float,
                               t_f: float, model_xyz: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Shift scan returns and accumulated cart model along +X to their portal-frame positions at frame time t_f."""
    pts = xyz.copy()
    pts[:, 0] += v_est * (t_f - times)
    s_f = float(displacement0 + v_est * (t_f - t0))
    occ = model_xyz.copy()
    occ[:, 0] += s_f
    return pts, occ


def sample_corners(u: np.ndarray, v: np.ndarray, width: int, height: int, shape: tuple[int, int],
                   method: str) -> tuple:
    """Where full-resolution pixel coordinates (u, v) land in an image of `shape` (ih, iw), possibly reduced.

    The geometry shared by every sampler, scalar or multi-channel: pixel (i, j) covers [i, i+1) x [j, j+1)
    in its own image, so its centre is (i + 0.5, j + 0.5). Returns
      * ('nearest', y, x) -- the containing pixel, clamped to the image, or
      * ('bilinear', (y0, y1, x0, x1), (wx, wy)) -- the four surrounding pixel centres (clamp to edge)
        and the fractional offsets within them.

    Factored out on 2026-12-20: fusion/rgb/colouring.py `sample_colours` and `sample_scalar` below had
    each written these ten lines out, and a fix to the half-pixel convention in one would not have
    reached the other.
    """
    if method not in SAMPLING_METHODS:
        raise ValueError(f'sampling: expected one of {SAMPLING_METHODS}, got {method!r}')
    ih, iw = shape
    sx, sy = iw / float(width), ih / float(height)
    if method == 'nearest':
        return ('nearest',
                np.clip(np.floor(v * sy).astype(np.int64), 0, ih - 1),
                np.clip(np.floor(u * sx).astype(np.int64), 0, iw - 1))
    x = np.clip(np.asarray(u, np.float64) * sx - 0.5, 0.0, iw - 1.0)
    y = np.clip(np.asarray(v, np.float64) * sy - 0.5, 0.0, ih - 1.0)
    x0, y0 = np.floor(x).astype(np.int64), np.floor(y).astype(np.int64)
    return ('bilinear',
            (y0, np.minimum(y0 + 1, ih - 1), x0, np.minimum(x0 + 1, iw - 1)),
            (x - x0, y - y0))


def sample_scalar(image: np.ndarray, u: np.ndarray, v: np.ndarray, width: int, height: int,
                  method: str = 'nearest') -> np.ndarray:
    """Sample a 2D scalar image at full-resolution pixel coordinates (u, v) (supports reduced grids like radiometric
    previews). Non-finite (no-data) source pixels propagate as NaN rather than corrupting valid samples."""
    img = np.asarray(image)
    if img.ndim != 2:
        raise ValueError(f'sample_scalar expects a 2D image, got shape {img.shape}')
    kind, a, b = sample_corners(u, v, width, height, img.shape, method)
    if kind == 'nearest':
        return img[a, b].astype(np.float64)
    y0, y1, x0, x1 = a
    wx, wy = b
    w00 = (1.0 - wx) * (1.0 - wy)
    w01 = wx * (1.0 - wy)
    w10 = (1.0 - wx) * wy
    w11 = wx * wy
    v00 = img[y0, x0].astype(np.float64)
    v01 = img[y0, x1].astype(np.float64)
    v10 = img[y1, x0].astype(np.float64)
    v11 = img[y1, x1].astype(np.float64)
    # Any corner with strictly positive weight must be finite; zero-weight corners do not taint pixel-centre samples.
    bad = (((w00 > 0.0) & ~np.isfinite(v00)) | ((w01 > 0.0) & ~np.isfinite(v01))
           | ((w10 > 0.0) & ~np.isfinite(v10)) | ((w11 > 0.0) & ~np.isfinite(v11)))
    s00 = np.where(w00 > 0.0, w00 * np.where(np.isfinite(v00), v00, 0.0), 0.0)
    s01 = np.where(w01 > 0.0, w01 * np.where(np.isfinite(v01), v01, 0.0), 0.0)
    s10 = np.where(w10 > 0.0, w10 * np.where(np.isfinite(v10), v10, 0.0), 0.0)
    s11 = np.where(w11 > 0.0, w11 * np.where(np.isfinite(v11), v11, 0.0), 0.0)
    return np.where(bad, np.nan, s00 + s01 + s10 + s11)


def selection_weights(views: list[dict], vis: np.ndarray, rule: str) -> tuple[np.ndarray, np.ndarray]:
    """Which camera wins each point, under one selection rule: (chosen (C, N) float weights, chosen index (N,)).

    `vis` is the (C, N) boolean of which camera may contribute to which point -- for RGB simply each
    view's `visible`, for a scalar modality that AND a finite value. The rules, all three of them in one
    place rather than once per modality:
      * 'weighted' -- every visible camera contributes, with weight 1 / depth^2; the reported index is
        the highest-weight one. Returns those weights.
      * 'nearest' / 'centre' -- one camera wins outright, by smallest depth or smallest normalized
        radius from the principal point. Returns None in place of weights.
    The index is -1 where no camera is visible; the caller decides what a point with no camera gets.
    """
    if rule not in SELECTION_RULES:
        raise ValueError(f'selection: expected one of {SELECTION_RULES}, got {rule!r}')
    any_vis = vis.any(axis=0)
    if rule == 'weighted':
        w = np.where(vis, 1.0 / np.square(np.stack([vw['depth'] for vw in views])), 0.0)
        return w, np.where(any_vis, np.argmax(w, axis=0), -1)
    key = 'depth' if rule == 'nearest' else 'radius'
    score = np.where(vis, np.stack([vw[key] for vw in views]), np.inf)
    return None, np.where(any_vis, np.argmin(score, axis=0), -1)


def select_scalar(views: list[dict], values: list[np.ndarray], rule: str,
                  n: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Combine per-camera scalar visibility into one value per point by the configured selection rule.

    Returns (val float64 (N,), valid bool (N,), chosen camera index (N,), -1 = none; 'weighted' reports the
    highest-weight camera). Non-finite values are excluded from selection.
    """
    if rule not in SELECTION_RULES:
        raise ValueError(f'selection: expected one of {SELECTION_RULES}, got {rule!r}')
    if not views:
        return np.full(n, np.nan, np.float64), np.zeros(n, bool), np.full(n, -1, np.int64)
    if len(views) == 1:
        val0 = np.asarray(values[0], np.float64)
        ok = views[0]['visible'] & np.isfinite(val0)
        out = np.where(ok, val0, np.nan)
        chosen = np.where(ok, 0, -1).astype(np.int64)
        return out, ok, chosen
    out = np.full(n, np.nan, np.float64)
    vals = np.stack(values)                                          # (C, N)
    # Unlike RGB, a camera that sees the point but read no temperature there (a no-data pixel, NaN)
    # must not win the selection: it is excluded from `vis` rather than selected and then discarded.
    vis = np.stack([vw['visible'] for vw in views]) & np.isfinite(vals)
    ok = vis.any(axis=0)
    if not ok.any():
        return out, ok, np.full(n, -1, np.int64)
    w, chosen = selection_weights(views, vis, rule)
    if w is not None:
        tot = w.sum(axis=0)
        safe_vals = np.where(vis, vals, 0.0)
        out[ok] = (w * safe_vals).sum(axis=0)[ok] / tot[ok]
        return out, ok, chosen
    idx = np.flatnonzero(ok)
    out[idx] = vals[chosen[idx], idx]
    return out, ok, chosen
