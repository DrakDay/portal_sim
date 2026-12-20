"""Matching fused cart voxels to the exported reference surface. This module reads truth.

Split out of evaluation/colour_accuracy.py (2026-12-20). evaluation/thermal_accuracy.py already reused
closest_on_triangles / nearest_surface / truth_alignment through a function-local
`from evaluation.colour_accuracy import ...`, i.e. one evaluation script importing another to borrow geometry.
The matching is the same question in both -- which cart surface is this voxel on, and where is the cart --
and only the per-voxel truth differs (colour there, apparent temperature here), so it lives in one module
both of them import.

The matching is exact and deterministic: no random surface sampling, no ICP. Ties resolve by export triangle
order, so a result does not depend on the batch size.
"""
from __future__ import annotations

import csv

import numpy as np
from scipy.spatial import cKDTree

from portal_core.colour import linear_to_srgb, srgb_to_linear


def closest_on_triangles(point, triangles):
    """Exact closest point and barycentrics for one point against nondegenerate triangles."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    ab, ac, ap = b - a, c - a, point - a
    dot = lambda x, y: np.einsum('ij,ij->i', x, y)
    d00, d01, d11 = dot(ab, ab), dot(ab, ac), dot(ac, ac)
    d20, d21 = dot(ap, ab), dot(ap, ac)
    denom = d00 * d11 - d01 * d01
    v, w = (d11 * d20 - d01 * d21) / denom, (d00 * d21 - d01 * d20) / denom
    bary = np.column_stack([1 - v - w, v, w])
    projected = a + v[:, None] * ab + w[:, None] * ac
    dist2 = np.sum((projected - point) ** 2, axis=1)
    dist2[(bary < 0).any(axis=1)] = np.inf
    for i, j in ((0, 1), (1, 2), (2, 0)):
        edge = triangles[:, j] - triangles[:, i]
        t = np.clip(dot(point - triangles[:, i], edge) / dot(edge, edge), 0, 1)
        q = triangles[:, i] + t[:, None] * edge
        d = np.sum((q - point) ** 2, axis=1)
        keep = d < dist2
        dist2[keep] = d[keep]
        bary[keep] = 0
        bary[keep, i], bary[keep, j] = 1 - t[keep], t[keep]
    return dist2, bary


def nearest_surface(points, triangles, batch_size):
    """Exact nearest triangle, accelerated by conservative centroid bounding spheres.

    Stable ties use export triangle order. No random surface sampling or ICP alignment.
    """
    triangles = np.asarray(triangles, float)
    valid = np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                    triangles[:, 2] - triangles[:, 0]), axis=1) > 0
    ids = np.flatnonzero(valid)
    if not len(ids):
        raise ValueError('reference contains no nondegenerate triangles')
    tri = triangles[ids]
    centers = tri.mean(axis=1)
    radius = np.linalg.norm(tri - centers[:, None], axis=2).max(axis=1)
    tree = cKDTree(centers)
    distances, chosen, weights = [], [], []
    for start in range(0, len(points), batch_size):
        chunk = points[start:start + batch_size]
        upper, _ = tree.query(chunk)
        candidates = tree.query_ball_point(chunk, np.nextafter(upper + radius.max(), np.inf))
        for point, bound, cand in zip(chunk, upper, candidates):
            cand = np.asarray(sorted(cand), int)
            lower = np.linalg.norm(centers[cand] - point, axis=1) - radius[cand]
            cand = cand[lower <= np.nextafter(bound, np.inf)]
            d, bary = closest_on_triangles(point, tri[cand])
            best = int(np.argmin(d))
            distances.append(np.sqrt(d[best]))
            chosen.append(ids[cand[best]])
            weights.append(bary[best])
    return np.asarray(distances), np.asarray(chosen, int), np.asarray(weights).reshape(-1, 3)


def reference_colours(reference, triangles, bary):
    """Bilinear, clamp-to-edge texture sampling in linear light; constants already linear."""
    mats = reference['materials'][triangles]
    linear = reference['linear_colours'][mats].copy()
    uv = np.einsum('ni,nij->nj', bary, reference['uv'][triangles])
    for mid in np.unique(mats):
        key = f'texture_{mid}'
        if key not in reference:
            continue
        mask = mats == mid
        image = srgb_to_linear(reference[key] / 255.)
        h, w = image.shape[:2]
        x = np.clip(uv[mask, 0] * w - 0.5, 0, w - 1)
        y = np.clip((1 - uv[mask, 1]) * h - 0.5, 0, h - 1)
        x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
        x1, y1 = np.minimum(x0 + 1, w - 1), np.minimum(y0 + 1, h - 1)
        wx, wy = (x - x0)[:, None], (y - y0)[:, None]
        linear[mask] = ((1-wy) * ((1-wx)*image[y0, x0] + wx*image[y0, x1])
                        + wy * ((1-wx)*image[y1, x0] + wx*image[y1, x1]))
    return linear_to_srgb(linear) * 255




def truth_alignment(trajectory, scans):
    """Anchor only at first accumulation; later motion drift remains visible in geometry residuals."""
    with trajectory.open(encoding='utf-8', newline='') as stream:
        rows = list(csv.DictReader(stream))
    times = np.asarray([float(r['t']) for r in rows], dtype=np.float64)
    x = np.asarray([float(r['cart_x']) for r in rows])
    if not len(times) or not np.isfinite(times).all() or not np.isfinite(x).all() or (np.diff(times) <= 0).any():
        raise ValueError(f'{trajectory}: expected finite, strictly increasing truth times')
    first = next((s for s in scans if s['new_accumulated'] > 0), None)
    if first is None:
        raise ValueError('no accumulated scan to establish cart-frame anchor')
    t, displacement = first['track_t'], first['track_displacement']
    if t is None or displacement is None or not times[0] <= t <= times[-1]:
        raise ValueError('fusion anchor is missing or outside the truth trajectory')
    offset = float(np.interp(t, times, x) - displacement)
    return dict(t=float(t), x_offset_m=offset, method='first accumulated track: truth_x(track_t) - track_displacement')
