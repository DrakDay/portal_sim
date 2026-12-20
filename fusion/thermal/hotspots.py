"""Candidate hotspots: observed voxels above the threshold, grouped into 3D connected components and
associated with nominal parts. Pure functions of the per-voxel statistics (fusion/thermal/mapping.py).
"""
from __future__ import annotations

import numpy as np

from fusion.voxel_grid import KEY_STRIDE, UnionFind, key_indices, neighbour_offsets
from portal_core.sensors.thermal import associate_part_candidates


HOTSPOT_STATS = ('median', 'p90')


def cluster_voxel_keys(hot_keys: np.ndarray, gap: int = 1) -> list[np.ndarray]:
    """3D connected components of packed voxel keys with Chebyshev distance <= gap (gap=1 -> 26-neighbourhood).

    Returns a list of index arrays into hot_keys (pure NumPy + `fusion.voxel_grid.UnionFind`, the same
    union-find and the same `neighbour_offsets` the scan segmentation clusters with).

    Two paths, same partition. Normally the neighbour of a packed key is the key plus a constant, so one
    searchsorted per offset answers every voxel at once. Near the edges of the 16-bit Y or Z field that
    constant would carry into the next axis, so coordinates are compared as tuples instead -- slower,
    and reached only by a cart sitting +-32 768 voxels from the origin.
    """
    keys = np.asarray(hot_keys, np.int64)
    h = len(keys)
    if h == 0:
        return []
    if h == 1:
        return [np.array([0], dtype=np.int64)]
    gap = int(gap)
    if gap < 1:
        raise ValueError(f'thermal.hotspot.cluster_gap_voxels must be >= 1, got {gap!r}')

    uf = UnionFind(h)
    ijk = key_indices(keys)
    yz = ijk[:, 1:]
    packed_safe = bool(int(yz.min()) >= gap and int(yz.max()) < KEY_STRIDE - gap)
    offsets = neighbour_offsets(gap)

    if packed_safe:
        order = np.argsort(keys, kind='stable')
        sk = keys[order]
        # Merge any identical keys first.
        same = np.flatnonzero(sk[:-1] == sk[1:])
        uf.union_pairs(same, same + 1)
        for dx, dy, dz in offsets:
            delta = (dx * KEY_STRIDE + dy) * KEY_STRIDE + dz
            q = sk + delta
            pos = np.searchsorted(sk, q)
            idx = np.flatnonzero(pos < h)
            if len(idx):
                p = pos[idx]
                hit = sk[p] == q[idx]
                if hit.any():
                    uf.union_pairs(idx[hit], p[hit])
        groups: dict[int, list[int]] = {}
        for s_idx in range(h):
            groups.setdefault(uf.find(s_idx), []).append(int(order[s_idx]))
        return [np.asarray(sorted(members), dtype=np.int64) for members in groups.values()]

    # Exact tuple fallback when coordinates lie near the 16-bit packed field edges.
    coord_to_idx: dict[tuple[int, int, int], int] = {}
    for i, (ix, iy, iz) in enumerate(ijk.tolist()):
        coord = (ix, iy, iz)
        prev = coord_to_idx.get(coord)
        if prev is not None:
            uf.union(prev, i)
        else:
            coord_to_idx[coord] = i
    for (ix, iy, iz), i in coord_to_idx.items():
        for dx, dy, dz in offsets:
            j = coord_to_idx.get((ix + dx, iy + dy, iz + dz))
            if j is not None:
                uf.union(i, j)
    groups = {}
    for i in range(h):
        groups.setdefault(uf.find(i), []).append(i)
    return [np.asarray(members, dtype=np.int64) for members in groups.values()]


def detect_hotspots(rows_xyz: np.ndarray, keys: np.ndarray, median: np.ndarray, p90: np.ndarray,
                    observed: np.ndarray, *, hotspot_cfg: dict, nominal_parts: list[dict],
                    cart_center_x: float, evidence_fn) -> list[dict]:
    """Detect connected hotspot clusters on observed cart voxels and associate each with nominal_parts."""
    if not len(keys) or not observed.any():
        return []
    stat_name = hotspot_cfg['statistic']
    if stat_name not in HOTSPOT_STATS:
        raise ValueError(f'thermal.hotspot.statistic: expected one of {HOTSPOT_STATS}, got {stat_name!r}')
    stat_vals = p90 if stat_name == 'p90' else median
    t_ref = float(np.median(median[observed]))
    abs_thr = float(hotspot_cfg['abs_threshold_c'])
    rel_thr = t_ref + float(hotspot_cfg['apparent_rise_c'])
    hot_mask = observed & ((stat_vals > abs_thr) | (stat_vals > rel_thr))
    hot_idx = np.flatnonzero(hot_mask)
    min_vox = int(hotspot_cfg['min_voxels'])
    if len(hot_idx) < min_vox:
        return []
    gap = int(hotspot_cfg['cluster_gap_voxels'])
    max_dist = float(hotspot_cfg['max_part_distance_m'])
    components = cluster_voxel_keys(keys[hot_idx], gap=gap)
    hotspots = []
    for comp in components:
        if len(comp) < min_vox:
            continue
        cloud_idx = hot_idx[comp]
        pts = np.asarray(rows_xyz[cloud_idx, :3], dtype=np.float64)
        centroid = pts.mean(axis=0)
        bmin = pts.min(axis=0)
        bmax = pts.max(axis=0)
        centroid_cart = [float(v) for v in centroid]
        centroid_rel = [float(centroid[0] - cart_center_x), float(centroid[1]), float(centroid[2])]
        side = 'left' if centroid_cart[1] >= 0.0 else 'right'
        c_stat = stat_vals[cloud_idx]
        t_peak = float(np.max(c_stat))
        t_stat = float(np.median(c_stat))
        delta_c = float(t_stat - t_ref)
        part, part_dist, candidates = associate_part_candidates(centroid_rel, nominal_parts, max_dist)
        hotspots.append(dict(
            id=0,
            side=side,
            centroid_cart_m=centroid_cart,
            bbox_cart_m=dict(min=[float(v) for v in bmin], max=[float(v) for v in bmax]),
            centroid_rel_m=centroid_rel,
            n_voxels=int(len(cloud_idx)),
            t_peak_c=t_peak,
            t_stat_c=t_stat,
            t_reference_c=t_ref,
            delta_c=delta_c,
            part=part,
            part_distance_m=part_dist,
            part_candidates=candidates,
            evidence=evidence_fn(cloud_idx),
            state='candidate',
        ))
    hotspots.sort(key=lambda h: (-h['t_peak_c'], -h['n_voxels'],
                                 h['centroid_cart_m'][0], h['centroid_cart_m'][1], h['centroid_cart_m'][2]))
    for i, h in enumerate(hotspots):
        h['id'] = i
    return hotspots
