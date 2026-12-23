"""Split a scan's returns into spatially connected objects: ground removal, then voxel clustering.

This module finds the objects in a scan. `fusion/lidar/tracking.py` decides which of them is the cart.

Clustering is needed because static background subtraction only tells what changed since the empty-track pass. An
inspection robot in the corridor is not in that background either, and without clustering its returns would be fused into
the cart cloud.

There is no list of known object types ([USER 2026-12-18]: what may appear later is open-ended, such as another robot,
several robots or drones). Every cluster is reported with an id and a bounding box, and only the cart is singled out.

Pure NumPy, no Isaac Sim, no truth access.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from fusion.voxel_grid import UnionFind, neighbour_offsets


@dataclass(frozen=True)
class Cluster:
    """One spatially connected group of returns, in the portal frame."""

    xyz: np.ndarray                 # (N, 3) member points
    index: np.ndarray               # positions of those points in the scan passed to segment()
    bbox_min: np.ndarray            # (3,) axis-aligned bounds
    bbox_max: np.ndarray

    @property
    def size(self) -> np.ndarray:
        return self.bbox_max - self.bbox_min

    @property
    def centre(self) -> np.ndarray:
        return (self.bbox_min + self.bbox_max) / 2.0

    def as_dict(self, **extra) -> dict:
        return dict(points=int(len(self.xyz)),
                    bbox_min=[float(v) for v in self.bbox_min],
                    bbox_max=[float(v) for v in self.bbox_max],
                    size=[float(v) for v in self.size],
                    centre=[float(v) for v in self.centre], **extra)


def remove_ground(xyz: np.ndarray, *, ground_z: float, tolerance: float) -> np.ndarray:
    """Boolean mask of returns standing clear of the ground plane.

    The lab floor is a single measured plane (lab_room.yaml records it flat to 0.0 mm peak-to-peak under the robot lane), so a
    height threshold is enough, and unlike a RANSAC plane fit it is deterministic. Replace this function if a sloped or
    multi-level floor appears.

    `ground_z` is not necessarily the floor. On pass_0031 (measured 2026-12-18) the cart body occupies z = 0.00 .. 0.28 while
    the sleepers and ballast run from -0.34 up to the rail top at z = 0, with no gap between them. Cutting at the floor
    (-0.317) leaves the cart joined to the track bed as one 1.26 m cluster, and the cart is never found. Cutting at the rail
    top separates them; `segmentation.ground_z_m` configures that.
    """
    return xyz[:, 2] > ground_z + tolerance


def cluster(xyz: np.ndarray, *, voxel_m: float, min_points: int) -> list[np.ndarray]:
    """Group returns into connected components, by 26-connectivity on a voxel grid.

    The scan carries ~115 000 returns and the result must land inside one scan period, so the cost has to be near-linear.
    Occupied voxels are labelled by merging neighbours (`fusion.voxel_grid.UnionFind`), which touches each voxel a constant
    number of times. A KD-tree radius search would search a neighbourhood per point.

    Returns index arrays into `xyz`, largest cluster first, each with at least `min_points` members.
    Clusters of equal size are ordered by their smallest member index, so the result does not depend on which voxel
    union-find made a root.
    """
    if not len(xyz):
        return []
    ijk = np.floor(xyz / voxel_m).astype(np.int64)
    keys, inverse = np.unique(ijk, axis=0, return_inverse=True)
    n = len(keys)
    uf = UnionFind(n)
    order = np.lexsort((keys[:, 2], keys[:, 1], keys[:, 0]))
    sorted_keys = keys[order]
    for off in neighbour_offsets(1):
        probe = sorted_keys + np.asarray(off, np.int64)
        pos = _lookup(sorted_keys, probe)
        hit = pos >= 0
        uf.union_pairs(order[hit], order[pos[hit]])

    labels = uf.roots()[inverse]
    out = []
    for label in np.unique(labels):
        idx = np.flatnonzero(labels == label)
        if len(idx) >= min_points:
            out.append(idx)
    out.sort(key=lambda idx: (-len(idx), int(idx[0])))
    return out


def _lookup(sorted_keys: np.ndarray, probe: np.ndarray) -> np.ndarray:
    """Row index of each probe key in `sorted_keys`, or -1 when absent.

    The three voxel coordinates are packed into one integer so a single searchsorted answers every probe
    at once; comparing rows directly would need a Python-level loop over 100 000 of them.

    Not fusion.voxel_grid.voxel_keys: that packs into fixed 16-bit fields around a fixed origin, which
    a scan's raw voxel indices (metres from the portal origin, at 5 cm) need not fit. The span here is
    computed from the data, so it is exact for whatever the scan contains.
    """
    lo = np.minimum(sorted_keys.min(axis=0), probe.min(axis=0)) if len(probe) else sorted_keys.min(axis=0)
    span = (np.maximum(sorted_keys.max(axis=0), probe.max(axis=0)) - lo + 2).astype(np.int64)
    def flat(a: np.ndarray) -> np.ndarray:
        s = a - lo
        return (s[:, 0] * span[1] + s[:, 1]) * span[2] + s[:, 2]
    fk, fp = flat(sorted_keys), flat(probe)
    order = np.argsort(fk, kind='stable')
    fk_sorted = fk[order]
    pos = np.searchsorted(fk_sorted, fp)
    pos_clipped = np.clip(pos, 0, len(fk_sorted) - 1)
    found = fk_sorted[pos_clipped] == fp
    return np.where(found, order[pos_clipped], -1)


def segment(xyz: np.ndarray, *, ground_z: float, ground_tolerance: float,
            voxel_m: float, min_points: int) -> tuple[list[Cluster], np.ndarray]:
    """Ground removal then clustering. Returns the clusters and the ground mask (True = above ground)."""
    above = remove_ground(xyz, ground_z=ground_z, tolerance=ground_tolerance)
    idx_above = np.flatnonzero(above)
    clusters = []
    for local in cluster(xyz[idx_above], voxel_m=voxel_m, min_points=min_points):
        members = idx_above[local]
        pts = xyz[members]
        clusters.append(Cluster(xyz=pts, index=members,
                                bbox_min=pts.min(axis=0), bbox_max=pts.max(axis=0)))
    return clusters, above
