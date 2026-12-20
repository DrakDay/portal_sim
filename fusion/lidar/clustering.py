"""Split a scan's returns into spatially connected objects: ground removal, then voxel clustering.

Split out of fusion/lidar/segmentation.py on 2026-12-20 (Commit 3.2). This half answers "what distinct
things are in this scan?" and nothing else; `fusion/lidar/tracking.py` answers "which of them is the
cart?". The division matters because the first question has one right answer and the second is a
judgement -- a bug in clustering is a geometry bug, a bug in identification is a policy bug, and they
were previously debugged in the same file.

Why clustering at all (2026-12-18). Until then the pipeline answered "which points are the cart?" with
static background subtraction: record an empty-track pass, and whatever is *not* in it during a cart
pass is the cart. That is not object perception, it is change detection, and it carries an assumption
the project has now outgrown -- that the only thing that ever moves is the cart. An inspection robot
walking into the corridor has no empty-track background to match, so every one of its returns was
fused into the cart cloud. `portal_core/config/validation.py` even encoded the weakness as a robot
constraint, refusing any waypoint within the fusion corridor.

What this deliberately does NOT do is maintain a list of known object types. The user's requirement
(2026-12-18) was explicit: the things that may appear later are open-ended -- a different robot,
several robots, drones, something nobody has thought of. A table of expected sizes would need an entry
per newcomer, which is the very maintenance burden this is meant to remove. So every cluster is
reported with an id and a bounding box, and only the cart is singled out, by tracking.py.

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

    The lab floor is a single measured plane (lab_room.yaml records it flat to 0.0 mm peak-to-peak under
    the robot lane), so a height threshold is enough and a RANSAC plane fit would only add a random
    component to a deterministic pipeline. If a sloped or multi-level floor ever appears, this is the one
    function to replace.

    `ground_z` is not necessarily the floor. Measured 2026-12-18 on pass_0031: the cart body occupies
    z = 0.00 .. 0.28 while the sleepers and ballast it stands on run from -0.34 up to the rail top at
    z = 0, with no gap between them. Cutting at the floor (-0.317) therefore leaves the cart welded to the
    track bed as one 1.26 m cluster, and the cart is never found. Cutting at the rail top separates them,
    which is what `segmentation.ground_z_m` configures.
    """
    return xyz[:, 2] > ground_z + tolerance


def cluster(xyz: np.ndarray, *, voxel_m: float, min_points: int) -> list[np.ndarray]:
    """Group returns into connected components, by 26-connectivity on a voxel grid.

    Voxel connectivity rather than a KD-tree radius search: the scan carries ~115 000 returns and the
    result must land inside one scan period, so the cost has to be near-linear. Occupied voxels are
    labelled by repeatedly merging neighbours (union-find, `fusion.voxel_grid.UnionFind`, shared with
    the hotspot clustering), which touches each occupied voxel a constant number of times instead of
    searching neighbourhoods per point.

    Returns index arrays into `xyz`, largest cluster first, each with at least `min_points` members.
    Clusters of equal size are ordered by their smallest member index, so the result does not depend
    on which voxel union-find happened to make a root (2026-12-20: before the shared implementation,
    the order of equal-size clusters followed the root indices, which was an accident of the union
    rule rather than anything a caller could rely on).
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
