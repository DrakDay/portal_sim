"""Split a scan's returns into objects, and decide which object is the cart.

Why this exists (2026-12-18). Until now the pipeline answered "which points are the cart?" with static
background subtraction: record an empty-track pass, and whatever is *not* in it during a cart pass is the
cart. That is not object perception, it is change detection, and it carries an assumption the project has
now outgrown -- that the only thing that ever moves is the cart. An inspection robot walking into the
corridor has no empty-track background to match, so every one of its returns was fused into the cart
cloud. `portal_core/config/validation.py` even encoded the weakness as a robot constraint, refusing any
waypoint within the fusion corridor.

The approach here is the standard LiDAR one: remove the ground, group the remaining returns into
spatially connected clusters, and judge each cluster on its own. What it deliberately does NOT do is
maintain a list of known object types. The user's requirement (2026-12-18) was explicit: the things that
may appear later are open-ended -- a different robot, several robots, drones, something nobody has
thought of. A table of expected sizes would need an entry per newcomer, which is the very maintenance
burden this is meant to remove.

So the question asked of each cluster is not "what is this?" but "is this the cart?". The cart is the one
object the project knows exactly: its size is measured (config/scene/portal.yaml), it sits on the track, and it
travels along X. Everything else is reported as a track with an id and a bounding box, and kept out of the
cart pipeline. Nothing needs configuring when a new kind of object turns up.

Classifying the others (robot vs drone vs person) would need a learned detector and labelled data; it is
not attempted. `tracks` carries the geometry, so a classifier could be added above this later without
disturbing the clustering underneath.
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


class CartIdentifier:
    """Decide which cluster, if any, is the cart.

    Three independent conditions, all of them physical properties of the cart rather than tuned
    parameters: it fits the measured envelope, it sits over the track, and (once moving) it travels along
    X. A cluster failing any of them is not the cart; it is not thereby claimed to be anything else.

    Only the *upper* size bound is enforced. A scan sees one side of the cart, and at the ends of a pass
    only part of it, so the observed cluster is routinely smaller than the real thing; requiring a minimum
    size would drop the cart exactly when it enters and leaves. Oversize is the informative failure: a
    cluster larger than the envelope is the cart merged with something else, or a wall.
    """

    def __init__(self, portal_cfg: dict, cfg: dict):
        cart, env = portal_cfg['cart'], portal_cfg['envelope']
        missing = [k for k in ('length_x', 'width_y', 'height') if k not in cart]
        if missing:
            raise KeyError(
                f'portal.cart is missing {missing}: identifying the cart needs its measured envelope. '
                'Tests that drive the pipeline with a synthetic point body should disable segmentation '
                '(tests.fixtures.repository.without_segmentation) rather than supply invented dimensions.')
        lat, vert = env['lateral_tolerance'], env['vertical_tolerance']
        self.max_size = np.array([cart['length_x'] + 2 * lat,
                                  cart['width_y'] + 2 * lat,
                                  cart['height'] + 2 * vert], float)
        self.corridor_y = cart['width_y'] / 2 + lat
        self.margin = float(cfg['cart_size_margin_m'])
        self.min_points = int(cfg['cart_min_points'])
        self.static_speed_mps = float(cfg['cart_static_speed_mps'])
        self.match_radius_m = float(cfg['track_match_radius_m'])
        # Both were literals in the code until 2026-12-20 (0.5 and 2.0). Same values, now configurable:
        # neither is a physical constant, and a change of scan rate or cart speed moves what they should be.
        self.speed_ema_weight = float(cfg['track_speed_ema_weight'])
        self.forget_s = float(cfg['track_forget_s'])
        self._tracks: dict[int, dict] = {}
        self._next_id = 1

    def reasons(self, c: Cluster) -> list[str]:
        """Why this cluster is not the cart; empty when it is a candidate."""
        why = []
        if len(c.xyz) < self.min_points:
            why.append(f'only {len(c.xyz)} points (min {self.min_points})')
        over = c.size - (self.max_size + self.margin)
        if np.any(over > 0):
            axis = 'xyz'[int(np.argmax(over))]
            why.append(f'{axis} extent {c.size[int(np.argmax(over))]:.3f} m exceeds the cart envelope '
                       f'{self.max_size[int(np.argmax(over))] + self.margin:.3f} m')
        # Over the track: the cart cannot stand beside it.
        if abs(c.centre[1]) > self.corridor_y:
            why.append(f'centre |y| {abs(c.centre[1]):.3f} m is outside the track corridor {self.corridor_y:.3f} m')
        return why

    def track(self, clusters: list[Cluster], t: float) -> list[int]:
        """Associate clusters with persistent tracks by nearest centre; returns one track id per cluster.

        Association is nearest-centre within `track_match_radius_m`, which is all this needs: the objects
        are metres apart and the scan rate is high. It exists to measure velocity -- a single scan cannot
        tell a parked cart from a standing robot, but a few scans can, because the cart is the only thing
        that travels along the rails.
        """
        ids, taken = [], set()
        for c in clusters:
            best_id, best_d = None, self.match_radius_m
            for tid, tr in self._tracks.items():
                if tid in taken:
                    continue
                dist = float(np.linalg.norm(tr['centre'] - c.centre))
                if dist < best_d:
                    best_id, best_d = tid, dist
            if best_id is None:
                best_id = self._next_id
                self._next_id += 1
                self._tracks[best_id] = dict(centre=c.centre, t=t, vx=None, seen=0)
            else:
                tr = self._tracks[best_id]
                dt = t - tr['t']
                if dt > 1e-9:
                    vx = float((c.centre[0] - tr['centre'][0]) / dt)
                    # Exponential smoothing: a single scan's centre jitters as the visible face changes.
                    w = self.speed_ema_weight
                    tr['vx'] = vx if tr['vx'] is None else (1.0 - w) * tr['vx'] + w * vx
                    tr['centre'], tr['t'] = c.centre, t
            self._tracks[best_id]['seen'] += 1
            taken.add(best_id)
            ids.append(best_id)
        # Forget tracks nothing matched for a while, so ids do not accumulate for a whole pass.
        for tid in [k for k, v in self._tracks.items() if t - v['t'] > self.forget_s]:
            del self._tracks[tid]
        return ids

    def speed_of(self, track_id: int) -> float | None:
        tr = self._tracks.get(track_id)
        return None if tr is None else tr['vx']

    def choose(self, clusters: list[Cluster], track_ids: list[int] | None = None) -> tuple[int | None, list[list[str]]]:
        """Index of the cart cluster and the per-cluster rejection reasons.

        When several clusters pass the static tests, movement decides: the cart travels along the rails
        and the things that get confused with it -- a robot standing in the corridor, a stack of parts --
        do not. Size alone is not enough, measured 2026-12-18: injected quadruped returns present a
        0.68 x 0.50 x 0.36 face that fits the cart envelope, because a scan only ever sees one side.
        Without the speed test only the point-count tie-break kept it out, which a more distant cart
        would have lost.

        Falls back to the point count while no velocity is known yet (the first scans of a pass, or a
        genuinely stationary cart): the largest candidate is the best available guess, and a stationary
        cart is not accumulated anyway (min_accumulate_speed_mps).

        Two candidates of exactly equal point count are decided by `segment`'s order, which since
        2026-12-20 is the smallest member index -- deterministic, where before it followed whichever
        voxel union-find had made a root. The choice between two equal-size clusters is arbitrary
        either way; what matters is that the same scan now gives the same answer twice.
        """
        all_reasons = [self.reasons(c) for c in clusters]
        candidates = [i for i, why in enumerate(all_reasons) if not why]
        if not candidates:
            return None, all_reasons
        moving = []
        if track_ids is not None:
            for i in candidates:
                v = self.speed_of(track_ids[i])
                if v is not None and abs(v) >= self.static_speed_mps:
                    moving.append(i)
        pool = moving or candidates
        best = max(pool, key=lambda i: len(clusters[i].xyz))
        # A cluster that fits the cart but was not chosen must still say why, otherwise it is reported as
        # refused with no reason, which reads like a bug in the caller.
        for i in candidates:
            if i == best:
                continue
            v = None if track_ids is None else self.speed_of(track_ids[i])
            if moving and i not in moving:
                all_reasons[i] = [f'fits the cart envelope but is not travelling along the rails '
                                  f'(vx {"unknown" if v is None else f"{v:+.3f} m/s"}, cart moves at least '
                                  f'{self.static_speed_mps} m/s)']
            else:
                all_reasons[i] = [f'fits the cart envelope but a larger matching cluster was found '
                                  f'({len(clusters[best].xyz)} points against {len(clusters[i].xyz)})']
        return best, all_reasons
