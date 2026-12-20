"""Decide which of a scan's clusters is the cart, and keep track of the others across scans.

Split out of fusion/lidar/segmentation.py on 2026-12-20 (Commit 3.2). `fusion/lidar/clustering.py`
finds the objects; this decides which one is the cart and gives the rest ids so they can be reported.

The question asked of each cluster is not "what is this?" but "is this the cart?". The cart is the one
object the project knows exactly: its size is measured (config/scene/portal.yaml), it sits on the
track, and it travels along X. Everything else is reported as a track with an id and a bounding box,
and kept out of the cart pipeline. Nothing needs configuring when a new kind of object turns up.

Classifying the others (robot vs drone vs person) would need a learned detector and labelled data; it
is not attempted. The tracks carry the geometry, so a classifier could be added above this later
without disturbing the clustering underneath.

Pure NumPy, no Isaac Sim, no truth access.
"""
from __future__ import annotations

import numpy as np

from fusion.lidar.clustering import Cluster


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
