"""LiDAR return processing for Single Pass capture (audit A5). Pure numpy: no Isaac Sim, USD or warp imports.

One GenericModelOutput scan (spherical azimuth / elevation / range per return) becomes LIDAR_DTYPE points in the
sensor frame (time-sorted) plus the hit prim path per point (truth). decode() always runs first and to_points() last;
the steps in between come from capture.yaml lidar.return_processing, in that order:

  gs_returns   capture.yaml lidar.gs_returns: replace = re-cast returns whose object ID maps to no prim (the 3DGS)
               along the same ray against the LiDAR-visible meshes (sim/lidar_raycast.py); rays without a mesh hit are
               dropped. keep = leave them as RTX returned them (only counted).
  range_noise  sensors.yaml lidar.range_noise: device range noise, seeded per LiDAR side.

Steps modify one ReturnBatch in place. Dropped returns stay in the batch (keep = False) until to_points(), so every
step sees and draws random numbers for the same returns regardless of what an earlier step dropped.
"""
from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass

import numpy as np

from portal_core.run_io import LIDAR_DTYPE
from portal_core.truth import RAYCAST_SUFFIX, UNMAPPED_HIT

MIN_NOISY_RANGE_M = 1e-3            # numerical floor after adding range noise


@dataclass
class ReturnBatch:
    """Valid returns of one scan, before conversion to LIDAR_DTYPE."""
    side: str
    directions: np.ndarray           # (N, 3) unit vectors, sensor frame
    range_m: np.ndarray              # (N,) float64
    intensity: np.ndarray            # (N,) float32
    ring: np.ndarray                 # (N,) native channel id
    t: np.ndarray                    # (N,) float64 s, pass-relative
    paths: np.ndarray                # (N,) object: hit prim path, or UNMAPPED_HIT
    keep: np.ndarray                 # (N,) bool


def decode(scan: Mapping, side: str, stable_ids: Mapping) -> ReturnBatch:
    """Raw GenericModelOutput arrays (ScanWriter dict) -> valid returns with directions, times and hit prims."""
    valid = np.isfinite(scan['r']) & (scan['r'] > 0)
    az, el, r = np.radians(scan['az'][valid]), np.radians(scan['el'][valid]), scan['r'][valid].copy()
    inten = scan['intensity'][valid].astype(np.float32).copy()
    t = (scan['ts_ns'] + scan['off_ns'][valid]) * 1e-9
    d = np.c_[np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)]
    paths = np.array([stable_ids.get(o, UNMAPPED_HIT) for o in scan['obj'][valid]], dtype=object) \
        if scan['obj'] is not None else np.full(int(valid.sum()), UNMAPPED_HIT, dtype=object)
    return ReturnBatch(side=side, directions=d, range_m=r, intensity=inten, ring=scan['ring'][valid], t=t, paths=paths,
                       keep=np.ones(len(r), bool))


def to_points(batch: ReturnBatch) -> tuple[np.ndarray, np.ndarray]:
    """Kept returns -> (LIDAR_DTYPE points sorted by time, hit prim path per point in the same order)."""
    keep = batch.keep
    pts = np.empty(int(keep.sum()), LIDAR_DTYPE)
    rr, dd = batch.range_m[keep], batch.directions[keep]
    pts['x'], pts['y'], pts['z'] = (dd * rr[:, None]).T
    pts['intensity'], pts['ring'], pts['t'] = batch.intensity[keep], batch.ring[keep], batch.t[keep]
    order = np.argsort(pts['t'], kind='stable')
    return pts[order], batch.paths[keep][order]


@dataclass(frozen=True)
class RaycastContext:
    """What the gs_returns re-cast needs from the stage. raycaster.cast(origin, dirs, cart_x, max_t) -> (range, normal, path)."""
    raycaster: object
    sensor_pose: Mapping[str, tuple[np.ndarray, np.ndarray]]      # side -> (R sensor->portal, origin in portal frame)
    cart_x: Callable[[np.ndarray], np.ndarray] | None              # planned cart x at given times; None = no cart
    far_m: float


class GaussianReturns:
    """gs_returns step. Collects the counters recorded in manifest capture_diagnostics.gs_returns."""
    name = 'gs_returns'

    def __init__(self, mode: str, *, raycast: RaycastContext | None, replaced_intensity: float,
                 validation_scans: int, validation_rays: int):
        if (mode == 'replace') != (raycast is not None):
            raise ValueError(f"gs_returns mode {mode!r} needs a raycast context exactly when mode == 'replace'")
        self.mode, self.raycast = mode, raycast
        self.replaced_intensity, self.validation_scans, self.validation_rays = replaced_intensity, validation_scans, validation_rays
        self.replaced, self.missed, self.kept = 0, 0, 0
        self.validation: list[dict] = []

    def __call__(self, b: ReturnBatch) -> None:
        if self.raycast is None:
            self.kept += int((b.paths == UNMAPPED_HIT).sum())
            return
        rc, cart_x, far_m = self.raycast.raycaster, self.raycast.cart_x, self.raycast.far_m
        R, o = self.raycast.sensor_pose[b.side]
        dw = b.directions @ R.T
        t, paths = b.t, b.paths
        gs = paths == UNMAPPED_HIT
        rng, nrm, hit = rc.cast(o, dw[gs], cart_x(t[gs]) if cart_x else None, far_m)
        ok = rng > 0
        gi = np.flatnonzero(gs)
        b.range_m[gi[ok]] = rng[ok]
        b.intensity[gi[ok]] = self.replaced_intensity * np.abs(np.einsum('ij,ij->i', nrm[ok], dw[gs][ok]))
        paths[gi[ok]] = np.array([h + RAYCAST_SUFFIX for h in hit[ok]], dtype=object)
        b.keep[gi[~ok]] = False
        self.replaced += int(ok.sum()); self.missed += int((~ok).sum())
        if len(self.validation) < self.validation_scans:        # RTX mesh hits re-cast: should agree
            mi = np.flatnonzero(~gs)[:: max(1, int((~gs).sum()) // self.validation_rays)]
            vr, _, vh = rc.cast(o, dw[mi], cart_x(t[mi]) if cart_x else None, far_m)
            same = (vr > 0) & (vh == paths[mi])
            r = b.range_m
            self.validation.append(dict(side=b.side, rays=int(len(mi)), same_prim=int(same.sum()),
                                        abs_dr_median_m=float(np.median(np.abs(vr[same] - r[mi][same]))) if same.any() else None,
                                        abs_dr_p95_m=float(np.percentile(np.abs(vr[same] - r[mi][same]), 95)) if same.any() else None))

    def diagnostics(self) -> dict:
        return dict(mode=self.mode, replaced=self.replaced, dropped_no_mesh_hit=self.missed, kept_unreplaced=self.kept,
                    raycast_vs_rtx_on_mesh_hits=self.validation)


class RangeNoise:
    """range_noise step: sigma grows quadratically from sigma_near_m beyond knee_m to sigma_far_m at far_m."""
    name = 'range_noise'

    def __init__(self, noise: Mapping | None, rngs: Mapping[str, np.random.Generator]):
        self.noise, self.rngs = noise, rngs

    def __call__(self, b: ReturnBatch) -> None:
        nz = self.noise
        if not nz:
            return
        r = b.range_m
        sig = nz['sigma_near_m'] + (nz['sigma_far_m'] - nz['sigma_near_m']) * \
            np.clip((r - nz['knee_m']) / (nz['far_m'] - nz['knee_m']), 0, None) ** 2
        b.range_m = np.maximum(r + self.rngs[b.side].normal(0.0, 1.0, len(r)) * sig, MIN_NOISY_RANGE_M)


STEPS = ('gs_returns', 'range_noise')
# gs_returns applies capture.lidar.gs_returns and feeds manifest capture_diagnostics.gs_returns (evaluation reads it).
REQUIRED_STEPS = ('gs_returns',)


def side_rngs(seed: int, sides: Sequence[str]) -> dict[str, np.random.Generator]:
    """One generator per LiDAR side, seeded by (runtime seed, side index in capture.yaml lidar.sides)."""
    return {s: np.random.default_rng([int(seed), k]) for k, s in enumerate(sides)}


class ReturnProcessor:
    """decode -> configured steps -> to_points. Holds the steps' state (counters, random generators) for one capture."""

    def __init__(self, steps: Sequence):
        names = [s.name for s in steps]
        if len(set(names)) != len(names):
            raise ValueError(f'return processing steps must be unique, got {names}')
        self.steps = tuple(steps)

    @classmethod
    def from_config(cls, order: Sequence[str], capture_lidar: Mapping, lidar: Mapping, *, seed: int,
                    raycast: RaycastContext | None) -> ReturnProcessor:
        """order: capture.lidar.return_processing; capture_lidar / lidar: resolved capture.lidar and sensors.lidar."""
        make = {
            'gs_returns': lambda: GaussianReturns(capture_lidar['gs_returns'], raycast=raycast,
                                                  replaced_intensity=capture_lidar['replaced_intensity'],
                                                  validation_scans=capture_lidar['validation_scans'],
                                                  validation_rays=capture_lidar['validation_rays']),
            'range_noise': lambda: RangeNoise(lidar['range_noise'], side_rngs(seed, capture_lidar['sides'])),
        }
        unknown = [n for n in order if n not in make]
        if unknown:
            raise ValueError(f'unknown return processing steps {unknown}; expected some of {STEPS}')
        missing = [n for n in REQUIRED_STEPS if n not in order]
        if missing:
            raise ValueError(f'capture.lidar.return_processing must include {missing}')
        return cls([make[n]() for n in order])

    def step(self, name: str):
        """The configured step of that name (KeyError if it is not in the chain)."""
        for s in self.steps:
            if s.name == name:
                return s
        raise KeyError(f'return processing step {name!r} is not configured ({[s.name for s in self.steps]})')

    def __call__(self, scan: Mapping, side: str, stable_ids: Mapping) -> tuple[np.ndarray, np.ndarray]:
        batch = decode(scan, side, stable_ids)
        for step in self.steps:
            step(batch)
        return to_points(batch)
