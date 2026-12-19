"""LiDAR return processing for Single Pass capture (audit A5). Pure numpy: no Isaac Sim, USD or warp imports.

One GenericModelOutput scan (spherical azimuth / elevation / range per return) becomes LIDAR_DTYPE points in the
sensor frame (time-sorted) plus the hit prim path per point (truth). decode() always runs first and to_points() last;
the steps in between come from capture.yaml lidar.return_processing, in that order:

  gs_returns   capture.yaml lidar.gs_returns: replace = re-cast returns whose object ID maps to no prim (the 3DGS)
               along the same ray against the LiDAR-visible meshes (sim/acquisition/lidar/raycast.py); rays without a mesh hit are
               dropped. keep = leave them as RTX returned them (only counted).
  lidar_bodies capture.yaml lidar.lidar_bodies (audit A9): only_self = every ray is also cast against the housings and
               os0 meshes of the *other* LiDARs (hidden from RTX, which cannot show a body to one LiDAR only); a closer
               body hit replaces the return. The housings are placeholder boxes, so these returns only approximate the
               real device shapes. all_lidar_bodies = no LiDAR body is visible (pre-A9 behaviour; step does nothing).
  range_noise  sensors.yaml lidar.range_noise: device range noise, seeded per LiDAR side.

Steps modify one ReturnBatch in place. Dropped returns stay in the batch (keep = False) until to_points(), so every
step sees and draws random numbers for the same returns regardless of what an earlier step dropped.
"""
from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass

import numpy as np

from portal_core import profiling
from portal_core.runs.reader import LIDAR_DTYPE
from portal_core.runs.truth import RAYCAST_SUFFIX, UNMAPPED_HIT

MIN_NOISY_RANGE_M = 1e-3            # numerical floor after adding range noise


def object_id_words(obj_ids: np.ndarray, n: int) -> np.ndarray:
    """GenericModelOutput objId buffer (16 bytes per return) -> (n, 2) uint64 (low, high word) of the first n returns.

    The 128-bit ID of a return is low | high << 64, as isaacsim.sensors.experimental.rtx.parse_object_ids builds it with
    int.from_bytes (little-endian) for every buffer entry; here nothing is converted per return."""
    a = np.ascontiguousarray(obj_ids)
    width = {np.dtype(np.uint8): 16, np.dtype(np.uint32): 4, np.dtype(np.uint64): 2}.get(a.dtype)
    if width is None:
        raise ValueError(f'unsupported object ID dtype {a.dtype}; expected uint8, uint32 or uint64')
    rows = a.reshape(-1, width)[:n]
    if len(rows) < n:
        raise ValueError(f'object ID buffer holds {len(rows)} IDs, {n} returns')
    return np.ascontiguousarray(rows).view('<u8').reshape(-1, 2).copy()


class StableIdTable:
    """Registered stable IDs (StableIdMap: a few hundred prims) as sorted 64-bit word arrays, rebuilt when the map grows.
    paths(words) resolves every return with one searchsorted instead of a dict lookup per distinct return ID (3DGS hits
    carry per-primitive IDs: ~10^4 distinct IDs per scan, none of them registered)."""

    def __init__(self):
        self.size = -1

    def _build(self, stable_ids: Mapping) -> None:
        keys = sorted(stable_ids)
        lo = np.array([k & 0xFFFFFFFFFFFFFFFF for k in keys], dtype=np.uint64)
        hi = np.array([k >> 64 for k in keys], dtype=np.uint64)
        order = np.lexsort((hi, lo))                       # by low word, then high word
        self.lo, self.hi = lo[order], hi[order]
        self.table = np.array([stable_ids[keys[i]] for i in order] + [UNMAPPED_HIT], dtype=object)
        self.size = len(stable_ids)

    def paths(self, words: np.ndarray, stable_ids: Mapping) -> np.ndarray:
        if len(stable_ids) != self.size:
            self._build(stable_ids)
        lo, hi = words[:, 0], words[:, 1]
        idx = np.full(len(lo), len(self.lo), dtype=np.int64)          # default: UNMAPPED_HIT (last table entry)
        if len(self.lo):
            left = np.searchsorted(self.lo, lo, side='left')
            right = np.searchsorted(self.lo, lo, side='right')
            for k in range(int((right - left).max(initial=0))):        # low-word collisions: tiny, usually 0..1
                cand = left + k
                ok = (cand < right) & (self.hi[np.minimum(cand, len(self.hi) - 1)] == hi)
                idx[ok & (idx == len(self.lo))] = cand[ok & (idx == len(self.lo))]
        return self.table[idx]


def raycast_paths(hit: np.ndarray) -> np.ndarray:
    """Per-return truth path of a re-cast hit (prim path + RAYCAST_SUFFIX)."""
    return np.array([h + RAYCAST_SUFFIX for h in hit], dtype=object)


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
    # render-state time: device clock minus the measured RTX render latency (SENSOR_FUSION time base; 0 when unknown)
    t = (scan['ts_ns'] + scan['off_ns'][valid]) * 1e-9 - float(scan.get('render_latency_s', 0.0))
    d = np.c_[np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)]
    words = scan.get('obj_words')
    if words is not None:                       # (n, 2) uint64 per return: vectorised lookup of registered IDs
        table = scan.get('id_table') or StableIdTable()
        paths = table.paths(words[valid], stable_ids)
    elif scan.get('obj') is not None:
        paths = np.array([stable_ids.get(o, UNMAPPED_HIT) for o in scan['obj'][valid]], dtype=object)
    else:
        paths = np.full(int(valid.sum()), UNMAPPED_HIT, dtype=object)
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
    # World-from-body transforms at given ray times, (N, 4, 4), for a body that moves in two dimensions
    # and turns -- the inspection robot walking its mission (2026-12-18). None while nothing is walking.
    body_pose: Callable[[np.ndarray], np.ndarray] | None = None


def rtx_hidden_body_ids(instances: Sequence[Mapping], other_sensor_bodies: Sequence[str]) -> list[str]:
    """Sensor ids whose housing is hidden from RTX, over every assembled instance (sensors.yaml instances), captured or
    not: every LiDAR (RTX cannot hide a body from one LiDAR only), then every non-LiDAR instance whose type is not in
    capture.yaml other_sensor_bodies."""
    return [i['id'] for i in instances if i['type'] == 'lidar'] + \
        [i['id'] for i in instances if i['type'] != 'lidar' and i['type'] not in other_sensor_bodies]


def body_occluder_ids(captured: Mapping[str, str], lidar_ids: Sequence[str], mode: str) -> dict[str, list[str]]:
    """capture.yaml lidar_bodies: per captured side (side -> its LiDAR id), the assembled LiDAR ids whose bodies it sees in
    the lidar_bodies step. only_self: every other assembled LiDAR (captured or not), never its own; all_lidar_bodies: none."""
    if mode == 'all_lidar_bodies':
        return {side: [] for side in captured}
    if mode != 'only_self':
        raise ValueError(f'unknown lidar_bodies mode {mode!r}')
    return {side: [i for i in lidar_ids if i != own] for side, own in captured.items()}


@dataclass(frozen=True)
class BodyContext:
    """lidar_bodies needs: occluders.cast(side, origin, dirs, max_t) -> (range, normal, path) for that LiDAR's bodies
    and occluders.summary() -> {side: {...}} for the manifest (sim/acquisition/lidar/raycast.py BodyOccluders)."""
    occluders: object
    sensor_pose: Mapping[str, tuple[np.ndarray, np.ndarray]]
    far_m: float


class LidarBodies:
    """lidar_bodies step. Counts body returns per side for manifest capture_diagnostics.lidar_bodies."""
    name = 'lidar_bodies'

    def __init__(self, mode: str, *, bodies: BodyContext | None, replaced_intensity: float):
        if (mode == 'only_self') != (bodies is not None):
            raise ValueError(f"lidar_bodies mode {mode!r} needs body occluders exactly when mode == 'only_self'")
        self.mode, self.bodies, self.replaced_intensity = mode, bodies, replaced_intensity
        self.returns: dict[str, int] = {}

    def __call__(self, b: ReturnBatch) -> None:
        if self.bodies is None:
            return
        R, o = self.bodies.sensor_pose[b.side]
        dw = b.directions @ R.T
        t, nrm, hit = self.bodies.occluders.cast(b.side, o, dw, self.bodies.far_m)
        # A body in front of the return (or on a ray whose 3DGS re-cast found no mesh) becomes the return.
        closer = np.flatnonzero((t > 0) & ((t < b.range_m) | ~b.keep))
        b.range_m[closer] = t[closer]
        b.intensity[closer] = self.replaced_intensity * np.abs(np.einsum('ij,ij->i', nrm[closer], dw[closer]))
        b.paths[closer] = raycast_paths(hit[closer])
        b.keep[closer] = True
        self.returns[b.side] = self.returns.get(b.side, 0) + len(closer)

    def diagnostics(self) -> dict:
        occ = self.bodies.occluders.summary() if self.bodies is not None else {}
        note = ('other LiDARs: housing = placeholder box (sensors.yaml size_xyz, approximate shape) + OS0 asset model mesh'
                if self.mode == 'only_self' else 'no LiDAR housing or OS0 model visible to any LiDAR')
        return dict(mode=self.mode, body_returns=dict(sorted(self.returns.items())), occluders=occ, note=note)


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
        body_pose = self.raycast.body_pose
        R, o = self.raycast.sensor_pose[b.side]
        dw = b.directions @ R.T
        t, paths = b.t, b.paths
        gs = paths == UNMAPPED_HIT
        rng, nrm, hit = rc.cast(o, dw[gs], cart_x(t[gs]) if cart_x else None, far_m,
                                body_pose=body_pose(t[gs]) if body_pose else None)
        ok = rng > 0
        gi = np.flatnonzero(gs)
        b.range_m[gi[ok]] = rng[ok]
        b.intensity[gi[ok]] = self.replaced_intensity * np.abs(np.einsum('ij,ij->i', nrm[ok], dw[gs][ok]))
        paths[gi[ok]] = raycast_paths(hit[ok])
        b.keep[gi[~ok]] = False
        self.replaced += int(ok.sum()); self.missed += int((~ok).sum())
        if len(self.validation) < self.validation_scans:        # RTX mesh hits re-cast: should agree
            mi = np.flatnonzero(~gs)[:: max(1, int((~gs).sum()) // self.validation_rays)]
            vr, _, vh = rc.cast(o, dw[mi], cart_x(t[mi]) if cart_x else None, far_m,
                                body_pose=body_pose(t[mi]) if body_pose else None)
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


STEPS = ('gs_returns', 'lidar_bodies', 'range_noise')
# gs_returns / lidar_bodies apply capture.lidar.gs_returns / lidar_bodies and feed manifest capture_diagnostics.
REQUIRED_STEPS = ('gs_returns', 'lidar_bodies')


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
                    raycast: RaycastContext | None, bodies: BodyContext | None = None) -> ReturnProcessor:
        """order: capture.lidar.return_processing; capture_lidar / lidar: resolved capture.lidar and sensors.lidar."""
        make = {
            'gs_returns': lambda: GaussianReturns(capture_lidar['gs_returns'], raycast=raycast,
                                                  replaced_intensity=capture_lidar['replaced_intensity'],
                                                  validation_scans=capture_lidar['validation_scans'],
                                                  validation_rays=capture_lidar['validation_rays']),
            'lidar_bodies': lambda: LidarBodies(capture_lidar['lidar_bodies'], bodies=bodies,
                                                replaced_intensity=capture_lidar['replaced_intensity']),
            'range_noise': lambda: RangeNoise(lidar['range_noise'], side_rngs(seed, capture_lidar['sides'])),
        }
        unknown = [n for n in order if n not in make]
        if unknown:
            raise ValueError(f'unknown return processing steps {unknown}; expected some of {STEPS}')
        missing = [n for n in REQUIRED_STEPS if n not in order]
        if missing:
            raise ValueError(f'capture.lidar.return_processing must include {missing}')
        if [n for n in STEPS if n in order] != list(order):
            raise ValueError(f'capture.lidar.return_processing {list(order)} must keep the order {STEPS} '
                             '(bodies are intersected on noise-free ranges, after the 3DGS re-cast)')
        return cls([make[n]() for n in order])

    def step(self, name: str):
        """The configured step of that name (KeyError if it is not in the chain)."""
        for s in self.steps:
            if s.name == name:
                return s
        raise KeyError(f'return processing step {name!r} is not configured ({[s.name for s in self.steps]})')

    def __call__(self, scan: Mapping, side: str, stable_ids: Mapping) -> tuple[np.ndarray, np.ndarray]:
        prof = profiling.get()
        with prof.span('returns.decode', cat='sim', side=side):
            batch = decode(scan, side, stable_ids)
        for step in self.steps:
            with prof.span(f'returns.{step.name}', cat='sim', side=side):
                step(batch)
        with prof.span('returns.to_points', cat='sim', side=side):
            return to_points(batch)


class ScanWorker:
    """Runs scan-processing tasks off the simulation loop, one thread, strictly in submission order (so the result and
    random-number consumption equal inline processing). Bounded queue: submit() blocks when full, never drops.
    capacity 0 = run each task inline in submit()."""

    def __init__(self, capacity: int):
        import queue
        import threading
        self.capacity = capacity
        self.wait_s = 0.0
        self.error: BaseException | None = None
        self.thread = None
        if capacity:
            self.q = queue.Queue(maxsize=capacity)
            self.thread = threading.Thread(target=self._run, name='lidar-returns', daemon=True)
            self.thread.start()

    def _run(self) -> None:
        while True:
            task = self.q.get()
            try:
                if task is None:
                    return
                if self.error is None:
                    task()
            except BaseException as exc:  # noqa: BLE001 - re-raised on the simulation loop by drain()/submit()
                self.error = exc
            finally:
                self.q.task_done()

    def submit(self, task: Callable[[], None]) -> None:
        if self.error is not None:
            raise RuntimeError(f'LiDAR return processing failed: {self.error}') from self.error
        if self.thread is None:
            task()
            return
        import time
        t0 = time.perf_counter()
        self.q.put(task)
        self.wait_s += time.perf_counter() - t0

    def drain(self) -> None:
        """Wait until every submitted task ran; re-raise the first failure."""
        if self.thread is not None:
            self.q.join()
        if self.error is not None:
            raise RuntimeError(f'LiDAR return processing failed: {self.error}') from self.error

    def close(self) -> None:
        if self.thread is not None and self.thread.is_alive():
            self.q.put(None)
            self.thread.join()
