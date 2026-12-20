"""When a scan's RGB frames are ready to colour with, and what to do while they are not.

Split out of fusion/rgb/colouring.py on 2026-12-20 (Commit 3.1). The colouring stage itself is per-scan
arithmetic; this is the bookkeeping around it -- which frame each camera contributes, whether its decode
has finished, and a bounded FIFO of scans still waiting. Keeping the two apart means the decode policy
can be reasoned about (and tested) without a camera model in the way.

The guarantee the whole arrangement exists to keep: the LiDAR path is never blocked on a JPEG decode.
A scan whose frames are not ready is queued and coloured on a later call; `flush` at the end of a pass
is the only place anything waits.

Pure Python + NumPy, no Isaac Sim, no truth access.
"""
from __future__ import annotations

import time
from collections import deque

import numpy as np

DECODE_POLICIES = ('on_demand', 'on_arrival')


class ColourJob:
    """Inputs of one scan's colouring plus the frame chosen per camera (None = camera abstains)."""

    __slots__ = ('stream', 'xyz', 'times', 'displacement', 'v_est', 'model_xyz', 't_ref', 'items', 'images',
                 'pending_skips', 't_submit')

    def __init__(self, stream, xyz, times, displacement, v_est, model_xyz, t_ref):
        self.stream, self.xyz, self.times, self.displacement = stream, xyz, times, displacement
        self.v_est, self.model_xyz, self.t_ref = v_est, model_xyz, t_ref
        self.items: dict[str, tuple | None] = {}
        self.images: dict[str, np.ndarray | None] = {}
        self.pending_skips = 0
        self.t_submit = time.perf_counter()


class FrameScheduler:
    """Chooses each scan's frames, tracks the queue of scans whose decodes have not finished, and drains it.

    `stores` is the per-camera FrameStore mapping and `counters` the colouriser's `totals` dict, which
    this updates in place (prefetched, evicted, deferred, max_queue, dropped_overflow, dropped_reset) so
    the pass summary keeps reporting exactly the fields it did before the split.

    `run_job` is the callback that actually colours one job; the scheduler never looks inside it.
    """

    def __init__(self, policy: str, *, stores: dict, cameras: list[str], executor, max_frame_offset_s: float,
                 max_pending: int, counters: dict, run_job):
        if policy not in DECODE_POLICIES:
            raise ValueError(f'rgb_colour.decode_policy: expected one of {DECODE_POLICIES}, got {policy!r}')
        self.policy = policy
        self.stores = stores
        self.cameras = cameras
        self.executor = executor
        self.max_frame_offset_s = float(max_frame_offset_s)
        self.max_pending = max(1, int(max_pending))
        self.totals = counters
        self._run_job = run_job
        self._jobs: deque[ColourJob] = deque()
        self._t_ref: dict[str, tuple[float, float | None]] = {}   # LiDAR stream -> (last t_ref, last period)

    @property
    def pending(self) -> int:
        return len(self._jobs)

    # Frame arrival ----------------------------------------------------------------------------------

    def note_scan_time(self, stream: str, t_ref: float) -> None:
        """Record a scan's reference time, so the next one can be predicted for prefetching."""
        last = self._t_ref.get(stream)
        self._t_ref[stream] = (t_ref, None if last is None else t_ref - last[0])

    def _predicted_t_ref(self) -> list[float]:
        """Next scan reference time per LiDAR stream, extrapolated from its last two (period ~ 1 / rotation rate)."""
        return [t + dt for t, dt in self._t_ref.values() if dt is not None and dt > 0]

    def prefetch(self, store) -> None:
        """on_demand: start decoding a just-arrived frame when it is the frame a coming scan will most likely choose
        (within half this camera's measured frame interval of a predicted scan time). Only affects latency: scans
        still select the exact nearest frame and wait for it if the prediction missed."""
        if self.policy != 'on_demand' or self.executor is None or len(store.frames) < 2 or store.calibration is None:
            return
        item = store.frames[-1]
        half = 0.5 * (item[0] - store.frames[-2][0])
        if any(abs(item[0] - p) <= half for p in self._predicted_t_ref()):
            store.request(item)
            self.totals['prefetched'] += 1

    # Scan submission --------------------------------------------------------------------------------

    def select_frames(self, job: ColourJob) -> None:
        """Choose the frame per camera: nearest in time (on_demand) or nearest already decoded (on_arrival)."""
        for cam in self.cameras:
            store = self.stores[cam]
            if not len(job.xyz) or store.calibration is None:
                job.items[cam] = None
                continue
            if self.policy == 'on_arrival':
                item, img, status = store.nearest_ready(job.t_ref, self.max_frame_offset_s)
                if status == 'pending':
                    job.pending_skips += 1
                job.items[cam], job.images[cam] = (item, img) if img is not None else (None, None)
            else:
                item = store.nearest(job.t_ref, self.max_frame_offset_s)
                job.items[cam] = item
                if item is not None:
                    store.request(item)                       # starts the background decode if not cached

    def submit(self, job: ColourJob) -> tuple[list[tuple[ColourJob, dict]], bool]:
        """Queue one scan, colour whatever is ready, and bound the backlog.

        Returns (completed jobs with their per-scan statistics, whether THIS job was deferred). The
        oldest scan is dropped when the queue would exceed max_pending: its returns still record their
        observation range, they simply never get a colour (counted as dropped_overflow).
        """
        self.select_frames(job)
        self._jobs.append(job)
        done = self.drain(block=False)
        while len(self._jobs) > self.max_pending:
            self._abstain(self._jobs.popleft())
            self.totals['dropped_overflow'] += 1
        self.totals['max_queue'] = max(self.totals['max_queue'], len(self._jobs))
        deferred = job in self._jobs
        if deferred:
            self.totals['deferred'] += 1
        return done, deferred

    def offsets_of(self, job: ColourJob) -> dict[str, float | None]:
        """Per-camera frame time offset from this scan's reference time, for a job not yet coloured."""
        return {c: (None if it is None else it[0] - job.t_ref) for c, it in job.items.items()}

    # Draining ---------------------------------------------------------------------------------------

    def _ready(self, job: ColourJob) -> bool:
        for cam, item in job.items.items():
            if item is None or cam in job.images:
                continue
            img, status = self.stores[cam].request(item)
            if status == 'pending':
                return False
            if status == 'evicted':
                self.totals['evicted'] += 1
            job.images[cam] = img                             # None when failed or evicted: camera abstains
        return True

    def drain(self, *, block: bool, timeout_s: float | None = None) -> list[tuple[ColourJob, dict]]:
        """Colour queued scans whose frames are decoded, in FIFO order; stop at the first not ready unless block."""
        done = []
        while self._jobs:
            job = self._jobs[0]
            if not self._ready(job):
                if not block:
                    break
                for cam, item in job.items.items():
                    if item is not None and cam not in job.images:
                        self.stores[cam].wait(item, timeout_s)
                if not self._ready(job):
                    for cam, item in job.items.items():   # timed out: those cameras abstain for this scan
                        job.images.setdefault(cam, None)
            self._jobs.popleft()
            done.append((job, self._run_job(job)))
        return done

    def _abstain(self, job: ColourJob) -> None:
        """Account a scan that will not be coloured: ranges only, every camera abstains."""
        job.images = {cam: None for cam in job.items}
        self._run_job(job)

    def discard_pending(self) -> int:
        """Drop queued scans without colouring them (acquisition reset / shutdown): their returns still record the
        observation range, never colour. Returns the number dropped (also counted as dropped_reset)."""
        n = len(self._jobs)
        while self._jobs:
            self._abstain(self._jobs.popleft())
        self.totals['dropped_reset'] += n
        return n

    @staticmethod
    def merge(done: list[tuple[ColourJob, dict]]) -> dict:
        """Sum the per-scan statistics of everything completed in one call."""
        per_cam: dict[str, int] = {}
        for _, d in done:
            for cam, k in d['per_camera'].items():
                per_cam[cam] = per_cam.get(cam, 0) + k
        return dict(coloured=sum(d['coloured'] for _, d in done), per_camera=per_cam,
                    skipped_stable=sum(d['skipped_stable'] for _, d in done))
