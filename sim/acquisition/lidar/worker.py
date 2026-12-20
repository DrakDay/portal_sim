"""Scan processing off the simulation loop. Pure Python: no Isaac Sim, USD or warp.

Return processing (`sim/acquisition/lidar/returns.py`) is the binding cost of a capture pass -- measured
2026-12-20, about 122 ms of a ~145 ms app_update. Moving it off the loop lets the renderer and PhysX get
on while a scan is decoded.

**One thread, strictly in submission order.** Not a pool, and not reordered: `RangeNoise` draws from a
per-side generator, so the result depends on the order tasks run in. A pool would make a pass
irreproducible from its seed -- the same configuration would give different points every time. This is a
contract, not an implementation detail (REFACTORING_PLAN commit 2.2 forbids changing it).
"""
from __future__ import annotations

from collections.abc import Callable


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
