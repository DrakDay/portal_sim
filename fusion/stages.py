"""The per-scan voxel modality stages of the online pipeline, as a registry rather than a list of branches.

Stages 8 (RGB colour) and 9 (thermal) do the same thing to a scan from fusion/online.py's point of view:
take the foreground returns, their times and displacement, project them into whatever instrument frames
are time-aligned, and accumulate something per cart-frame voxel. They differ in what that something is.
Until 2026-12-20 OnlineLidarFusion held each one as its own attribute, its own try/except, its own
counter and its own pair of methods; adding a third modality meant adding all of that again. Sound is not
one of these: it is measured per axle end, not per voxel (fusion/acoustic/evidence.py).

What a stage owes the pipeline is `VoxelModalityStage` below. `MODALITY_STAGE_FACTORIES` maps a
configuration section name to the function that builds one, so the pipeline iterates over whatever is
enabled instead of naming modalities.

Failure policy, which is the same for every stage and now written once: a modality that raises is
logged, counted, and reported as `available: False` in that scan's result. Geometry and tracking are
never dropped for it -- a thermal camera delivering corrupt frames must not cost the pass its cart
cloud.

`StageObserver` is how a caller watches the stages without reaching inside them. tools/bench_fusion.py
used to monkey-patch six private attributes to time them; it now passes an observer.

Pure Python + NumPy, no Isaac Sim, no truth access.
"""
from __future__ import annotations

import logging
import time
from typing import Protocol, runtime_checkable

import numpy as np

logger = logging.getLogger(__name__)


@runtime_checkable
class VoxelModalityStage(Protocol):
    """One per-scan modality that accumulates into cart-frame voxels.

    `name` is the configuration section it was built from ('rgb_colour', 'thermal'), which is also the
    key its per-scan result appears under. `cameras` is the instrument streams it reads, in the order
    its evidence bitmasks number them.
    """

    name: str
    cameras: list[str]

    def add_frame(self, stream: str, entry: dict, **payload) -> bool:
        """Buffer one instrument frame for the current acquisition. False when the frame is not used."""

    def process_scan(self, stream: str, xyz: np.ndarray, times: np.ndarray, displacement: np.ndarray,
                     v_est: float, model_xyz: np.ndarray) -> dict:
        """Project and accumulate one scan; returns that scan's statistics (with 'available': True)."""

    def empty_result(self, points: int, error: str) -> dict:
        """What this scan's result looks like when the stage failed: 'available': False plus the error."""


@runtime_checkable
class StageObserver(Protocol):
    """Watches the pipeline's stages from outside. Every method is optional in practice (see NullObserver)."""

    def stage_started(self, name: str) -> None:
        ...

    def stage_finished(self, name: str, seconds: float, *, failed: bool = False) -> None:
        ...


class NullObserver:
    """The default observer: records nothing, costs two calls per stage."""

    def stage_started(self, name: str) -> None:
        pass

    def stage_finished(self, name: str, seconds: float, *, failed: bool = False) -> None:
        pass


class TimingObserver:
    """Accumulates wall time per stage name, for a benchmark or a profiling run.

    `totals` is seconds per stage since the last `reset`; `counts` how many scans each covered. Reading
    it concurrently with a scan in flight is not supported -- the pipeline is single-threaded per
    acquisition, which is what makes a plain dict enough here.
    """

    def __init__(self):
        self.totals: dict[str, float] = {}
        self.counts: dict[str, int] = {}
        self._t0: dict[str, float] = {}

    def reset(self) -> None:
        self.totals.clear()
        self.counts.clear()
        self._t0.clear()

    def stage_started(self, name: str) -> None:
        self._t0[name] = time.perf_counter()

    def stage_finished(self, name: str, seconds: float, *, failed: bool = False) -> None:
        self.totals[name] = self.totals.get(name, 0.0) + seconds
        self.counts[name] = self.counts.get(name, 0) + 1

    def seconds(self, name: str) -> float:
        return self.totals.get(name, 0.0)


class ModalityStage:
    """Wraps one modality implementation (RgbColouriser, ThermalMapper) as a VoxelModalityStage.

    The adapter exists because the two implementations predate the protocol and name their per-scan
    entry points after what they do (`colour_scan`, `map_scan`) rather than after their role. Renaming
    them would reach into every caller and test for no gain; naming the role here costs one attribute
    lookup per scan.

    `result_keys` are the fields a failed scan's result must still carry, so a reader that always looks
    for `coloured` or `mapped` keeps working when the stage failed (they are reported as 0).
    """

    def __init__(self, name: str, impl, *, scan_method: str, result_keys: tuple[str, ...]):
        self.name = name
        self.impl = impl
        # The NAME, resolved per scan, not the bound method captured here. Binding once would make the
        # stage immune to patching its implementation, which is how a failure-isolation test drives the
        # error path, and would quietly pin an implementation that replaced its own method at runtime.
        self._scan_method = scan_method
        if not callable(getattr(impl, scan_method, None)):
            raise TypeError(f'{name} stage: {type(impl).__name__} has no callable {scan_method}()')
        self.result_keys = result_keys

    @property
    def cameras(self) -> list[str]:
        return list(self.impl.cameras)

    def add_frame(self, stream: str, entry: dict, **payload) -> bool:
        return self.impl.add_frame(stream, entry, **payload)

    def process_scan(self, stream: str, xyz, times, displacement, v_est: float, model_xyz) -> dict:
        return getattr(self.impl, self._scan_method)(stream, xyz, times, displacement, v_est, model_xyz)

    def empty_result(self, points: int, error: str) -> dict:
        out = dict(available=False, error=error, points=int(points))
        out.update({k: 0 for k in self.result_keys})
        return out


def _rgb_stage(manifest: dict, cfg: dict, *, voxel_m: float, projection_cfg: dict,
               sensor_origins: dict) -> ModalityStage:
    from fusion.rgb.colouring import RgbColouriser
    impl = RgbColouriser(manifest, cfg, voxel_m, sensor_origins, projection_cfg=projection_cfg)
    return ModalityStage('rgb_colour', impl, scan_method='colour_scan', result_keys=('coloured',))


def _thermal_stage(manifest: dict, cfg: dict, *, voxel_m: float, projection_cfg: dict,
                   sensor_origins: dict) -> ModalityStage:
    from fusion.thermal.mapping import ThermalMapper
    impl = ThermalMapper(manifest, cfg, voxel_m, projection_cfg=projection_cfg)
    return ModalityStage('thermal', impl, scan_method='map_scan', result_keys=('mapped',))


# Configuration section -> factory. A modality appears in the pipeline exactly when its section exists
# and carries `enabled: true`; the acoustic arrays are configured but have no synthesizer, so they have
# no entry here and the pipeline never asks for one.
MODALITY_STAGE_FACTORIES = {
    'rgb_colour': _rgb_stage,
    'thermal': _thermal_stage,
}


def build_stages(manifest: dict, fusion_cfg: dict, *, voxel_m: float,
                 sensor_origins: dict) -> list[ModalityStage]:
    """Every enabled voxel modality stage, in registry order.

    The shared projection geometry is passed to each; a stage resolves it with its OWN overrides and is
    never handed another modality's block (2026-12-19, when the thermal projection silently followed
    whatever the RGB colouring was set to).
    """
    projection = fusion_cfg['projection']
    stages = []
    for name, factory in MODALITY_STAGE_FACTORIES.items():
        cfg = fusion_cfg.get(name) or {}
        if not cfg.get('enabled'):
            continue
        stages.append(factory(manifest, cfg, voxel_m=voxel_m, projection_cfg=projection,
                              sensor_origins=sensor_origins))
    return stages


class StageRunner:
    """Runs one stage for one scan under the shared failure policy, reporting to an observer.

    `errors` counts the failures of each stage by name; the pipeline surfaces it in the modality's
    cloud summary (`colour_errors`, `thermal_errors`), which is how a reader tells "nothing was mapped"
    apart from "mapping kept failing".
    """

    def __init__(self, observer: StageObserver | None = None):
        self.observer = observer if observer is not None else NullObserver()
        self.errors: dict[str, int] = {}

    def run(self, stage: ModalityStage, stream: str, xyz, times, displacement, v_est: float,
            model_xyz, *, t_end: float) -> dict:
        """One stage, one scan. Never raises: a failure is logged, counted and returned as the result."""
        self.observer.stage_started(stage.name)
        t0 = time.perf_counter()
        try:
            result = stage.process_scan(stream, xyz, times, displacement, v_est, model_xyz)
        except Exception as exc:  # noqa: BLE001 - a modality failure must never drop LiDAR geometry/tracking
            self.errors[stage.name] = self.errors.get(stage.name, 0) + 1
            self.observer.stage_finished(stage.name, time.perf_counter() - t0, failed=True)
            logger.warning('%s failed on %s scan t_end=%.6f; emitting geometry without it',
                           stage.name, stream, float(t_end), exc_info=True)
            return stage.empty_result(len(xyz), f'{type(exc).__name__}: {exc}')
        self.observer.stage_finished(stage.name, time.perf_counter() - t0)
        return result

    def count_error(self, name: str) -> int:
        """Record one failure outside `run` (a frame buffered badly, a cloud lookup that failed)."""
        self.errors[name] = self.errors.get(name, 0) + 1
        return self.errors[name]
