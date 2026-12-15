"""Fault batch plan (decision D9): one fault per pass, side / axle / overheat drawn from a seeded generator.

Pure (numpy only). config/temperatures.yaml `batch` and `faults`; each pass gets its own runtime seed (recorded), so
sensor noise differs between passes and the whole batch is reproducible from (base seed, config).
"""
from __future__ import annotations

import numpy as np

DELTA_DECIMALS = 1


def plan_batch(batch: dict, faults: dict, seed: int) -> list[dict]:
    """batch: temperatures.batch; faults: temperatures.faults; seed: base seed (runtime.seed).

    Returns `passes` entries per fault type (in batch.types order), then `healthy_passes` entries without a fault.
    Entry: index, scenario, defect (dict for sim/capture.py --defect, or None), seed (runtime seed of that pass)."""
    rng = np.random.default_rng(int(seed))
    out = []
    for kind in batch['types']:
        lo, hi = (float(v) for v in faults[kind]['delta_c'])
        for _ in range(int(batch['passes'])):
            out.append(dict(scenario=kind, defect=dict(
                type=kind, axle=int(rng.choice(batch['axles'])), side=str(rng.choice(batch['sides'])),
                delta_c=round(float(rng.uniform(lo, hi)), DELTA_DECIMALS))))
    out += [dict(scenario='healthy', defect=None) for _ in range(int(batch['healthy_passes']))]
    for k, e in enumerate(out):
        e.update(index=k, seed=int(seed) + 1 + k)
    return out


def defect_arg(defect: dict) -> str:
    """sim/capture.py --defect TYPE:AXLE:SIDE:DELTA_C."""
    return f"{defect['type']}:{defect['axle']}:{defect['side']}:{defect['delta_c']:g}"
