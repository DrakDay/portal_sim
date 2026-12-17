"""A cart model and scans to register against it (fusion/compute)."""
from __future__ import annotations

import numpy as np

from fusion.lidar.accumulation import CartAccumulator


DELTAS = np.arange(-0.05, 0.05 + 0.00125, 0.0025)


def model_and_scans(seed: int):
    rng = np.random.default_rng(seed)
    acc = CartAccumulator(0.01, 2)
    for i in range(6):
        acc.add(rng.uniform([-0.4, -0.45, 0.0], [0.4, 0.45, 0.3], (3000, 3)), rng.uniform(0, 0.02, 3000), i % 2)
    scans = []
    for _ in range(8):
        n = int(rng.integers(1, 6000))
        scans.append((rng.uniform([-0.6, -0.6, -0.1], [0.6, 0.6, 0.45], (n, 3)), rng.uniform(-0.05, 0.05, n)))
    return acc, scans
