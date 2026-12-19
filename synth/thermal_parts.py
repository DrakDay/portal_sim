"""Per-prim temperature and emissivity for thermal synthesis (config/sensors/temperatures.yaml + injected faults).

Generation side only (truth): sim/ thermal capture and synth/ use it; fusion/ and backend/ never import synth.
"""
from __future__ import annotations

from dataclasses import dataclass
from fnmatch import fnmatchcase

import numpy as np


@dataclass(frozen=True)
class PartState:
    part: str            # rule name (bearing, wheel, ..., background)
    temperature_c: float
    emissivity: float
    fault: str | None     # fault type that raised this prim, if any


def fault_patterns(temperatures: dict, defect: dict) -> list[str]:
    """Cart-relative prim patterns a defect heats (temperatures.yaml faults.<type>.parts with axle/side filled in)."""
    spec = temperatures['faults'][defect['type']]
    return [p.format(axle=int(defect['axle']), side=defect['side']) for p in spec['parts']]


def check_defect(temperatures: dict, defect: dict, n_axles: int) -> None:
    lo, hi = temperatures['faults'][defect['type']]['delta_c']
    if not lo <= float(defect['delta_c']) <= hi:
        raise ValueError(f"{defect['type']}: delta_c {defect['delta_c']} outside [{lo}, {hi}]")
    if not 1 <= int(defect['axle']) <= n_axles:
        raise ValueError(f"{defect['type']}: axle {defect['axle']} outside 1..{n_axles}")


def resolve(path: str, temperatures: dict, scene_paths: dict, defects=()) -> PartState:
    """State of one prim path ('' = no prim: 3DGS / unlabelled pixel)."""
    cart_root = scene_paths['cart_component'].rstrip('/') + '/'
    if path.startswith(cart_root):
        rel = path[len(cart_root):]
        rule = next(r for r in temperatures['cart_parts'] if any(fnmatchcase(rel, m) for m in r['match']))
        t, fault = float(rule['normal_c']), None
        for d in defects:
            if any(fnmatchcase(rel, p) for p in fault_patterns(temperatures, d)):
                t, fault = t + float(d['delta_c']), d['type']
        return PartState(rule['name'], t, float(rule['emissivity']), fault)
    for rule in temperatures['static_parts']:
        root = scene_paths[rule['scene_path']].rstrip('/')
        if not (path == root or path.startswith(root + '/')):
            continue
        # A rule with suffixes covers only the named meshes of that subtree: the unified room asset holds
        # the rails (bare steel) and the portal frame (painted) as meshes beside the walls, and their
        # emissivities differ. Their depth below the scene path belongs to the asset, so match a whole
        # path component. Rules are tried in order, so these precede the plain rule on the same subtree.
        suffixes = rule.get('suffixes')
        if suffixes is not None and not (set(path.split('/')) & set(suffixes)):
            continue
        return PartState(rule['name'], float(rule['normal_c']), float(rule['emissivity']), None)
    bg = temperatures['background']
    return PartState('background', float(bg['normal_c']), float(bg['emissivity']), None)


def apparent_temperature_c(t_c, emissivity, reflected_c) -> np.ndarray:
    """Broadband apparent temperature: T_app^4 = e T^4 + (1 - e) T_refl^4 (kelvin). Simplified model (no band
    integration, no multiple reflections, no atmosphere); documented in the manifest."""
    k = 273.15
    t = np.asarray(t_c, dtype=np.float64) + k
    e = np.asarray(emissivity, dtype=np.float64)
    tr = float(reflected_c) + k
    return (e * t ** 4 + (1.0 - e) * tr ** 4) ** 0.25 - k


def reflected_temperature_c(temperatures: dict) -> float:
    """Reflected (surroundings) temperature of the apparent-temperature model: the lab ambient (simplification)."""
    return float(temperatures['ambient_c'])
