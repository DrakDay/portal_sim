"""Narrow views of the configuration, built once so every caller passes the same thing.

`fusion/` takes a plain `portal_cfg` mapping rather than the typed section, because it runs on recorded
passes and must not depend on the schema that produced them. Each caller used to assemble that mapping
by hand, and they disagreed: `tools/run_fusion.py` and `backend/__main__.py` included the cart's
`length_x`, while `tools/bench_fusion.py` and `evaluation/icp_benchmark.py` did not. Object segmentation
identifies the cart by its measured envelope and needs all three dimensions, so both of those raised

    KeyError: portal.cart is missing ['length_x']

on every run (reproduced 2026-12-20 on pass_20261219_224637). The mapping is built here now, so adding a
field to what fusion needs is one edit and cannot reach three of four callers.
"""
from __future__ import annotations

from collections.abc import Mapping

# What fusion/lidar/segmentation.py requires of portal.cart. Named here so the one place that builds the
# mapping and the test that checks it agree, and so adding a dimension is a single edit.
FUSION_CART_KEYS = ('width_y', 'height', 'length_x')
FUSION_ENVELOPE_KEYS = ('lateral_tolerance', 'vertical_tolerance')


def fusion_portal_config(portal: Mapping) -> dict:
    """The portal geometry `fusion/` reads: the cart's measured envelope and the clearance tolerances.

    Takes the resolved `cfg['portal']` mapping, which is what every caller has, and returns plain floats
    in a plain mapping matching what a manifest carries -- so fusion code is identical whether it runs
    live or replays a recording.
    """
    cart, envelope = portal['cart'], portal['envelope']
    missing = [k for k in FUSION_CART_KEYS if k not in cart]
    if missing:
        raise KeyError(f'portal.cart is missing {missing}')
    return dict(
        cart={k: float(cart[k]) for k in FUSION_CART_KEYS},
        envelope={k: float(envelope[k]) for k in FUSION_ENVELOPE_KEYS},
    )
