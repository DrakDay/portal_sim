"""The sRGB transfer function (IEC 61966-2-1), shared by the cart bake and the colour evaluation.

The cart appearance is baked in linear light and written as sRGB textures (sim/scene_builder/cart/refinement.py).
evaluation/colour_accuracy.py reads those textures back and compares them with the fused voxel colours, so both must
use the same curve.

Both directions clamp to [0, 1], because the transfer function is only defined there and a splat radiance may land
slightly outside. The dtype of the input is kept (np.clip decides it): the cart bake feeds float32 radiance, and
computing it in float64 moves a texel across a rounding boundary.
"""
from __future__ import annotations

import numpy as np


def srgb_to_linear(rgb):
    """Display sRGB in [0,1] -> linear light."""
    c = np.clip(rgb, 0, 1)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def linear_to_srgb(rgb):
    """Linear light -> display sRGB in [0,1]."""
    c = np.clip(rgb, 0, 1)
    return np.where(c <= 0.0031308, 12.92 * c, 1.055 * c ** (1 / 2.4) - 0.055)
