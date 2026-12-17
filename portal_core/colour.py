"""The sRGB transfer function (IEC 61966-2-1), in one place because two sides of the project must agree.

The cart appearance is baked in linear light and written out as sRGB textures (sim/scene_builder/cart/refinement.py);
the colour evaluation reads those textures back and compares them with the fused voxel colours
(evaluation/colour_accuracy.py). If the two used different curves the comparison would be meaningless.

Both directions clamp to [0, 1]: a splat radiance or an accumulated colour may land slightly outside it, and the
transfer function is only defined inside. The dtype of the input is kept (np.clip decides it): the cart bake feeds
float32 radiance from the USD splat, and computing it in float64 instead moves a texel across a rounding boundary.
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
