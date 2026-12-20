"""Cart refinement: structural openings, wheel profiles and GS-derived appearance. Needs pxr.

The work moved into three focused modules on 2026-12-20 and this one re-exports them, so
sim/scene_builder/cart/build.py and anything else that imports `refine` is unchanged:

    geometry_refine.py  the structural refinement (truss arms, wheels, fasteners, box -> mesh conversion)
    materials.py        material categories and the GS-derived appearance bake
    splat_baker.py      sampling the cart-only 3DGS splats as anisotropic Gaussians
    uv_atlas.py         the box-projection UV atlas (pure numpy, no pxr)

Source arrays are read only. DC radiance is a colour proxy, not recovered intrinsic reflectance.
"""
from sim.scene_builder.cart.geometry_refine import refine
from sim.scene_builder.cart.materials import apply_appearance, material_category
from sim.scene_builder.cart.splat_baker import SplatField, cart_frame_points
from sim.scene_builder.cart.uv_atlas import build_atlas

__all__ = ['SplatField', 'apply_appearance', 'build_atlas', 'cart_frame_points', 'material_category', 'refine']
