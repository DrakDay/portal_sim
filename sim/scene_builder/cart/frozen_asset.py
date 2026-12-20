"""Frozen cart asset bookkeeping: drift signature and component path. Pure (no pxr), testable without Isaac Sim.

The signature is stored in the frozen asset (portal_sim:cart_sources) by --rebuild-cart; a normal build compares it
with the current inputs and warns when the frozen cart is stale.
"""
from __future__ import annotations

import json
from collections.abc import Callable
from pathlib import Path
from portal_core.provenance import SHORT, data_sha256, file_sha256

# Code that generates the cart: signature key -> repository-relative file. The keys are the identifiers recorded in
# the frozen asset (portal_sim:cart_sources); they name the generator files, not their current location. So
# 'cart_refinement.py' keeps its key although refinement.py became a re-export shim on 2026-12-20, and the three
# modules the refinement work moved into are listed beside it: every file that can change the generated cart has
# to be in here, or a change to it would silently leave the frozen asset looking current.
CART_SOURCE_FILES = {'cart_refinement.py': 'sim/scene_builder/cart/refinement.py',
                     'cart_geometry_refine.py': 'sim/scene_builder/cart/geometry_refine.py',
                     'cart_materials.py': 'sim/scene_builder/cart/materials.py',
                     'cart_splat_baker.py': 'sim/scene_builder/cart/splat_baker.py',
                     'cart_uv_atlas.py': 'sim/scene_builder/cart/uv_atlas.py',
                     'scene/cart.py': 'sim/scene_builder/cart/build.py',
                     'usd_geom.py': 'sim/scene_builder/authoring/usd_prims.py',
                     'geometry.py': 'sim/scene_builder/authoring/geometry.py'}
# scene.display_colors entries written into the cart (build_test_cart and cart_refinement.refine).
CART_COLORS = ('white', 'red', 'steel', 'green')
# Gaussian-signature fields of the cart-only splat sidecar: what selected the splats the textures are baked from.
CART_SPLAT_FIELDS = ('source', 'source_sha256', 'kind', 'hollow_cart', 'colors', 'cart_origin_in_room')
# Frozen asset metadata: prim path of the cart component inside the asset.
COMPONENT_KEY = 'portal_sim:cart_component'


class CartAssetError(RuntimeError):
    """The frozen cart asset cannot be used with the current configuration."""


def cart_inputs(root: Path, cfg: dict) -> dict:
    """Configuration outside cart_model.yaml that shapes the generated cart (cfg: resolved Config.as_dict())."""
    sidecar = (root / cfg['lab_room']['cart_display']['output']).with_suffix('.json')
    splat = json.loads(sidecar.read_text(encoding='utf-8')) if sidecar.is_file() else None
    return dict(colors={name: cfg['scene']['display_colors'][name] for name in CART_COLORS},
                wheel_center_y=cfg['cart_model']['wheel']['center_y'],          # derived from portal.rail.gauge
                cart_splat=None if splat is None else {k: splat.get(k) for k in CART_SPLAT_FIELDS})


def cart_source_hashes(root: Path, cart_model_file: Path, cfg: dict) -> dict:
    """Everything that defines the generated cart: cart_model.yaml, other config inputs, generator code."""
    # Line endings normalised: git checkouts may switch CRLF/LF without changing content.
    files = {'cart_model.yaml': cart_model_file}
    files.update({key: root / rel for key, rel in CART_SOURCE_FILES.items()})
    hashes = {k: file_sha256(p, text=True, length=SHORT) for k, p in files.items()}
    hashes['cart_inputs'] = data_sha256(json.dumps(cart_inputs(root, cfg), sort_keys=True).encode(), length=SHORT)
    return hashes


def frozen_reference_target(asset: str, recorded: str | None, configured: str, has_prim: Callable[[str], bool]) -> str:
    """Prim inside the frozen asset to reference at scene.paths.cart_component.

    recorded: the asset's COMPONENT_KEY (assets frozen before it was recorded use the configured path).
    """
    target = recorded or configured
    if not has_prim(target):
        raise CartAssetError(f'{asset}: no cart component prim {target!r} (scene.paths.cart_component = {configured!r}); '
                             'run sim/scene.py --rebuild-cart to regenerate the frozen cart')
    return target
