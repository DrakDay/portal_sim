"""Edit the lab-room 3DGS (NuRec ParticleField3DGaussianSplat) without touching the source file.

Two derived files, both driven by config/lab_room.yaml:
  * hollow_cart.output  - the room with the cart Gaussians removed (room coordinates)
  * cart_display.output - only the cart Gaussians, positions moved to the cart-local origin
                          (= registration.origin_in_room + [cart_x_in_portal_frame, 0, 0])

Each output gets a .json sidecar holding the source sha256 and the selection parameters; `ensure_derived()`
rebuilds an output only when it is missing or its sidecar no longer matches (pass force=True to always rebuild).
Needs pxr, i.e. run inside Isaac Sim's python (sim/scene.py calls this after SimulationApp has started).
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, Vt
if __package__:
    from sim.scene_builder.environment.signatures import gaussian_signatures, gaussian_source
    from sim.scene_builder.authoring.prim_paths import SPLAT_CHILD
else:
    from asset_signatures import gaussian_signatures, gaussian_source
    from usd_paths import SPLAT_CHILD

SH_C0 = 0.28209479177387814          # SH band-0 constant: DC colour = 0.5 + SH_C0 * coeff
SH_ATTR = "radiance:sphericalHarmonicsCoefficients"


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def select_cart(pos: np.ndarray, sh_dc: np.ndarray, hollow_cfg: dict) -> np.ndarray:
    """pos (N,3) room coords, sh_dc (N,3) SH band-0 coeffs -> bool mask of cart Gaussians."""
    rgb = np.clip(0.5 + SH_C0 * sh_dc, 0, 1)
    sel = np.zeros(len(pos), bool)
    for b in hollow_cfg["boxes"]:
        lo, hi = np.array(b["min"]), np.array(b["max"])
        inside = np.all((pos >= lo) & (pos <= hi), axis=1)
        for y0, y1 in b.get("keep_y_bands", []):
            inside &= ~((pos[:, 1] >= y0) & (pos[:, 1] <= y1))
        if b.get("only_color"):
            c = hollow_cfg["colors"][b["only_color"]]
            inside &= (rgb[:, 0] >= c["r_min"]) & (rgb[:, 1] <= c["g_max"]) & (rgb[:, 2] <= c["b_max"])
        print(f"    box {b['name']}: {int(inside.sum())} Gaussians")
        sel |= inside
    return sel


def _open_copy(src: Path, dst: Path):
    """Copy the source layer into a fresh layer at dst (reusing an already-open layer handle if any)."""
    dst.parent.mkdir(parents=True, exist_ok=True)
    src_layer = Sdf.Layer.FindOrOpen(str(src))
    dst_layer = Sdf.Layer.Find(str(dst))
    if dst_layer is None:
        if dst.exists():
            dst.unlink()
        dst_layer = Sdf.Layer.CreateNew(str(dst))
    else:
        dst_layer.Clear()
    dst_layer.TransferContent(src_layer)
    stage = Usd.Stage.Open(dst_layer)
    prim = stage.GetDefaultPrim().GetChild(SPLAT_CHILD)
    if not prim:
        raise RuntimeError(f"{src}: no '{SPLAT_CHILD}' child under the default prim")
    return dst_layer, stage, prim


def _filter_particles(prim, keep: np.ndarray, offset: np.ndarray | None = None) -> np.ndarray:
    """Keep the particles in `keep` for every per-particle array (N or N*k long). Returns new positions."""
    n_all = len(keep)
    for a in prim.GetAttributes():
        if not a.HasAuthoredValue():
            continue
        v = a.Get()
        if not hasattr(v, "__len__") or isinstance(v, str) or len(v) == 0:
            continue
        n = len(v)
        if n == n_all:
            arr = np.asarray(v)[keep]
            if a.GetName() == "positions" and offset is not None:
                arr = (arr - offset).astype(np.float32)
            a.Set(type(v).FromNumpy(arr))
        elif n % n_all == 0:
            k = n // n_all
            arr = np.asarray(v).reshape(n_all, k, -1)[keep]
            a.Set(type(v).FromNumpy(arr.reshape(-1, arr.shape[-1])))
    pos = np.asarray(prim.GetAttribute("positions").Get())
    prim.GetAttribute("extent").Set(Vt.Vec3fArray([Gf.Vec3f(*pos.min(0).tolist()), Gf.Vec3f(*pos.max(0).tolist())]))
    return pos


def _read(prim):
    pos = np.asarray(prim.GetAttribute("positions").Get(), dtype=np.float32)
    sh = np.asarray(prim.GetAttribute(SH_ATTR).Get(), dtype=np.float32).reshape(len(pos), -1, 3)[:, 0, :]
    return pos, sh


def cart_origin_in_room(lab: dict) -> np.ndarray:
    reg = lab["registration"]
    return np.array(reg["origin_in_room"], float) + np.array([reg["cart_x_in_portal_frame"], 0.0, 0.0])


def ensure_derived(root: Path, lab: dict, force: bool = False, *, resources=None, signature_lab: dict | None = None) -> dict:
    """Make sure both derived gs files exist and match config/lab_room.yaml. Returns a summary dict.

    lab holds resolved paths for file IO; signature_lab (Config.as_dict(resolve_paths=False)) holds the paths as
    written in YAML, so the cache signature does not depend on the configured asset roots.
    """
    sig_lab = lab if signature_lab is None else signature_lab
    src = root / lab["source"]["dir"] / lab["source"]["gaussians"]
    src_hash = sha256(src)
    origin = cart_origin_in_room(lab)
    jobs = {
        "hollow": dict(dst=root / lab["hollow_cart"]["output"], offset=None),
        "cart_only": dict(dst=root / lab["cart_display"]["output"], offset=origin),
    }
    jobs['cleaned'] = dict(dst=root / lab['background_cleanup']['output'], offset=None)
    source = gaussian_source(root, sig_lab)
    expected = gaussian_signatures(sig_lab, source, src_hash, origin.round(6).tolist())
    summary = {}
    for kind, job in jobs.items():
        dst, side = job["dst"], job["dst"].with_suffix(".json")
        if resources is not None:
            resources.writable(dst)
            resources.writable(side)
        if not force and dst.exists() and side.exists():
            old = json.loads(side.read_text(encoding="utf-8"))
            if {k: old.get(k) for k in expected[kind]} == expected[kind]:
                print(f"  gs {kind}: up to date ({(dst.relative_to(root) if dst.is_relative_to(root) else dst)}, {old['count']} Gaussians)")
                summary[kind] = old
                continue
        if src.resolve() == dst.resolve():
            raise ValueError(f"refusing to overwrite the source splat {src} (lab_room {kind} output)")
        print(f"  gs {kind}: building {(dst.relative_to(root) if dst.is_relative_to(root) else dst)}")
        layer, _stage, prim = _open_copy(src, dst)   # keep the stage alive while editing prim
        pos, sh = _read(prim)
        cart = select_cart(pos, sh, lab["hollow_cart"])
        keep = ~cart if kind in ('hollow', 'cleaned') else cart
        if kind == 'cleaned':
            keep &= ~select_cart(pos, sh, lab['background_cleanup'])
        newpos = _filter_particles(prim, keep, job["offset"])
        layer.customLayerData = {
            "portal_sim:derived_from": expected[kind]["source"],
            "portal_sim:edit": ("cart and replaced rig Gaussians removed (config/lab_room.yaml)" if kind == "cleaned"
                                else "cart Gaussians removed (config/lab_room.yaml hollow_cart)" if kind == "hollow"
                                else "cart-only Gaussians, positions relative to the cart-local origin"),
            "portal_sim:generator": "sim/scene_builder/environment/gaussians.py",
        }
        layer.Save()
        if sha256(src) != src_hash:
            raise RuntimeError("source splat changed while editing!")
        rec = dict(expected[kind], output=str((dst.relative_to(root) if dst.is_relative_to(root) else dst)).replace("\\", "/"), count=int(keep.sum()),
                   source_count=int(len(pos)), extent=[newpos.min(0).round(4).tolist(), newpos.max(0).round(4).tolist()])
        side.write_text(json.dumps(rec, indent=2), encoding="utf-8")
        print(f"    kept {rec['count']} of {len(pos)}; {dst.stat().st_size / 1e6:.1f} MB")
        summary[kind] = rec
    return summary
