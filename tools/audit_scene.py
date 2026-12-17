"""Verify final stage composition, topology, source integrity and external textures.

Run:  & "$env:ISAAC_SIM_DIR\\python.bat" tools\\audit_scene.py      -> reports/scene_audit.json (exit 1 on failure)
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class AuditError(RuntimeError):
    """The scene violates an audited invariant."""


def require(ok: bool, message: str) -> None:
    if not ok:
        raise AuditError(message)


def audit(app_config, out: Path) -> None:
    import numpy as np
    from pxr import Usd, UsdGeom

    from portal_core.config import read_json
    from sim.scene_builder.environment import gaussians
    from sim.scene_builder.checks import check_single_mesh_cart
    from sim.scene_builder.authoring.usd_prims import SIDES
    from sim.scene_builder.authoring.prim_paths import ScenePaths

    cfg = app_config.as_dict()
    paths = ScenePaths.from_config(cfg['scene']['paths'])
    scene_path = ROOT / cfg['scene']['output']
    source_dir = ROOT / cfg['lab_room']['source']['dir']
    lab = cfg['lab_room']
    gaussians.ensure_derived(ROOT, lab, resources=app_config.resources,
                           signature_lab=app_config.as_dict(resolve_paths=False)['lab_room'])
    stage = Usd.Stage.Open(str(scene_path))
    cart = stage.GetPrimAtPath(paths.cart)
    check_single_mesh_cart(stage, paths)
    require(not stage.GetPrimAtPath(paths.world).GetVariantSets().HasVariantSet('render_pass'),
            f'{paths.world}: legacy render_pass variant set present')
    cm = cfg['cart_model']
    for n, x in enumerate(cm['axle']['x'], 1):
        for side, sign in SIDES:
            p = stage.GetPrimAtPath(f'{paths.cart_component}/wheel_{n}_{side}')
            expected = [x, sign * cm['wheel']['center_y'], cm['wheel']['tread_radius']]
            actual = np.asarray(p.GetAttribute('xformOp:translate').Get())
            require(np.allclose(actual, expected), f'{p.GetPath()}: wheel attachment origin {actual.tolist()}, expected {expected}')
    meshes, textures = [], []
    for p in Usd.PrimRange(cart):
        if p.IsA(UsdGeom.Gprim):
            require(p.IsA(UsdGeom.Mesh), f'{p.GetPath()}: cart geometry must be a Mesh, got {p.GetTypeName()}')
        if p.IsA(UsdGeom.Mesh):
            m = UsdGeom.Mesh(p)
            pts = np.asarray(m.GetPointsAttr().Get())
            ids = np.asarray(m.GetFaceVertexIndicesAttr().Get())
            counts = np.asarray(m.GetFaceVertexCountsAttr().Get())
            require(np.isfinite(pts).all() and counts.sum() == len(ids) and ids.min() >= 0 and ids.max() < len(pts),
                    f'{p.GetPath()}: invalid mesh topology ({len(pts)} points, {len(ids)} indices, {int(counts.sum())} counted)')
            meshes.append(str(p.GetPath()))
        a = p.GetAttribute('inputs:file')
        if a and a.Get():
            require(bool(a.Get().resolvedPath) and Path(a.Get().resolvedPath).exists(), f'{p.GetPath()}: unresolved texture {a.Get()}')
            textures.append(a.Get().resolvedPath)
    asset = Usd.Stage.Open(str(ROOT / cfg['portal']['cart']['asset']))
    require(bool(asset.GetDefaultPrim()), f"{cfg['portal']['cart']['asset']}: no default prim")
    for p in asset.Traverse():
        a = p.GetAttribute('inputs:file')
        if a and a.Get():
            require(Path(a.Get().resolvedPath).exists(), f'{p.GetPath()}: standalone asset texture does not resolve: {a.Get()}')
    manifest = read_json(source_dir / 'manifest.json')
    splat_file = lab['source']['gaussians']
    source = gaussians.sha256(source_dir / splat_file)
    recorded = manifest['files'][splat_file]['sha256']
    require(source == recorded, f'{source_dir / splat_file}: sha256 {source} differs from manifest {recorded}')
    frames = [str(p.GetAttribute('portal_sim:frame_id').Get()) for p in stage.Traverse() if p.HasAttribute('portal_sim:frame_id')]
    configured = [i['frame'] for i in cfg['sensors']['instances']]
    require(sorted(frames) == sorted(configured), f'sensor frames {sorted(frames)}, expected sensors.instances {sorted(configured)}')
    result = dict(passed=True, stage_sha256=gaussians.sha256(scene_path), source_sha256=source,
                  mesh_count=len(meshes), meshes=meshes, texture_bindings=len(textures), standalone_asset_resolves=True,
                  variant_sets=stage.GetPrimAtPath(paths.world).GetVariantSets().GetNames(), sensor_frames=frames)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps({k: v for k, v in result.items() if k != 'meshes'}, indent=2), flush=True)
    print(f'Audit only. {len(configured)} configured sensor streams NOT CAPTURED.')


def main() -> int:
    sys.path.insert(0, str(ROOT))
    from portal_core.config import load_config
    from sim import runtime

    app_config = load_config()
    out = app_config.resources.project_output('reports/scene_audit.json')
    app = runtime.start_app()
    return runtime.run_and_close(app, lambda: audit(app_config, out))


if __name__ == '__main__':
    sys.exit(main())
