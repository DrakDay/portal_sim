"""Export frozen cart geometry/materials for Isaac-free evaluation; never reads run truth.

Requires CPU OpenUSD (pxr), numpy and Pillow, but no SimulationApp or GPU.
python tools/export_colour_reference.py --output <temporary reference.npz>
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from portal_core.config import load_config


def export(asset: Path, output: Path) -> None:
    from pxr import Usd, UsdGeom, UsdShade

    stage = Usd.Stage.Open(str(asset))
    cache = UsdGeom.XformCache()
    triangles, uvs, parts, materials = [], [], [], []
    images, colours, material_ids, hashes = {}, [], {}, {}
    hashes[str(asset.resolve())] = hashlib.sha256(asset.read_bytes()).hexdigest()

    def material_id(material):
        key = str(material.GetPath())
        if key in material_ids:
            return material_ids[key]
        shader = material.ComputeSurfaceSource()[0]
        if shader.GetIdAttr().Get() != 'UsdPreviewSurface':
            raise ValueError(f'{key}: expected UsdPreviewSurface')
        diffuse = shader.GetInput('diffuseColor')
        mid = len(colours)
        connection = diffuse.GetConnectedSource()
        if connection:
            texture = UsdShade.Shader(connection[0])
            if texture.GetIdAttr().Get() != 'UsdUVTexture':
                raise ValueError(f'{key}: unsupported diffuse texture graph')
            if texture.GetInput('sourceColorSpace').Get() != 'sRGB':
                raise ValueError(f'{key}: expected explicit sRGB texture')
            for name in ('scale', 'bias', 'wrapS', 'wrapT'):
                inp = texture.GetInput(name)
                if inp and inp.GetAttr().HasAuthoredValueOpinion():
                    raise ValueError(f'{key}: unsupported authored texture {name}')
            file = texture.GetInput('file').Get()
            path = Path(file.resolvedPath or asset.parent / file.path)
            with Image.open(path) as image:
                images[f'texture_{mid}'] = np.asarray(image.convert('RGB'))
            hashes[str(path.resolve())] = hashlib.sha256(path.read_bytes()).hexdigest()
            colours.append([0., 0., 0.])  # texture is the complete diffuse colour, not a multiplier
        else:
            value = diffuse.Get()
            if value is None:
                raise ValueError(f'{key}: missing diffuseColor')
            colours.append(list(value))  # USD constants are linear RGB
        material_ids[key] = mid
        return mid

    for prim in stage.Traverse():
        if prim.IsA(UsdGeom.Gprim) and not prim.IsA(UsdGeom.Mesh):
            raise ValueError(f'{prim.GetPath()}: reference requires mesh geometry')
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(prim)
        points = np.asarray(mesh.GetPointsAttr().Get(), dtype=float)
        transform = np.asarray(cache.GetLocalToWorldTransform(prim))
        points = (np.column_stack([points, np.ones(len(points))]) @ transform)[:, :3]
        counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
        pv = UsdGeom.PrimvarsAPI(mesh).GetPrimvar('st')
        st = np.asarray(pv.ComputeFlattened()) if pv else None
        interpolation = str(pv.GetInterpolation()) if pv else None
        bound = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
        face_material = np.full(len(counts), material_id(bound))
        for subset in UsdGeom.Subset.GetAllGeomSubsets(mesh):
            mat = UsdShade.MaterialBindingAPI(subset.GetPrim()).ComputeBoundMaterial()[0]
            if mat:
                face_material[np.asarray(subset.GetIndicesAttr().Get(), dtype=int)] = material_id(mat)
        start = 0
        for face, count in enumerate(counts):
            ids = indices[start:start + count]
            if st is None:
                face_uv = np.zeros((count, 2))
            elif interpolation == 'faceVarying':
                face_uv = st[start:start + count]
            elif interpolation in ('vertex', 'varying'):
                face_uv = st[ids]
            else:
                raise ValueError(f'{prim.GetPath()}: unsupported UV interpolation {interpolation}')
            # Frozen asset polygons are convex; deterministic fan triangulation.
            for j in range(1, count - 1):
                fan = [0, j, j + 1]
                triangles.append(points[ids[fan]])
                uvs.append(face_uv[fan])
                parts.append(str(prim.GetPath()))
                materials.append(face_material[face])
            start += count
    output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output, triangles=triangles, uv=uvs, parts=parts,
                        materials=materials, linear_colours=colours,
                        metadata=json.dumps(dict(source_hashes=hashes, material_ids=material_ids,
                                                 asset_sha256=hashes[str(asset.resolve())],
                                                 reference='USD diffuse albedo; texture RGB assumed sRGB')),
                        **images)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output', required=True, type=Path)
    args = ap.parse_args()
    cfg = load_config()
    export(ROOT / cfg.as_dict()['portal']['cart']['asset'], args.output)


if __name__ == '__main__':
    main()
