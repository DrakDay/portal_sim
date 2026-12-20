"""Material categories and the GS-derived appearance bake of the cart. Needs pxr.

Split out of sim/scene_builder/cart/refinement.py (2026-12-20). The bake writes one texture per textured
mesh under assets/subjects/rail_cart/textures/ plus appearance.json; the base albedo stays photo-calibrated
and the 3DGS DC colour only modulates it relative to the per-category median, so baked lab lighting cannot
shift a whole part.
"""
import json
import numpy as np
from pxr import Usd, UsdGeom, UsdShade, Gf, Sdf, Vt

from portal_core.colour import linear_to_srgb
from sim.scene_builder.cart.splat_baker import SplatField, cart_frame_points
from sim.scene_builder.cart.uv_atlas import build_atlas


def material_category(path):
    """Material category from the component path (order matters: collars/nuts before the generic rules)."""
    if 'collar' in path or ('bearing_' in path and ('fastener' in path or 'washer' in path)): return 'nut'
    if 'top_button' in path and 'base' not in path: return 'button'
    if 'top_button_base' in path: return 'nut'
    if 'fastener' in path or 'knob' in path: return 'fastener'
    if '/wheel_' in path: return 'wheel'
    if 'axle_' in path: return 'steel'
    if 'electronics' in path: return 'green'
    if 'bolster_top' in path: return 'cover'
    return 'paint'

def apply_appearance(stage,cfg,root,*,cart_root,splat_path,resources):
    from PIL import Image
    from scipy.ndimage import distance_transform_edt
    c=cfg['reconstruction']; settings=c['appearance']; bake=settings['bake']
    textured=settings['textured_categories']
    field=SplatField(splat_path,bake) if textured else None
    texdir=resources.writable('assets/subjects/rail_cart/textures'); texdir.mkdir(parents=True,exist_ok=True)
    for old in texdir.glob('*.png'): old.unlink()          # generated output only; no stale textures
    UsdGeom.Scope.Define(stage,root+'/Looks')
    stats={}; pending=[]; materials={}
    # Modelled details (screws, nuts, button, axle...) already carry their own colour: texels within
    # their bounds + margin fall back to the base albedo so the GS colour is not baked in twice (halos).
    details=[]
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.IsA(UsdGeom.Mesh) and material_category(str(prim.GetPath())) not in textured:
            pts=cart_frame_points(stage,prim,cart_root)
            details.append((pts.min(0)-bake['detail_margin'],pts.max(0)+bake['detail_margin']))
    def near_detail(p):
        hit=np.zeros(len(p),bool)
        for lo,hi in details: hit|=((p>=lo)&(p<=hi)).all(1)
        return hit
    for prim in list(Usd.PrimRange(stage.GetPrimAtPath(root))):
        if not prim.IsA(UsdGeom.Gprim): continue
        name=prim.GetName(); full=str(prim.GetPath())
        category=material_category(full)
        material=settings['materials'][category]
        matpath=root+'/Looks/'+full.removeprefix(root+'/').replace('/','_')
        mat=UsdShade.Material.Define(stage,matpath)
        shader=UsdShade.Shader.Define(stage,matpath+'/Shader'); shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*material['color']))
        shader.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(material['metallic'])
        shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(material['roughness'])
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat); materials[full]=mat
        if category not in textured or not prim.IsA(UsdGeom.Mesh):
            stats[full]={'category':category,'texture':None}; continue
        mesh_=UsdGeom.Mesh(prim); points=cart_frame_points(stage,prim,cart_root)
        st,spos,snorm,filled,info=build_atlas(points,list(mesh_.GetFaceVertexCountsAttr().Get()),
                                              list(mesh_.GetFaceVertexIndicesAttr().Get()),bake)
        gs,weight=field.sample(spos[filled],snorm[filled])
        weight[near_detail(spos[filled])]=0
        pending.append(dict(prim=prim,full=full,matpath=matpath,shader=shader,category=category,st=st,
                            filled=filled,gs=gs,conf=np.clip(weight/bake['coverage_full'],0,1),info=info))
    # Per-category GS reference colour: textures carry the GS variation *relative* to it, so the
    # photo-calibrated base albedo stays the mean and baked lab lighting cannot shift the whole part.
    reference={}
    for cat in sorted({p['category'] for p in pending}):       # sorted: reproducible appearance.json
        g=np.concatenate([p['gs'][p['conf']>=bake['reference_min_confidence']] for p in pending if p['category']==cat])
        reference[cat]=np.median(g,axis=0) if len(g) else None
    for p in pending:
        base=np.asarray(settings['materials'][p['category']]['color'],float)
        ref=reference[p['category']]
        if ref is None: ratio=np.ones_like(p['gs'])
        elif p['category'] in bake['luminance_ratio_categories']:   # one scalar per texel: stable for saturated parts (red wheel G/B ~ 0)
            luma=np.asarray(bake['luminance_weights'])
            ratio=np.repeat(np.clip((p['gs']@luma)/max(ref@luma,1e-4),*bake['ratio_range'])[:,None],3,1)
        else: ratio=np.clip(p['gs']/np.maximum(ref,1e-4),*bake['ratio_range'])
        ratio=1+bake['strength']*p['conf'][:,None]*(ratio-1)
        H,W=p['filled'].shape; img=np.zeros((H,W,3))
        img[p['filled']]=np.clip(base*ratio,0,1)
        _,(iy,ix)=distance_transform_edt(~p['filled'],return_indices=True)   # bleed into padding
        img=img[iy,ix]
        filename=p['matpath'].rsplit('/',1)[1]+'.png'
        Image.fromarray((linear_to_srgb(img)*255+.5).astype('uint8')).save(resources.writable(texdir / filename))
        UsdGeom.PrimvarsAPI(p['prim']).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.faceVarying).Set(Vt.Vec2fArray.FromNumpy(p['st']))
        reader=UsdShade.Shader.Define(stage,p['matpath']+'/UV'); reader.CreateIdAttr('UsdPrimvarReader_float2')
        reader.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st')
        tex=UsdShade.Shader.Define(stage,p['matpath']+'/Texture'); tex.CreateIdAttr('UsdUVTexture')
        tex.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath('./cart/textures/'+filename))
        tex.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB')
        tex.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(),'result')
        p['shader'].GetInput('diffuseColor').ConnectToSource(tex.ConnectableAPI(),'rgb')
        stats[p['full']]={'category':p['category'],'texture':filename,**p['info'],
                          'texels':int(p['filled'].sum()),'covered_fraction':float((p['conf']>=bake['reference_min_confidence']).mean())}
    # Tread subset: the wheel's own baked material when the wheel is textured, else the uniform tread finish.
    mat=UsdShade.Material.Define(stage,root+'/Looks/tread'); sh=UsdShade.Shader.Define(stage,root+'/Looks/tread/Shader'); sh.CreateIdAttr('UsdPreviewSurface')
    for key,value in settings['materials']['tread'].items():
        key='diffuseColor' if key=='color' else key
        sh.CreateInput(key,Sdf.ValueTypeNames.Color3f if isinstance(value,list) else Sdf.ValueTypeNames.Float).Set(Gf.Vec3f(*value) if isinstance(value,list) else value)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface')
    for prim in stage.Traverse():
        if prim.GetName()=='tread' and prim.IsA(UsdGeom.Subset):
            owner=str(prim.GetParent().GetPath())
            baked=stats.get(owner,{}).get('texture')
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(materials[owner] if baked else mat)
    resources.writable('assets/subjects/rail_cart/appearance.json').write_text(json.dumps({
        'method':'photo-calibrated base albedo per category (2026-12-11); for appearance.textured_categories the base is '
                 'modulated by 3DGS DC colour relative to the category median, sampled as opacity-weighted anisotropic '
                 'Gaussians on a box-projection UV atlas (face-varying st). DC radiance is a colour proxy, not reflectance.',
        'reference_linear':{k:(None if v is None else v.round(4).tolist()) for k,v in reference.items()},
        'parts':stats},indent=2),newline='\n')
