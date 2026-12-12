"""Verify final stage composition, topology, source integrity and external textures."""
from pathlib import Path
import json,hashlib,sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'sim'))
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
from pxr import Usd,UsdGeom,UsdSemantics
import numpy as np
import yaml
import gs_edit
status=0
try:
    lab=yaml.safe_load((ROOT/'config/lab_room.yaml').read_text(encoding='utf-8'))
    gs_edit.ensure_derived(ROOT,lab)
    stage=Usd.Stage.Open(str(ROOT/'assets/portal_scene.usd'))
    cart=stage.GetPrimAtPath('/World/Cart')
    assert [p.GetName() for p in cart.GetChildren()]==['test']
    assert not stage.GetPrimAtPath('/World').GetVariantSets().HasVariantSet('render_pass')
    cfg=yaml.safe_load((ROOT/'config/cart_model.yaml').read_text(encoding='utf-8'))
    for n,x in enumerate(cfg['axle']['x'],1):
        for side,sign in [('left',1),('right',-1)]:
            p=stage.GetPrimAtPath(f'/World/Cart/test/wheel_{n}_{side}')
            expected=[x,sign*cfg['wheel']['center_y'],cfg['wheel']['tread_radius']]
            assert np.allclose(np.asarray(p.GetAttribute('xformOp:translate').Get()),expected), 'wheel attachment origin'
    meshes=[]; textures=[]
    for p in Usd.PrimRange(cart):
        assert 'Gaussian' not in p.GetTypeName()
        if p.IsA(UsdGeom.Gprim): assert p.IsA(UsdGeom.Mesh),str(p.GetPath())
        if p.IsA(UsdGeom.Mesh):
            m=UsdGeom.Mesh(p); pts=np.asarray(m.GetPointsAttr().Get()); ids=np.asarray(m.GetFaceVertexIndicesAttr().Get())
            counts=np.asarray(m.GetFaceVertexCountsAttr().Get())
            assert np.isfinite(pts).all() and counts.sum()==len(ids) and ids.min()>=0 and ids.max()<len(pts)
            meshes.append(str(p.GetPath()))
        a=p.GetAttribute('inputs:file')
        if a and a.Get():
            assert a.Get().resolvedPath and Path(a.Get().resolvedPath).exists(),str(a.Get())
            textures.append(a.Get().resolvedPath)
    asset=Usd.Stage.Open(str(ROOT/'assets/cart/rail_cart.usd'))
    assert asset.GetDefaultPrim()
    for p in asset.Traverse():
        a=p.GetAttribute('inputs:file')
        if a and a.Get(): assert Path(a.Get().resolvedPath).exists(),str(a.Get())
    manifest=json.loads((ROOT/'assets/source/projectroom/manifest.json').read_text())
    source=gs_edit.sha256(ROOT/'assets/source/projectroom/gs.usdc')
    assert source==manifest['files']['gs.usdc']['sha256']
    result=dict(passed=True,stage_sha256=gs_edit.sha256(ROOT/'assets/portal_scene.usd'),source_sha256=source,
                mesh_count=len(meshes),meshes=meshes,texture_bindings=len(textures),standalone_asset_resolves=True,
                variant_sets=stage.GetPrimAtPath('/World').GetVariantSets().GetNames(),
                sensor_frames=[str(p.GetAttribute('portal_sim:frame_id').Get()) for p in stage.Traverse() if p.HasAttribute('portal_sim:frame_id')])
    assert len(result['sensor_frames'])==7
    (ROOT/'reports').mkdir(exist_ok=True)
    (ROOT/'reports/scene_audit.json').write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k!='meshes'},indent=2),flush=True)
    print('Audit only. Seven sensor streams NOT CAPTURED.')
except Exception:
    import traceback; traceback.print_exc(); status=1
finally: app.close(exit_code=status)
