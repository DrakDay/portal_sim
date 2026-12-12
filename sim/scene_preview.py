"""Static checks of the fixed production stage; no variants or reference cart."""
import time
import numpy as np
from pxr import UsdGeom
from PIL import Image
import presentation

def render(app, root, output, sensors, pc, scale=0.5, subframes=8, warmup=60, *, resources=None):
    import omni.replicator.core as rep
    import isaacsim.core.experimental.utils.stage as su
    ok,stage=su.open_stage(str(output))
    if not ok: raise RuntimeError(str(output))
    for _ in range(warmup): app.update()
    deadline=time.perf_counter()+180
    while su.is_stage_loading():
        if time.perf_counter()>deadline: raise TimeoutError('stage loading')
        app.update()
    assert not stage.GetPrimAtPath('/World/Cart/display')
    assert not stage.GetPrimAtPath('/World').GetVariantSets().HasVariantSet('render_pass')
    jobs=[(n,s['camera'],s['resolution']) for n,s in sensors.items() if 'camera' in s]
    jobs += [('presentation_'+n,pc['camera_path'],pc['resolution']) for n in pc['presets']]
    out = resources.project_output('preview/final_scene') if resources else root / 'preview/final_scene'
    out.mkdir(parents=True, exist_ok=True)
    rows=[]
    for name,path,res in jobs:
        if name.startswith('presentation_'):
            presentation.set_pose(UsdGeom.Camera(stage.GetPrimAtPath(path)),pc,name.removeprefix('presentation_'),0)
        size=tuple(max(64,int(x*scale)) for x in res)
        rp=rep.create.render_product(path,size)
        rgb=rep.AnnotatorRegistry.get_annotator('rgb'); rgb.attach(rp)
        sem=rep.AnnotatorRegistry.get_annotator('semantic_segmentation',init_params={'colorize':False}); sem.attach(rp)
        for _ in range(warmup): rep.orchestrator.step(rt_subframes=1)
        rep.orchestrator.step(rt_subframes=subframes)
        img=np.asarray(rgb.get_data())[...,:3].astype('uint8')
        labels=sem.get_data(); ids=np.asarray(labels['data'])
        fractions={str(v):float((ids==int(k)).mean()) for k,v in labels['info']['idToLabels'].items()}
        path = out / f'{name}.png'
        Image.fromarray(img).save(resources.writable(path) if resources else path)
        rows.append(dict(camera=name,frames=1,sim_time=[0,0],resolution=size,classes=fractions,
                         anomalies=['black frame'] if img.mean()<3 else [],
                         png=str(path.relative_to(root) if path.is_relative_to(root) else path)))
        print('[preview]',rows[-1],flush=True)
        rgb.detach(); sem.detach(); rp.destroy()
    print('LiDAR and acoustic: NOT CAPTURED. Thermal images are RGB/semantic checks, not temperature synthesis.')
    return rows
