"""Static checks of the fixed production stage; no variants or reference cart. Needs pxr (after Kit start)."""
import numpy as np
from pxr import Usd, UsdGeom
from PIL import Image

from sim.scene_builder import presentation_camera
from sim import runtime
from sim.scene_builder.checks import SceneCheckError, check_single_mesh_cart

def render(app, root, output, sensors, pc, scale, subframes, warmup, *, resources=None, paths, load_timeout_s):
    """paths: sim.scene_builder.authoring.prim_paths.ScenePaths; scale/subframes/warmup/load_timeout_s from config/scene/scene.yaml (preview, stage_load)."""
    import omni.replicator.core as rep
    stage=runtime.open_stage(app,output,warmup_updates=warmup,timeout_s=load_timeout_s)
    check_single_mesh_cart(stage,paths)          # no display/reference cart beside the mesh cart
    if stage.GetPrimAtPath(paths.world).GetVariantSets().HasVariantSet('render_pass'):
        raise SceneCheckError(f'{output}: legacy render_pass variant set on {paths.world}')
    jobs=[(n,s['camera'],s['resolution']) for n,s in sensors.items() if 'camera' in s]
    jobs += [('presentation_'+n,pc['camera_path'],pc['resolution']) for n in pc['presets']]
    out = resources.project_output('preview/final_scene') if resources else root / 'preview/final_scene'
    out.mkdir(parents=True, exist_ok=True)
    rows=[]
    robot = stage.GetPrimAtPath(paths.robot)
    robot_xyz = (UsdGeom.Xformable(robot).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
                 if robot else None)
    for name,path,res in jobs:
        if name.startswith('presentation_'):
            presentation_camera.set_pose(UsdGeom.Camera(stage.GetPrimAtPath(path)),pc,name.removeprefix('presentation_'),0,
                                         robot_xyz=robot_xyz)
        size=tuple(max(64,int(x*scale)) for x in res)
        rp=rep.create.render_product(path,size)
        rgb=rep.AnnotatorRegistry.get_annotator('rgb'); rgb.attach(rp)
        sem=rep.AnnotatorRegistry.get_annotator('semantic_segmentation',init_params={'colorize':False}); sem.attach(rp)
        # These are static checks, not physics steps. The default delta_time advances the timeline:
        # an articulated robot falls during warmup when mission colliders have not been installed.
        for _ in range(warmup): rep.orchestrator.step(rt_subframes=1, delta_time=0.0)
        rep.orchestrator.step(rt_subframes=subframes, delta_time=0.0)
        img=np.asarray(rgb.get_data())[...,:3].astype('uint8')
        labels=sem.get_data(); ids=np.asarray(labels['data'])
        fractions={str(v):float((ids==int(k)).mean()) for k,v in labels['info']['idToLabels'].items()}
        path = out / f'{name}.png'
        Image.fromarray(img).save(resources.writable(path) if resources else path)
        rows.append(dict(camera=name,frames=1,sim_time=[0,0],resolution=size,classes=fractions,
                         anomalies=['black frame'] if img.mean()<3 else [],
                         png=(path.relative_to(root) if path.is_relative_to(root) else path).as_posix()))
        print('[preview]',rows[-1],flush=True)
        rgb.detach(); sem.detach(); rp.destroy()
    print('LiDAR and acoustic: NOT CAPTURED. Thermal images are RGB/semantic checks, not temperature synthesis.')
    return rows
