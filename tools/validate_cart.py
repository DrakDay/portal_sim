"""Offline matched-camera reference/mesh renders. Never used by production simulation.

Importing this module starts nothing: until 2026-12-20 the argument parsing, the configuration load and
`runtime.start_app()` all ran at module level, so merely importing it (as the architecture tests do when
they read every entry point) launched Isaac Sim. Everything now happens inside `main()`.
"""
from pathlib import Path
import argparse
import json
import time
import hashlib
import sys

ROOT = Path(__file__).resolve().parents[1]


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--scene', help='override scene.output')
    ap.add_argument('--output', help='override preview/comparison output location')
    ap.add_argument('--views', nargs='*')
    return ap.parse_args(argv)


def debris_mask(pos, cart, rule):
    """Reference splats that cannot belong to the cart, from the configured cart envelope only."""
    import numpy as np
    w = cart['wheel']
    r_max = max(p[1] for p in cart['reconstruction']['wheel_profile']) * w['tread_radius']
    flange_bottom = w['tread_radius'] - r_max
    below = pos[:, 2] < flange_bottom - rule['below_flange_tolerance']
    in_wheel = np.zeros(len(pos), bool)
    half = w['width'] / 2 + w['flange_thickness'] + rule['wheel_tolerance']
    for xa in cart['axle']['x']:
        for sgn in (1, -1):
            radial = np.hypot(pos[:, 0] - xa, pos[:, 2] - w['tread_radius'])
            in_wheel |= (np.abs(pos[:, 1] - sgn * w['center_y']) <= half) & (radial <= r_max + rule['wheel_tolerance'])
    low = (pos[:, 2] < cart['bolster']['web_z'][0] - rule['low_zone_tolerance']) & ~in_wheel
    return below, low & ~below

def run(ctx):
    import numpy as np
    from PIL import Image, ImageDraw
    from pxr import Usd, UsdGeom, Sdf, Gf, Vt
    import omni.replicator.core as rep
    from sim import runtime
    from sim.scene_builder import presentation_camera
    from sim.scene_builder.authoring.prim_paths import SPLAT_CHILD, child

    # Everything the render loop needs, built in main() after the app has started. Globals before
    # 2026-12-20, which is what made importing this module start Isaac.
    args, CFG, RESOURCES, SCENE, OUT, PATHS = (ctx['args'], ctx['cfg'], ctx['resources'], ctx['scene'],
                                               ctx['out'], ctx['paths'])
    MESH, REFERENCE, CAMERA = ctx['mesh'], ctx['reference'], ctx['camera']
    app = ctx['app']
    cfg, pc = CFG['cart_validation'], CFG['presentation']
    out = OUT
    out.mkdir(parents=True, exist_ok=True)
    source = Usd.Stage.Open(str(SCENE))
    flat = source.Flatten()
    stage = runtime.new_stage()
    UsdGeom.SetStageUpAxis(stage, 'Z')
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.Xform.Define(stage, PATHS.world)
    Sdf.CopySpec(flat, PATHS.cart_component, stage.GetRootLayer(), MESH)
    UsdGeom.Imageable(stage.GetPrimAtPath(MESH)).MakeVisible()
    ref = UsdGeom.Xform.Define(stage, REFERENCE)
    ref.GetPrim().GetReferences().AddReference(str(ROOT / CFG['lab_room']['cart_display']['output']))
    debris = {'enabled': False}
    rule = cfg['reference_debris']
    if rule['enabled']:
        cart = CFG['cart_model']
        splats = stage.GetPrimAtPath(child(REFERENCE, SPLAT_CHILD))
        pos = np.asarray(splats.GetAttribute('positions').Get(), float)
        below, low = debris_mask(pos, cart, rule)
        opacity = np.asarray(splats.GetAttribute('opacities').Get(), np.float32).copy()
        opacity[below | low] = 0          # session-layer override; source file untouched
        splats.GetAttribute('opacities').Set(Vt.FloatArray.FromNumpy(opacity))
        debris = {'enabled': True, 'rule': rule, 'total_splats': int(len(pos)),
                  'removed_below_flange': int(below.sum()), 'removed_low_outside_wheels': int(low.sum())}
        print('reference debris removed:', debris, flush=True)
    Sdf.CopySpec(flat, PATHS.lights, stage.GetRootLayer(), PATHS.lights)
    cam = UsdGeom.Camera.Define(stage, CAMERA)
    cam.AddTransformOp()
    w,h = cfg['resolution']
    ha = cfg['horizontal_aperture_mm']
    cam.CreateHorizontalApertureAttr(ha)
    cam.CreateVerticalApertureAttr(ha*h/w)
    cam.CreateClippingRangeAttr(Gf.Vec2f(*cfg['clipping_range']))
    views = dict(cfg['views'])
    for name,p in pc['presets'].items():
        views['presentation_'+name] = dict(eye=p['eye'], target=p['target'], focal_mm=p['focal_mm'], held_out=False)
    for rgb_id in (i['id'] for i in CFG['sensors']['instances'] if i['type'] == 'rgb'):   # zero or more RGB views
        sensor = source.GetPrimAtPath(PATHS.sensor_camera(rgb_id))
        views[rgb_id] = {'matrix': np.asarray(UsdGeom.Xformable(sensor).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).tolist(),
                         'focal_mm': UsdGeom.Camera(sensor).GetFocalLengthAttr().Get(), 'held_out': False}
    if args.views:
        views = {k:views[k] for k in args.views}
    runtime.update(app, cfg['stage_warmup_updates'])
    rp = rep.create.render_product(CAMERA, (w,h))
    annot = rep.AnnotatorRegistry.get_annotator('rgb')
    annot.attach(rp)
    depth = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
    depth.attach(rp)
    runtime.update(app, cfg['annotator_warmup_updates'])
    result = {'scene':args.scene or CFG['scene']['output'],'scene_sha256':hashlib.sha256(SCENE.read_bytes()).hexdigest(),
              'config':cfg,'method':('foreground = finite distance_to_image_plane per render' if cfg['mask_source']=='depth'
                                     else 'difference from matched empty-stage render > configured threshold')+'; union foreground metrics; '
                       +('reference GS debris (below flange / low zone outside wheels) hidden via opacity override' if debris['enabled'] else 'raw GS includes selection debris'),
              'reference_debris':debris,
              'sensor_capture':'none; static offline renders', 'views':{}}
    start = time.perf_counter()
    for name,v in views.items():
        mat = Gf.Matrix4d(*np.array(v['matrix']).reshape(-1).tolist()) if 'matrix' in v else presentation_camera.look_at_matrix(v['eye'],v['target'])
        cam.GetOrderedXformOps()[0].Set(mat)
        focal = v['focal_mm'] if v['focal_mm'] is not None else cfg['focal_mm']
        cam.GetFocalLengthAttr().Set(focal)
        for path in (REFERENCE,MESH):
            UsdGeom.Imageable(stage.GetPrimAtPath(path)).GetVisibilityAttr().Set('invisible')
        for _ in range(cfg['background_steps']): rep.orchestrator.step(rt_subframes=1)
        bg=np.asarray(annot.get_data())[...,:3].astype(np.int16)
        imgs = []; depths = []
        for mode in ('reference','mesh'):
            for path,visible in ((REFERENCE,mode=='reference'),(MESH,mode=='mesh')):
                UsdGeom.Imageable(stage.GetPrimAtPath(path)).GetVisibilityAttr().Set('inherited' if visible else 'invisible')
            for _ in range(cfg['warmup_frames']):
                rep.orchestrator.step(rt_subframes=1)
            rep.orchestrator.step(rt_subframes=cfg['subframes'])
            img=np.asarray(annot.get_data())[...,:3].astype(np.uint8)
            dz=np.asarray(depth.get_data(),float)
            Image.fromarray(img).save(RESOURCES.writable(out / f'{name}_{mode}.png'))
            imgs.append(img); depths.append(np.isfinite(dz)&(dz>0)&(dz<cfg['clipping_range'][1]))
        a,b=imgs
        if cfg['mask_source']=='depth':      # geometry coverage; independent of lighting and background colour
            ma,mb=depths
        else:
            ma=np.abs(a.astype(np.int16)-bg).max(2)>cfg['mask_threshold']
            mb=np.abs(b.astype(np.int16)-bg).max(2)>cfg['mask_threshold']
        Image.fromarray((ma*255).astype('uint8')).save(RESOURCES.writable(out / f'{name}_reference_mask.png'))
        Image.fromarray((mb*255).astype('uint8')).save(RESOURCES.writable(out / f'{name}_mesh_mask.png'))
        union=ma|mb; inter=ma&mb
        diff=np.abs(a.astype(float)-b.astype(float))
        mse=float(np.mean((a[union].astype(float)-b[union].astype(float))**2)) if union.any() else None
        metrics={'iou':float(inter.sum()/max(1,union.sum())), 'mae_union':float(diff[union].mean()) if union.any() else None,
                 'psnr_union':float(10*np.log10(255**2/max(mse,1e-12))) if mse is not None else None,
                 'reference_pixels':int(ma.sum()),'mesh_pixels':int(mb.sum()),'held_out':v['held_out']}
        try:
            from scipy.ndimage import binary_erosion, distance_transform_edt
            ca=ma^binary_erosion(ma); cb=mb^binary_erosion(mb)
            metrics['contour_error_px']=float((distance_transform_edt(~ca)[cb].mean()+distance_transform_edt(~cb)[ca].mean())/2)
            from scipy.ndimage import gaussian_filter
            af=a.astype(float); bf=b.astype(float)
            mu_a=gaussian_filter(af,(1.5,1.5,0)); mu_b=gaussian_filter(bf,(1.5,1.5,0))
            va=gaussian_filter(af*af,(1.5,1.5,0))-mu_a*mu_a
            vb=gaussian_filter(bf*bf,(1.5,1.5,0))-mu_b*mu_b
            cov=gaussian_filter(af*bf,(1.5,1.5,0))-mu_a*mu_b
            ss=((2*mu_a*mu_b+6.5025)*(2*cov+58.5225))/((mu_a**2+mu_b**2+6.5025)*(va+vb+58.5225))
            metrics['ssim_union']=float(ss[union].mean())
        except ImportError as e:
            metrics['optional_metrics_unavailable']=str(e)
        sil=np.zeros_like(a); sil[inter]=[220,220,220]; sil[ma&~mb]=[255,70,70]; sil[mb&~ma]=[40,180,255]
        canvas=Image.new('RGB',(w*2,h*2+40))
        for im,xy in zip([a,b,np.clip(diff*3,0,255).astype('uint8'),sil],[(0,40),(w,40),(0,h+40),(w,h+40)]):
            canvas.paste(Image.fromarray(im),xy)
        ImageDraw.Draw(canvas).text((10,10),f'{name} | GS / mesh | 3x difference / silhouette | IoU {metrics["iou"]:.3f}',fill='white')
        canvas.save(RESOURCES.writable(out / f'{name}_comparison.png'))
        result['views'][name]={'metrics':metrics,'camera_to_world_row_matrix':np.asarray(mat).tolist(),
                               'K':[[w*focal/ha,0,w/2],[0,w*focal/ha,h/2],[0,0,1]],'resolution':[w,h],
                               'cart_position':[0,0,0], 'focal_mm':focal}
        print(name,metrics,flush=True)
        RESOURCES.writable(out / 'metrics.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    result['mean_iou']=float(np.mean([v['metrics']['iou'] for v in result['views'].values()]))
    result['elapsed_s']=time.perf_counter()-start
    RESOURCES.writable(out / 'metrics.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    annot.detach(); rp.destroy()
    # Counted, not the literal 'Nine': the instrument count is configuration (sensors.instances), and a
    # hardcoded number here would have gone stale the moment one was added or removed.
    print(f"{len(CFG['sensors']['instances'])} sensor streams: NOT CAPTURED. "
          'Static offline comparison only.', flush=True)


def main(argv=None) -> int:
    args = parse_args(argv)
    # Inside main(), as tools/audit_scene.py does: the module's top level stays free of side effects, so
    # the architecture tests can import it with stubs.
    sys.path.insert(0, str(ROOT))
    from portal_core.config import load_config
    from sim import runtime
    from sim.scene_builder.authoring.prim_paths import (VALIDATION_CAMERA, VALIDATION_MESH,
                                                       VALIDATION_REFERENCE, ScenePaths)

    app_config = load_config()
    cfg = app_config.as_dict()
    resources = app_config.resources
    paths = ScenePaths.from_config(cfg['scene']['paths'])
    mesh, reference, camera = (paths.validation(n) for n in (VALIDATION_MESH, VALIDATION_REFERENCE,
                                                            VALIDATION_CAMERA))
    ctx = dict(
        args=args, cfg=cfg, resources=resources, paths=paths, mesh=mesh, reference=reference, camera=camera,
        scene=ROOT / (args.scene if args.scene is not None else cfg['scene']['output']),
        out=(resources.writable(args.output) if args.output is not None
             else resources.project_output('preview/comparison')),
    )
    # Isaac starts here, not at import: --help and an import both return without launching it.
    ctx['app'] = runtime.start_app()
    return runtime.run_and_close(ctx['app'], lambda: run(ctx))


if __name__ == '__main__':
    sys.exit(main())
