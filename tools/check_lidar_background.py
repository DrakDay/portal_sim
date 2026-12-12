"""Offline static GS-on/off LiDAR diagnostic, not a production traversal or capture pipeline."""
from pathlib import Path
import json
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from portal_core.config import load_config
from sim.lidar_settings import rtx_range_attributes

APP_CONFIG = load_config()
CFG = APP_CONFIG.as_dict()
RESOURCES = APP_CONFIG.resources
OUT = RESOURCES.project_output('reports/lidar_background')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
import numpy as np
from PIL import Image
import omni.timeline
import omni.replicator.core as rep
from pxr import UsdGeom
from isaacsim.core.experimental.utils import stage as su
from isaacsim.sensors.experimental.rtx import Lidar,LidarSensor,parse_generic_model_output_data

class BackgroundProbeWriter(rep.Writer):
    def __init__(self):
        self.data_structure='renderProduct'
        self.annotators=[rep.annotators.get('GenericModelOutput')]
        self.rows=[]; self.clouds=[]
    def write(self,data):
        for d in data.get('renderProducts',{}).values():
            raw=d.get('GenericModelOutput')
            if isinstance(raw,dict): raw=raw.get('data')
            if raw is None: continue
            g=parse_generic_model_output_data(raw)
            if not g.numElements: continue
            # Native GMO spherical fields: azimuth/elevation degrees, range m.
            ranges=np.asarray(g.z).copy(); valid=np.isfinite(ranges)&(ranges>0)
            self.rows.append(dict(timestamp_ns=int(g.timestampNs),elements=int(g.numElements),valid=int(valid.sum()),
                             range_min=float(ranges[valid].min()) if valid.any() else None,
                             range_median=float(np.median(ranges[valid])) if valid.any() else None))
            self.clouds.append(np.c_[np.asarray(g.x),np.asarray(g.y),ranges])

def run():
    cfg = CFG['sensors']['lidar']
    ok,stage=su.open_stage(str(ROOT / CFG['portal']['scene']['output']))
    if not ok: raise RuntimeError('stage open failed')
    # Keep the GS streamed by an existing presentation camera, and retain visual evidence.
    pc = CFG['presentation']
    rp=rep.create.render_product(pc['camera_path'],tuple(pc['resolution']))
    rgb=rep.AnnotatorRegistry.get_annotator('rgb'); rgb.attach(rp)
    rep.WriterRegistry.register(BackgroundProbeWriter)
    writers=[]; sensor_metadata={}
    for side in cfg['sides']:
        lidar=Lidar.create(path=f'/World/Portal/sensors/lidar_{side}/probe',config='OS0',variant=cfg['sim_variant'],
                           aux_output_level=cfg['aux_output_level'],attributes=rtx_range_attributes(cfg['sim_min_range_m']))
        runtime=LidarSensor(lidar,annotators=['generic-model-output'])
        writer=runtime.attach_writer('BackgroundProbeWriter'); writers.append((side,runtime,writer))
        sensor_metadata[side]={'prim':str(lidar.prims[0].GetPath()),
            'attributes':{a.GetName():str(a.Get()) for a in lidar.prims[0].GetAttributes() if any(x in a.GetName().lower() for x in ('frameofreference','coordinat','outputtype'))}}
    timeline=omni.timeline.get_timeline_interface(); timeline.play()
    def step():
        rep.orchestrator.step(rt_subframes=1,delta_time=1/60,pause_timeline=False)
    out = OUT
    out.mkdir(parents=True, exist_ok=True)
    results={'scope':'static offline diagnostic; no moving acquisition','variant':cfg['sim_variant'],
             'channels':'native 128; no 64-ring filtering applied','sensors':sensor_metadata,'cases':{}}
    # Empty corridor first, then stationary cart, with same sensor poses.
    for cart in (False,True):
        UsdGeom.Imageable(stage.GetPrimAtPath('/World/Cart')).GetVisibilityAttr().Set('inherited' if cart else 'invisible')
        for repeat,background in enumerate((False,True,False)):
            UsdGeom.Imageable(stage.GetPrimAtPath('/World/Environment')).GetVisibilityAttr().Set('inherited' if background else 'invisible')
            for _ in range(90): step()
            for _,_,writer in writers: writer.rows.clear(); writer.clouds.clear()
            for _ in range(60): step()
            case=f'cart_{cart}_background_{background}'+('_repeat' if repeat==2 else '')
            results['cases'][case]={}
            img=np.asarray(rgb.get_data())[...,:3]
            if not img.size: raise RuntimeError('presentation render empty; GS loading not verified')
            Image.fromarray(img.astype('uint8')).save(RESOURCES.writable(out / f'{case}.png'))
            for side,_,writer in writers:
                results['cases'][case][side]={'frames':len(writer.rows),'samples':writer.rows}
                if writer.clouds: np.save(RESOURCES.writable(out / f'{case}_{side}_spherical.npy'),writer.clouds[-1])
                print(case,side,'frames',len(writer.rows),'last',writer.rows[-1:] ,flush=True)
            RESOURCES.writable(out / 'results.json').write_text(json.dumps(results, indent=2), encoding='utf-8')
    valid=True
    for side in cfg['sides']:
        prior=-1
        for case,rows in results['cases'].items():
            samples=rows[side]['samples']
            if not samples or samples[0]['timestamp_ns']<=prior: valid=False
            if samples: prior=samples[-1]['timestamp_ns']
    results['timestamp_validation_passed']=valid
    results['visual_background_validation']='Inspect saved GS-on images; nonempty RGB alone does not prove streamed GS.'
    RESOURCES.writable(out / 'results.json').write_text(json.dumps(results, indent=2), encoding='utf-8')
    if not valid: raise RuntimeError('LiDAR cases empty or timestamps stale; no background conclusion is valid')
    timeline.stop()
    rgb.detach(); rp.destroy()
    print('Presentation diagnostic frames saved. Top RGB/thermal/acoustic NOT CAPTURED.',flush=True)

status=0
try: run()
except Exception:
    import traceback; traceback.print_exc()
    status=1
finally: app.close(exit_code=status)
