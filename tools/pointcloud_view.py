"""Point-cloud viewer for a recorded pass: self-contained interactive HTML (WebGL, no network) + top/side PNGs.

usage (any Python with numpy + Pillow, e.g. Isaac's python.bat):
  python tools/pointcloud_view.py runs/pass_0003 [--native] [--stride 4] [--max-points 0] [--out <dir>]
Every point inside the crop box is kept by default (coordinates stored as int16 millimetres).

Each frame merges corresponding LiDAR scans in the portal frame.
Default applies the emulated hardware recorded in the run manifest (channels, min range); --native keeps all
simulated rings and returns >= the simulation near range. Colour modes: source, height, ring, and
"hit (truth)" = which prim each ray hit (cart / proxies / 3DGS) read from runs/<pass>/truth/ — a diagnostic
colouring only; fusion never reads it.
"""
from __future__ import annotations

import argparse
import base64
import json
import logging
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from fusion.lidar_merge import merge_scans  # noqa: E402
from portal_core import Run  # noqa: E402
from portal_core.config import load_config  # noqa: E402
from portal_core.lidar import DeviceParameters, lidar_provenance, resolve_lidar_devices  # noqa: E402

logger = logging.getLogger(__name__)

HIT_CLASSES = [('3DGS / non-prim', (150, 150, 150)), ('cart', (230, 60, 50)), ('rail proxy', (60, 120, 255)),
               ('portal proxy', (40, 200, 120)), ('sensor housing', (240, 190, 40)), ('other prim', (200, 80, 220))]


def hit_class(path: str) -> int:
    if path.startswith('<'):
        return 0
    for k, prefix in ((1, '/World/Cart'), (2, '/World/Rails'), (3, '/World/Portal/frame'), (4, '/World/Portal/sensors')):
        if path.startswith(prefix):
            return k
    return 5


def load_frames(run: Run, native: bool, crop: dict, max_points: int, stride: int, *, devices: dict[str, DeviceParameters]):
    run_dir = run.dir
    prims = json.loads((run_dir / 'truth/lidar_hit_prims.json').read_text(encoding='utf-8')) \
        if (run_dir / 'truth/lidar_hit_prims.json').exists() else {}
    cls_of = np.array([hit_class(prims[str(i)]) for i in range(len(prims))], np.uint8) if prims else None
    streams = run.lidar_streams
    profiles = {s: None if native else devices[s].profile(run.manifest['devices'][s]) for s in streams}
    scans = {s: run.scans(s) for s in streams}
    frames = []
    for k in range(0, min(len(v) for v in scans.values()), stride):
        entries = {s: scans[s][k] for s in streams}
        merged = merge_scans(run, entries, profiles)
        xyz = merged.xyz
        classes = np.zeros(len(xyz), np.uint8)
        if cls_of is not None:
            classes = np.concatenate([
                cls_of[np.load(run_dir / 'truth' / f"{s}_hits_{entry['t_start']:010.6f}.npy")[merged.masks[s]]]
                for s, entry in entries.items()
            ])
        lo, hi = np.array(crop['min']), np.array(crop['max'])
        inside = np.all((xyz >= lo) & (xyz <= hi), axis=1)
        idx = np.flatnonzero(inside)
        if max_points and len(idx) > max_points:       # optional regular thinning (keeps the scan-line pattern)
            idx = idx[:: int(np.ceil(len(idx) / max_points))]
        source = merged.source[idx]
        frames.append(dict(t=entries[streams[0]]['t_start'], xyz=np.round(xyz[idx] * 1000).astype('<i2'),
                           src=source.astype(np.uint8), ring=merged.ring[idx].astype(np.uint8), cls=classes[idx],
                           counts={s: int((source == i).sum()) for i, s in enumerate(streams)}))
    return streams, frames


def save_pngs(frames, out: Path, title: str):
    from PIL import Image, ImageDraw
    f = frames[len(frames) // 2]
    cols = np.array([c for _, c in HIT_CLASSES], np.uint8)
    for name, (a, b), (lo, hi) in (('top', (0, 1), ((-2.0, -1.4), (2.0, 1.4))), ('side', (0, 2), ((-2.0, -0.45), (2.0, 1.35)))):
        W, H = 1200, int(1200 * (hi[1] - lo[1]) / (hi[0] - lo[0]))
        img = Image.new('RGB', (W, H + 40), (18, 18, 22)); px = img.load()
        xyz = f['xyz'] / 1000.0
        u = ((xyz[:, a] - lo[0]) / (hi[0] - lo[0]) * (W - 1)).astype(int)
        v = (H - 1 - (xyz[:, b] - lo[1]) / (hi[1] - lo[1]) * (H - 1)).astype(int) + 40
        ok = (u >= 0) & (u < W) & (v >= 40) & (v < H + 40)
        order = np.argsort(f['cls'][ok] != 0)          # draw foreground classes last
        for uu, vv, c in zip(u[ok][order], v[ok][order], f['cls'][ok][order]):
            px[int(uu), int(vv)] = tuple(int(x) for x in cols[c])
        d = ImageDraw.Draw(img)
        d.text((10, 8), f"{title} | {name} view (portal frame, x {lo[0]}..{hi[0]} m) | t = {f['t']:.1f} s | colour = hit (truth)", fill='white')
        x0 = 10
        for label, c in HIT_CLASSES:
            d.rectangle([x0, 26, x0 + 10, 36], fill=c); d.text((x0 + 14, 24), label, fill='white'); x0 += 150
        img.save(out / f'{name}.png')


HTML = r"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>__TITLE__</title>
<style>body{margin:0;background:#121216;color:#ddd;font:13px system-ui,sans-serif;overflow:hidden}
#ui{position:absolute;top:8px;left:8px;background:#000a;padding:8px 10px;border-radius:6px;max-width:560px}
#ui label{margin-right:10px}#legend span{display:inline-block;margin-right:10px}#legend i{display:inline-block;width:10px;height:10px;margin-right:4px}
input[type=range]{vertical-align:middle}canvas{display:block}</style></head><body>
<div id="ui"><b>__TITLE__</b><br><span id="meta"></span><br>
<label>frame <input id="fr" type="range" min="0" value="0"> <span id="ft"></span></label>
<button id="play">play</button><br>
<label>colour <select id="cm"><option value="cls">hit (truth, diagnostic)</option><option value="src">source LiDAR</option>
<option value="h">height</option><option value="ring">ring</option></select></label>
<label>point size <input id="ps" type="range" min="1" max="8" value="2"></label>
<label><input id="bg" type="checkbox" checked> 3DGS / non-prim hits</label>
<div id="legend"></div><div style="opacity:.7">drag: rotate · right-drag / shift-drag: pan · wheel: zoom · portal frame: x travel, y left, z up (m)</div></div>
<canvas id="c"></canvas><script>
const D=__DATA__;
const b64=s=>Uint8Array.from(atob(s),c=>c.charCodeAt(0));
const frames=D.frames.map(f=>{const q=new Int16Array(b64(f.xyz).buffer),x=new Float32Array(q.length);for(let i=0;i<q.length;i++)x[i]=q[i]/1000;
 return {t:f.t,counts:f.counts,xyz:x,src:b64(f.src),ring:b64(f.ring),cls:b64(f.cls)}});
const cv=document.getElementById('c'),gl=cv.getContext('webgl');
const vs=`attribute vec3 p;attribute vec3 c;uniform mat4 M;uniform float S;varying vec3 vc;void main(){gl_Position=M*vec4(p,1.);gl_PointSize=S;vc=c;}`;
const fs=`precision mediump float;varying vec3 vc;void main(){gl_FragColor=vec4(vc,1.);}`;
function sh(t,s){const o=gl.createShader(t);gl.shaderSource(o,s);gl.compileShader(o);return o}
const pr=gl.createProgram();gl.attachShader(pr,sh(gl.VERTEX_SHADER,vs));gl.attachShader(pr,sh(gl.FRAGMENT_SHADER,fs));gl.linkProgram(pr);gl.useProgram(pr);
const bp=gl.createBuffer(),bc=gl.createBuffer(),lp=gl.getAttribLocation(pr,'p'),lc=gl.getAttribLocation(pr,'c');
gl.enable(gl.DEPTH_TEST);
let yaw=-0.9,pitch=0.45,dist=4.2,tx=0,ty=0,tz=0.3,cur=0,n=0;
const CLS=D.classes,SRC=[[0.2,0.75,1],[1,0.55,0.2],[0.6,1,0.4]];
function hsv(h){const k=n=>(n+h*6)%6;const f=n=>1-Math.max(0,Math.min(k(n),4-k(n),1));return[f(5),f(3),f(1)]}
function load(){const f=frames[cur],cm=document.getElementById('cm').value,bg=document.getElementById('bg').checked;
 const P=[],C=[];for(let i=0;i<f.cls.length;i++){if(!bg&&f.cls[i]==0)continue;P.push(f.xyz[3*i],f.xyz[3*i+1],f.xyz[3*i+2]);
 let c;if(cm=='cls')c=CLS[f.cls[i]][1].map(v=>v/255);else if(cm=='src')c=SRC[f.src[i]];
 else if(cm=='h')c=hsv(Math.min(1,Math.max(0,(f.xyz[3*i+2]+0.4)/1.6))*0.8);else c=hsv((f.ring[i]%128)/128*0.85);C.push(...c)}
 n=P.length/3;gl.bindBuffer(gl.ARRAY_BUFFER,bp);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(P),gl.STATIC_DRAW);
 gl.bindBuffer(gl.ARRAY_BUFFER,bc);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(C),gl.STATIC_DRAW);
 document.getElementById('ft').textContent=`t = ${f.t.toFixed(1)} s (${cur+1}/${frames.length})`;
 document.getElementById('meta').textContent=`${D.subtitle} · shown ${n} pts · `+Object.entries(f.counts).map(([k,v])=>k+': '+v).join(' · ');
 const L=document.getElementById('legend');L.innerHTML=cm=='cls'?CLS.map(([l,c])=>`<span><i style="background:rgb(${c})"></i>${l}</span>`).join(''):
 cm=='src'?D.streams.map((s,i)=>`<span><i style="background:rgb(${SRC[i].map(v=>v*255)})"></i>${s}</span>`).join(''):cm=='h'?'colour = height z (−0.4 … 1.2 m)':'colour = native ring id';draw()}
function mat(){const w=cv.width,h=cv.height,a=h?w/h:1,f=1/Math.tan(0.45),nr=0.02,fr=60;
 const cy=Math.cos(yaw),sy=Math.sin(yaw),cp=Math.cos(pitch),sp=Math.sin(pitch);
 const ex=tx+dist*cp*cy,ey=ty+dist*cp*sy,ez=tz+dist*sp;let zx=ex-tx,zy=ey-ty,zz=ez-tz;let l=Math.hypot(zx,zy,zz);zx/=l;zy/=l;zz/=l;
 let xx=-zy,xy=zx,xz=0;l=Math.hypot(xx,xy);xx/=l;xy/=l;const yx=zy*xz-zz*xy,yy=zz*xx-zx*xz,yz=zx*xy-zy*xx;
 const V=[xx,yx,zx,0,xy,yy,zy,0,xz,yz,zz,0,-(xx*ex+xy*ey+xz*ez),-(yx*ex+yy*ey+yz*ez),-(zx*ex+zy*ey+zz*ez),1];
 const P=[f/a,0,0,0,0,f,0,0,0,0,(fr+nr)/(nr-fr),-1,0,0,2*fr*nr/(nr-fr),0];const R=new Array(16).fill(0);
 for(let i=0;i<4;i++)for(let j=0;j<4;j++)for(let k=0;k<4;k++)R[j*4+i]+=P[k*4+i]*V[j*4+k];return R}
function draw(){cv.width=innerWidth;cv.height=innerHeight;gl.viewport(0,0,cv.width,cv.height);gl.clearColor(0.07,0.07,0.09,1);
 gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.uniformMatrix4fv(gl.getUniformLocation(pr,'M'),false,mat());
 gl.uniform1f(gl.getUniformLocation(pr,'S'),+document.getElementById('ps').value);
 gl.bindBuffer(gl.ARRAY_BUFFER,bp);gl.enableVertexAttribArray(lp);gl.vertexAttribPointer(lp,3,gl.FLOAT,false,0,0);
 gl.bindBuffer(gl.ARRAY_BUFFER,bc);gl.enableVertexAttribArray(lc);gl.vertexAttribPointer(lc,3,gl.FLOAT,false,0,0);gl.drawArrays(gl.POINTS,0,n)}
let drag=null;cv.onmousedown=e=>drag={x:e.clientX,y:e.clientY,pan:e.button==2||e.shiftKey};cv.oncontextmenu=e=>e.preventDefault();
onmouseup=()=>drag=null;onmousemove=e=>{if(!drag)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;drag.x=e.clientX;drag.y=e.clientY;
 if(drag.pan){const s=dist*0.0015;tx+=(-Math.sin(yaw)*dx)*s-Math.cos(yaw)*Math.sin(pitch)*dy*s*-1;ty+=(Math.cos(yaw)*dx)*s+Math.sin(yaw)*Math.sin(pitch)*dy*s;tz+=Math.cos(pitch)*dy*s}
 else{yaw-=dx*0.006;pitch=Math.max(-1.5,Math.min(1.5,pitch+dy*0.006))}draw()};
cv.onwheel=e=>{dist*=Math.exp(e.deltaY*0.001);draw()};onresize=draw;
const fr=document.getElementById('fr');fr.max=frames.length-1;fr.value=cur=Math.floor(frames.length/2);fr.oninput=()=>{cur=+fr.value;load()};
document.getElementById('ps').value=1;
['cm','bg'].forEach(id=>document.getElementById(id).onchange=load);document.getElementById('ps').oninput=draw;
let timer=null;document.getElementById('play').onclick=e=>{if(timer){clearInterval(timer);timer=null;e.target.textContent='play'}
 else{timer=setInterval(()=>{cur=(cur+1)%frames.length;fr.value=cur;load()},100);e.target.textContent='pause'}};load();
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--native', action='store_true', help='all simulated rings, no hardware min-range filter')
    ap.add_argument('--max-points', type=int, default=0, help='per frame inside the crop box; 0 = every point (default)')
    ap.add_argument('--stride', type=int, default=4, help='use every n-th scan period (file size); 1 = all')
    ap.add_argument('--crop', choices=['room', 'portal'], default='room', help='room = everything the LiDARs return')
    ap.add_argument('--out', help='default: <output root>/<pass>/viewer_<profile>/')
    ap.add_argument('--use-current-lidar-config', action='store_true', help='override recorded LiDAR hardware with the resolved sensors config')
    ap.add_argument('--cart-cloud', help='show a fused cart cloud (fusion_online_*/cart_cloud.npy: x, y, z, source) instead of raw scans')
    a = ap.parse_args()
    if a.use_current_lidar_config and (a.native or a.cart_cloud):
        ap.error('--use-current-lidar-config requires hardware-filtered raw scans')
    app_cfg = load_config()
    resources = app_cfg.resources
    run_dir = resources.run_input(a.run)
    run = Run(run_dir)
    log = logging.LoggerAdapter(logger, {'run_id': run.pass_id})
    if a.cart_cloud:
        c = np.load(a.cart_cloud)
        streams = run.lidar_streams
        f = dict(t=0.0, xyz=np.round(c[:, :3] * 1000).astype('<i2'), src=c[:, 3].astype(np.uint8),
                 ring=np.zeros(len(c), np.uint8), cls=np.ones(len(c), np.uint8),
                 counts={s: int((c[:, 3] == i).sum()) for i, s in enumerate(streams)})
        cloud_dir = Path(a.cart_cloud).parent.resolve()
        out = resources.writable(Path(a.out).resolve()) if a.out else (
            cloud_dir if cloud_dir.is_relative_to(resources.output) else resources.result_dir(run.pass_id, cloud_dir.name))
        out.mkdir(parents=True, exist_ok=True)
        enc = lambda arr: base64.b64encode(np.ascontiguousarray(arr).tobytes()).decode()  # noqa: E731
        data = dict(streams=streams, classes=HIT_CLASSES, subtitle=f'{run_dir.name} · fused cart cloud, motion-compensated, cart frame',
                    frames=[dict(t=0.0, counts=f['counts'], xyz=enc(f['xyz']), src=enc(f['src']), ring=enc(f['ring']), cls=enc(f['cls']))])
        resources.writable(out / 'cart_cloud.html').write_text(HTML.replace('__TITLE__', f'{run_dir.name} fused cart cloud')
                                             .replace('__DATA__', json.dumps(data)), encoding='utf-8')
        log.info('Wrote %s (%d points)', out / 'cart_cloud.html', len(c))
        return
    crop = dict(min=[-2.5, -1.6, -0.5], max=[2.5, 1.6, 1.6]) if a.crop == 'portal' else dict(min=[-30, -30, -5], max=[30, 30, 10])
    cfg = app_cfg.as_dict()
    devices = {} if a.native else resolve_lidar_devices(run.manifest, cfg['sensors']['lidar'], override=a.use_current_lidar_config)
    streams, frames = load_frames(run, a.native, crop, a.max_points, a.stride, devices=devices)
    if a.native:
        profile = 'native rings, sim near range'
    else:
        labels = {s: f"{d.values['revision']} {d.values['channels']} ch, min range {d.values['min_range_m']} m"
                  for s, d in devices.items()}
        profile = next(iter(labels.values())) if len(set(labels.values())) == 1 else ', '.join(f'{s}: {v}' for s, v in labels.items())
    out = resources.writable(Path(a.out).resolve()) if a.out else resources.result_dir(
        run.pass_id, 'viewer_native' if a.native else 'viewer_hw')
    out.mkdir(parents=True, exist_ok=True)
    enc = lambda arr: base64.b64encode(np.ascontiguousarray(arr).tobytes()).decode()  # noqa: E731
    data = dict(streams=streams, classes=HIT_CLASSES, subtitle=f'{run.pass_id} · {profile} · crop {crop["min"]}..{crop["max"]} m',
                lidar_devices=lidar_provenance(devices), lidar_config_override=a.use_current_lidar_config,
                frames=[dict(t=f['t'], counts=f['counts'], xyz=enc(f['xyz']), src=enc(f['src']), ring=enc(f['ring']), cls=enc(f['cls']))
                        for f in frames])
    title = f'{run.pass_id} LiDAR point cloud'
    resources.writable(out / 'pointcloud.html').write_text(
        HTML.replace('__TITLE__', title).replace('__DATA__', json.dumps(data).replace('<', r'\u003c')), encoding='utf-8')
    for name in ('top.png', 'side.png'):
        resources.writable(out / name)
    save_pngs(frames, out, f'{run.pass_id} · {profile}')
    log.info('Wrote %s (%.1f MB, %d frames), top.png and side.png',
             out / 'pointcloud.html', (out / 'pointcloud.html').stat().st_size / 1e6, len(frames))


if __name__ == '__main__':
    handler = logging.StreamHandler(sys.stdout)
    handler.setFormatter(logging.Formatter('%(levelname)s [run_id=%(run_id)s] %(message)s', defaults={'run_id': '-'}))
    logging.basicConfig(level=logging.INFO, handlers=[handler])
    main()
