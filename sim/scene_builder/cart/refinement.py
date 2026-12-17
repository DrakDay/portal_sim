"""Config-driven structural openings, wheel profiles and GS-derived appearance.

Called by sim/scene/cart.py after the compatible component tree is authored. Source arrays
are read only. DC radiance is a color proxy, not recovered intrinsic reflectance. Needs pxr.
"""
import json
import numpy as np
from pxr import Usd, UsdGeom, UsdShade, Gf, Sdf, Vt

from sim.scene_builder.authoring.usd_prims import SIDES, box_rng, cylinder_y, extrude, mesh, quat_rpy_deg, xform
from sim.scene_builder.authoring.prim_paths import SPLAT_CHILD

def refine(stage, cfg, *, colors, splat_path, resources, root, cart_root):
    """cfg: resolved cart_model; colors: scene.display_colors; splat_path: cart-only 3DGS (lab_room.cart_display);
    root: cart component prim (scene.paths.cart_component); cart_root: kinematic cart prim (scene.paths.cart)."""
    WHITE,RED,STEEL=colors['white'],colors['red'],colors['steel']
    c=cfg['reconstruction']; f=cfg['side_frame']; w=cfg['wheel']
    # Each arm is split into three closed prisms around a triangular aperture.
    for side,sgn in SIDES:
        for end,xsgn in [('front',1),('rear',-1)]:
            path=f'{root}/side_frame_{side}_arm_{end}'
            stage.RemovePrim(path)
            xform(stage,path)
            tip,bottom,top=[np.array(p,float) for p in c['truss_opening_positive_x']]
            wx=f['window_x'][1]; xmax=f['x_range'][1]
            upper=[[wx,float(np.interp(wx,*np.asarray(f['top_profile']).T))]]+[p for p in f['top_profile'] if p[0]>wx]
            lower=[[wx,float(np.interp(wx,*np.asarray(f['bottom_profile']).T))]]+[p for p in f['bottom_profile'] if p[0]>wx]
            polygons=[upper+[tip.tolist(),top.tolist()],
                      lower+[tip.tolist(),bottom.tolist()],
                      [upper[0],lower[0],bottom.tolist(),top.tolist()]]
            for i,poly in enumerate(polygons):
                extrude(stage,f'{path}/rib_{i}',[(xsgn*p[0],p[1]) for p in poly],
                            'y',sgn*f['center_y'],f['thickness'],WHITE,cfg['semantic']['frame'])
    # Revolved wheel profile with a red recessed web and dark outer running surface.
    for n,xa in enumerate(cfg['axle']['x'],1):
        for side,sgn in SIDES:
            path=f'{root}/wheel_{n}_{side}'
            stage.RemovePrim(path); stage.RemovePrim(path+'_flange')
            xform(stage,path,(xa,sgn*w['center_y'],w['tread_radius']))
            rings=c['wheel_profile']
            count=w['segments']; angles=np.arange(count)*2*np.pi/count
            profile=np.asarray(rings,float)*np.array([w['width'],w['tread_radius']])
            tangents=np.diff(profile,axis=0)
            seg_n=np.c_[tangents[:,0],-tangents[:,1]]          # (radial, axial) normal of each profile segment
            seg_n/=np.maximum(np.linalg.norm(seg_n,axis=1,keepdims=True),1e-12)
            crease=np.cos(np.radians(c['wheel_crease_deg']))
            def end_normal(j,k):
                """Normal of segment j at profile point k: averaged with the neighbour only across gentle bends."""
                o=j-1 if k==j else j+1
                if 0<=o<len(seg_n) and seg_n[j]@seg_n[o]>=crease:
                    v=seg_n[j]+seg_n[o]; return v/np.linalg.norm(v)
                return seg_n[j]
            # Two vertex rings per profile segment, so sharp rim/web/hub corners stay crisp;
            # face index of segment j, sector i remains j*count+i (material subsets unchanged).
            pts=[]; normals=[]; ids=[]; counts=[]
            for j in range(len(rings)-1):
                for k in (j,j+1):
                    axial,radial=rings[k]; nr,ny=end_normal(j,k)
                    pts.extend([(radial*w['tread_radius']*np.cos(a),sgn*axial*w['width'],radial*w['tread_radius']*np.sin(a)) for a in angles])
                    normals.extend([(nr*np.cos(a),sgn*ny,nr*np.sin(a)) for a in angles])
                base=2*j*count
                for i in range(count):
                    ids.extend([base+i,base+(i+1)%count,base+count+(i+1)%count,base+count+i]); counts.append(4)
            m=mesh(stage,path+'/profile',pts,counts,ids,RED,cfg['semantic']['wheel'])
            m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(normals,dtype='float32')))
            m.SetNormalsInterpolation('vertex')
            # Dark tread is a material subset, leaving a continuous editable wheel surface.
            subset=UsdGeom.Subset.Define(stage,path+'/profile/tread')
            subset.CreateElementTypeAttr('face'); subset.CreateFamilyNameAttr('materialBind')
            subset.CreateIndicesAttr(list(range(c['tread_profile_segment']*count,(c['tread_profile_segment']+1)*count)))
            flange=UsdGeom.Subset.Define(stage,path+'/profile/flange')
            flange.CreateElementTypeAttr('face')
            flange.CreateIndicesAttr(list(range(3*count,6*count)))
            # Preserve the former flange path and attachment origin without duplicating surfaces.
            yf=sgn*(w['center_y']-w['width']/2-w['flange_thickness']/2)
            anchor=xform(stage,path+'_flange',(xa,yf,w['tread_radius']))
            anchor.GetPrim().CreateRelationship('portal_sim:geometry').SetTargets([flange.GetPath()])
            anchor.GetPrim().SetCustomDataByKey('portal_sim:note','Legacy flange anchor; edit the linked wheel profile subset.')
            m.GetPrim().SetCustomDataByKey('portal_sim:appearance','wheel')
            # Axle end outside the side frame: zinc washer + hex nut (photo). Path of the nut kept as _fastener.
            for key,suffix in (('bearing_washer','washer'),('bearing_fastener','fastener')):
                cap=c[key]
                cylinder_y(stage,f'{root}/bearing_{n}_{side}_{suffix}',
                               (xa,sgn*cap['center_y'],w['tread_radius']),cap['radius'],cap['length'],
                               STEEL,cfg['semantic']['bearing'],cap['segments'])
            col=c['axle_collar']
            inner=w['center_y']+min(p[0] for p in c['wheel_profile'])*w['width']
            cylinder_y(stage,f'{root}/axle_{n}_collar_{side}',
                           (xa,sgn*(inner-col['gap']-col['length']/2),w['tread_radius']),col['radius'],col['length'],
                           STEEL,cfg['semantic']['axle'],col['segments'])
    screws=c['frame_fasteners']
    for side,sgn in SIDES:
        for ix,x in enumerate(screws['x']):
            for iz,z in enumerate(screws['z']):
                cylinder_y(stage,f'{root}/frame_fastener_{side}_{ix}_{iz}',
                               (x,sgn*screws['center_y'],z),screws['radius'],screws['length'],
                               STEEL,cfg['semantic']['frame'],screws['segments'])
    bolts=c['top_fasteners']
    for ix,x in enumerate(bolts['x']):
        for iy,y in enumerate(bolts['y']):
            bolt=cylinder_y(stage,f'{root}/top_fastener_{ix}_{iy}',
                                (x,y,cfg['bolster']['top_plate']['z'][1]+bolts['height']/2),
                                bolts['radius'],bolts['height'],STEEL,cfg['semantic']['bolster'],bolts['segments'])
            bolt.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat_rpy_deg(90,0,0))
            wing=bolts['wing']
            if wing:     # wing nut: flat bar across the hex body
                z0=cfg['bolster']['top_plate']['z'][1]+bolts['height']
                box_rng(stage,f'{root}/top_fastener_{ix}_{iy}_wing',(x-wing['span']/2,x+wing['span']/2),
                            (y-wing['thickness']/2,y+wing['thickness']/2),(z0-0.001,z0+wing['height']),
                            STEEL,cfg['semantic']['bolster'])
    roof=cfg['bolster']['top_plate']['z'][1]
    def upright(path,x,y,z0,radius,height,segments):
        part=cylinder_y(stage,path,(x,y,z0+height/2),radius,height,STEEL,cfg['semantic']['bolster'],segments)
        part.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat_rpy_deg(90,0,0))
    b=c['top_button']
    if b:        # emergency stop: metal base + red cap
        upright(f'{root}/top_button_base',b['x'],b['y'],roof,b['base_radius'],b['base_height'],b['segments'])
        upright(f'{root}/top_button',b['x'],b['y'],roof+b['base_height'],b['radius'],b['height'],b['segments'])
    k=c['top_knob']
    if k:
        upright(f'{root}/top_knob',k['x'],k['y'],roof,k['radius'],k['height'],k['segments'])
    # Convert remaining cart boxes into explicit editable meshes, preserving paths and transforms.
    for prim in list(Usd.PrimRange(stage.GetPrimAtPath(root))):
        if not prim.IsA(UsdGeom.Cube): continue
        prim.SetTypeName('Mesh'); m=UsdGeom.Mesh(prim)
        pts=[(-.5,-.5,-.5),(.5,-.5,-.5),(.5,.5,-.5),(-.5,.5,-.5),
             (-.5,-.5,.5),(.5,-.5,.5),(.5,.5,.5),(-.5,.5,.5)]
        m.CreatePointsAttr(pts); m.CreateFaceVertexCountsAttr([4]*6)
        m.CreateFaceVertexIndicesAttr([0,3,2,1,4,5,6,7,0,1,5,4,1,2,6,5,2,3,7,6,3,0,4,7])
        m.CreateSubdivisionSchemeAttr('none')
    apply_appearance(stage,cfg,root,cart_root=cart_root,splat_path=splat_path,resources=resources)
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.IsA(UsdGeom.Gprim) or (prim.GetParent().GetPath()==Sdf.Path(root)):
            prim.CreateAttribute('portal_sim:component_id',Sdf.ValueTypeNames.String).Set(str(prim.GetPath()).removeprefix(root+'/'))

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

def srgb_to_linear(c):
    c=np.clip(c,0,1); return np.where(c<=0.04045,c/12.92,((c+0.055)/1.055)**2.4)

def linear_to_srgb(c):
    c=np.clip(c,0,1); return np.where(c<=0.0031308,c*12.92,1.055*c**(1/2.4)-0.055)

class SplatField:
    """Cart-only 3DGS splats evaluated as anisotropic Gaussians (DC colour, opacity, scale, orientation)."""
    def __init__(self,path,bake):
        from scipy.spatial import cKDTree
        gs_stage=Usd.Stage.Open(str(path)); prim=gs_stage.GetDefaultPrim().GetChild(SPLAT_CHILD)
        self.pos=np.asarray(prim.GetAttribute('positions').Get(),float)
        sh=np.asarray(prim.GetAttribute('radiance:sphericalHarmonicsCoefficients').Get()).reshape(len(self.pos),-1,3)[:,0]
        self.lin=srgb_to_linear(.5+0.28209479177387814*sh)        # DC radiance treated as display sRGB
        self.opacity=np.asarray(prim.GetAttribute('opacities').Get(),float)
        q=np.array([[x.GetReal(),*x.GetImaginary()] for x in prim.GetAttribute('orientations').Get()],float)
        w,x,y,z=(q/np.linalg.norm(q,axis=1,keepdims=True)).T
        R=np.stack([1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),
                    2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),
                    2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],1).reshape(-1,3,3)
        s2=np.asarray(prim.GetAttribute('scales').Get(),float)**2+bake['extra_sigma']**2
        self.precision=np.einsum('nij,nj,nkj->nik',R,1/s2,R)       # R diag(1/s^2) R^T
        self.tree=cKDTree(self.pos); self.bake=bake
    def sample(self,points,normals,chunk=16384):
        """Opacity-weighted Gaussian colour at surface points; splats behind the outward surface are ignored."""
        b=self.bake; color=np.zeros((len(points),3)); weight=np.zeros(len(points))
        for s in range(0,len(points),chunk):
            p=points[s:s+chunk]; n=normals[s:s+chunk]
            dist,ix=self.tree.query(p,k=b['query_neighbors'],distance_upper_bound=b['query_radius'])
            ok=np.isfinite(dist); ix=np.where(ok,ix,0)
            d=self.pos[ix]-p[:,None]
            w=self.opacity[ix]*np.exp(-0.5*np.einsum('bki,bkij,bkj->bk',d,self.precision[ix],d))*ok
            w[np.einsum('bki,bi->bk',d,n)<-b['back_tolerance']]=0
            weight[s:s+chunk]=w.sum(1)
            color[s:s+chunk]=np.einsum('bk,bkc->bc',w,self.lin[ix])/np.maximum(w.sum(1),1e-12)[:,None]
        return color,weight

def cart_frame_points(stage,prim,cart_root):
    points=np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get(),dtype=float)
    local=UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    parent=UsdGeom.Xformable(stage.GetPrimAtPath(cart_root)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse()
    return (np.c_[points,np.ones(len(points))]@np.asarray(local*parent))[:,:3]

def build_atlas(points,counts,indices,bake):
    """Box-projection UV atlas: faces grouped by dominant outward-normal axis, split into connected
    charts, shelf-packed at a fixed texel size. Returns face-varying st and per-texel surface samples."""
    starts=np.r_[0,np.cumsum(counts)[:-1]]
    faces=[np.asarray(indices[s:s+c]) for s,c in zip(starts,counts)]
    center=points.mean(0)
    normals=[]
    for f in faces:                                   # Newell normal, oriented away from the part centroid
        v=points[f]; n=np.cross(v,np.roll(v,-1,0)).sum(0); n/=max(np.linalg.norm(n),1e-12)
        normals.append(-n if n@(v.mean(0)-center)<0 else n)
    normals=np.asarray(normals); axis=np.abs(normals).argmax(1)
    group=axis*2+(normals[np.arange(len(faces)),axis]<0)
    _,vkey=np.unique(np.round(points,6),axis=0,return_inverse=True); vkey=vkey.ravel()
    parent=list(range(len(faces)))
    def find(i):
        while parent[i]!=i: parent[i]=parent[parent[i]]; i=parent[i]
        return i
    seen={}
    for fi,f in enumerate(faces):
        for k in vkey[f]:
            key=(group[fi],k)
            if key in seen: parent[find(fi)]=find(seen[key])
            else: seen[key]=fi
    roots=np.array([find(i) for i in range(len(faces))])
    charts=[np.flatnonzero(roots==r) for r in np.unique(roots)]
    texel=bake['texel_size']; pad=bake['padding_px']
    while True:
        boxes=[]
        for ch in charts:
            a=axis[ch[0]]; uv_axes=[i for i in range(3) if i!=a]
            pts=np.concatenate([points[faces[fi]][:,uv_axes] for fi in ch])
            lo=pts.min(0); size=np.ceil((pts.max(0)-lo)/texel).astype(int)+1+2*pad
            boxes.append((uv_axes,lo,size))
        width=1<<int(np.ceil(np.log2(max(max(b[2][0] for b in boxes),np.sqrt(sum(b[2].prod() for b in boxes))*1.15))))
        order=sorted(range(len(charts)),key=lambda i:-boxes[i][2][1])
        x=y=row=0; offsets={}
        for i in order:                               # shelf packing, tallest charts first
            w,h=boxes[i][2]
            if x+w>width: x=0; y+=row; row=0
            offsets[i]=(x,y); x+=w; row=max(row,h)
        height=1<<int(np.ceil(np.log2(y+row)))
        if max(width,height)<=bake['max_texture_size']: break
        texel*=1.25
    st=[None]*len(faces)
    sample_pos=np.zeros((height,width,3)); sample_n=np.zeros((height,width,3)); filled=np.zeros((height,width),bool)
    for i,ch in enumerate(charts):
        uv_axes,lo,_=boxes[i]; ox,oy=offsets[i]
        for fi in ch:
            v3=points[faces[fi]]
            px=(v3[:,uv_axes]-lo)/texel+np.array([ox+pad,oy+pad])
            st[fi]=np.c_[px[:,0]/width,1-px[:,1]/height]
            for t in range(1,len(v3)-1):              # fan triangles; caps are already ear-clipped
                tri=px[[0,t,t+1]]; tri3=v3[[0,t,t+1]]
                x0,y0=np.floor(tri.min(0)).astype(int); x1,y1=np.ceil(tri.max(0)).astype(int)
                gx,gy=np.meshgrid(np.arange(x0,x1)+.5,np.arange(y0,y1)+.5)
                T=np.array([tri[1]-tri[0],tri[2]-tri[0]]).T
                if abs(np.linalg.det(T))<1e-12: continue
                l12=np.linalg.solve(T,np.stack([gx.ravel()-tri[0,0],gy.ravel()-tri[0,1]]))
                bary=np.vstack([1-l12.sum(0),l12]).T
                inside=(bary>=-1e-4).all(1)
                cx=gx.ravel()[inside].astype(int); cy=gy.ravel()[inside].astype(int)
                sample_pos[cy,cx]=bary[inside]@tri3; sample_n[cy,cx]=normals[fi]; filled[cy,cx]=True
    st=np.concatenate(st).astype('float32')
    return st,sample_pos,sample_n,filled,{'texel_size':texel,'charts':len(charts),'size':[width,height]}

def apply_appearance(stage,cfg,root,*,cart_root,splat_path,resources):
    from PIL import Image
    from scipy.ndimage import distance_transform_edt
    c=cfg['reconstruction']; settings=c['appearance']; bake=settings['bake']
    textured=settings['textured_categories']
    field=SplatField(splat_path,bake) if textured else None
    texdir=resources.writable('assets/cart/textures'); texdir.mkdir(parents=True,exist_ok=True)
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
    resources.writable('assets/cart/appearance.json').write_text(json.dumps({
        'method':'photo-calibrated base albedo per category (2026-12-11); for appearance.textured_categories the base is '
                 'modulated by 3DGS DC colour relative to the category median, sampled as opacity-weighted anisotropic '
                 'Gaussians on a box-projection UV atlas (face-varying st). DC radiance is a colour proxy, not reflectance.',
        'reference_linear':{k:(None if v is None else v.round(4).tolist()) for k,v in reference.items()},
        'parts':stats},indent=2),newline='\n')
