"""Config-driven structural openings, wheel profiles and fasteners of the cart. Needs pxr.

Split out of sim/scene_builder/cart/refinement.py (2026-12-20). Called by sim/scene_builder/cart/build.py
after the compatible component tree is authored; it replaces the placeholder boxes with the revolved wheel
profile, the three-prism truss arms and the modelled details, then hands the finished geometry to the
appearance bake in sim/scene_builder/cart/materials.py.
"""
import numpy as np
from pxr import Usd, UsdGeom, Sdf, Vt

from sim.scene_builder.authoring.usd_prims import SIDES, box_rng, cylinder_y, extrude, mesh, quat_rpy_deg, xform
from sim.scene_builder.cart.materials import apply_appearance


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
