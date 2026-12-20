"""Sampling the cart-only 3DGS splats as anisotropic Gaussians, for the appearance bake. Needs pxr.

Split out of sim/scene_builder/cart/refinement.py (2026-12-20). DC radiance is a colour proxy, not recovered
intrinsic reflectance; the bake downstream uses it only as variation relative to a category median, never as
an absolute albedo.
"""
import numpy as np
from pxr import Usd, UsdGeom

from portal_core.colour import srgb_to_linear
from sim.scene_builder.authoring.prim_paths import SPLAT_CHILD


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
