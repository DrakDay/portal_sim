"""Box-projection UV atlas for the cart meshes. Pure numpy: no pxr, no Isaac Sim, no USD.

Split out of sim/scene_builder/cart/refinement.py (2026-12-20) and listed in PURE_SIM_MODULES, so the
packing can be unit-tested on plain arrays. It is the one piece of the appearance bake that is a
self-contained geometry problem: given a mesh's points and face indices, where does each face land in the
texture, and which surface point does each texel see.
"""
from __future__ import annotations

import numpy as np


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
