"""Quick orthographic painter renderer (matplotlib) for study sheets."""
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
VIEWS={ # (right axis, up axis, view dir toward camera)
 'front':(np.array([1,0,0]),np.array([0,0,1]),np.array([0,-1,0])),
 'back': (np.array([-1,0,0]),np.array([0,0,1]),np.array([0,1,0])),
 'side': (np.array([0,-1,0]),np.array([0,0,1]),np.array([1,0,0])),   # right side, front to the left... 
 'left': (np.array([0,1,0]),np.array([0,0,1]),np.array([-1,0,0])),
 'top':  (np.array([1,0,0]),np.array([0,-1,0]),np.array([0,0,1])),
}
def iso(az=-35,el=25):
    a,e=np.radians(az),np.radians(el)
    d=np.array([np.sin(a)*np.cos(e),-np.cos(a)*np.cos(e),np.sin(e)])
    r=np.cross([0,0,1],d);r/=np.linalg.norm(r);u=np.cross(d,r)
    return r,u,d
def draw(ax,parts,view='front',offset=(0,0),scale=1.0,light=None,edge=False,maxfaces=None,keep=None,left=None):
    r,u,d=VIEWS[view] if isinstance(view,str) else view
    L=(d+ -0.45*r+0.6*u) if light is None else light
    L=L/np.linalg.norm(L)
    polys=[];cols=[];depth=[]
    for k,items in parts.items():
        if keep and k not in keep:continue
        for v,f,c in items:
            v=v*scale
            tri=v[f]
            n=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
            nn=np.linalg.norm(n,axis=1);ok=nn>1e-9
            tri,n=tri[ok],n[ok]/nn[ok,None]
            vis=(n@d)>0
            tri,n=tri[vis],n[vis]
            if not len(tri):continue
            sh=.42+.58*np.clip(n@L,0,1)+.12*(n@d)
            p2=np.stack([tri@r,tri@u],-1)+offset
            polys.append(p2);depth.append((tri@d).mean(1))
            cc=np.clip(np.outer(sh,c[:3]),0,1)
            cols.append(cc)
    P=np.concatenate(polys);D=np.concatenate(depth);C=np.concatenate(cols)
    if left is not None:
        P=P+[left-P[...,0].min()+offset[0]*0,0]
    o=np.argsort(D);P,C=P[o],C[o]
    ax.add_collection(PolyCollection(P,facecolors=C,edgecolors=C if not edge else 'k',linewidths=.15 if not edge else .05))
    lo,hi=P.reshape(-1,2).min(0),P.reshape(-1,2).max(0)
    return lo,hi
