"""Solid modelling, 3D mecha-chiseling, panel-seam engraving & heavy mechanical joint tools.
Parts are authored at installed tractor coordinates."""
from pathlib import Path
import json, math
import numpy as np
from build123d import Solid, Wire, Face, Plane, export_brep, import_brep, Compound
AXES=np.eye(3)

def B(x,X,y,Y,z,Z):
    assert X>x and Y>y and Z>z,(x,X,y,Y,z,Z)
    return Solid.make_box(X-x,Y-y,Z-z,Plane(origin=(x,y,z)))

def V(axis,a,u,v):
    return [(a,u,v),(u,a,v),(u,v,a)]['xyz'.index(axis)]

def C(axis,a,b,u,v,r):
    assert b>a
    return Solid.make_cylinder(r,b-a,Plane(origin=V(axis,a,u,v),z_dir=tuple(AXES['xyz'.index(axis)])))

def profile(axis,a,b,p):
    assert b>a
    return Solid.extrude(Face(Wire.make_polygon([V(axis,a,*q) for q in p])),tuple(AXES['xyz'.index(axis)]*(b-a)))

def panel(axis,a,b,u,U,v,W,k=2):
    k=min(k,(U-u)*.46,(W-v)*.46)
    return profile(axis,a,b,[(u+k,v),(U-k,v),(U,v+k),(U,W-k),(U-k,W),(u+k,W),(u,W-k),(u,v+k)])

def slot(axis,a,b,u,v,du,dv,r=1.78):
    assert bool(du)!=bool(dv)
    l,m=sorted([u,u+du]);h,j=sorted([v,v+dv])
    if du:h-=r;j+=r
    else:l-=r;m+=r
    return profile(axis,a,b,[(l,h),(m,h),(m,j),(l,j)]).fuse(
        C(axis,a,b,u,v,r),C(axis,a,b,u+du,v+dv,r)).clean()

from .source import rig,bb,tess,CACHE
from .layout import *

def bounds(p):
    b=p.bounding_box()
    return np.array([list(b.min),list(b.max)])
def move(p,m):return rig.place(p,m)
def mirror(p):return p.mirror(Plane.YZ)

def octa(a,b,c,d,k):
    k=min(k,(b-a)*.48,(d-c)*.48)
    return [(a+k,c),(b-k,c),(b,c+k),(b,d-k),(b-k,d),(a+k,d),(a,d-k),(a,c+k)]

def loft(axis,sections,ruled=True):
    return Solid.make_loft([Wire.make_polygon([V(axis,u,*p) for p in pts]) for u,pts in sections],ruled=ruled)

def arc_pts(cu,cv,ru,rv,deg0,deg1,n=7):
    """Sample n points along an elliptical arc for smooth curved armor domes, arches, and hoods."""
    return [(cu+ru*math.cos(math.radians(a)), cv+rv*math.sin(math.radians(a)))
            for a in np.linspace(deg0,deg1,n)]

def prow_pts(pts, center_u, prow_axis_idx, prow_depth, half_span):
    """Bend a 2D polygon into a 3D V-prow/bowed profile by pushing center vertices along one coordinate."""
    out=[]
    for u,v in pts:
        d=abs((u if prow_axis_idx==1 else v)-center_u)
        t=max(0.0, 1.0 - d/max(half_span,1e-4))
        if prow_axis_idx==1: out.append((u, v + prow_depth*t))
        else: out.append((u + prow_depth*t, v))
    return out

def curved_loft(axis,sections):
    """Smooth multi-section compound-curved 3D armor loft (BSpline surface interpolation)."""
    try:
        sh=Solid.make_loft([Wire.make_polygon([V(axis,u,*p) for p in pts]) for u,pts in sections],ruled=False)
        if sh.is_valid and len(sh.solids()):
            return sh
    except Exception:
        pass
    return loft(axis,sections,ruled=True)

def safe_fillet(sh,r=0.8,min_len=2.2):
    """Safely fillet non-trivial edges of a solid for sleek high-poly light-catching bevels."""
    try:
        eds=[e for e in sh.edges() if e.length>=min_len]
        if eds:
            f=sh.fillet(r,eds)
            if f.is_valid and len(f.solids()):
                return f
    except Exception:
        pass
    return sh

def rounded_poly(pts,r=1.5,n=4):
    """Round corners of a 2D polygon into smooth n-segment arcs for sleek high-poly extrusions/lofts."""
    out=[]
    m=len(pts)
    for i in range(m):
        p0=np.array(pts[(i-1)%m],float); p1=np.array(pts[i],float); p2=np.array(pts[(i+1)%m],float)
        v1=p0-p1; v2=p2-p1
        l1=np.linalg.norm(v1); l2=np.linalg.norm(v2)
        if l1<1e-4 or l2<1e-4:
            out.append(tuple(p1)); continue
        u1=v1/l1; u2=v2/l2
        dot=float(np.clip(np.dot(u1,u2),-0.999,0.999))
        ang=math.acos(dot)
        if ang>math.pi-0.05 or ang<0.15:
            out.append(tuple(p1)); continue
        d=min(r/math.tan(ang*0.5), l1*0.42, l2*0.42)
        a=p1+u1*d; b=p1+u2*d
        if n<=1:
            out.append(tuple(a)); out.append(tuple(b))
        else:
            for k in range(n+1):
                t=k/n
                # Quadratic Bezier corner blend
                q=(1-t)**2*a + 2*(1-t)*t*p1 + t**2*b
                out.append((float(q[0]),float(q[1])))
    return out

def bevel(ax,a,b,l,h,p,q,k=2,e=1):
    e=min(e,(b-a)*.4,(h-l)*.3,(q-p)*.3)
    return loft(ax,[(a,octa(l+e,h-e,p+e,q-e,k)),(a+e,octa(l,h,p,q,k)),(b-e,octa(l,h,p,q,k)),(b,octa(l+e,h-e,p+e,q-e,k))])

def sym(P):return P+[(-a,b) for a,b in reversed(P) if a!=0]

# --- 3D Mecha-Chiseling, Panel-Seam Engraving & Mechanical Hardware Primitives ---
def _shrink_poly(pts, scale_f):
    arr=np.array(pts,float)
    ctr=arr.mean(0)
    return [tuple(p) for p in (ctr+(arr-ctr)*scale_f)]

def chisel(axis,a,b,pts,f_a=0.82,f_b=0.88,d_a=None,d_b=None):
    """3D faceted beveled mecha armor plate from an arbitrary polygon."""
    span=b-a
    assert span>0
    da=min(span*0.35, 1.4 if d_a is None else d_a)
    db=min(span*0.35, 1.2 if d_b is None else d_b)
    secs=[]
    if da>1e-4 and f_a<0.999:
        secs.append((a,_shrink_poly(pts,f_a)))
        secs.append((a+da,pts))
    else:
        secs.append((a,pts))
    if db>1e-4 and f_b<0.999:
        if (b-db)>(secs[-1][0]+1e-4):
            secs.append((b-db,pts))
        secs.append((b,_shrink_poly(pts,f_b)))
    else:
        secs.append((b,pts))
    return loft(axis,secs)

def hex_plate(axis,a,b,u0,u1,v0,v1,cu=2.5,cv=2.5,f_a=0.84,f_b=0.90):
    cu=min(cu,(u1-u0)*0.42); cv=min(cv,(v1-v0)*0.42)
    pts=[(u0+cu,v0),(u1-cu,v0),(u1,v0+cv),(u1,v1-cv),(u1-cu,v1),(u0+cu,v1),(u0,v1-cv),(u0,v0+cv)]
    return chisel(axis,a,b,pts,f_a=f_a,f_b=f_b)

def chevron_plate(axis,a,b,u0,u1,v0,v1,tip=3.5,f_a=0.82,f_b=0.92):
    um=(u0+u1)*0.5
    pts=[(um,v0),(u1,v0+tip),(u1,v1-tip),(um,v1),(u0,v1-tip),(u0,v0+tip)]
    return chisel(axis,a,b,pts,f_a=f_a,f_b=f_b)

def diamond_stud(axis,a,b,u,v,r=1.1):
    pts=[(u,v-r),(u+r,v),(u,v+r),(u-r,v)]
    return chisel(axis,a,b,pts,f_a=0.55,f_b=0.95)

def hex_nut(axis,a,b,u,v,r=1.45,bore_r=0.0):
    """Machined 6-sided mecha socket bolt/nut head (optional recessed hex socket)."""
    pts=[(u+r*math.cos(math.pi/3*i),v+r*math.sin(math.pi/3*i)) for i in range(6)]
    sh=chisel(axis,a,b,pts,f_a=0.82,f_b=0.95,d_a=min(0.4,(b-a)*0.3))
    if bore_r>0.1:
        sh=sh.cut(C(axis,a-0.1,b+0.1,u,v,bore_r))
    return sh

def seam_cut(axis,a,b,p0,p1,w=0.85):
    """Crisp recessed panel-line groove cutter from 2D point p0 to p1 along axis a..b."""
    dx,dy=p1[0]-p0[0],p1[1]-p0[1]
    L=math.hypot(dx,dy)
    assert L>1e-4
    nx,ny=-dy/L*(w*0.5), dx/L*(w*0.5)
    pts=[(p0[0]+nx,p0[1]+ny),(p1[0]+nx,p1[1]+ny),(p1[0]-nx,p1[1]-ny),(p0[0]-nx,p0[1]-ny)]
    return profile(axis,a,b,pts)

def engrave(sh,*cutters):
    """Engrave recessed panel lines or bolt pockets cleanly into an armor solid."""
    if not cutters:return sh
    return sh.cut(*cutters)

def rover_slab(axis,a,h,pts,k=0.45):
    """Rover Mk II signature flat-backed polygon armor plate with real chamfered exposed lip."""
    assert abs(h)>1e-4
    idx='xyz'.index(axis)
    wire=Wire.make_polygon([V(axis,a,*q) for q in pts])
    dvec=tuple(AXES[idx]*h)
    s=Solid.extrude(Face(wire),dvec)
    if k>0.05:
        try:
            a_end=a+h
            end_eds=[e for e in s.edges() if abs(tuple(e.start_point())[idx]-a_end)<1e-3 and abs(tuple(e.end_point())[idx]-a_end)<1e-3]
            if end_eds:
                c=s.chamfer(k,None,end_eds)
                if c.is_valid and len(c.solids()):
                    return c
        except Exception:
            pass
    return s

def rover_skin(axis,u0,v0,depth,sweep_u=0.0,sweep_v=0.0,sign=1):
    """Rover Mk II multi-tier swept/raked armor panel factory with real chamfered exposed outer lips.
    axis: 'x','y','z' extrusion normal; sign=+1 extrudes inward (-axis) from depth+e, sign=-1 extrudes +axis."""
    idx='xyz'.index(axis)
    def panel(pts,e=0.0,h=3.5,k=0.45):
        verts=[]
        for u,v in pts:
            w=depth+sign*(e - (u-u0)*sweep_u - (v-v0)*sweep_v)
            verts.append(V(axis,w,u,v))
        face=Face(Wire.make_polygon(verts))
        s=Solid.extrude(face,tuple(AXES[idx]*(-sign*h)))
        if k>0.05:
            try:
                from build123d import Vector
                vset=[Vector(*q) for q in verts]
                end=[ed for ed in s.edges() if all(any((p.center()-q).length<1e-4 for q in vset) for p in ed.vertices())]
                if end:
                    c=s.chamfer(k,None,end)
                    if c.is_valid and len(c.solids()):
                        return c
            except Exception:
                pass
        return s
    return panel

def mech_drum(axis,a,b,u,v,r,grooves=2,g_depth=0.9,g_width=1.2):
    """Heavy-duty ribbed cylindrical mechanical joint drum (elbows, hips, ankles, shoulders)."""
    sh=C(axis,a,b,u,v,r)
    span=b-a
    if grooves>0 and span>grooves*g_width*1.8:
        for i in range(grooves):
            t=a+span*(i+1)/(grooves+1)
            ring=C(axis,t-g_width*0.5,t+g_width*0.5,u,v,r+0.5).cut(C(axis,t-g_width*0.6,t+g_width*0.6,u,v,r-g_depth))
            sh=sh.cut(ring)
    return sh

class Design:
    def __init__(self):self.shapes={}
    def add(self,g,n,c,sh):
        assert n not in self.shapes and sh.is_valid and len(sh.solids()),(g,n)
        self.shapes[n]=(g,c,sh)
    def both(self,g,n,c,sh,common=False):
        for s,k in SIDES:self.add(g if common else g+k,n+'_'+k,c,sh if s==1 else mirror(sh))
    def family(self,g,both=False,common=False):
        def f(n,c,sh):
            if both:self.both(g,n,c,sh,common)
            else:self.add(g,n,c,sh)
        return f
    def write(self,key):
        data={};buf={}
        folder=CACHE/key;folder.mkdir(exist_ok=True)
        for n,(g,c,sh) in self.shapes.items():
            data[n]=dict(group=g,color=c,volume=sum(s.volume for s in sh.solids()),section=key)
            buf[n+'v'],buf[n+'f']=tess(sh)
            export_brep(sh,str(folder/(n+'.brep')))
        np.savez(folder/'parts.npz',**buf)
        (folder/'parts.json').write_text(json.dumps(data,indent=1))
        print(key,len(data))
