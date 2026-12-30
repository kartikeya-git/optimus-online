"""For every move of the fold: is there a click at its start and at its end (a small overlap just beside the rest), and how strong.  python clicks_i.py CACHE.solids"""
import os,sys,pickle,numpy as np; H=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[H,H+'/../d',H+'/../f']
import kin; from manifold3d import Manifold as M, Mesh64
d=pickle.load(open(sys.argv[1],'rb')); m=kin.Model('I')
for n,(par,v,f) in d['p'].items(): m.add(n,par,[(M(Mesh64(v,f)),(0,0,0))])
m.strokes=d['s']; P=kin.run(m); names=list(m.parts); BB={n:np.array(m.parts[n].solid.bounding_box()) for n in names}
def sub(n):
    own={n}
    while True:
        k={a for a,r in m.parts.items() if r.parent in own}-own
        if not k: return own
        own|=k
def ov(q,own):
    """largest overlap of the moving group with the rest"""
    O={}; r={}
    def pl(n):
        if n not in O: O[n]=kin.placed(m,q,n)
        return O[n]
    B={}
    for n in names:
        l=BB[n]; c=np.array([(x,y,z) for x in l[[0,3]] for y in l[[1,4]] for z in l[[2,5]]])@q[n][:3,:3].T+q[n][:3,3]; B[n]=(c.min(0),c.max(0))
    for a in own:
        for b in names:
            if b in own or not((B[a][0]<B[b][1]).all() and (B[b][0]<B[a][1]).all()): continue
            v=(pl(a)^pl(b)).volume()
            if v>.004: r[(a,b)]=round(v,3)
    return r
for i,(ph,lab,mv) in enumerate(m.strokes):
    done=set()
    for x in kin.expand(m,mv):
        n=x[1]; 
        if n.endswith('_B') or n in done: continue
        done.add(n); own=sub(n); L=x[4] if x[0]=='rot' else np.linalg.norm(x[2])
        if abs(L)<.1: continue
        par=m.parts[n].parent
        out=[]
        for t0,sg in ((0,1),(1,-1)):
            best={}
            for st in ([v for v in (1.5,3,5,7,9,12,15,19,24,30) if v<=max(abs(L)*.5,8)] if x[0]=='rot' else [v for v in (.3,.5,.7,.9,1.2,1.6) if v<=abs(L)]):
                t=t0+sg*st/abs(L)
                if not 0<=t<=1: continue
                for k,v in ov(kin.apply(m,P[i],mv,t),own).items(): best[k]=max(best.get(k,0),v)
            b=max(best.items(),key=lambda z:z[1]) if best else (None,0); out.append(('ok  ' if b[1]>.012 else 'NONE')+f' {b[1]:.3f} {b[0][0]+"/"+b[0][1] if b[0] else "-"}')
        print(f'{i+1:2d} {n:8s} on {par:8s} {x[0]:5s} {abs(L):6.1f}  start: {out[0]:34s} end: {out[1]:34s}')
