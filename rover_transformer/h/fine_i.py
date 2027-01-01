"""Collisions in fine steps: every pair of parts that moves against each other, right, middle and left against right (the left side is the right one's mirror image).
    python fine_i.py CACHE.solids 1-53 [.8]                 the fold, step by step, a look every .8 mm of the fastest point
    python fine_i.py CACHE.solids knee,hip,... [1.5]        the posable joints, every 1.5 degrees; also: presets, doors (the chest doors with the arms in every position)
What it lists is the volume (mm3) in which two parts overlap. A click bump rides over its face with .03 to .12, the hip's ratchet with .3; more than that is a collision."""
import os,sys,pickle,numpy as np; sys.path[:0]=[os.path.join(os.path.dirname(os.path.abspath(__file__)),'..',p) for p in ('h','d','f')]
import kin; from manifold3d import Manifold as M, Mesh64; from multiprocessing import Pool
d=pickle.load(open(sys.argv[1],'rb')); m=kin.Model('I')
for n,(par,v,f) in d['p'].items(): m.add(n,par,[(M(Mesh64(v,f)),(0,0,0))])
m.strokes=d['s']; P=kin.run(m); NN=list(m.parts); STEP=float(sys.argv[3]) if len(sys.argv)>3 else .8; FOLD=sys.argv[2][0].isdigit()
B0={n:np.array(m.parts[n].solid.bounding_box()) for n in m.parts}; CR={n:np.array([(x,y,z) for x in b[[0,3]] for y in b[[1,4]] for z in b[[2,5]]]) for n,b in B0.items()}
pos=lambda q,n: CR[n]@q[n][:3,:3].T+q[n][:3,3]
def jobs(i):
    a,b=P[i],P[i+1]; mid=[kin.apply(m,a,m.strokes[i][2],t) for t in np.linspace(0,1,9)]; L=max(sum(np.linalg.norm(pos(mid[k+1],n)-pos(mid[k],n),axis=1).max() for k in range(8)) for n in NN); K=min(160,max(6,int(np.ceil(L/STEP)))); return [(i,float(t)) for t in np.linspace(0,1,K+1)]
def one(k):
    i,t=k; a=P[i]; q=kin.apply(m,a,m.strokes[i][2],t) if t>0 else a; r=[]; mv={n for n in NN if abs(q[n]-a[n]).max()>1e-9}; bb={n:(pos(q,n).min(0),pos(q,n).max(0)) for n in NN}; S={}
    pl=lambda n: S[n] if n in S else S.setdefault(n,m.parts[n].solid.transform(q[n][:3].tolist()))
    for x,u in enumerate(NN):
        for w in NN[x+1:]:
            if u not in mv and w not in mv: continue
            if (u.endswith('_B') and not w.endswith('_A')) or (w.endswith('_B') and not u.endswith('_A')): continue          # the left side is the right one's mirror image: only left against right is new
            if abs(np.linalg.inv(a[u])@a[w]-np.linalg.inv(q[u])@q[w]).max()<1e-7: continue
            if (bb[u][0]>bb[w][1]).any() or (bb[w][0]>bb[u][1]).any(): continue
            X=pl(u)^pl(w); v=X.volume()
            if v>.03: r.append((u,w,round(v,2),np.round(X.transform(np.linalg.inv(q['chest'])[:3].tolist()).bounding_box(),1).tolist()))
    return i,t,r
import model_i as mi, doors_i as D, compact_i as CO
R=P[-1]; lim={q[0]:q[6:9] for q in mi.POSES}; L=[]; DEG=float(sys.argv[3]) if len(sys.argv)>3 else 1.5; FA={'arm':(60,60)}; DO=('rot','wind_',tuple(np.array(D.on(D.DX,0,D.DB))+[0,CO.D,0]),(0,*D.F.U))
if not FOLD:
    for k in sys.argv[2].split(','):
        if k=='presets': L+=[('preset '+n,0,v,0) for n,v in mi.PRESETS.items()]
        elif k=='doors':
            # the doors from their V to all the way open (to shut them the plates have to be folded in first), with the arms in every position
            L+=[(f'doors, arm {a}, elbow {e}',d,{'arm':(a,a),'elbow':(e,e)},d-D.VEE) for a in (0,15,30,45,60,75,90) for e in (0,45,90) for d in (D.VEE,35,65,95)]
        else:
            lo,hi,_=lim[k]
            for name,base in (('straight',{'abd':(0,0),'ank_z':(0,0)}),('stance',{})):
                L+=[(f'{k} {name}',float(a),{**FA,**base,k:(a,0 if name=='straight' or k not in mi.STANCE else mi.STANCE[k])},0) for a in np.linspace(lo,hi,int((hi-lo)/DEG)+1)]
def two(j):
    n,a,v,d=j; q=kin.apply(m,R,mi.pose_moves(v),1.0)
    if d: q=kin.apply(m,q,[(*DO,float(d),None,True)],1.0)
    r=[]; bb={x:(pos(q,x).min(0),pos(q,x).max(0)) for x in NN}; S={}
    pl=lambda x: S[x] if x in S else S.setdefault(x,m.parts[x].solid.transform(q[x][:3].tolist()))
    for i,u in enumerate(NN):
        for w in NN[i+1:]:
            if abs(np.linalg.inv(R[u])@R[w]-np.linalg.inv(q[u])@q[w]).max()<1e-7: continue
            if (bb[u][0]>bb[w][1]).any() or (bb[w][0]>bb[u][1]).any(): continue
            X=pl(u)^pl(w); z=X.volume()
            if z>.03: r.append((u,w,round(z,2),np.round(X.transform(np.linalg.inv(q[u])[:3].tolist()).bounding_box(),1).tolist()))
    return n,a,r
if __name__=='__main__' and FOLD:
    a,b=map(int,sys.argv[2].split('-')); J=[j for i in range(a-1,b) for j in jobs(i)]
    with Pool(3) as p: R=p.map(one,J,chunksize=3)
    O={}
    for i,t,r in R:
        for u,w,v,bx in r: O.setdefault((i+1,u,w),[]).append((v,t,bx))
    for k,l in sorted(O.items(),key=lambda q:(q[0][0],-max(q[1])[0])): print(k,max(l)[0],'mm3 at %.2f'%max(l)[1],max(l)[2],'%.2f-%.2f'%(min(x[1] for x in l),max(x[1] for x in l)))
    print('checked',len(J),'positions of steps',sys.argv[2])
if __name__=='__main__' and not FOLD:
    with Pool(3) as p: Z=p.map(two,L,chunksize=2)
    O={}
    for n,a,r in Z:
        for u,w,v,b in r: O.setdefault((n,u,w),[]).append((v,a,b))
    for k,l in sorted(O.items(),key=lambda q:-max(q[1])[0]): print(k,max(l)[0],'mm3 at',round(max(l)[1],1),max(l)[2],'%.0f..%.0f'%(min(x[1] for x in l),max(x[1] for x in l)))
    print('checked',len(Z),'positions of',sys.argv[2])
