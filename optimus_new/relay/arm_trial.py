"""Rehearse the complete five-piece right arm, using reopened prototype STLs."""
from .printkit import load, fitted, P, META, tri, rig, write_3mf, np, Tree, dll, ct, ptr, json
from .layout import STAGES,frames
from .sweep import run_stage

def export():
    M,report=load()
    order=[('stepR',None),('sliderR','+Y'),('armR','+Y'),('pivot_pin_R','+Z'),('handR','+Y'),('blasterR','+Y')]
    chosen={n:M[n] for n,_ in order}
    plate={}
    x=7
    for name,m in chosen.items():
        v,f=tri(m)
        v=rig.apply(np.array(report[name]['to_bed']),v)
        plate[name]=(v+[x,7,0],f,m.volume())
        x+=np.ptp(v[:,0])+8
    write_3mf(P/'right_arm.3mf',plate)
    # Insert with the stem turned as in truck mode. The pin is vertical here.
    trees={k:Tree(p) for k,p in fitted(chosen,report).items()}
    tools=frames(len(STAGES))
    dll.insert_test.argtypes=[ptr,ptr,ptr,ct.c_double]
    dll.insert_test.restype=ct.c_int
    rows=[]
    for i,(n,axis) in enumerate(order):
        t=trees[n]
        t.place(tools[t.link.group])
        if not axis:continue
        d=400.*np.eye(3)['XYZ'.index(axis[1])]
        blocks=[p for p,_ in order[:i] if dll.insert_test(t.p,trees[p].p,d.ctypes.data,.08)]
        rows.append(dict(item=n,from_side=axis,blocked=blocks))
        assert not blocks,(n,blocks)
    tests=[]
    for i,(key,*_) in enumerate(STAGES):
        if key in ('blasters','grip','elbows','twist','reach'):
            tests.append(run_stage(trees,key,lambda t:frames(i+t),.20))
    for t in trees.values():dll.release(t.p)
    assert len(tests)==5 and not any(r['alerts'] for r in tests)
    (META/'arm_trial.json').write_text(json.dumps(dict(parts=list(chosen),posture='truck',assembly=rows,
        assembly_margin_mm=.08,motion_margin_mm=.20,motion=tests),indent=2))

if __name__=='__main__':export()
