"""Lower triangle count for the CPU path tracer. CAD remains full resolution."""
from .views import *
from .verify import make
def run():
    D=assembly()
    for p in D.values():
        if len(p.f)<80:continue
        m=make(p).simplify(.032)
        if m.volume()<p.volume*.96 or m.num_tri()<10:continue
        q=m.to_mesh64()
        p.v=q.vert_properties[:,:3]
        p.f=q.tri_verts.astype(np.int64)
    print(len(D),sum(len(p.f) for p in D.values()),'render triangles',flush=True)
    glb(D,0,'robot-proof',upright=True)
    glb(D,len(STAGES),'truck-proof')
if __name__=='__main__':run()
