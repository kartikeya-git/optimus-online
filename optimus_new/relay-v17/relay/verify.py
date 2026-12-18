"""Union fixed details for volume and containment checks. No materials assigned."""
from .layout import *
from .source import OUT,json,bb
from .screen import groups
from .data import assembly
from itertools import combinations
import manifold3d as md
from scipy.spatial import ConvexHull
def make(p):
    m=md.Manifold(md.Mesh64(np.ascontiguousarray(p.v),p.f.astype(np.uint64)))
    assert m.status()==md.Error.NoError and m.volume()>0,(p.name,str(m.status()))
    return m
def mass(m):
    data=m.to_mesh64()
    a,b,c=data.vert_properties[data.tri_verts].transpose(1,0,2)
    w=np.einsum('ij,ij->i',a,np.cross(b,c))
    return (w[:,None]*(a+b+c)).sum(0)/(4*w.sum())
def run():
    D=assembly();ms={};model={}
    for k,ps in groups(D).items():
        u=md.Manifold.batch_boolean([make(p) for p in ps],md.OpType.Add)
        assert u.status()==md.Error.NoError and u.volume()>0,k
        ms[k]=u
        model[k]=dict(volume_mm3=u.volume(),solid_regions_mm3=sorted([m.volume() for m in u.decompose() if m.volume()>.001],reverse=True))
    report=dict(groups=model,entries=len(D),count=len(ms),volume_mm3=sum(u.volume() for u in ms.values()))
    for label,t,base in [('robot',0,standing),('truck',len(STAGES),I)]:
        pose=frames(t)
        solids={k:m.transform((base@pose[k])[:3]) for k,m in ms.items()}
        pts={k:m.to_mesh64().vert_properties[:,:3] for k,m in solids.items()}
        bounds={k:bb(v) for k,v in pts.items()}
        overlap=[];gaps=[]
        for a,b in combinations(solids,2):
            lo,hi=bounds[a];u,v=bounds[b]
            if (np.minimum(hi,v)-np.maximum(lo,u)).min()<-1:continue
            meet=solids[a]^solids[b]
            assert meet.status()==md.Error.NoError
            if abs(meet.volume())>1e-5:overlap.append([a,b,meet.volume()])
            gaps.append([a,b,solids[a].min_gap(solids[b],1)])
        xyz=np.vstack(list(pts.values()))
        center=np.average([mass(s) for s in solids.values()],weights=[s.volume() for s in solids.values()],axis=0)
        floor=xyz[:,2].min()
        contact=xyz[xyz[:,2]<floor+.06,:2]
        support=ConvexHull(contact)
        margin=-(support.equations[:,:2]@center[:2]+support.equations[:,2]).max()
        contacts=[k for k,p in pts.items() if p[:,2].min()<floor+.06]
        report[label]=dict(intersections_mm3=overlap,unweighted_material_com=center.tolist(),contacts=contacts,
                      support_margin_mm=margin,closest=sorted(gaps,key=lambda v:v[2])[:12],extents_mm=np.ptp(xyz,axis=0).tolist())
        print(label,report[label]['extents_mm'],overlap,contacts,margin)
    print('distinct bodies within groups',[(k,len(v['solid_regions_mm3'])) for k,v in model.items() if len(v['solid_regions_mm3'])>1])
    (OUT/'checks'/'volume.json').write_text(json.dumps(report,indent=2))
    assert not any(report[n]['intersections_mm3'] for n in ['robot','truck'])
if __name__=='__main__':run()
