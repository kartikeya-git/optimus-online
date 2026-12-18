"""Right-hand bench sample of the concealed slide and reversible kneecap."""
from .data import assembly,Piece
from .verify import md,make
from .kit import *
from .source import OUT,bb
from .sweep import Tree,dll,ptr,ct
from itertools import combinations
import struct,lib3mf as mf
P=OUT/'trial'
def model():
    from .printkit import components,fuse
    nodes=components()
    return {k:fuse(nodes[n],{}) for k,n in [('shin','shinR'),('thigh','thighR'),('knee','kneeR'),
            ('deck_axis','deck_axis_R'),('slide_pin','slide_pin_R'),('lock','lockR')]}
def tri(m):
    mesh=m.to_mesh64()
    return mesh.vert_properties[:,:3],mesh.tri_verts.astype(np.int64)
def paths(M):
    dll.insert_test.argtypes=[ptr,ptr,ptr,ct.c_double]
    dll.insert_test.restype=ct.c_int
    ts={k:Tree(Piece(k,k,*tri(v),'',v.volume())) for k,v in M.items()}
    stage=['shin'];result=[]
    for name,axis in [('thigh','-Y'),('slide_pin','-X'),('knee','+Z'),('deck_axis','-Y'),('lock','+X')]:
        d=400.*(1 if axis[0]=='+' else -1)*np.eye(3)['XYZ'.index(axis[1])]
        hits=[s for s in stage if dll.insert_test(ts[name].p,ts[s].p,d.ctypes.data,.08)]
        print(name,axis,'blocked',hits)
        result.append(dict(item=name,approach=axis,blocked=hits))
        stage.append(name)
    for v in ts.values():dll.release(v.p)
    assert not any(q['blocked'] for q in result)
    return result
wrapper=mf.get_wrapper()
dtype=np.dtype([('normal','<f4',(3,)),('points','<f4',(3,3)),('attribute','<u2')])
assert dtype.itemsize==50
def validate(v,f,exact):
    tri=v[f].astype(float)
    normal=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
    assert np.linalg.norm(normal,axis=1).min()>1e-8
    edge=np.vstack([f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]])
    assert len(np.unique(edge,axis=0))==len(edge)
    _,count=np.unique(np.sort(edge,axis=1),axis=0,return_counts=True)
    assert count.min()==count.max()==2
    vol=np.einsum('ij,ij->',tri[:,0],normal)/6
    assert vol>0 and abs(vol/exact-1)<.003,(vol,exact)
    return vol

def write_stl(path,v,f,exact):
    tri=v[f]
    normal=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
    out=np.zeros(len(f),dtype=dtype)
    out['normal']=normal/np.linalg.norm(normal,axis=1)[:,None]
    out['points']=tri
    path.write_bytes(b'Relay | full-scale millimetres'.ljust(80)+struct.pack('<I',len(f))+out.tobytes())
    buf=path.read_bytes()
    pts=np.frombuffer(buf,dtype=dtype,offset=84)['points']
    assert len(pts)==len(f)==struct.unpack('<I',buf[80:84])[0]
    assert np.max(abs(pts-tri))<.00003
    vv,ix=np.unique(pts.reshape(-1,3),axis=0,return_inverse=True)
    return validate(vv,ix.reshape(-1,3),exact)

def write_3mf(path,items):
    model=wrapper.CreateModel()
    model.SetUnit(mf.ModelUnit.MilliMeter)
    for name,(v,f,vol) in items.items():
        obj=model.AddMeshObject()
        obj.SetName(name)
        obj.SetGeometry([mf.Position(tuple(t)) for t in v],[mf.Triangle(tuple(t)) for t in f])
        model.AddBuildItem(obj,wrapper.GetIdentityTransform())
    model.QueryWriter('3mf').WriteToFile(str(path))
    # Read actual build objects, including placement. Reject any skipped item.
    check=wrapper.CreateModel()
    reader=check.QueryReader('3mf')
    reader.ReadFromFile(str(path))
    assert check.GetUnit()==mf.ModelUnit.MilliMeter
    it=check.GetBuildItems()
    seen={}; boxes=[]
    while it.MoveNext():
        item=it.GetCurrent()
        obj=check.GetMeshObjectByID(item.GetObjectResourceID())
        name=obj.GetName()
        assert name not in seen and obj.IsManifoldAndOriented() and obj.IsValid(),name
        ref,faces,vol=items[name]
        v=np.array([list(p.Coordinates) for p in obj.GetVertices()])
        f=np.array([list(t.Indices) for t in obj.GetTriangleIndices()])
        tr=np.array(item.GetObjectTransform().Fields)
        v=v@tr[:3]+tr[3]
        assert np.array_equal(f,faces) and abs(v-ref).max()<.0001,(name,np.max(abs(v-ref)))
        lo,hi=v.min(0),v.max(0)
        assert abs(lo[2])<.001 and lo[:2].min()>=4.999 and hi[:2].max()<=235.001 and hi[2]<=240
        boxes.append((lo[:2],hi[:2]))
        seen[name]=validate(v,f,vol)
    for (l,h),(a,b) in combinations(boxes,2):
        assert max(np.maximum(l,a)-np.minimum(h,b))>=5.99
    assert set(seen)==set(items)
    print(path.name,len(seen),'objects')
    return seen


def export():
    from .sweep import run_stage
    M=model()
    P.mkdir(exist_ok=True)
    seats={'shin':(I,7,7),'thigh':(rx(-90),108,7),'knee':(rx(180),152,7),
           'slide_pin':(ry(-90),199,7),'deck_axis':(rx(90),213,7),'lock':(ry(90),152,68)}
    plate={};checked={};report={}
    for name,m in M.items():
        assert len(m.decompose())==1,(name,[s.volume() for s in m.decompose()])
        v,f=tri(m)
        mat,x,y=seats[name]
        pts=rig.apply(mat,v)
        low=pts.min(0)
        pts=pts-low
        print(name,len(f),pts.max(0))
        file=P/(name+'.stl')
        volume=write_stl(file,pts,f,m.volume())
        report[name]=dict(size_mm=pts.max(0).tolist(),volume_mm3=volume)
        plate[name]=(pts+[x,y,0],f,m.volume())
        soup=np.frombuffer(file.read_bytes(),dtype=dtype,offset=84)['points']
        vv,ff=np.unique(soup.reshape(-1,3),axis=0,return_inverse=True)
        b=md.Manifold(md.Mesh64(np.ascontiguousarray((vv+low)@mat[:3,:3]),ff.reshape(-1,3).astype(np.uint64)))
        assert b.status()==md.Error.NoError and len(b.decompose())==1
        checked[name]=b
    write_3mf(P/'right_shin.3mf',plate)
    order=paths(checked)
    ts={k:Tree(Piece(k,k,*tri(v),'',v.volume())) for k,v in checked.items()}
    # Keep the shin fixed. Turn the cap while the leg is extended, then collapse.
    def case(a,y,l):
        return {k:(ry(a,21,76) if k=='knee' else T(0,y,0) if k=='thigh' else T(l,0,0) if k=='lock' else I) for k in ts}
    tests=[run_stage(ts,'reverse',lambda f:case(180*(1-f),-50,0),.08),
           run_stage(ts,'release',lambda f:case(0,-50,16*f),.08),
           run_stage(ts,'slide',lambda f:case(0,-50*(1-f),16),.08),
           run_stage(ts,'lock',lambda f:case(0,0,16*(1-f)),.08)]
    for t in ts.values():dll.release(t.p)
    assert not any(r['alerts'] for r in tests)
    for a,b in combinations(checked.values(),2):assert a.min_gap(b,1)>.08
    result=dict(parts=report,assembly=order,motion=tests)
    (OUT/'checks'/'trial.json').write_text(json.dumps(result,indent=2))
if __name__=='__main__':export()
