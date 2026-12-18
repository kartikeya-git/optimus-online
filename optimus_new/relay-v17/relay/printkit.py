"""Make a prototype kit with separate fasteners, reload every file and measure it."""
import csv
from .trial import *
from .screen import groups,check
DIR=OUT/'prototype'
META=OUT/'checks'
PINS=('crest_pin_','toe_pin_','mantle_pin_','roof_pin_','tip_pin_','visor_pin','pivot_pin_','deck_axis_','slide_pin_','ankle_pin_','hip_pin_','waist_journal','wing_rail','swing_pin','inner_stop','tilt_pin','stack_pin_')
def components():
    data=assembly()
    parts={}
    for n,p in data.items():
        k=n if n.startswith(PINS) else p.group
        parts.setdefault(k,[]).append(p)
    return parts

def fuse(nodes,meta):
    # Local roundoff treatment for tangent detail edges in the print mesh.
    u=md.Manifold.batch_boolean([make(p).with_precision(.0005/450) for p in nodes],md.OpType.Add).remove_degenerates()
    meta.update(welds=0,minor_shells_mm3=[])
    for j in range(5):
        cells=sorted(u.decompose(),key=lambda x:x.volume(),reverse=True)
        for small in cells[1:]:
            assert abs(small.volume())<.01,(nodes[0].name,small.volume(),small.bounding_box())
            meta['minor_shells_mm3'].append(small.volume())
        u=cells[0]
        v,f=tri(u)
        vv,ix,counts=np.unique(v.round(4),axis=0,return_inverse=True,return_counts=True)
        ix=ix.ravel()[f]
        bad=np.where(counts>1)[0]
        if len(bad)==0:
            validate(v,f,u.volume())
            assert u.status()==md.Error.NoError
            return u
        e=np.concatenate([ix[:,[0,1]],ix[:,[1,2]],ix[:,[2,0]]])
        edges,tally=np.unique(np.sort(e,axis=1),axis=0,return_counts=True)
        problem=edges[tally>2]
        fills=[u]
        r=.018
        def cube(x):
            return md.Manifold.cube((2*r,)*3,True).translate(x).with_precision(.0002/450)
        for a,b in problem:
            fills.append(md.Manifold.batch_hull([cube(vv[a]),cube(vv[b])]))
        for a in sorted(set(bad)-set(problem.ravel())):fills.append(cube(vv[a]))
        meta['welds']+=len(fills)-1
        u=md.Manifold.batch_boolean(fills,md.OpType.Add).remove_degenerates()
    raise ValueError('Failed to regularize '+nodes[0].name)

def bed(v,f,name):
    # Choose a planar support face. Place turned pins with circular ends down.
    poses=[I,rx(180),ry(90),ry(-90),rx(90),rx(-90)]
    def area(m):
        a,b,c=rig.apply(m,v)[f].transpose(1,0,2)
        bottom=v@(m[2,:3])
        base=bottom[f].max(axis=1)<bottom.min()+.001
        return np.abs(np.cross(b-a,c-a)[base,2]).sum()/2
    m=max(poses,key=area)
    if name.startswith(('front','drive','tail')):m=ry(-90 if name[-1]=='R' else 90)
    # Compare sections at 0.20 mm. Favour fewer unsupported starts where
    # the alternative still has a substantial footprint on the bed.
    if name in ('waist','shinL','shinR','podL','podR'):m=I
    if name in ('armR','armL'):m=ry(90 if name[-1]=='R' else -90)
    if name in ('handR','handL','head'):m=rx(-90)
    if name in ('roofR','roofL'):m=ry(90 if name[-1]=='R' else -90)
    if name in ('cornerR','cornerL'):m=ry(-90 if name[-1]=='R' else 90)
    if name=='torso':m=ry(90)
    if name.startswith(('mantle_pin','hip_pin','mast','sleeve','ankle_pin')):m=I
    if name.startswith(('crest_pin','deck_axis','waist_journal','roof_pin','tip_pin')):m=rx(-90)
    if name.startswith(('pivot_pin','toe_pin','slide_pin','tilt_pin','visor_pin','runner','lock','swing_pin','wing_rail','stack_pin')):m=ry(90)
    if name.startswith(('tipR','tipL','blasterR','blasterL','visor')):m=I
    a=rig.apply(m,v)
    return T(*-a.min(0))@m,area(m)
def plates(objects,report):
    # Rows on 240 mm square beds with a 5 mm exclusion at all four edges.
    layouts=[]
    for key in sorted(objects,key=lambda k:-report[k]['size'][1]):
        v,f,vol=objects[key]
        w,h,_=report[key]['size']
        assert max(w,h)<230
        for idx,(p,rows) in enumerate(layouts+[({},[])],1):
            r=next((r for r in rows if r[0]+w<=235 and h<=r[2]),None)
            if r is None:
                y=5 if not rows else rows[-1][1]+rows[-1][2]+7
                if y+h>235:continue
                r=[5,y,h]
                rows.append(r)
            if idx>len(layouts):layouts.append((p,rows))
            p[key]=(v+[r[0],r[1],0],f,vol)
            report[key].update(plate=idx,xy=r[:2])
            r[0]+=w+7
            break
    for i,(objects,_) in enumerate(layouts,1):
        write_3mf(DIR/f'plate_{i:02}.3mf',objects)
def read_stl(name,info):
    file=DIR/'parts'/(name+'.stl')
    pts=np.frombuffer(file.read_bytes(),dtype=dtype,offset=84)['points']
    vv,ff=np.unique(pts.reshape(-1,3),axis=0,return_inverse=True)
    vf=rig.apply(np.linalg.inv(np.array(info['to_bed'])),vv)
    m=md.Manifold(md.Mesh64(np.ascontiguousarray(vf),ff.reshape(-1,3).astype(np.uint64)))
    assert m.status()==md.Error.NoError and len(m.decompose())==1,name
    return m
def load():
    report=json.loads((META/'prototype.json').read_text())
    return {n:read_stl(n,q) for n,q in report.items()},report
def export_kit():
    (DIR/'parts').mkdir(exist_ok=True,parents=True)
    objs={};report={}
    for n,ps in components().items():
        q=report[n]=dict(group=ps[0].group,details=[p.name for p in ps])
        print(n,end=' ',flush=True)
        m=fuse(ps,q)
        v,f=tri(m)
        mat,a=bed(v,f,n);v=rig.apply(mat,v)
        q.update(size=v.max(0).tolist(),to_bed=mat.tolist(),base_mm2=a,material_mm3=m.volume())
        write_stl(DIR/'parts'/(n+'.stl'),v,f,m.volume())
        read_stl(n,q)
        objs[n]=(v,f,m.volume())
    print()
    plates(objs,report)
    (META/'prototype.json').write_text(json.dumps(report,indent=1))
    with (DIR/'parts.csv').open('w') as fp:
        w=csv.writer(fp);w.writerow(['item','group','plate','width_mm','length_mm','height_mm','base_mm2','solid_cc'])
        for n,p in report.items():
            w.writerow([n,p['group'],p['plate'],*np.round(p['size'],3),round(p['base_mm2'],2),round(p['material_mm3']/1000,3)])
def fitted(M,report):
    return {n:Piece(n,report[n]['group'],*tri(v),'',v.volume()) for n,v in M.items()}
if __name__=='__main__':export_kit()
