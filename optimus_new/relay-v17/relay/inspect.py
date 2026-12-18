"""An offline drawing viewer. Each stop comes from a rigid placement in layout."""
import base64,csv
from .source import ROOT,OUT,np,json,rig,bb
from .layout import STAGES,frames,standing,I,ry
from .views import COLORS,ALT
from .screen import groups,combine
from .data import assembly

def make():
    D=assembly()
    sets=groups(D)
    blob=bytearray()
    components=[]
    cases=[]
    poses=[frames(i) for i in range(len(STAGES)+1)]
    stills=[('robot',1,0,'Standing robot'),*STAGES,('truck',5,90,'Set the truck down on its wheels')]
    rotations={'crests','stance','mantles','align','elbows','open','wings','stacks','visor','tips','twist','lip','nose_out','nose_fold','nose_up','turn_half','turn','joint','arches','forward','top','deck','truck'}
    def col(d,key):
        return np.clip(np.rint((1.055*np.array(d[key])**(1/2.4)-.055)*255),0,255)
    for group,items in sets.items():
        start=len(blob)//12
        for part in items:
            pts=part.v[part.f].reshape(-1,3)
            assert abs(pts).max()<512
            out=np.empty(len(pts),dtype=[('xyz','<i2',3),('a','u1',3),('b','u1',3)])
            out['xyz']=np.round(pts*64)
            out['a']=col(COLORS,part.color);out['b']=col(ALT,part.color)
            blob.extend(out.tobytes())
        components.append(dict(group=group,start=start,count=len(blob)//12-start,entries=len(items)))
    samples=20
    verts={k:np.vstack([p.v for p in pieces]) for k,pieces in sets.items()}
    with (OUT/'motion.csv').open('w') as fp:
        w=csv.writer(fp);w.writerow(['stop','reference_sheet','action','value','unit','moving_groups'])
        for i,(name,sheet,amount,label) in enumerate(stills):
            j=min(i,len(poses)-1)
            pose=poses[j];moved=[]
            # Hold the chest in the hand as the yoke swings beneath it.
            base=standing@ry(180,0,44)@np.linalg.inv(pose['torso']) if i==j else I
            tr={k:base@m for k,m in pose.items()}
            if i:moved=[k for k in pose if not np.allclose(tr[k],previous[k])]
            previous=tr
            bounds={k:bb(rig.apply(tr[k],verts[k])).round(4).tolist() for k in pose}
            unit='deg' if name in rotations else 'mm'
            w.writerow([i,sheet,label,amount,unit,' '.join(moved)])
            # Record actual poses along each joint path for manual scrubbing.
            # Stationary groups inherit the current stop to keep the file small.
            mid=[]
            if 1<=i<=len(STAGES):
                for sub in range(1,samples):
                    partial=frames(i-1+sub/samples)
                    stand=standing@ry(180,0,44)@np.linalg.inv(partial['torso'])
                    xm={k:stand@partial[k] for k in moved}
                    mid.append(dict(pose={k:m.T.round(9).ravel().tolist() for k,m in xm.items()},
                                    boxes={k:bb(rig.apply(m,verts[k])).round(4).tolist() for k,m in xm.items()}))
            cases.append(dict(mid=mid,key=name,sheet=sheet,label=label,travel=(str(amount)+('°' if unit=='deg' else ' mm')) if i else '',
                         moved=moved,pose={k:m.T.round(9).ravel().tolist() for k,m in tr.items()},boxes=bounds))
    doc=(ROOT/'relay'/'inspect.html').read_text()
    doc=doc.replace('/*METADATA*/null',json.dumps(dict(parts=components,cases=cases),separators=(',',':')))
    (OUT/'inspect.html').write_text(doc.replace('@mesh@',base64.b64encode(blob).decode()))
    print(len(components),'rigid groups',len(cases),'poses')
if __name__=='__main__':make()
