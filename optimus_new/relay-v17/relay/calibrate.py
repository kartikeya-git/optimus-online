"""Print the same nominal bores parallel and normal to the bed."""
from .trial import *
import csv

def run():
    bores=[3.24,3.44,3.60,3.8,3.82,4.08,4.24,4.62,4.98,5.12,5.22,5.30,5.48,5.54,5.56,5.84,6.48,7.1,9.28,12.46,12.72]
    thick=7
    centres=[8.]
    for a,b in zip(bores,bores[1:]):
        centres.append(centres[-1]+max(9,(a+b)*.5+3.1))
    length=centres[-1]+10
    assert length < 222
    assert all(centres[i+1]-centres[i]>(a+b)/2+2 for i,(a,b) in enumerate(zip(bores,bores[1:])))
    h=panel('y',0,thick,0,length,0,20,2)
    flat=panel('z',0,thick,0,length,0,20,2)
    p=OUT/'trial'
    p.mkdir(exist_ok=True)
    with (p/'bores.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['index_from_notched_end','centre_mm','diameter_mm'])
        for i,d in enumerate(bores):
            x=centres[i]
            h=h.cut(C('y',-1,8,x,10,d/2))
            flat=flat.cut(C('z',-1,8,x,10,d/2))
            w.writerow([i+1,x,d])
    h=h.cut(B(-1,4,-2,9,14,21))
    flat=flat.cut(B(-1,4,14,21,-2,9))
    parts={}
    for name,o,xy in [('vertical',flat,(8,7)),('horizontal',h,(8,36))]:
        v,f=tess(o)
        m=md.Manifold(md.Mesh64(v,f.astype(np.uint64)))
        v,f=tri(m)
        assert len(m.decompose())==1
        parts[name]=(v+[*xy,0],f,m.volume())
    write_3mf(p/'bore_gauges.3mf',parts)
if __name__=='__main__':run()
