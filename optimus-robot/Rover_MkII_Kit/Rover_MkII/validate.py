from motion import *
from pathlib import Path
import csv
for i,a in P.items():
 assert a.volume()>1
 for j,b in P.items():
    if i<j:assert (a^b).volume()<.0001,(i,j)
print('All 210 pairs clear')
from axes import wheels,direction
for w in wheels:
 pnt=wheels[w][:3]
 for deg in range(0,361,5):
    hit=check([w],pnt,direction(w),deg)
    if hit:raise ValueError(('wheel',w,deg,hit))
 else:print(w,'checked')
for k,(kids,p,axis,end) in joints.items():
 lo,hi={'neck':(-60,60),'waist':(-30,30),'shoulder':(-110,85),'elbow':(-70,70),'wrist':(-90,90),'hip':(-25,30),'knee':(0,50),'ankle':(-20,30)}[k]
 for deg in range(lo,hi+1,5):
    if check(kids,p,axis,deg):raise ValueError((k,deg))
 print(k,lo,hi)
for label,kids,step in [('elbow',[5,6],(0,0,-1)),('knee',[7],(0,0,1)),('ankle',[9],(0,0,-1)),('hip',[7,8,9,11,12],(0,0,-1))]:
 for dist in range(1,31):
    for i in kids:
        q=P[i].translate(np.array(step)*dist)^P[{'elbow':4,'knee':8,'ankle':8,'hip':3}[label]]
        if q.volume()>.001: print('insertion',label,dist,q.volume(),q.bounding_box());break
    else:continue
    break
 else:print('insert ok',label)
with open('Mesh_checks.csv','w') as f:
 w=csv.writer(f);w.writerow(['STL file','X mm','Y mm','Z mm','Triangles','Watertight','Bodies','Volume mm3'])
 for path in sorted(Path('STL').glob('*.stl'))+sorted(Path('Fit_test').glob('*.stl')):
    t0=t.load(path)
    print(path, t0.is_volume,t0.body_count,t0.euler_number, t0.area_faces.min(),t0.nondegenerate_faces().all())
    assert t0.is_volume and t0.body_count==1
    w.writerow([path.name,*t0.extents.round(2),len(t0.faces),t0.is_watertight,t0.body_count,round(t0.volume,1)])
