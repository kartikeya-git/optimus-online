"""Small elbow trial, matches joint diameter, cheek spacing and counterbore."""
import rover as r
import trimesh as tm
from math import pi
r.name='14_Fork'
r.fork(44,66,50,60,163,7.55,175,46,True)
r.box('D',55,0,175.6,21,14,8,.55)
r.name='15_Tongue'
r.axle('M',50.3,59.7,0,163,7.35)
r.box('M',55,0,154,9.4,13,17,.55)
for i in range(3):r.axle('D',52+i*2.3,53+i*2.3,0,163,7.86)
r.axle('-',49,61,0,163,r.CLEAR/2)
solids=[]
for n,seq in r.pieces.items():
    t,m=r.colors(seq)
    solids.append(m)
    t.apply_transform(tm.transformations.rotation_matrix(pi/2,[0,1,0]))
    t.apply_translation(-t.bounds[0])
    p=r.out/'Fit_test'/(n+'.stl')
    p.parent.mkdir(exist_ok=True)
    t.export(p)
    a=tm.load(p)
    assert a.is_volume and a.body_count==1
    print(n,a.extents)
assert (solids[0]^solids[1]).volume()<.0001
