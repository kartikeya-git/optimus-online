from motion import *
screws=[
('waist',3,1,(0,0,144),Z,11,20),
('neck',2,1,(0,0,217),(0,0,-1),13,20),
('wrist',6,5,(61,0,115),Z,10,16),
('shoulder',4,1,(46,0,194),(-1,0,0),13,20),
('elbow',4,4,(46,0,163),(1,0,0),14,18),
('hip',7,3,(22,0,139),(-1,0,0),10,16),
('knee',8,8,(37.6,0,94),(-1,0,0),15.9,20),
('ankle',8,8,(55,0,23),(-1,0,0),16.3,20),
]
from axes import wheels,direction as outward
for i,base in [(10,4),(11,8),(12,8)]:
    d=np.array(outward(i))
    screws.append(('wheel '+str(i),i,base,tuple(np.array(wheels[i][:3])+9*d),tuple(-d),9,16))
def cyl(center,axis,h,r):
    mat=t.geometry.align_vectors([0,0,1],axis)
    mat[:3,3]=center
    return m.Manifold.cylinder(h,r,quality=48).transform(mat[:3])
if __name__=='__main__':
 for label,src,dest,seat,direction,d,L in screws:
    print(label)
    u=np.array(direction);p=np.array(seat)
    for k,solid in [('head',cyl(p-1.75*u,u,1.75,2.9)),('shank',cyl(p,u,d,1.5)),('pilot',cyl(p+d*u,u,L-d,1.20)),('drive',cyl(p,-u,105,3.12))]:
        for j,q in P.items():
            v=(q^solid).volume()
            if v>.0001:print('contact',k,j,round(v,4))
    shell=cyl(p+(d+.1)*u,u,L-d-.15,2.5)-cyl(p+d*u,u,L-d,1.36)
    print('wall',round((shell^P[dest]).volume()/shell.volume(),3))
