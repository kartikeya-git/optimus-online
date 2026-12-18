"""Clearance tests across all printed parts and nominal fastener envelopes."""
from screws import P,screws,t,m,cyl,X,Z,np
from axes import hstations as piv,direction
idx=[0,3,1,0,1,4,5,3,7,8,4,8,8]
poses={'Neutral':{},
       'Stance':{4:9,5:-33,-4:9,-5:-33,7:-8,8:14,9:-6,-7:-8,-8:14,-9:-6},
       'Reach':{1:-12,2:25,4:-43,5:-54,6:-20,-4:25,-5:-35,-6:15}}
def frame(i,angles):
    if i==0:return np.eye(4)
    k=abs(i)
    par=idx[k]
    side=np.sign(i)
    v=np.array(piv[k])*[side,1,1]
    axis=Z if k in (1,2,3,6) else X
    if k>9:axis=np.array(direction(k))*[1,1,side]
    return frame(par if par<4 else par*side,angles)@t.transformations.rotation_matrix(
        np.radians(angles.get(i,0)),axis,v)
def parts():
    assert len(P)==21,'Run python rover.py first'
    items=[(str(i),i,q) for i,q in P.items()]
    for label,src,dest,seat,direction_,d,L in screws:
        u=np.array(direction_)
        p=np.array(seat)
        # Pilot core is intentionally smaller than the pilot. Tapping is a separate operation.
        q=cyl(p-1.75*u,u,1.75,2.90)+cyl(p,u,d,1.5)+cyl(p+d*u,u,L-d,1.23)
        for side in ([1] if src<4 else [1,-1]):
            items.append((label+(' B' if side<0 else ' A'),dest*side if dest>=4 else dest,
                          q if side==1 else q.mirror(X)))
    return items
def checkpose(name,values,objects):
    shapes=[(label,q.transform(frame(i,values)[:3])) for label,i,q in objects]
    bounds=[np.array(q.bounding_box()).reshape(2,3) for label,q in shapes]
    pairs=0
    for i,(l,q) in enumerate(shapes):
        a=bounds[i]
        for j,(other,r) in enumerate(shapes[:i]):
            pairs+=1
            b=bounds[j]
            if (a[1]<=b[0]+1e-6).any() or (b[1]<=a[0]+1e-6).any():continue
            vol=(q^r).volume()
            assert vol<.001,(name,l,other,vol)
    print(name, len(shapes),'bodies including hardware,',pairs,'pairs clear')
if __name__=='__main__':
    objects=parts()
    for name,values in poses.items():checkpose(name,values,objects)
