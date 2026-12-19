import numpy as np, tp, kin
m,P=tp.pose_variant(0,0,0,wdrop=36,wout=22)
pts={}
for n,part in m.parts.items():
    T=m.S@P[n]
    for s,_ in part.pieces:
        mm=s.transform(T[:3,:].tolist()).to_mesh()
        v=np.asarray(mm.vert_properties)[:,:3]
        pts[n]=v
allv=np.vstack(list(pts.values()))
print('bbox',allv.min(0).round(0),allv.max(0).round(0))
# height map: rows y_t bins of 20, cols x bins
ys=np.arange(0,440,20); xs=[-140,-110,-80,-55,-30,0,30,55,80,110,140]
print('y_t\\x '+' '.join(f'{x:5d}' for x in xs[:-1]))
for y in ys[:-1]:
    row=[]
    for a,b in zip(xs[:-1],xs[1:]):
        sel=allv[(allv[:,1]>=y)&(allv[:,1]<y+20)&(allv[:,0]>=a)&(allv[:,0]<b)]
        row.append(f'{sel[:,2].max():5.0f}' if len(sel) else '    .')
    print(f'{y:4d}  '+' '.join(row))
for n,v in pts.items():
    print(f'{n:12s} x {v[:,0].min():6.0f}..{v[:,0].max():6.0f} y {v[:,1].min():6.0f}..{v[:,1].max():6.0f} z {v[:,2].min():6.0f}..{v[:,2].max():6.0f}') if n.endswith(('A','_')) or n in('pelvis','torso','chest','head') else None
