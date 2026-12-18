import trimesh as t,numpy as np,glob,manifold3d as m
paths=sorted(glob.glob('work/*.ply'))
parts={int(path[5:7])*(-1 if '_B.ply' in path else 1):t.load(path,process=False) for path in paths if '13_Test' not in path}
P={i:m.Manifold(m.Mesh64(np.array(a.vertices),np.array(a.faces,dtype=np.uint64))) for i,a in parts.items()}
if len(P)!=21:raise RuntimeError('Run python rover.py in the kit folder first to create the 21 working meshes.')
def check(kids,pt,axis,ang):
  move=t.transformations.rotation_matrix(np.radians(ang),axis,pt)
  for i in kids:
    a=P[i].transform(move[:3])
    b=np.asarray(a.bounding_box()).reshape(2,3)
    for j,c in P.items():
        if j in kids:continue
        d=np.asarray(c.bounding_box()).reshape(2,3)
        if (b[1]<=d[0]+.000001).any() or (d[1]<=b[0]+.000001).any():continue
        q=a^c
        if q.volume()>.002:return (i,j,round(q.volume(),3),np.round(q.bounding_box(),1))
X=(1,0,0);Z=(0,0,1)
joints={'neck':([2],(0,0,204),Z,90),'waist':([1,2,4,5,6,10,-4,-5,-6,-10],(0,0,155),Z,45),'shoulder':([4,5,6,10],(33,0,194),X,130),'elbow':([5,6],(55,0,163),X,120),'wrist':([6],(61,0,125),Z,90),'hip':([7,8,9,11,12],(12,0,139),X,70),'knee':([8,9,11,12],(28,0,94),X,115),'ankle':([9],(45,0,23),X,40)}
if __name__=='__main__':
 for k,(kids,p,axis,end) in joints.items():
  for dr in [-1,1]:
    for deg in range(5,end+1,5):
        c=check(kids,p,axis,deg*dr)
        if c:
            print(k,deg*dr,c,flush=True);break
    else:print(k,'clear',deg*dr,flush=True)
