"""the new truck front as a study: outer shapes only, at proportions that leave room for head, nose and arms"""
import os,sys,pickle,numpy as np; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[HERE,HERE+'/../d',HERE+'/../f']
import model_h as mh; from manifold3d import Manifold as M, OpType
from leg_exact import hull, cyl, uni; from legs_i import bx, clean
D=pickle.load(open(sys.argv[1],'rb'))      # CACHE.solids of model I: the rear of the truck comes from it
rn=lambda q,r: mh.rnd(q,r) if r else q
H=lambda pts,r=0.0: rn(hull(pts),r)
sy=lambda pts: pts+[(-x,y,z) for x,y,z in pts]
two=lambda q: q+q.mirror([1,0,0])
P=[]; A=lambda q,c,mir=True: P.append((two(q) if mir else q,c))
WF=61.0
# ---------------------------------------------------------------- body: lower block, fenders, hood
A(H([(0,5,9),(0,5,46),(45,5,12),(45,5,45),(47,12,10),(47,12,46),(0,34,9),(44,34,12),(0,34,48),(44,34,48),(42,2.6,16),(42,2.6,34),(0,2.6,14),(0,2.6,40)],.6),'orange')
arch_o=[(6,17),(7.5,31),(19,46.5),(31,50.5),(63,50.5),(74.5,42),(80,25)]; arch_i=[(12.5,17),(14.5,29.5),(24,41.5),(33.5,45),(60.5,45),(69,38.5),(73.5,25)]
for k in range(6):
    (y0,z0),(y1,z1)=arch_o[k],arch_o[k+1]; (u0,v0),(u1,v1)=arch_i[k],arch_i[k+1]
    A(H([(x,y,z) for x,dz in ((44,1.2),(58.5,0.6),) for y,z in ((y0,z0+dz),(y1,z1+dz),(u0,v0),(u1,v1))]+[(WF,y*.94+u*.06,z*.94+v*.06-.9) for (y,z),(u,v) in (((y0,z0),(u0,v0)),((y1,z1),(u1,v1)))]+[(WF,u,v) for u,v in ((u0,v0),(u1,v1))],.35),'orange')
A(cyl((30,48,21),(43,48,21),23.6,n=72)^bx(30,58,20,80,0,46),'black')
# hood side: one large plane a side, one crease
A(H([(12,3.5,50.5),(43,4.5,46.8),(49,11,46.8),(57,24,51.2),(57.5,58,51.2),(41,58,55.5),(38,40,57),(12,38,57.5),(12,4,40),(43,5,42),(49,12,42),(57,24,46),(57,58,46),(12,58,46)],.5),'orange')
# hood middle: a raised block that opens into a plateau at the windshield
A(H(sy([(12.6,-.5,55.2),(16.6,.5,50.5),(14.6,12,57.4),(18.4,12,52),(15.6,26,59.0),(20,26,54),(16,40,59.6),(21,40,54)]),.45),'orange',False)
A(H(sy([(15,25,58.9),(27,31.5,58.6),(28,42,59.4),(32,32,54.5),(33,43,55),(15,42,59.8),(15,24,54)]),.45),'orange',False)
A(two(hull([(5.0,17.5,58.6),(9.0,17.5,58.6),(9.6,30,60.3),(5.4,30,60.3),(5.0,17.5,57.5),(9,17.5,57.5),(9.6,30,58.4),(5.4,30,58.4)])),'cut'); A(hull([(4.9,17.4,57.0),(9.1,17.4,57.0),(9.7,30.1,58.6),(5.3,30.1,58.6),(4.9,17.4,56),(9.1,17.4,56),(9.7,30.1,57),(5.3,30.1,57)]),'black')
for k in range(5): A(hull([(4.9+k*.08,18.6+k*2.35+d,57.3+k*.27+e) for d,e in ((0,0),(1.1,.55),(1.1,0))]+[(9.2+k*.08,18.6+k*2.35+d,57.3+k*.27+e) for d,e in ((0,0),(1.1,.55),(1.1,0))]),'dark')
# ---------------------------------------------------------------- the grille: tall, proud, angular
o=[(18.2,15.5),(18.2,46.5),(12.8,54.0)]; i_=[(14.4,19),(14.4,44.6),(10.6,49.8)]
fr=H(sy([(x,-4.5,z) for x,z in o]+[(x-1.1,-6.2,z-.9 if z>20 else z+1.2) for x,z in o]+[(x,3.5,z+(1.6 if z>50 else 0)) for x,z in o]),.35)-hull(sy([(x,y,z) for x,z in i_ for y in (-9,-3.4)]))
A(fr,'silver',False); A(hull(sy([(x+.1,y,z) for x,z in i_ for y in (-3.6,-2.4)])),'black',False)
for k in range(6):
    z=20.0+k*4.95; w=float(np.interp(z+2,[44.6,49.8],[14.1,10.4])); A(H(sy([(w,-5.0,z),(w,-5.4,z+.9),(w,-5.2,z+3.4),(w,-4.4,z+4.1),(w,-3,z),(w,-3,z+4.1)]),.12),'silver',False)
    A(uni(bx(s*w*.5-.16,s*w*.5+.16,-6,-4.9,z+1.1,z+3.2) for s in (1,-1)),'cut',False)
# ---------------------------------------------------------------- headlights: wrap round the corner
def lampbox(x0,y0,x1,y1,z0,z1,d,c,r=.25):
    n=np.array([-(y1-y0),x1-x0]); n=-n/np.linalg.norm(n)*(1 if n[1]>0 else -1); n=np.array([ (y1-y0),-(x1-x0)])/np.hypot(x1-x0,y1-y0); return H([(x+n[0]*k,y+n[1]*k,z) for x,y in ((x0,y0),(x1,y1)) for k in d for z in (z0,z1)],r)
A(H([(20.2,.2,35.2),(20.2,.2,46.0),(45.2,.2,35.2),(45.2,.2,46),(20.2,8,35.2),(45.2,8,46),(45.2,8,35.2),(20.2,8,46)],.3),'silver'); A(H([(45.0,.2,35.2),(45.0,.2,46),(57.2,13.0,36.6),(57.2,13,46),(45,9,35.2),(45,9,46),(56,17,36.6),(56,17,46)],.3),'silver')
for a,b in ((22.6,32.4),(33.4,43.4)): A(bx(a,b,-1,1.4,37.2,44.0),'cut'); A(H([(x,y,z) for x in (a+.05,b-.05) for y in (.1,2) for z in (37.3,43.9)]+[((a+b)/2,-.35,40.6)],.1),'amber')
A(lampbox(46.8,1.9,55.4,11.0,37.6,44.4,(-1,.9),'cut'),'cut')
for k in range(5): A(lampbox(46.8,1.9,55.4,11.0,37.8+k*1.35,38.7+k*1.35,(-1.2,.75),'x',.08),'amber')
A(H([(20.2,.6,27.5),(22.6,.6,27.5),(20.2,.2,46),(22.6,.2,46),(20.2,4,27.5),(22.6,4,27.5),(20.2,5,46),(22.6,5,46)],.3),'silver')
# ---------------------------------------------------------------- lower front: panels, corner guards, tow bar
A(H([(26.5,1.0,11),(26.5,1.0,27),(29,.2,29.4),(41,.2,29.4),(43.6,1,27),(43.6,1,11.5),(41,.8,8.6),(29,.8,8.6),(26.5,6,10),(43.6,6,10),(26.5,6,29),(43.6,6,29)],.4),'orange')
A(H([(45.4,1.4,9.5),(45.4,1.4,26.5),(50.5,3.2,9.5),(50.5,3.2,26.5),(45.4,9,9.5),(50.5,9,26.5),(50.5,9,9.5),(45.4,9,26.5)],.4),'silver')
for z in (13.4,21.6): A(uni([cyl((49.5,4.6,z),(56.4,9.6,z),3.4,n=28),cyl((56.4,9.6,z),(57.2,17,z),3.4,n=28),M.sphere(3.4,28).translate([56.4,9.6,z])]),'silver')
A(uni(cyl((47.9,1.2,z),(47.9,3,z),.95,n=18) for z in (12.4,23.6)),'steel')
A(H([(18.6,-1.5,15.5),(22.6,-1.0,15.5),(20.8,-8.4,5.6),(25.2,-7.6,5.6),(18.6,3,15.5),(22.6,3,15.5),(20.8,-3,5.0),(25.2,-3,5.0),(21,-8.2,9),(25,-7.4,9)],.4),'silver')
A(cyl((0,-6.0,7.4),(21.5,-6.0,7.4),1.9,n=28),'silver'); A(uni([cyl((0,-7.4,13.0),(12,-7.4,13.0),1.35,n=24),M.sphere(1.35,24).translate([12,-7.4,13.0]),cyl((12,-7.4,13.0),(15.6,-3.6,17),1.35,n=24)]),'silver'); A(H(sy([(5.5,-4,9),(5.5,-4,14.5),(4,-6.4,10),(4,-6.4,13.4),(7,3,8),(7,3,16)]),.3),'steel',False)
A(bx(0,40,4,70,11,20),'black')
# ---------------------------------------------------------------- the windshield: 52 degrees from upright, glass as large as before
R=np.radians(52); u=np.array([0,np.sin(R),np.cos(R)]); n=np.array([0,-np.cos(R),np.sin(R)]); F0=np.array([0,41.0,59.0]); W=lambda x,t,h: tuple(F0+u*t+n*h+np.array([x,0,0])); L=34.0
wx=lambda t: 41.0-t*.10
A(H(sy([W(wx(t),t,h) for t in (-1.0,L) for h in (-3.5,0)]+[W(wx(t)-1.2,t,1.0) for t in (.4,L-.4)]),.4),'orange',False)
def pane(e,h0,h1): t0,t1=4.0-e,29.0+e; pts=[(3.1-e,t0),(wx(t0)-4.4+e,t0),(wx(t1)-4.4+e,t1),(3.1-e,t1)]; c=np.mean(pts,0); q=[]
def pane_(e,h0,h1,r=2.0):
    t0,t1=4.0-e,29.0+e; pts=[(3.0-e,t0),(wx(t0)-4.2+e,t0),(wx(t1)-4.2+e,t1),(3.0-e,t1)]; out=[]
    for k,p in enumerate(pts):
        a,b=np.array(pts[k-1])-p,np.array(pts[(k+1)%4])-p; a,b=a/np.linalg.norm(a),b/np.linalg.norm(b); out+=[tuple(np.array(p)+a*r*(1-np.sin(q))+b*r*(1-np.cos(q))) for q in np.linspace(0,np.pi/2,6)]
    return hull([W(x,t,h) for x,t in out for h in (h0,h1)])
A(pane_(1.1,.1,3),'cut'); A(pane_(1.05,-.6,.12),'dark'); A(pane_(.35,-.4,3),'cut'); A(pane_(.4,-1.5,-.35),'black')
for a,b in (((9,2.4),(24,7.0)),): A(uni([cyl(W(31,1.6,1.2),W(22,8.2,1.5),.55,n=14),cyl(W(12.5,7.0,1.4),W(30.5,9.2,1.4),.5,n=14),M.sphere(1.2,18).translate(list(W(31,1.6,1.1)))]),'dark')
A(uni(M.sphere(.5,12).translate(list(W(x,1.5,1.05))) for x in np.arange(6,29,4.2)),'steel')
# cowl under it: one dark band across the whole width
A(H([(0,36.5,58.0),(0,43.5,60.2),(39,37,56.4),(41.5,44,59.6),(0,36.5,54),(0,44,54),(39,37,54),(41.5,44,54)],.2),'dark')
for k in range(3): A(hull([(1+.0,38.4+k*1.7,58.5+k*.52),(37.5,38.7+k*1.7,57.2+k*.62),(1,39.3+k*1.7,59.3+k*.52),(37.5,39.6+k*1.7,58.0+k*.62),(1,39.3+k*1.7,57.5+k*.52),(37.5,39.6+k*1.7,56.4+k*.62)]),'black')
# ---------------------------------------------------------------- cab: low greenhouse, side glass that follows the windshield, flat roof
TOP=np.array(W(0,L,0)); yT,zT=TOP[1],TOP[2]
A(H([(41.2,42,56),(41.2,42,59.6),(41.2,104,59.6),(41.2,104,38),(41.2,64,38),(41.2,58,50),(0,42,56),(0,104,38),(0,104,59.6),(0,46,59.6),(0,64,38)],.5),'orange')
A(H([(41,46,59.3),(41,104,59.3),(wx(L)-.2,yT+1,zT-.6),(37.2,102,zT-.2),(0,46,59.3),(0,104,59.3),(0,yT+1,zT-.6),(0,102,zT)],.5),'orange')
A(H([(0,yT-2.6,zT-1.0),(0,yT-1.4,zT+1.6),(0,yT+8,zT+3.0),(37.2,yT-1.9,zT-1.2),(36.6,yT-.8,zT+1.0),(34,yT+8,zT+2.4),(0,101,zT+2.6),(34,101,zT+2.0),(37.4,102.5,zT-1),(0,102.5,zT-1),(37.6,yT+6,zT-1),(0,yT+6,zT-1.5)],.45),'orange')
sd=lambda pts,x0,x1: hull([(x-(z-59)*.17+d,y,z) for y,z in pts for x,d in ((41.0,x0),(41.0,x1))])
for g,c in (((53.5,61.2),(66.8,61.2),(66.8,73.0)),'q'),(((69.0,61.2),(87.5,61.2),(87.5,76.6),(71.2,76.6),(69,74.8)),'w'): A(sd(g,-.55,3),'cut'); A(sd(g,-1.6,-.5),'black')
A(sd([(89.6,40),(90.1,40),(89.6,77),(90.1,77)],-.4,2),'cut'); A(sd([(57.0,58.2),(89.8,58.2),(89.8,58.7),(57,58.7)],-.4,2),'cut'); A(H([(40.8,81,53.4),(41.9,81.6,53.8),(41.9,86.4,53.8),(40.8,87,53.4),(41.9,81.6,55.2),(41.9,86.4,55.2),(40.8,81,55.6),(40.8,87,55.6)],.15),'dark')
A(H([(41.4,60.5,62.5),(46.6,59.6,62.8),(46.6,59.6,70.4),(41.4,60.5,70.6),(41.4,63,62.5),(46.6,63,62.8),(46.6,63,70.4),(41.4,63,70.6)],.6),'dark')
# roof: a low pod over the hatch, six flat lamps in the visor
A(H(sy([(12.6,yT+9,zT+2.4),(10.2,yT+12,zT+5.4),(14.6,yT+30,zT+6.2),(17.4,yT+31,zT+2.0),(14.6,100.5,zT+5.8),(17.4,101.5,zT+2)]),.45),'orange',False); A(H(sy([(8.4,yT+12.2,zT+5.2),(8.4,yT+12.8,zT+5.75),(12.4,yT+30,zT+6.55),(12.4,99,zT+6.1),(12.4,99,zT+5),(8.4,yT+13,zT+4)]),.15),'dark',False)
for x in (6.4,17.4,28.4): A(H([(x+a,yT+b,zT+c) for a in (-4.2,4.2) for b,c in ((-.4,1.0),(.4,3.0),(5.6,4.3),(7.4,2.6),(7,1.4))],.3),'black'); A(H([(x+a,yT+b,zT+c) for a in (-3.2,3.2) for b,c in ((-.75,1.25),(-.1,2.75),(1.5,2.8),(1.5,1.2))],.1),'amber')
# behind the cab: louvres, exhausts
A(H([(0,104,58),(0,104,zT+1),(37,104,58),(36,104,zT+.4),(0,111,58),(0,111,zT-1),(35,110,58),(34,110,zT-1)],.4),'orange'); A(uni(bx(6,31,110.2,112,60.5+k*3.0,62.2+k*3.0) for k in range(6)),'dark')
EX=len(P); X,Yx=49.8,113.0; oc=lambda r,z,sx=1.0: [(X+r*np.cos(t)*sx,Yx+r*np.sin(t),z) for t in np.linspace(0,2*np.pi,9)[:-1]+np.pi/8]
sh=H(oc(7.2,38.5)+oc(7.2,66.5)+oc(6.2,68.2)+oc(6.2,37),.3); hs=uni(cyl((X+7.6*np.cos(a),Yx+7.6*np.sin(a),z),(X+5.6*np.cos(a),Yx+5.6*np.sin(a),z),.85,n=14) for a in np.radians([0,45,-45,90,-90,135,180,-135]) for z,_ in ((42+4.0*k,0) for k in range(6)))+uni(cyl((X+7.6*np.cos(a)-np.sin(a)*d,Yx+7.6*np.sin(a)+np.cos(a)*d,z),(X+5.6*np.cos(a)-np.sin(a)*d,Yx+5.6*np.sin(a)+np.cos(a)*d,z),.85,n=14) for a in np.radians([0,45,-45,90,-90,135,180,-135]) for d in (-1.55,1.55) for z in (44+4.0*k for k in range(5)))
A(sh-hs,'silver'); A(cyl((X,Yx,40),(X,Yx,66),5.75,n=36),'black'); A(cyl((X,Yx,68),(X,Yx,72.5),4.7,n=36),'steel'); tip=cyl((X,Yx,72),(X,Yx,92),3.6,n=36)-hull([(X+a,Yx+b,c) for a in (-6,6) for b,c in ((-6,95),(-6,91.5),(6,86.5),(6,95))]); A(tip-cyl((X,Yx,84),(X,Yx,95),2.9,n=36),'chrome')
V,log=clean(P[:EX]); print('loose',log[:6]); E_=P[EX:]; V=list(V)
for sd_ in (1,-1):
    hb=bx(*sorted((0,sd_*80)),0,200,-5,200); V+=list(clean([(q^hb,c) for q,c in E_])[0])
O={}; k=0
for q,c in V:
    g=q.to_mesh(); O[f'v{k}_{c}']=np.asarray(g.vert_properties)[:,:3].astype(np.float32); O[f'f{k}_{c}']=np.asarray(g.tri_verts).astype(np.int32); k+=1
# (in the picture the rest of the truck is model I, 5.5 % wider, front wheels 7 mm and tanks 9.5 mm further out)
np.savez(sys.argv[2],**O)
