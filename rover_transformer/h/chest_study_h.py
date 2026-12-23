"""Linked chest studies: every moving part has a modelled parent link (beam, post, arm). Study only, not the model.
Run: python chest_study_h.py 1 (or 2, 3): link check, sweep of the new strokes, size and balance."""
import sys; from pathlib import Path; sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np, model_h as mh, kin
from kin import box, cyl, rot_move as R, slide_move as S
_BUILD=mh.build
STEEL=(0.55,0.57,0.6); GD=mh.GREEN_D; X=(1,0,0); Z=(0,0,1); Y=(0,1,0)
FACE=['grille','bumper','bend_A','bend_B','lamp_A','lamp_B']
PY=90.0; LIFT=10.0
def bar(x0,x1,p,q,r=2.6):
    """flat link with round ends between (y,z) points p and q"""
    a=cyl(((x0+x1)/2,p[0],p[1]),'x',r,x1-x0); b=cyl(((x0+x1)/2,q[0],q[1]),'x',r,x1-x0)
    return kin.M.batch_hull([a,b])
def pin(x0,x1,p,r=1.4): return cyl(((x0+x1)/2,p[0],p[1]),'x',r,x1-x0)
def para(d,L,side):
    """parallelogram link vector before/after for a (y,z) displacement d; side picks which way it bulges"""
    d=np.array(d,float); c=np.linalg.norm(d); u=d/c; n=side*np.array([-u[1],u[0]]); h=np.sqrt(L*L-c*c/4)
    v0=-u*c/2+n*h; v1=u*c/2+n*h
    a=np.degrees(np.arctan2(v1[1],v1[0])-np.arctan2(v0[1],v0[0])); a=(a+180)%360-180
    return v0,v1,a
def recut(m,name,cut,only=None):
    p=m.parts[name]; m.parts[name]=kin.Part(name,p.parent,[(s-cut,c) for s,c in p.pieces if not (s-cut).is_empty()],p.role)
def reparent(m,name,par): m.parts[name].parent=par
def face_unit(m):
    """grille, lamps, bumper on one carrier bar"""
    f=box(-30,30,9.5,13.0,24,34)+box(-7,7,6,13,20,48)+box(-30,30,5,12.5,18,25)
    m.add('face',None,[(f,STEEL)],'link')
    for n in FACE: reparent(m,n,'face')
def shoulders(m):
    """fender + front wheel: slides out on two pins, then a parallelogram pair swings it up; it stays upright"""
    v0,v1,a=para((40,44),34,+1)
    tips=[(45.5,46.0),(38.5,38.5)]; piv=[(t[0]-v0[0],t[1]-v0[1]) for t in tips]; OUT=16.0
    fp=None
    for i,(t,p) in enumerate(zip(tips,piv)):
        m.side('flink%d_'%i,'cab',[(bar(39.4,41.6,p,t,2.2)+pin(28,41.6,p)-pin(38,43,t,1.7),STEEL)],'link')
        one=pin(22,45,t); fp=one if fp is None else fp+one
    lug=box(42.0,45.5,35.5,48.5,43.6,48.0)+box(42.0,45.5,34.5,41.5,35.0,46)
    chan=None
    for t,p in zip(tips,piv):
        c=bar(20,41.9,p,t,2.6); chan=c if chan is None else chan+c
    for s_,suf in ((1,'A'),(-1,'B')):
        f=(lambda q:q) if s_>0 else kin.mx
        reparent(m,'fender_'+suf,'flink0_'+suf)
        p=m.parts['fender_'+suf]; m.parts['fender_'+suf]=kin.Part('fender_'+suf,p.parent,[(q-f(chan),c) for q,c in p.pieces]+[(f(fp+lug),STEEL)],p.role)
        hole=chan
        for t in tips: hole=hole+pin(18,46,t,1.8)
        for n in ('cab','hood'): recut(m,n,f(hole))
        boss=box(26,36.9,66,82,44.5,60)-pin(20,42,piv[0],1.4)-pin(20,42,piv[1],1.4)
        c=m.parts['cab']; m.parts['cab']=kin.Part('cab',c.parent,c.pieces+[(f(boss),STEEL)],c.role)
    m.stroke('Shoulders','each front fender with its wheel slides 16 mm out on two pins',S('fender_',(OUT,0,0),ref='flink0_'))
    m.stroke('Shoulders','two parallel links on the cab side swing the fender up and back; it stays upright and becomes the shoulder',
        R('flink0_',(40,*piv[0]),X,a),R('flink1_',(40,*piv[1]),X,a),R('fender_',(40,*tips[0]),X,-a,ref='flink0_'))
def turntable(m,y0=30,tower=False):
    """beam (root): the pelvis slides under it; the sleeve on its mast lifts and turns the whole upper body"""
    beam=box(-6,6,y0,140,33.3,38.6)+box(-2.5,2.5,58,140,28,34)+box(-5,5,58,140,26,28.6)+cyl((0,PY,52),'z',3.6,38)
    if tower: beam=beam+box(-6,6,35.5,43,25.5,38.6)
    post=cyl((0,PY,54.5),'z',6.0,31)-cyl((0,PY,54.5),'z',3.9,40)
    m.add('beam',None,[(beam,STEEL)],'link'); m.add('post','beam',[(post,STEEL)],'link')
    slot=box(-8.4,8.4,26,150,32,42)+box(-14.8,14.8,126,150,32,43.5)
    slot=slot if tower else box(-8.4,8.4,26,150,32,42)
    recut(m,'waist',box(-9,9,100,150,mh.WAIST_TOP,60)+box(-2.8,2.8,100,150,28,34)+box(-5.3,5.3,100,150,25.7,28.9))
    bore=cyl((0,PY,54.5),'z',6.3,45)
    recut(m,'cab',slot+bore); recut(m,'chassis',slot)
    p=m.parts['cab']; hub=cyl((0,PY,60),'z',11,12)-cyl((0,PY,60),'z',6.0,14)+box(-36,36,PY-4,PY+4,56,64)-cyl((0,PY,60),'z',6.0,14)
    web=box(35.0,37.8,92,105,28,37); hub=hub+web+kin.mx(web)
    m.parts['cab']=kin.Part('cab',p.parent,p.pieces+[(hub,STEEL)],p.role)
    reparent(m,'waist','beam'); reparent(m,'chassis','post')
def turn(m,why):
    m.stroke('Turn','pull the upper body up 28.5 mm on its post, so the side panels clear the beam',S('post',(0,0,28.5),sides=False))
    m.stroke('Turn',why,R('chassis',(0,PY,0),Z,180,sides=False))
    m.stroke('Turn','push it down again; it stops 10 mm higher than in the truck, which leaves the hips room to swing',S('post',(0,0,-18.5),sides=False))
def hood_fold(m,deg=-112):
    p=m.parts['hood']; hinge=(54.0,60.0)
    g=box(-24,24,50,54.5,57.0,59.0)+cyl((0,*hinge),'x',1.6,48)
    m.parts['hood']=kin.Part('hood','cab',p.pieces+[(g,STEEL)],p.role)
    m.stroke('Hood','the hood hinges up and lies back against the windshield (piano hinge at the foot of the windshield)',R('hood',(0,*hinge),X,deg,sides=False))
def opt1():
    m=_BUILD(); turntable(m,30,True); face_unit(m); hood_fold(m); shoulders(m)
    d=(13.4,46.0); v0,v1,a=para(d,28,+1)
    base=[(42.0,36.0),(38.8,27.8)]
    tips=[(b[0]+v0[0],b[1]+v0[1]) for b in base]
    for i,(b,t) in enumerate(zip(base,tips)):
        x=(6.3,8.8) if i==0 else (9.2,11.7)
        arm=bar(*x,b,t)+kin.mx(bar(*x,b,t))+pin(-11.7,11.7,b)+pin(-14,14,t)
        m.add('garm%d'%i,'beam',[(arm,STEEL)],'link')
    lug=box(11.9,14.5,9,23.5,8,21)
    p=m.parts['face']; m.parts['face']=kin.Part('face','garm0',p.pieces+[(lug+kin.mx(lug),STEEL)],'link')
    turn(m,'the upper body turns 180 degrees on the post; the grille stays at the front on the beam')
    m.stroke('Chest','two parallel arms swing the grille unit up and back onto the chest; it stays upright',
        R('garm0',(0,*base[0]),X,a,sides=False),R('garm1',(0,*base[1]),X,a,sides=False),R('face',(0,*tips[0]),X,-a,ref='garm0',sides=False))
    print('opt1 arm swing %.0f'%a,'tips',np.round(tips,1).tolist())
    return m
def opt2():
    m=_BUILD(); turntable(m,62); face_unit(m); hood_fold(m)
    py,pz=82.5,47.5
    yoke=bar(50.0,53.0,(py,pz),(28,40))+box(26,53,25.5,30.5,35,43); yoke=yoke+kin.mx(yoke)+box(-30,30,25.5,30.5,35,43)+pin(24,52,(py,pz),2)+kin.mx(pin(24,52,(py,pz),2))
    m.add('yoke','cab',[(yoke,STEEL)],'link')
    p=m.parts['face']; m.parts['face']=kin.Part('face','yoke',p.pieces+[(cyl((0,20,29.5),'y',4,18),STEEL),(box(-4,4,25,30,29,40),STEEL)],'link')
    for s in 'AB':
        x=(1 if s=='A' else -1)
    m.stroke('Stacks','the stacks fold down outward to let the grille past',R('stack_',(41.0,126,56),Y,95))
    m.stroke('Chest','two long side arms swing the grille unit up, over the cab',R('yoke',(0,py,pz),X,-90,sides=False))
    m.stroke('Chest','at the top the grille rolls 180 degrees on the crossbar, or it would arrive upside down',R('face',(0,20,29.5),Y,180,sides=False))
    m.stroke('Chest','the arms swing on down behind the cab',R('yoke',(0,py,pz),X,-90,sides=False))
    shoulders(m)
    turn(m,'the upper body turns 180 degrees, so the grille faces forward')
    return m
def opt3():
    m=_BUILD(); turntable(m,62); face_unit(m); m.parts['face']=kin.Part('face','cab',m.parts['face'].pieces+[(box(-13,-9,10,56,38,43)+box(9,13,10,56,38,43)+box(-13,13,9.5,13,33,43),STEEL)],'link'); hood_fold(m); shoulders(m)
    # chest plate: lies face down on the deck as its top skin; its hidden side is a grille
    pl=box(-29,29,114.2,140.4,66.0,69.0)
    ribs=[(box(-17,17,y,y+1.6,64.9,66.2),mh.SILVER if hasattr(mh,'SILVER') else (0.75,0.77,0.8)) for y in np.arange(117,137,3.2)]
    lamps=[(box(s*23-5,s*23+5,y,y+4,64.9,66.2),mh.AMB) for s in (-1,1) for y in (118,126)]
    lug=box(-26,-20,113.7,116.5,58,67)+box(20,26,113.7,116.5,58,67)
    m.add('cplate','chassis',[(pl,GD)]+ribs+lamps+[(cyl((0,115.4,67.0),'x',1.6,54),STEEL)],'link')
    p=m.parts['chassis']; m.parts['chassis']=kin.Part('chassis',p.parent,p.pieces+[(lug,STEEL)],p.role)
    turn(m,'the upper body turns 180 degrees; the real grille and nose stay on it as the backpack')
    m.stroke('Chest','the deck plate stands up 90 degrees on its hinge and shows the second grille on its hidden side',R('cplate',(0,115.4,67.0),X,90,sides=False))
    return m
OPT={'1':opt1,'2':opt2,'3':opt3}
if __name__=='__main__':
    v=sys.argv[1]; m=OPT[v](); P=kin.run(m); names=list(m.parts); n0=len(_BUILD().strokes)
    if False: base=0
    base=kin.overlaps(m,P[0],[(a,b) for i,a in enumerate(names) for b in names[i+1:]],1)
    print(v,'truck-pose overlaps with links',{k:round(x) for k,x in base.items() if any(q in k for q in ('beam','post','face','yoke','cplate','garm0','garm1','flink0_A','flink1_A'))})
    print(v,'LINK CHECK (parent must touch child at the start and end):')
    bad=[]
    for n in names:
        par=m.parts[n].parent; par='cab' if (n=='chassis') else ('sbox_'+n[-1] if n[:5]=='stack' else par)
        if par is None: continue
        g=[kin.placed(m,Q,n).min_gap(kin.placed(m,Q,par),5) for Q in (P[0],P[-1])]
        if max(g)>0.45: bad.append((n,par,np.round(g,2).tolist()))
    print('   not touching parent:',bad)
    ch=m.children()
    for k in range(n0,len(m.strokes)):
        ph,lab,mv=m.strokes[k]; w={}
        for t in np.linspace(0,1,13)[1:]:
            Q=kin.apply(m,P[k],mv,t,ch)
            mvp=[(a,b) for i,a in enumerate(names) for b in names[i+1:] if {a,b}!={'cab','post'} and m.parts[a].parent!=b and m.parts[b].parent!=a and not np.allclose(np.linalg.inv(P[k][a])@P[k][b],np.linalg.inv(P[k+1][a])@P[k+1][b],atol=1e-6)]
            for key,x in kin.overlaps(m,Q,mvp,3).items(): w[key]=max(w.get(key,0),round(x))
        print(v,'stroke',k+1,ph,lab[:50],'|',w or 'CLEAR')
    leg=set(m.subtree('waist')); T=[n for n in names if n not in leg]
    b=np.array([kin.placed(m,P[-1],n).bounding_box() for n in T]); a=np.array([kin.placed(m,P[-1],n).bounding_box() for n in names])
    print(v,'torso y %.0f..%.0f depth %.0f'%(b[:,1].min(),b[:,4].max(),b[:,4].max()-b[:,1].min()),'robot height %.0f width %.0f'%(a[:,5].max()-a[:,2].min(),a[:,3].max()-a[:,0].min()))
    tot=np.zeros(3);V=0
    for n in names:
        for u in kin.placed(m,P[-1],n).decompose():
            vv=np.asarray(u.to_mesh().vert_properties)[:,:3]; w=u.volume(); tot+=w*vv.mean(0); V+=w
    print(v,'COM y %.0f (feet y 67..139)'%(tot/V)[1])
