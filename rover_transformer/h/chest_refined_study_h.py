"""Refined option 2 study: M-skirt pelvis over the thighs, turn about a post in the pelvis (no waist slide),
grille over the cab on folding arms, black glass on the cab back as the upper chest.
Study only, not the model. Run: python chest_refined_study_h.py (link check, sweep of every stroke, balance).
The sweep skips a part against its own parent."""
import sys; from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
import numpy as np, model_h as mh, kin, chest_study_h as cs
from kin import box, cyl, rot_move as R, slide_move as S
from chest_study_h import bar, pin, para, recut, reparent, STEEL, FACE
_BUILD=mh.build
M=kin.M; X=(1,0,0); Y=(0,1,0); Z=(0,0,1); mx=kin.mx
HY,HZ=135.0,35.5            # hip axis: over the middle of the thigh
PY=114.0                    # turn axis
UP,REST=36.0,31.2           # lift for the turn, then rest height
OUT=21.0
PV=(88.0,48.0)              # pivot of the grille arms on the cab side
HOOD=-113.0
SL=(26.0,25.0)              # last slide of the grille (truck frame before the flip)
SKH=(108.6,30.4)              # front skirt hinge (Y, Z), along X
SSH=(36.4,41.2)              # side skirt hinge (X, Z), along Y
STH=(45.0,108.4)             # step box hinge (X, Y), vertical
FLARE=12.0                   # the side skirts' flare in robot mode
GLASS=(0.03,0.035,0.045)
def both(s): return s+mx(s)
def rx(s,p,a): return s.translate([0,-p[0],-p[1]]).rotate([a,0,0]).translate([0,p[0],p[1]])
def hullp(pts): return M.hull_points(np.array(pts,float))
def swept(): 
    b=box(1.5,34.8,141.3,197,16.4,54.8); v=None
    st=[rx(b,(HY,HZ),a) for a in range(0,-136,-9)]
    return M.batch_boolean([M.batch_hull([p,q]) for p,q in zip(st,st[1:])],kin.m3d.OpType.Add)
def pelvis(m):
    sw=both(swept()+cyl((18.0,HY,HZ),'x',5.9,12.6)+box(11.7,24.3,HY,142,29,41.5))
    keep=[(q-sw,c) for q,c in m.parts['chassis'].pieces]; keep=[(q,c) for q,c in keep if not q.is_empty()]
    well=cyl((0,PY,50),'z',6.5,90)+cyl((0,PY,56),'z',10.5,11)
    keep=[(q-well,c) for q,c in keep]; keep=[(q,c) for q,c in keep if not q.is_empty()]
    lug=None
    for a,b in ((5.4,11.6),(24.4,29.4)):
        l=kin.M.batch_hull([cyl(((a+b)/2,HY,HZ),'x',5.4,b-a),box(a,b,122,132,44,46)])+box(a,b,120,134,44,57); lug=l if lug is None else lug+l
    core=box(-29.7,29.7,112.2,121,40,58)-sw-well
    p=[(both(lug)-both(cyl((15,HY,HZ),'x',2.0,40)),mh.GREY_D),(both(cyl((17.3,HY,HZ),'x',1.9,25)),mh.SILVER),(core,mh.GREEN_D)]
    # M-skirt front: centre plate and two front skirts, hidden under the cab floor in truck mode
    c1=hullp([(sx*w,y,z) for sx in (1,-1) for w,z in ((7.5,32.4),(7.5,27),(5.4,21)) for y in (102.6,107.5)])
    c0=hullp([(sx*w,y,z) for sx in (1,-1) for w,z in ((7.5,31),(7.5,22),(5.5,11.5)) for y in (104.2,109)])
    c2=hullp([(sx*w,y,z) for sx in (1,-1) for w,z in ((3.4,20.6),(2.6,12.6)) for y in (103.4,105)])
    hang=box(-29.7,29.7,111.4,113.5,27,32.4)+box(-29.7,29.7,112.0,116,27,41)-sw
    hang=hang+box(-7.5,7.5,106.5,113.5,27,32.4)-sw+both(box(5,12.6,107,113.5,29.6,32.4)+box(29.0,30.2,107,113.5,28.5,32.4)-sw)+both(cyl((20.8,SKH[0],SKH[1]),'x',0.9,18.6))
    p+=[(c1,mh.SILVER),(c0,mh.GREEN),(c2,mh.YEL),(hang,mh.GREEN_D)]
    mast=cyl((0,PY,35.4),'z',3.6,48.4)+cyl((0,PY,12.6),'z',5.6,2.8)+box(-5,5,104,PY,11.2,14)
    ab=hullp([(sx*w,y,z) for sx in (1,-1) for w,z in ((11,49.4),(12.2,32.4)) for y in (103.6,107.4)]); ab2=hullp([(sx*w,y,z) for sx in (1,-1) for w,z in ((5,47),(7,34)) for y in (102.6,104)])
    p+=[(mast,STEEL),(ab,mh.GREY_D),(ab2,mh.SILVER)]
    m.parts['waist']=kin.Part('waist',None,keep+p,'frame')
    m.parts['chassis']=None; del m.parts['chassis']
    for s in 'AB': del m.parts['hpawl_'+s]
    m.add('post','waist',[(cyl((0,PY,35.7),'z',6.0,42.6)-cyl((0,PY,35),'z',3.9,60),mh.GREY_D)],'link')
    # cab: hub plate over the post (the deck's top plate at its front edge)
    slotk=box(1.0,36,104,112.5,20,33.2)
    recut(m,'cab',cyl((0,PY,40),'z',10.4,45)+box(-14.6,14.6,102,113.6,20,50.5)+box(-30,30,103,113,20,32.9))
    hub=box(-10,10,100,PY,51,61.5)+cyl((0,PY,56.3),'z',10,10.4); hub=hub-cyl((0,PY,45),'z',6.0,24)-cyl((0,PY,45),'z',3.9,30)
    ring=cyl((0,PY,58.4),'z',6.2,2.8)-cyl((0,PY,58),'z',3.9,3.8)
    p=m.parts['cab']; m.parts['cab']=kin.Part('cab','post',p.pieces+[(hub+ring,STEEL)],p.role)
    recut(m,'waist',box(-10.4,10.4,100,PY,50.6,64)+cyl((0,PY,57),'z',10.4,12.8)-cyl((0,PY,40),'z',3.7,60))
    # side panels: hip skirts on the pelvis
    for s,g in (('A',lambda q:q),('B',mx)):
        reparent(m,'tpan_'+s,'waist'); reparent(m,'step_'+s,'tpan_'+s);  recut(m,'tpan_'+s,g(box(20,34.9,100,150,5,60)))
        pp=m.parts['tpan_'+s]; tie=box(34.9,36.6,109,140,30,39.6)+cyl((SSH[0],128.9,SSH[1]),'y',1.7,14)+box(35.0,37.6,122.4,135.4,38,41)-cyl((SSH[0],128.9,SSH[1]),'y',1.15,30)
        m.parts['tpan_'+s]=kin.Part('tpan_'+s,'waist',pp.pieces+[(g(tie),mh.GREEN_D)],pp.role)
        # hip yoke: new knuckle over the middle of the thigh
        h=m.parts['hipj_'+s]; cut=box(-60,60,100,141.5,0,70)+box(-60,60,100,200,0,16.4)
        pc=[(q-cut,c) for q,c in h.pieces]; pc=[(q,c) for q,c in pc if not q.is_empty()]
        kn=cyl((15,HY,HZ),'x',5.4,6)+box(12,18,HY,143,31,40)-cyl((15,HY,HZ),'x',2.0,20)
        m.parts['hipj_'+s]=kin.Part('hipj_'+s,'waist',pc+[(g(kn),mh.GREY_D)],h.role)
def skirts(m):
    """front skirts on a hinge along X; step boxes fold back over the side skirts as their second layer; a blade slides down out of each"""
    y,z=SKH; bore=cyl((20.8,y,z),'x',1.2,40)
    sk=hullp([(w,q,h) for w,h in ((13.0,29.6),(28.6,29.6),(32.6,22),(27,12.5),(13.0,17.5)) for q in (104.6,110.4)])
    sk=sk+cyl((20.8,y,z),'x',1.9,15.4)-bore
    top=hullp([(w,q,h) for w,h in ((14.5,28.6),(27.6,28.6),(28.6,25.2),(14.5,25.2)) for q in (103.9,106)])
    dots=cyl((16,104.4,19.6),'y',0.8,1.2)+cyl((27,104.4,16.4),'y',0.8,1.2)
    m.side('fsk_','waist',[(sk,mh.GREEN),(top,mh.YEL),(dots,mh.YEL)],'frame')
    hx,hy=STH
    for s_,g in (('A',lambda q:q),('B',mx)):
        st=m.parts['step_'+s_]; hole=g(box(38.2,41.4,91.8,106.4,9,30.2)); skin=g(box(30,36.0,80,112,5,36)); 
        pc=[]
        for q,c in st.pieces:
            q=q-hole
            for u,cc in ((q-skin,c),(q^skin,mh.GREEN)):
                if not u.is_empty(): pc.append((u,cc))
        band=g(hullp([(x,q,h) for x in (34.2,35.2) for q,h in ((93.5,27),(97.5,27),(104.5,15),(100.5,15))]))
        brl=cyl((hx,hy,18),'z',1.7,6)+cyl((hx,hy,28),'z',1.7,6)+box(41.8,hx,104,hy,15,21)+box(41.8,hx,104,hy,25,31)
        pc+=[(band,mh.YEL),(g(brl),mh.GREEN_D)]; m.parts['step_'+s_]=kin.Part('step_'+s_,'tpan_'+s_,pc,st.role)
        bl=hullp([(x,q,h) for x in (38.6,41.0) for q,h in ((92.2,29.8),(106,29.8),(106,14),(99,11.4),(92.2,17))])
        m.add('blade_'+s_,'step_'+s_,[(g(bl),mh.GREEN),(g(box(38.45,38.8,97.5,100.5,13.5,24)),mh.YEL)],'frame')
        t=m.parts['tpan_'+s_]; mid=cyl((hx,hy,23),'z',1.7,3.4)+cyl((hx,hy,23),'z',0.8,14)+box(41.5,hx,hy,112,21.4,24.6)
        t_=[(q-g(cyl((hx,hy,23),'z',2.1,18)),c) for q,c in t.pieces]
        m.parts['tpan_'+s_]=kin.Part('tpan_'+s_,'waist',t_+[(g(mid),mh.GREEN_D)],t.role)
        w=m.parts['waist']; ax,az=SSH; pn=cyl((ax,130,az),'y',0.9,18)+box(29,ax,119.4,121.6,az-1.2,az+1.2)+box(29,ax,136.4,138.4,az-1.2,az+1.2)
        m.parts['waist']=kin.Part('waist',None,w.pieces+[(g(pn),mh.GREEN_D)],w.role)
def shoulders(m):
    v0,v1,a=para((40,44),34,+1)
    tips=[(45.5,46.0),(38.5,38.5)]; piv=[(t[0]-v0[0],t[1]-v0[1]) for t in tips]
    fp=chan=None
    for i,(t,p) in enumerate(zip(tips,piv)):
        m.side('flink%d_'%i,'cab',[(bar(39.4,41.6,p,t,2.2)+pin(28,41.6,p)-pin(38,43,t,1.7),mh.ORANGE_D)],'link')
        one=pin(17.5,45,t); fp=one if fp is None else fp+one
        c=bar(20,41.9,p,t,2.6); chan=c if chan is None else chan+c
    lug=box(42.0,45.0,42.5,48.5,43.6,48.0)+box(42.0,45.0,35.5,41.5,35.0,41)+box(45.4,48.3,35.5,48.5,35,48)+pin(44,46,tips[0],1.4)+pin(44,46,tips[1],1.4)
    armslot=bar(20,45.3,PV,(26,29.5),4.2)+box(20,45.3,22,70,25,60)
    for s_,suf in ((1,'A'),(-1,'B')):
        f=(lambda q:q) if s_>0 else mx
        reparent(m,'fender_'+suf,'flink0_'+suf)
        p=m.parts['fender_'+suf]; q0=[(q-f(chan)-f(armslot),c) for q,c in p.pieces]; q0=[(q,c) for q,c in q0 if not q.is_empty()]
        m.parts['fender_'+suf]=kin.Part('fender_'+suf,p.parent,q0+[(f(fp+lug),STEEL)],p.role)
        hole=chan
        for t in tips: hole=hole+pin(18,46,t,1.8)
        for n in ('cab','hood'): recut(m,n,f(hole))
        boss=box(26,36.9,66,82,44.5,60)-pin(20,46,piv[0],1.4)-pin(20,46,piv[1],1.4)
        c=m.parts['cab']; m.parts['cab']=kin.Part('cab',c.parent,c.pieces+[(f(boss),STEEL)],c.role)
        # arm: bar along the sill from the fender to the stack box; the step box rides on it (upper arm), the stacks are the forearm
        S0=(82.0,32.5); E=(111.5,45.0)
        bar_=bar(43.6,47.6,S0,E,3.6)
        m.add('uarm_'+suf,'fender_'+suf,[(f(bar_+pin(42,48,S0,2)),mh.ORANGE_D)],'arm')
        el=bar(39.6,43.3,E,(119,46),3.4)+pin(39.6,47.6,E,1.8)
        sb=m.parts['sbox_'+suf]; tie=box(36,42.5,114,137,44,48)
        m.parts['sbox_'+suf]=kin.Part('sbox_'+suf,'uarm_'+suf,sb.pieces+[(f(el+tie),STEEL)],sb.role)
        st=m.parts['stack_'+suf]; m.parts['stack_'+suf]=kin.Part('stack_'+suf,'sbox_'+suf,st.pieces+[(f(cyl((35.8,119.4,56),'z',2.5,3)+cyl((35.8,132.4,56),'z',2.5,3)),STEEL)],st.role)
        recut(m,'fender_'+suf,f(bar(43.3,48,S0,E,3.9)+bar(43.3,48,S0,(S0[0]+10,S0[1]-31.7),3.9)-pin(42,49,S0,1))); recut(m,'step_'+suf,f(bar(43.3,48,S0,E,3.9)+box(39,48,109,142,41,62))); recut(m,'waist',f(box(29.9,48,112,141,41.0,62)))
    return a,piv,tips,S0,E
def face(m):
    f=box(-30,30,9.5,13.0,28,34)+box(-7,7,6,13,28,48)+cyl((0,18,30.0),'y',2.4,18)
    m.add('face',None,[(f,STEEL)],'link')
    for n in ('grille','lamp_A','lamp_B'): reparent(m,n,'face')
    bp=[((46.0,33.0),(17.0,21.0)),((52.5,33.0),(23.5,21.0))]
    bc=box(-30,30,5,12.5,18,25)+both(box(13.5,16.0,11,25.8,18.8,23.2))
    for i,(b,t) in enumerate(bp):
        x=(16.3,18.4) if i==0 else (19.1,21.2)
        m.add('blink%d'%i,'cab',[(both(bar(*x,b,t,2.0)+pin(13.5,x[1],t)+pin(14,24,b)),STEEL)],'link')
    m.add('bump','blink0',[(bc,STEEL)],'link')
    for n in ('bumper','bend_A','bend_B'): reparent(m,n,'bump')
    ch=both(M.batch_boolean([bar(16.0,21.6,b,t,2.6) for b,t in bp],kin.m3d.OpType.Add)+box(16.0,21.6,42,84,30,36.2)); recut(m,'cab',ch)
    lk=both(M.batch_boolean([bar(16.0,21.6,b,t,2.6) for b,t in bp]+[bar(16.0,21.6,(t[0],t[1]),(t[0]-29,t[1]+12),2.6) for b,t in bp],kin.m3d.OpType.Add)); recut(m,'bumper',lk); recut(m,'bend_A',lk); recut(m,'bend_B',lk)
    ears=both(box(21.7,24.5,43.5,60,30.5,38)+box(12,15.9,43.5,60,30.5,38)+box(12,24.5,53.5,60,36.6,41)-pin(10,26,bp[0][0],1.4)-pin(10,26,bp[1][0],1.4)); p=m.parts['cab']; m.parts['cab']=kin.Part('cab',p.parent,p.pieces+[(ears,STEEL)],p.role)
    m.bp=bp
    d=np.array(SL)/np.hypot(*SL); a=np.array([27.0,29.5])
    rod=both(bar(42.4,44.6,a,a+d*44,2.0))+box(-44.6,44.6,25.2,28.8,27.7,31.3)+cyl((0,27,30.0),'y',3.0,3.6)
    slv=bar(42.2,45.0,a+d*37,a+d*56,3.4)-bar(42.3,46,a-d*5,a+d*95,2.2)+bar(42.2,45.0,a+d*50,PV,3.2)+pin(30,45,PV,2.2)
    m.add('garm','cab',[(both(slv),mh.ORANGE_D)],'link'); m.add('grod','garm',[(rod,mh.GREY_D)],'link')
    reparent(m,'face','grod')
    for n in ('cab','hood'): recut(m,n,both(pin(29,43,PV,2.4)))
    boss=both(box(30,38.6,PV[0]-5,PV[0]+5,PV[1]-5,PV[1]+5)-pin(29,43,PV,2.4)); p=m.parts['cab']; m.parts['cab']=kin.Part('cab',p.parent,p.pieces+[(boss,STEEL)],p.role)
def chest(m):
    """cab back = upper chest: black wraparound glass in three facets with an orange frame"""
    y0=113.3; z0,z1=62.0,86.0
    def fac(x0,x1,ya,yb,za,zb,t=2.2): return hullp([(x,y-dy,z) for (x,y) in ((x0,ya),(x1,yb)) for dy in (0,t) for z in (za,zb)])
    g=fac(-12.6,12.6,y0+5.6,y0+5.6,z0,z1)+both(fac(13.2,35,y0+5.6,y0+1.6,z0,z1)); mul=both(box(12.4,13.4,y0+2,y0+5.2,z0,z1))+box(-34,34,y0,y0+3.2,z0,z1)
    back=box(-34,34,y0-2,y0+1.4,z0-3,z1+2)
    top=hullp([(sx*w,y,z) for sx in (1,-1) for w in (31.5,) for y,z in ((y0-2,z1),(y0+6.0,z1),(y0-2,z1+2.6),(y0+3,z1+2.6))])
    p=m.parts['cab']; m.parts['cab']=kin.Part('cab',p.parent,p.pieces+[(back,mh.GREY_D),(g,(0.075,0.09,0.105)),(mul,mh.GREY_D),(top,mh.ORANGE)],p.role)
def build():
    m=_BUILD(); leg=[s for s in m.strokes]
    m.strokes=[]
    pelvis(m); skirts(m); a,piv,tips,S0,E=shoulders(m); face(m); chest(m)
    hinge=(54.0,60.0); recut(m,'cab',box(-24.3,24.3,53,56.2,56.6,62)); p=m.parts['hood']; g=box(-26,-24,53,55.6,57,62)*0 if False else box(-24,24,50,54.5,57.0,59.0)+cyl((0,*hinge),'x',1.6,48)
    m.add('hlink','cab',[(g-both(box(8,14,30,53,50,70)),STEEL)],'link')
    m.parts['hood']=kin.Part('hood','hlink',p.pieces+[(both(box(8.3,13.7,42,54.4,55.6,57.0)),STEEL)],p.role)
    m.strokes+=[leg[1],leg[5]]
    m.stroke('Legs','hips: both legs swing down 90 degrees on the new hip pins, which sit over the middle of the thighs',R('hipj_',(12.0,HY,HZ),X,-90.0))
    m.strokes+=leg[3:5]+leg[6:]
    m.stroke('Hood','the hood hinges up against the windshield and becomes the back',R('hlink',(0,*hinge),X,HOOD,sides=False))
    m.stroke('Hood','the folded hood slides 18 mm down on its hinge plate, level with the roof',S('hood',(0,18,0),ref='hlink',sides=False))
    m.stroke('Arms','each fender slides 21 mm out on two pins, with its wheel, the step box and the stacks behind it (the whole arm)',S('fender_',(OUT,0,0),ref='flink0_'))
    m.stroke('Turn','pull the upper body up on its post',S('post',(0,0,UP),sides=False))
    m.stroke('Turn','the upper body turns 180 degrees; the turn also carries it back over the legs, so the pelvis does not slide',R('cab',(0,PY,0),Z,180,sides=False))
    m.stroke('Turn','push it down onto the pelvis',S('post',(0,0,REST-UP),sides=False))
    b0,t0=m.bp[0]; b1,t1=m.bp[1]; an=2*np.degrees(np.arctan2(b0[0]-t0[0],b0[1]-t0[1]))
    m.stroke('Bumper','the bumper swings down and back on two pairs of links, and tucks in under the cab as the lower back',R('blink0',(0,*b0),X,an,sides=False),R('blink1',(0,*b1),X,an,sides=False),R('bump',(0,*t0),X,-an,ref='blink0',sides=False))
    m.stroke('Chest','two side arms lift the grille unit up over the roof',R('garm',(0,*PV),X,-90,sides=False))
    m.stroke('Chest','the grille rolls 180 degrees on its centre pin, so it lands upright',R('face',(0,18,30.0),Y,180,sides=False))
    m.stroke('Chest','the arms swing on down in front of the new chest',R('garm',(0,*PV),X,-90,sides=False))
    m.stroke('Chest','the arms shorten: the grille slides in and down against the chest, under the black glass',S('grod',(0,SL[0],SL[1]),sides=False))
    m.stroke('Skirts','each step box folds 180 degrees back over the green side panel: the second layer of the side skirt',R('step_',(STH[0],STH[1],0),Z,180))
    m.stroke('Skirts','a green blade slides 13 mm down out of each folded box',S('blade_',(0,0,-13)))
    m.stroke('Skirts','the side skirts flare out on their top hinges',R('tpan_',(SSH[0],0,SSH[1]),Y,-FLARE))
    m.stroke('Arms','two parallel links lift each fender to the shoulder',R('flink0_',(40,*piv[0]),X,a),R('flink1_',(40,*piv[1]),X,a),R('fender_',(40,*tips[0]),X,-a,ref='flink0_'))
    m.stroke('Arms','each arm swings down from the shoulder',R('uarm_',(45,*S0),X,-84))
    m.stroke('Arms','the forearms unfold; the stacks point down along them',R('sbox_',(42,*E),X,-84))
    return m
def check(m,ks=None,ts=9):
    P=kin.run(m); names=list(m.parts); ch=m.children()
    out=[]
    for n in names:
        par=m.parts[n].parent
        if par is None: continue
        g=[kin.placed(m,Q,n).min_gap(kin.placed(m,Q,par),6) for Q in (P[0],P[-1])]
        if max(g)>0.45: out.append((n,par,np.round(g,2).tolist()))
    print('not touching parent:',out)
    for k in (ks or range(len(m.strokes))):
        ph,lab,mv=m.strokes[k]; w={}
        rel=lambda P_,a,b: np.linalg.inv(P_[a])@P_[b]
        mp=[(a,b) for i,a in enumerate(names) for b in names[i+1:] if m.parts[a].parent!=b and m.parts[b].parent!=a and not np.allclose(rel(P[k],a,b),rel(P[k+1],a,b),atol=1e-6)]
        for t in np.linspace(0,1,ts)[1:]:
            for q,x in kin.overlaps(m,kin.apply(m,P[k],mv,t,ch),mp,3).items():
                if x>w.get(q,(0,0))[0]: w[q]=(round(x),round(t,2))
        print(k+1,ph,lab[:46],'|',{('/'.join(a)):b for a,b in w.items()} or 'CLEAR',flush=True)
    bb=lambda ns: (np.min([kin.placed(m,P[-1],n).bounding_box()[:3] for n in ns],0),np.max([kin.placed(m,P[-1],n).bounding_box()[3:] for n in ns],0))
    a,b=bb(names); print('robot size',np.round(b-a),'z',np.round([a[2],b[2]]))
    for lab,ns in (('cab+chest',['cab','hood','face','grille','lamp_A']),('pelvis',['waist','tpan_A']),('thigh',['thigh_A','kneeb_A']),('shin',['rbody_A']),('foot',['tail_A','toe_A','heel_A'])):
        a,b=bb(ns); print(f'  {lab}: y {a[1]:.0f}..{b[1]:.0f} (middle {(a[1]+b[1])/2:.0f}) z {a[2]:.0f}..{b[2]:.0f}')
    tot=np.zeros(3);V=0
    for n in names:
        for u in kin.placed(m,P[-1],n).decompose():
            vv=np.asarray(u.to_mesh().vert_properties)[:,:3]; w=u.volume(); tot+=w*vv.mean(0); V+=w
    print('COM',np.round(tot/V,1))
if __name__=='__main__': check(build())
