"""Independent nominal pivot and slide constraints on the 45-stroke Relay Prime v17 path."""
from .layout import SIDES,STAGES,frames,np
from .source import OUT,json
from .data import assembly

def run(n=24):
    samples=[frames(t) for t in np.linspace(0,len(STAGES),n*len(STAGES)+1)]
    groups={k:np.array([s[k] for s in samples]) for k in samples[0]}
    def xyz(g,p):
        return (groups[g] @ np.array([*p,1.]))[:,:3]
    def local(g,world):
        m=groups[g]
        return np.einsum('nji,nj->ni',m[:,:3,:3],world-m[:,:3,3])
    # The stowed elbow axle must be vertical for the pin insertion path.
    for sign,side in SIDES:
        axis=groups['slider'+side][-1,:3,0]
        assert np.allclose(axis,[0,0,-sign],atol=1e-8),axis
    parts=assembly()
    pivots={};slides={};engagement={};pins={}
    def pin(name,axis,p,ends):
        v=parts[name].v
        i='xyz'.index(axis)
        other=[j for j in range(3) if j!=i]
        err=max(
                np.ptp(np.linalg.norm(v[:,other]-np.array(p)[other],axis=1)),
                abs(v[:,i].min()-min(ends)),abs(v[:,i].max()-max(ends)))
        assert err<.001,(name,err)
        pins[name]=dict(length_mm=round(float(np.ptp(v[:,i])),5),
            diameter_mm=round(float(2*np.mean(np.linalg.norm(v[:,other]-np.array(p)[other],axis=1))),4))
    def hinge(name,a,b,axis,p,q=None):
        u=np.eye(3)['xyz'.index(axis)]
        err=max(np.linalg.norm(xyz(a,p+u*t)-xyz(b,(p if q is None else q)+u*t),axis=1).max() for t in (-5,5))
        assert err<1e-7,(name,err)
        pivots[name]=float(err)
    def slide(name,base,g,axis,p,low,high):
        i='xyz'.index(axis)
        a=local(base,xyz(g,p))-p
        err=np.max(np.abs(np.delete(a,i,axis=1)))
        v=a[:,i]
        assert max(err,abs(v.min()-low),abs(v.max()-high))<1e-7,(name,err,v.min(),v.max())
        slides[name]=dict(range_mm=[low,high],axis_error_mm=float(err))
        return v
    def overlap(name,values):
        val=float(np.min(values))
        assert val>0,(name,val)
        engagement[name]=round(val,4)

    hinge('pelvis','torso','waist','y',[0,165,44])
    hinge('bonnet link','torso','swing','x',[0,72,22])
    hinge('grille link','swing','grille','x',[0,22,22])
    hinge('cab tilt','mast','cab','x',[0,116,100])
    hinge('visor flip','cab','visor','x',[0,87,111])
    pin('visor_pin','x',[0,87,111],(-40.0,40.0))
    slide('helmet','torso','head','y',[0,91,46],-44,0)
    lift=slide('outer lift','torso','sleeve','z',[0,116,42],0,23)
    inner=slide('inner lift','sleeve','mast','z',[0,116,100],0,42)
    overlap('sleeve in housing',74-(42+lift))
    overlap('ram including stop in sleeve',91-(42+inner))
    hood=slide('hood','torso','bonnet','y',[0,40,80],0,44)
    overlap('hood runner',np.minimum(101,53+hood)-(41+hood))

    for s,k in SIDES:
        pin('pivot_pin_'+k,'x',[0,155,33],(47*s,75*s))
        pin('roof_pin_'+k,'y',[s*20,0,118],(100.3,150.7))
        pin('crest_pin_'+k,'y',[s*46.9,0,69.45],(62,96))
        hinge('crest '+k,'shoulder'+k,'crest'+k,'y',[s*46.9,76,69.45])
        offset=slide('wheel spread '+k,'runner'+k,'shoulder'+k,'x',[s*50,75,24.6],*sorted([0,31*s]))
        overlap('runner at shoulder '+k,73.5-38.7-s*offset)
        pin('tip_pin_'+k,'y',[s*66.5,0,66.5],(45.2,64.2))
        pin('stack_pin_'+k,'x',[0,142,95],(s*40.8,s*52.8))
        pin('toe_pin_'+k,'x',[0,334,42.5],(s*2,s*43))
        pin('slide_pin_'+k,'x',[0,206,34],(s*1,s*44))
        hinge('mantle '+k,'block'+k,'mantle'+k,'z',[s*53.6,9.8,37])
        sp=slide('stack tube '+k,'stack'+k,'pipe'+k,'z',[s*49.2,142,129],-22,0)
        overlap('stack tube insertion '+k,130-(123.8+sp))
        hinge('roof '+k,'cab','roof'+k,'y',[s*20,125,118])
        hinge('shoulder tip '+k,'shoulder'+k,'tip'+k,'y',[s*66.5,55,66.5])
        hinge('exhaust '+k,'cab','stack'+k,'x',[s*46.5,142,95])
        hinge('elbow '+k,'slider'+k,'arm'+k,'x',[s*61,155,33],[0,-24,0])
        dx=slide('upper crank '+k,'torso','joint'+k,'x',[s*40,100.5,27.5],*sorted([0,s*9]))
        overlap('guard journal '+k,38.62-22-s*dx)
        axis=xyz('joint'+k,[s*40,100.5,27.5])-xyz('joint'+k,[s*35,100.5,27.5])
        assert np.max(abs(axis-(xyz('torso',[s*40,100.5,27.5])-xyz('torso',[s*35,100.5,27.5]))))<1e-7
        hinge('hip '+k,'waist','thigh'+k,'z',[s*22,188,34])
        hinge('ankle '+k,'shin'+k,'foot'+k,'z',[s*22,318,34])
        hinge('coupling '+k,'shin'+k,'knee'+k,'y',[s*21,230,76])
        for wheel,y in [('front',75),('drive',235),('tail',292)]:
            hinge(wheel+' '+k,'shoulder'+k if y==75 else 'shin'+k,wheel+k,'x',[s*55,y,24.6])
        stem=slide('elbow stem '+k,'step'+k,'slider'+k,'y',[s*61,121,33],0,7.5)
        wrist=slide('wrist '+k,'arm'+k,'hand'+k,'y',[0,7.5,0],-23,0)
        bl=slide('blaster '+k,'arm'+k,'blaster'+k,'y',[s*18.5,-18.0,0],0,29.0)
        overlap('blaster rail '+k,18.5-(-18.0+bl))
        overlap('elbow stem in step '+k,150-(121+stem))
        overlap('palm guide '+k,12.2-(7.5+wrist))
        # The arm turns on its own spindle at y=120 before the 2 mm translation.
        off=xyz('step'+k,[s*42,122,60.5])-xyz('step'+k,[s*12,122,60.5])
        ref=xyz('torso',[s*42,120,60.5])-xyz('torso',[s*12,120,60.5])
        assert np.max(abs(off-ref))<1e-7
        tip=local('torso',xyz('step'+k,[s*7.5,122,60.5]))
        assert np.max(abs(tip[:,2]-60.5))<1e-7 and np.max(abs(tip[:,1]-121))<1.000001
        overlap('lateral arm spindle '+k,41-s*tip[:,0])
        corner=slide('corner '+k,'grille','corner'+k,'x',[s*37,22,22],*sorted([0,-s*31]))
        overlap('bumper spindle past corner entrance '+k,47-(37+s*corner))
        slide('fog lamp '+k,'corner'+k,'pad'+k,'y',[s*50,22,22],-15.2,0)
        toe=slide('toe '+k,'foot'+k,'toe'+k,'z',[s*22,334,6.5],0,36.0)
        overlap('toe tongue below heel lip '+k,45.8-(4.5+toe))
        leg=slide('leg '+k,'thigh'+k,'shin'+k,'y',[s*22,206,34],0,50)
        bolt=slide('lock '+k,'shin'+k,'lock'+k,'x',[s*24,206,45],*sorted([0,16*s]))
        assert np.allclose(bolt[(leg>1e-6)&(leg<49.999999)],s*16)
        assert abs(bolt[0])+abs(bolt[-1])<1e-7

    report=dict(samples=len(samples),intervals_per_stroke=n,axis_errors_mm=pivots,slides=slides,
                nominal_minimum_axial_overlap_mm=engagement,cad_pin_measurements=pins)
    (OUT/'checks/joints.json').write_text(json.dumps(report,indent=2))
    print(len(samples),'configurations',len(pivots),'hinges',len(slides),'guides')

if __name__=='__main__':run()
