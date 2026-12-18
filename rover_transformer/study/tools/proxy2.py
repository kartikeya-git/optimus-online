import sys;sys.path.insert(0,'.')
from proxy import *
tk=load("optimus_new/relay-v17/output/preview/truck-proof.glb")
def ground(P,key='Wheel'):
    z=min(v[:,2].min() for k,it in P.items() if key in k for v,_,_ in it)
    return {k:[(v-[0,0,z],f,c) for v,f,c in it] for k,it in P.items()}
def split_chest(P,cut=-17.0):
    """Cut the 01_Cab torso at robot y=cut: the front skin becomes a separate 'chest' (grille) piece."""
    front=[];back=[]
    for v,f,c in P['01_Cab']:
        m=v[f].mean(1)[:,1]<cut
        if m.any():front.append((v,f[m],c))
        if (~m).any():back.append((v,f[~m],c))
    P=dict(P);P['01_Cab']=back;P['chest']=front;return P
def build(opts):
    P=pose(3,opts)
    # space legs by their real inner faces
    for k in P:
        if k[:-2] in LEG:
            s=-1 if k.endswith('_A') else 1   # after the waist turn side A sits at -x
            P[k]=[(v+[s*opts['leg_gap'],0,0],f,c) for v,f,c in P[k]]
    P=split_chest(P)
    if opts.get('nose'):
        # chest swings up and over to the head position, grille facing robot +Z (truck forward)
        M=tt.translation_matrix([0,0,opts['nose_z']])@RM(-np.pi/2,[1,0,0],[0,-17,190])
        P['chest']=xf(P['chest'],M)
    if opts.get('hide_head'):P.pop('02_Helmet')
    T=to_truck(P)
    if opts.get('cab'):
        cab={k:v for k,v in tk.items() if k in ('cab','visor','roofL','roofR')}
        # Relay truck GLB coords: front at y~0, rear at +y. Our truck: front -y. Map y -> y_front + y
        y0=min(v[:,1].min() for it in T.values() for v,_,_ in it)
        sh=opts['cab_y']
        cab={k:[(v+[0,y0+sh,opts.get('cab_dz',0)],f,np.r_[[.93,.45,.18] if k=='cab' else c[:3],1]) for v,f,c in it] for k,it in cab.items()}
        T.update({'CAB_'+k:v for k,v in cab.items()})
    return T
def bb(T):
    a=np.vstack([v for it in T.values() for v,_,_ in it]);return a.min(0),a.max(0)
if __name__=='__main__':
    base=dict(leg_in=0,arm_in=0,head=0,ankle=0,leg_gap=0)
    # measure greave inner face after straightening + turn
    P=pose(3,base);g=np.vstack([v for v,_,_ in P['08_Greave_A']]);print('greave A x-range after turn:',g[:,0].min(),g[:,0].max())
