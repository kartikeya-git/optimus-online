import sys;sys.path.insert(0,'.')
from proxy2 import *
def cutpart(items,normal,point):
    keep=[];rest=[]
    for v,f,c in items:
        m=(v[f].mean(1)-point)@np.asarray(normal,float)>0
        if m.any():keep.append((v,f[m],c))
        if (~m).any():rest.append((v,f[~m],c))
    return keep,rest
def target(opts):
    P=pose(3,dict(leg_in=0,arm_in=0,head=0,ankle=opts['ankle'],leg_gap=0))
    for k in list(P):
        if k[:-2] in LEG:
            s=-1 if k.endswith('_A') else 1
            P[k]=[(v+[s*opts['leg_gap'],0,0],f,c) for v,f,c in P[k]]
    P=split_chest(P)
    P.pop('02_Helmet')                                  # head stowed inside the torso
    # nose: chest plate swings to the front of the torso top, grille facing robot +Z (truck forward)
    M=tt.translation_matrix([0,opts['nose_dy'],opts['nose_dz']])@RM(-np.pi/2,[1,0,0],[0,-17,215])
    P['chest']=xf(P['chest'],M)
    for s,suf in [(1,'_A'),(-1,'_B')]:
        crown,bicep=cutpart(P['04_UpperArm'+suf],[0,0,1],[0,0,opts['crown_z']])
        # shoulder pod (crown + blades + wheel): forward beside the hood, in against the torso side
        Mp=tt.translation_matrix([-opts['pod_in']*s,0,opts['pod_dz']])
        P['pod'+suf]=xf(crown,Mp)
        P['10_ShoulderWheel'+suf]=xf(P['10_ShoulderWheel'+suf],Mp)
        # lower arm (bicep + forearm + fist): slides in and back along the chassis side (side box / tank)
        Ma=tt.translation_matrix([-opts['arm_in']*s,0,-opts['arm_back']])
        P['04_UpperArm'+suf]=xf(bicep,Ma)
        for k in ('05_Gauntlet','06_Fist'):P[k+suf]=xf(P[k+suf],Ma)
    T=to_truck(P)
    cab={k:v for k,v in tk.items() if k in ('cab','visor','roofL','roofR')}
    y0=bounds(T['01_Cab'])[0][1]
    zc=bounds(T['01_Cab'])[1][2]
    cab={k:[(v+[0,0,0],f,c) for v,f,c in it] for k,it in cab.items()}
    cb0,cb1=bounds(sum(cab.values(),[]))
    dy=(y0+opts['cab_y'])-cb0[1];dz=zc-6-cb0[2]
    T.update({'CAB_'+k:[(v+[0,dy,dz],f,np.r_[[.93,.45,.18],1] if k=='cab' else c) for v,f,c in it] for k,it in cab.items()})
    return T
