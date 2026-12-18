"""Rigid re-posing of the UNMODIFIED Rover parts into a Relay-style truck layout (study proxy)."""
import sys;sys.path.insert(0,'.')
from load import *;from render import *
import trimesh.transformations as tt
RM=tt.rotation_matrix
S=1.604
rov=load("optimus-robot/Rover_MkII_Kit/Rover_MkII/Rover_MkII.glb")
rov={k:v for k,v in rov.items() if not k.startswith('M3_')}
def xf(items,M):return [(tt.transform_points(v,M),f,c) for v,f,c in items]
def side(k):return 1 if k.endswith('_A') else (-1 if k.endswith('_B') else 0)
LEG=('07_Thigh','08_Greave','09_Boot','11_UpperWheel','12_LowerWheel')
ARM=('04_UpperArm','05_Gauntlet','06_Fist','10_ShoulderWheel')
def pose(stage, opts):
    out={}
    for k,items in rov.items():
        s=side(k);base=k[:-2] if s else k
        M=np.eye(4)
        if base in LEG:
            # 1) hip abduction: make hip->ankle line vertical (15.9 deg), then close the gap
            a=np.degrees(np.arctan2(33,116))
            M=RM(np.radians(a)*s,[0,1,0],[12*s,0,139])@M if stage>=1 else M
            M=tt.translation_matrix([-opts.get('leg_in',0)*s,0,0])@M if stage>=1 else M
            # boots: ankle pitch so the toe points to the truck floor (mud-flap / bumper)
            if base=='09_Boot' and stage>=3:
                ank=tt.transform_points([[45*s,0,23]],M)[0]
                M=RM(np.radians(opts.get('ankle',0)),[1,0,0],ank)@M
        if base in ARM and stage>=2:
            M=tt.translation_matrix([-opts.get('arm_in',0)*s,0,0])@M
            if base=='10_ShoulderWheel':   # straighten the 14 deg axle to a level truck axle (modification)
                c=np.array([63.5*s,7,191])
                M=tt.translation_matrix([-opts.get('arm_in',0)*s,0,0])@RM(np.radians(14)*s,[0,1,0],c)
        if base in LEG or k=='03_Pelvis':
            if stage>=1: M=RM(np.pi,[0,0,1],[0,0,155])@M      # 180 deg waist turn (legs + pelvis)
        if k=='02_Helmet' and stage>=2: M=tt.translation_matrix([0,0,-opts.get('head',0)])@M
        out[k]=xf(items,M)
    return out
def to_truck(P):
    G=tt.scale_matrix(S)@RM(np.pi/2,[1,0,0])         # robot +Z -> truck forward(-Y), robot back(+Y) -> truck up
    P={k:xf(v,G) for k,v in P.items()}
    z=min(v[:,2].min() for k,it in P.items() if 'Wheel' in k for v,_,_ in it)
    return {k:[(v-[0,0,z],f,c) for v,f,c in it] for k,it in P.items()}
if __name__=='__main__':
    opts=dict(leg_in=0,arm_in=0,head=0,ankle=0)
    T=to_truck(pose(3,opts))
    a=np.vstack([v for it in T.values() for v,_,_ in it]);print('truck bbox (unmodified rover, legs straight, waist turned):',np.round(a.min(0)),np.round(a.max(0)),'size',np.round(a.max(0)-a.min(0)))
    for k in ['10_ShoulderWheel_A','11_UpperWheel_A','12_LowerWheel_A','08_Greave_A','05_Gauntlet_A','04_UpperArm_A','01_Cab','03_Pelvis','09_Boot_A']:
        b0,b1=bounds(T[k]);print(f"{k:20s} x[{b0[0]:6.0f},{b1[0]:6.0f}] y[{b0[1]:6.0f},{b1[1]:6.0f}] z[{b0[2]:5.0f},{b1[2]:5.0f}]")
