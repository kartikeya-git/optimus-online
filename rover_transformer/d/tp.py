"""Truck-first pose lab: model_d truck pose with the shoulder group (pod, wheel, arm) re-posed per option."""
import sys, numpy as np, importlib
import still, kin
from kin import about, move
from render import iso
import model_d as M
K=M.K
SH=np.array([0,0,310.0])      # shoulder axis (x) at y=0,z=310 (kit: (33,0,194)*1.6)
EL=np.array([0,0,163*K])      # elbow axis
def Rx(deg, pt): return about(np.array(pt,float),(1,0,0),deg)
def pose_variant(phi, drop, elbow=0.0, wheel_toe=True, wdrop=0.0, wout=0.0):
    m=M.build(); poses=kin.run(m); P=dict(poses[-1])
    for s,sg in (('A',1),('B',-1)):
        Tpod=move([0,-drop,0])@Rx(phi,SH)
        # base pose of these parts in model_d truck pose has the Fenders drop; replace it
        for n in ('upperarm_','swheel_','gaunt_','fist_'):
            base=P[n+s]
            # undo model_d's pod drop on pod-group parts (they only have the Fenders slide)
            P[n+s]=Tpod
        # elbow fold of gauntlet+fist
        Te=Tpod@Rx(elbow,EL)
        P['gaunt_'+s]=Te; P['fist_'+s]=Te@move([0,0,24])
        if wdrop or wout:
            # wheel slides on the pod frame (pod frame = Tpod): out along x, down along -y
            P['swheel_'+s]=move([wout*sg,-wdrop,0])@Tpod
    return m,P
VIEWS={'3q':('front 3q',iso(-35,22)),'r3q':('rear 3q',iso(145,25)),'side':('side','side'),'top':('top','top'),'front':('front','front'),'low':('low 3q',iso(-40,8))}
if __name__=='__main__':
    tag=sys.argv[1]; phi=float(sys.argv[2]); drop=float(sys.argv[3]); elbow=float(sys.argv[4]); wdrop=float(sys.argv[5]); wout=float(sys.argv[6]); vs=sys.argv[7:] or ['3q','side','top']
    m,P=pose_variant(phi,drop,elbow,wdrop=wdrop,wout=wout)
    still.sheet(m,P,m.S,[VIEWS[v] for v in vs],tag+'.png',dpi=70,size=(9,6.5))
