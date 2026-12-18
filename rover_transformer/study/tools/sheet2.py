import sys;sys.path.insert(0,'.')
from proxy3 import *
def scene_bb(T):
    a=np.vstack([v for it in T.values() for v,_,_ in it]);return a.min(0),a.max(0)
asis=build(dict(leg_in=0,arm_in=0,head=0,ankle=0,leg_gap=12.65))
tgt=target(dict(leg_gap=12.65,ankle=-90,nose_dy=47,nose_dz=22,crown_z=186,pod_in=10,pod_dz=22,arm_in=12,arm_back=38,cab_y=52))
rel=ground(tk,key="")
# relay GLB truck front is at y~0 and rear +341 in our converted coords? check
for name,T in [('as-is',asis),('target',tgt),('relay',rel)]:
    lo,hi=scene_bb(T);print(name,'size',np.round(hi-lo),'lo',np.round(lo),'hi',np.round(hi))
import pickle;pickle.dump((asis,tgt,rel),open(OUT/'proxies.pkl','wb'))
