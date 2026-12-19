"""One-off: the Rover's own parts, hand-posed into a truck, nothing added."""
import sys; sys.path.insert(0,'/tmp/claude-0/s/373249554259/scratchpad/study')
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from render import draw, iso
from rv import PR, items
from kin import about, move, rot
K=1.6; HIP=np.array([12,0,139])*K; SPLAY=np.degrees(np.arctan2(33,116))
ZOFF=50
SD=np.eye(4); SD[:3,:3]=[[1,0,0],[0,0,-1],[0,1,0]]; SD[:3,3]=[0,400,ZOFF]
def Tof(n):
    base=n[:-2] if n[-2:] in('_A','_B') else n; sg=1 if n.endswith('_A') else -1 if n.endswith('_B') else 0
    T=np.eye(4)
    if base in ('07_Thigh','08_Greave','09_Boot','11_UpperWheel','12_LowerWheel'):
        T=about(HIP*[sg,1,1],(0,1,0),SPLAY*sg)            # close the stance
    if base in ('11_UpperWheel','12_LowerWheel'):
        T=move([0,-33.5,0])@T
    if base in ('10_ShoulderWheel','04_UpperArm','05_Gauntlet','06_Fist'):
        T=move([-24*sg,0,0])@T
    if base in ('10_ShoulderWheel','04_UpperArm'):
        T=move([0,-33.5,22])@T
    return SD@T
names=sorted(PR)
fig,axs=plt.subplots(2,2,figsize=(20,12))
for ax,(t,v) in zip(axs.ravel(),[('front 3q',iso(-35,22)),('side','side'),('top','top'),('rear 3q',iso(145,25))]):
    d={'r':[it for n in names for it in items([n],T_of=Tof)]}
    lo,hi=draw(ax,d,v); ax.set_xlim(lo[0]-8,hi[0]+8); ax.set_ylim(lo[1]-8,hi[1]+8); ax.set_aspect('equal'); ax.axis('off'); ax.set_title(t)
plt.tight_layout(); plt.savefig('pose1.png',dpi=55)
