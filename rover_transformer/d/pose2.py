"""Truck-first pose study: place the real Rover parts directly where the reference truck wants them."""
import sys; sys.path.insert(0,'/tmp/claude-0/s/373249554259/scratchpad/study')
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from render import draw, iso
from rv import PR, items
from kin import about, move
import model_d as M
ZOFF=M.ZOFF
SD=M.SET_DOWN
HIP=M.HIP
def flipx(c, deg=180): return about(c,(1,0,0),deg)
def Tof(n):
    base=n[:-2] if n[-2:] in('_A','_B') else n; sg=1 if n.endswith('_A') else -1 if n.endswith('_B') else 0
    T=np.eye(4)
    if base in ('07_Thigh','08_Greave','09_Boot','11_UpperWheel','12_LowerWheel'):
        T=move([5*sg,0,0])@about(HIP*[sg,1,1],(0,1,0),(M.SPLAY-8)*sg)
    if base in ('11_UpperWheel','12_LowerWheel'):
        T=move([0,-(35.5 if base=='11_UpperWheel' else 43),0])@move([12*sg,0,0])@T
    if base=='09_Boot':
        T=about((M.ANKLE-[0,0,7])*[sg,1,1],np.array(M.LEG_AXIS)*[1,sg,sg],90*1)@move([0,0,-7])@T if False else T
    if base in ('04_UpperArm','10_ShoulderWheel'):
        T=move([0,-36,0])@flipx((0,11.5,308))      # pod flipped over its wheel
    if base in ('05_Gauntlet','06_Fist'):
        T=move([0,-36,0])@flipx((0,11.5,308))
    return SD@T
if __name__=='__main__':
    names=[n for n in sorted(PR) if not n.startswith(('05','06'))]
    fig,axs=plt.subplots(1,3,figsize=(27,7))
    for ax,(t,v) in zip(axs,[('front 3q',iso(-35,22)),('side','side'),('top','top')]):
        d={'r':[it for n in names for it in items([n],T_of=Tof)]}
        lo,hi=draw(ax,d,v); ax.set_xlim(lo[0]-8,hi[0]+8); ax.set_ylim(lo[1]-8,hi[1]+8); ax.set_aspect('equal'); ax.axis('off'); ax.set_title(t)
    plt.tight_layout(); plt.savefig('pose2.png',dpi=55)
