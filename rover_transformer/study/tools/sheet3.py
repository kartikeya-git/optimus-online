import sys,pickle;sys.path.insert(0,'.')
from load import OUT
from render import *
import numpy as np
asis,tgt,rel=pickle.load(open(OUT/'proxies.pkl','rb'))
# second pass with explicit vertical offsets
fig,ax=plt.subplots(figsize=(24,14),dpi=100)
rows=[(rel,'Relay v17 truck (reference)'),(asis,'Rover x1.6 laid down as-is (legs straightened, waist turned, nothing added)'),(tgt,'Rover x1.6 target-layout proxy: chest -> nose, shoulder crowns+wheels -> fenders, arms -> side boxes, Relay cab as placeholder')]
yoff=0
for T,name in rows:
    x=0
    hs=[]
    for view in [VIEWS['left'],iso(-35,22),VIEWS['top']]:
        sh={k:[(v,f,c) for v,f,c in it] for k,it in T.items()}
        # compute 2D bounds first
        r,u,d=view
        pts=np.vstack([v for it in T.values() for v,_,_ in it])
        lo2=np.array([ (pts@r).min(), (pts@u).min()]);hi2=np.array([(pts@r).max(),(pts@u).max()])
        draw(ax,T,view,offset=(x-lo2[0],yoff-lo2[1]))
        x+=hi2[0]-lo2[0]+40;hs.append(hi2[1]-lo2[1])
    ax.text(0,yoff+max(hs)+10,name,fontsize=13,weight='bold')
    yoff-=max(hs)+70
ax.set_aspect('equal');ax.autoscale();ax.axis('off')
fig.savefig(OUT/'truck_proxies.png',bbox_inches='tight')
