import sys;sys.path.insert(0,'.')
from load import *;from render import *
rov=load("optimus-robot/Rover_MkII_Kit/Rover_MkII/Rover_MkII.glb")
rov={k:v for k,v in rov.items() if not k.startswith('M3_')}
rb=load("optimus_new/relay-v17/output/preview/robot-proof.glb")
for k in rov: print(k,end=' ')
print()
# ground both at z=0
def ground(P):
    z=min(v[:,2].min() for it in P.values() for v,_,_ in it)
    return {k:[(v-[0,0,z],f,c) for v,f,c in it] for k,it in P.items()}
rov=ground(rov);rb=ground(rb)
H_r=max(v[:,2].max() for it in rov.values() for v,_,_ in it)
H_b=max(v[:,2].max() for it in rb.values() for v,_,_ in it)
s=H_b/H_r;print("rover height",H_r,"relay",H_b,"scale",s)
fig,ax=plt.subplots(figsize=(22,9),dpi=110)
x=0
labels=[]
for P,sc,name in [(rov,1,'Rover Mk II (true size 235)'),(rov,s,f'Rover x{s:.2f} (377)'),(rb,1,'Relay v17 robot (377)')]:
    for view in ['front','side','back']:
        b=draw(ax,P,view,scale=sc,left=x)
        w=b[1][0]-b[0][0]
        # recentre: shift so left edge at x
        labels.append((x+ (b[0][0]+b[1][0])/2 - x, name if view=='front' else '', view))
        ax.text((b[0][0]+b[1][0])/2,-18,view,ha='center',fontsize=9)
        if view=='front':ax.text((b[0][0]+b[1][0])/2,-34,name,ha='center',fontsize=11,weight='bold')
        x=b[1][0]+25
    x+=30
for z in range(0,401,50):ax.axhline(z,color='#ccc',lw=.5,zorder=-1);ax.text(-130,z,f'{z}',fontsize=7,va='center')
ax.set_aspect('equal');ax.autoscale();ax.axis('off')
fig.savefig(OUT/'compare_robots.png',bbox_inches='tight')
