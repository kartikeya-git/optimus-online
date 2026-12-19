import sys; sys.path.insert(0,'/tmp/claude-0/s/373249554259/scratchpad/study')
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from render import draw, iso
from rv import PR, items
names = sorted(PR)
print({n: (PR[n]['v'].min(0).round(0).tolist(), PR[n]['v'].max(0).round(0).tolist()) for n in names})
SD = np.eye(4); SD[:3,:3] = [[1,0,0],[0,0,-1],[0,1,0]]; SD[:3,3] = [0,400,45]
fig, axs = plt.subplots(2, 3, figsize=(24, 13))
for ax, (title, T, view) in zip(axs.ravel(), [
    ('robot front', np.eye(4), 'front'), ('robot 3q', np.eye(4), iso(-35,20)), ('robot back', np.eye(4), 'back'),
    ('prone, front 3q', SD, iso(-35,25)), ('prone, side', SD, 'side'), ('prone, top', SD, 'top')]):
    lo, hi = draw(ax, {'r': items(names, T)}, view)
    ax.set_xlim(lo[0]-10, hi[0]+10); ax.set_ylim(lo[1]-10, hi[1]+10); ax.set_aspect('equal'); ax.axis('off'); ax.set_title(title)
plt.tight_layout(); plt.savefig('look_rover.png', dpi=60)
