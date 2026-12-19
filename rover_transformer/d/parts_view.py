import sys; sys.path.insert(0,'/tmp/claude-0/s/373249554259/scratchpad/study')
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from render import draw, iso
from rv import PR, items
names = sys.argv[2:]
fig, axs = plt.subplots(1, 4, figsize=(28, 8))
for ax, (t, v) in zip(axs, [('front', 'front'), ('side', 'side'), ('top', 'top'), ('3q', iso(-40, 25))]):
    lo, hi = draw(ax, {'p': items(names)}, v); ax.set_xlim(lo[0]-5, hi[0]+5); ax.set_ylim(lo[1]-5, hi[1]+5); ax.set_aspect('equal'); ax.axis('off'); ax.set_title(t)
plt.tight_layout(); plt.savefig(sys.argv[1], dpi=50)
