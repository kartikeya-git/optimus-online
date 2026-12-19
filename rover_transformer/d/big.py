import sys, numpy as np, importlib
import still, kin
from render import iso
import matplotlib.pyplot as plt
mod = importlib.import_module(sys.argv[1]); tag = sys.argv[2]; stage = sys.argv[3]   # 'truck' | 'robot' | int pose index
views = sys.argv[4:] or ['3q']
V = {'3q': ('front 3q', iso(-35, 22)), 'r3q': ('rear 3q', iso(145, 25)), 'side': ('side', 'side'), 'top': ('top', 'top'), 'front': ('front', 'front'),
     'back': ('back', 'back'), 'low': ('low front 3q', iso(-40, 8)), 'under': ('under', iso(-30, -35)), 'l3q': ('left 3q', iso(35, 22)), 'rside': ('side L', 'left')}
m = mod.build(); poses = kin.run(m)
if stage == 'truck': P, S = poses[-1], m.S
elif stage == 'robot': P, S = poses[0], np.eye(4)
else: P, S = poses[int(stage)], (m.S if int(stage) == len(poses) - 1 else np.eye(4))
still.sheet(m, P, S, [V[v] for v in views], f'{tag}.png', dpi=75, size=(9, 6.5))
