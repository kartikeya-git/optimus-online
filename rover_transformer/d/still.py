"""Painter stills of a model at its robot pose, truck pose or any stroke fraction."""
import sys, numpy as np, importlib
sys.path.insert(0, '/tmp/claude-0/s/373249554259/scratchpad/study')
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from render import draw, iso
import kin, ovl

def paint(m, pose, S=np.eye(4), skip=()):
    out = {}
    for n in m.parts:
        if n in skip: continue
        T = S @ pose[n]; items = []
        for v, f, ao, ci, c in ovl.disp(n):
            w = v @ T[:3, :3].T + T[:3, 3]
            band = np.minimum((ao[f].mean(1) * 5).astype(int), 4)
            for k in np.unique(ci):
                for b in range(5):
                    mk = (ci == k) & (band == b)
                    if mk.any(): items.append((w, f[mk], np.array(c[k] * (0.3 + 0.7 * (b + 0.5) / 5))))
        if not items:   # new part: solid colours
            for solid, rgb in m.parts[n].pieces:
                mm = solid.transform(T[:3, :].tolist()).to_mesh()
                items.append((np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), np.array(rgb)))
        out[n] = items
    return out

def sheet(m, pose, S, views, path, dpi=60, size=(8, 6)):
    n = len(views); cols = min(n, 3); rows = (n + cols - 1) // cols
    fig, axs = plt.subplots(rows, cols, figsize=(size[0] * cols, size[1] * rows), squeeze=False)
    parts = paint(m, pose, S)
    for ax, (t, v) in zip(axs.ravel(), views):
        lo, hi = draw(ax, parts, v)
        ax.set_xlim(lo[0] - 8, hi[0] + 8); ax.set_ylim(lo[1] - 8, hi[1] + 8); ax.set_aspect('equal'); ax.axis('off'); ax.set_title(t)
    plt.tight_layout(); plt.savefig(path, dpi=dpi); plt.close()

TRUCK_VIEWS = [('front 3q', iso(-35, 22)), ('side', 'side'), ('top', 'top'), ('rear 3q', iso(145, 25)), ('front', 'front'), ('back', 'back')]
ROBOT_VIEWS = [('front', 'front'), ('3q', iso(-35, 18)), ('back', 'back')]
if __name__ == '__main__':
    m = importlib.import_module(sys.argv[1]).build(); poses = kin.run(m); tag = sys.argv[2]
    which = sys.argv[3] if len(sys.argv) > 3 else 'both'
    if which in ('both', 'truck'): sheet(m, poses[-1], m.S, TRUCK_VIEWS, f'{tag}_truck.png')
    if which in ('both', 'robot'): sheet(m, poses[0], np.eye(4), ROBOT_VIEWS, f'{tag}_robot.png')
