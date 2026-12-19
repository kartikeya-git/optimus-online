"""Render block-out sheets: robot views, transformation stages, truck views."""
import sys, numpy as np
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / 'study' / 'tools'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from render import draw, VIEWS, iso
import kin

def _extent(parts, view):
    r, u, d = VIEWS[view] if isinstance(view, str) else view
    pts = np.vstack([v for it in parts.values() for v, _, _ in it])
    return np.array([(pts @ r).min(), (pts @ u).min()]), np.array([(pts @ r).max(), (pts @ u).max()])

def row(ax, items, y0, gap=40, label=None, x0=0):
    """items: [(parts, view, caption)] drawn left to right, bottoms aligned at y0."""
    x = x0; top = y0
    for parts, view, cap in items:
        lo, hi = _extent(parts, view)
        draw(ax, parts, view, offset=(x - lo[0], y0 - lo[1]))
        if cap:
            ax.text(x + (hi[0] - lo[0]) / 2, y0 - 22, cap, ha='center', va='top', fontsize=9)
        x += hi[0] - lo[0] + gap; top = max(top, y0 + hi[1] - lo[1])
    if label:
        ax.text(x0, top + 16, label, fontsize=13, weight='bold')
    return top

def sheet(model, path, stages, title):
    poses = kin.run(model)
    robot = kin.meshes(model, poses[0])
    truck = kin.meshes(model, poses[-1], model.S)
    fig, ax = plt.subplots(figsize=(26, 19), dpi=90)
    y = 0
    t = row(ax, [(truck, 'left', 'side'), (truck, iso(-35, 22), 'three-quarter'), (truck, 'front', 'front'),
                 (truck, 'back', 'rear'), (truck, 'top', 'top')], y, label='Truck')
    y = t + 120
    items = []
    for k, cap in stages:
        items.append((kin.meshes(model, poses[k]), iso(-35, 18), f"after {k}: {cap}" if k else cap))
    t = row(ax, items, y, gap=30, label='Transformation (robot frame, three-quarter view)')
    y = t + 120
    row(ax, [(robot, 'front', 'front'), (robot, 'left', 'side'), (robot, 'back', 'back'),
             (robot, iso(-35, 15), 'three-quarter'), (robot, iso(145, 15), 'rear three-quarter')], y, label='Robot')
    ax.set_title(title, fontsize=16, weight='bold', loc='left')
    ax.set_aspect('equal'); ax.autoscale(); ax.axis('off')
    fig.savefig(path, bbox_inches='tight'); plt.close(fig)
