"""Attachment check: at every sample of every stroke each part must touch the rest of the body (anything outside its own
subtree) or sit within `tol` mm of it (a print-in-place pin or slide clearance). A part that floats free shows up here
even though the collision sweep, which only looks for overlaps, passes."""
import sys
sys.path[:0] = ['../d', '../f']
import numpy as np, trimesh
from scipy.spatial import cKDTree
import kin

def _pts(solid, n):
    ms = solid.to_mesh(); t = trimesh.Trimesh(ms.vert_properties[:, :3], ms.tri_verts, process=False)
    p, _ = trimesh.sample.sample_surface(t, n, seed=1)
    return np.vstack([p, np.asarray(t.vertices)])

def check(m, samples=6, tol=1.5, only=None):
    poses = kin.run(m); ch = m.children()
    sub = {}
    def desc(n):
        if n not in sub:
            sub[n] = {n}.union(*[desc(c) for c in ch[n]]) if ch[n] else {n}
        return sub[n]
    pts = {n: _pts(p.solid, 4000) for n, p in m.parts.items()}
    trees = {n: cKDTree(pts[n]) for n in m.parts}
    bad = {}
    for k, (ph, lab, mv) in enumerate(m.strokes):
        for t in np.linspace(0, 1, samples + 1):
            P = kin.apply(m, poses[k], mv, t, ch)
            W = {n: pts[n] @ P[n][:3, :3].T + P[n][:3, 3] for n in m.parts}
            lo = {n: W[n].min(0) - tol for n in W}; hi = {n: W[n].max(0) + tol for n in W}
            def gap(a, b):
                """distance from part a's points to part b, in the current pose"""
                if np.any(lo[a] > hi[b]) or np.any(lo[b] > hi[a]):
                    return 1e9
                Pb = np.linalg.inv(P[b]); q = W[a] @ Pb[:3, :3].T + Pb[:3, 3]
                return trees[b].query(q)[0].min()
            def outside(a, excl):
                return min([gap(a, o) for o in m.parts if o not in excl] + [1e9])
            for n, p in m.parts.items():
                if p.parent is None or (only and n not in only):
                    continue
                best = outside(n, desc(n))
                # a part is also held by a child that touches it AND touches the body outside this part's subtree
                # (a pin fixed to the nose half and bored into the chest)
                for c in ch[n]:
                    if best <= tol:
                        break
                    if gap(n, c) <= tol:
                        best = min(best, max(gap(n, c), outside(c, desc(n))))
                if best > tol:
                    key = (k + 1, n); bad[key] = max(bad.get(key, 0), best)
    return bad

if __name__ == '__main__':
    import model_g as model_f
    m = model_f.build(cavities=True)
    bad = check(m)
    labels = {i + 1: s[1] for i, s in enumerate(m.strokes)}
    print('floating parts (step, part, worst gap mm to the rest of the body):')
    for (k, n), d in sorted(bad.items()):
        print(f'  step {k:2d} {n:8s} {d:6.1f}   {labels[k][:64]}')
    print('attached throughout' if not bad else f'{len(bad)} part-steps float')
