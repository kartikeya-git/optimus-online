"""Does model I stand?  Every part weighs what its solid shape weighs (one density, so infill only changes the weight, not the balance point).
A pose stands when the plumb line from the balance point falls inside the face of the robot's convex hull that it rests on, with the robot leaning no more than TILT.
python balance_i.py CACHE.pkl          the six poses, the stance and the truck       (CACHE: dict(p={name: (parent, vertices, triangles)}, s=strokes))
python balance_i.py CACHE.pkl search   click positions for each pose that stand best"""
import sys, os, pickle, itertools
import numpy as np
from scipy.spatial import ConvexHull
H = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [H, H + '/../d', H + '/../f']
import kin, model_i as mi

TILT = 4.0
RHO = 1.24e-3                                             # g/mm3, PLA printed solid


def load(path):
    d = pickle.load(open(path, 'rb')); m = kin.Model('I'); W = {}
    for n, (par, v, f) in d['p'].items():
        m.parts[n] = type('P', (), {'parent': par, 'name': n})()
        a, b, c = (v[f[:, k].astype(int)] for k in range(3)); k = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6
        W[n] = (k.sum(), ((a + b + c) / 4 * k[:, None]).sum(0) / k.sum(), v[ConvexHull(v).vertices])
    m.strokes = d['s']
    return m, kin.run(m), W


def stand(q, W, up=(0, 0, 1.0), tilt=TILT):
    """-> (margin mm: how far inside the resting face the balance point falls, lean deg, tipping angle, balance point, the floor's normal (down) and its distance) of the best resting face"""
    vol = sum(w[0] for w in W.values()); c = sum(w[0] * (q[n][:3, :3] @ w[1] + q[n][:3, 3]) for n, w in W.items()) / vol
    V = np.vstack([w[2] @ q[n][:3, :3].T + q[n][:3, 3] for n, w in W.items()]); lo = V[:, 2].min(); V = V[V[:, 2] < lo + 45]
    V = np.vstack([V, [c + (0, 0, 60)]]); h = ConvexHull(V, qhull_options='QJ1e-4'); up = np.array(up)
    best = (-99.0, 0.0)
    E = np.vstack([[*-up, (V[:-1] @ up).min()], h.equations]); seen = []          # the floor under its lowest points first, then every other face it could rest on
    for e in E[(-E[:, :3] @ up) > np.cos(np.radians(tilt))]:
        if any(np.dot(e[:3], s) > .99998 for s in seen):
            continue
        seen.append(e[:3]); n = e[:3]; on = V[np.abs(V @ n + e[3]) < .25]
        if len(on) < 3:
            continue
        x = np.cross(n, (0, 1.0, 0)); x /= np.linalg.norm(x); y = np.cross(n, x); P2 = np.c_[on @ x, on @ y]
        try:
            f = ConvexHull(P2)
        except Exception:
            continue
        g = -(f.equations[:, :2] @ np.array([c @ x, c @ y]) + f.equations[:, 2]); r = g.min()
        if r > best[0]:
            ht = abs(c @ n + e[3]); best = (r, np.degrees(np.arccos(np.clip(-n @ up, -1, 1))), np.degrees(np.arctan(max(r, 0) / ht)), n, -e[3])
    r, lean, tip, n, h_ = best if len(best) == 5 else (*best, 0.0, -up, 0.0); return r, lean, tip, c, n, h_


def report(m, P, W, presets=None):
    print('weight, printed solid: %.0f g' % (RHO * sum(w[0] for w in W.values())))
    r = stand(P[0], W); print('truck          margin %5.1f mm, tips at %4.1f deg' % (r[0], r[2]))
    r = stand(P[-1], W); print('robot, stance  margin %5.1f mm, leans %.1f, tips at %4.1f deg, balance point %s' % (r[0], r[1], r[2], r[3].round(1)))
    for k, v in (presets or mi.PRESETS).items():
        r = stand(kin.apply(m, P[-1], mi.pose_moves(v), 1.0), W); print('%-14s margin %5.1f mm, leans %.1f, tips at %4.1f deg  %s' % (k, r[0], r[1], r[2], 'STANDS' if r[0] > 2 else 'falls'))


if __name__ == '__main__':
    m, P, W = load(sys.argv[1]); report(m, P, W)
