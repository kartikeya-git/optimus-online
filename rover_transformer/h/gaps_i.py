"""Print-in-place gaps: every joined pair of parts, in the truck (as it is printed).  A spot closer than G mm is likely to fuse; click bumps are meant to be close and stay under a tenth of a cubic mm.
python gaps_i.py CACHE.pkl"""
import sys, os, pickle
import numpy as np
H = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [H, H + '/../d', H + '/../f']
import kin
from manifold3d import Manifold as M, Mesh64

G, LEAST = .15, .1
ONE = ({'waist', 'hpawl'}, {'chassis', 'cab'})             # printed in one piece


def run(path):
    d = pickle.load(open(path, 'rb')); m = kin.Model('I')
    for n, (par, v, f) in d['p'].items():
        m.add(n, par, [(M(Mesh64(v, f)), (0, 0, 0))])
    m.strokes = d['s']; q = kin.run(m)[0]; S = {n: kin.placed(m, q, n) for n in m.parts}; B = {n: np.array(s.bounding_box()) for n, s in S.items()}; R = []; names = list(S); pairs = 0
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if a.endswith('_B') and b.endswith('_B') or {a.split('_')[0], b.split('_')[0]} in ONE or not ((B[a][:3] - G < B[b][3:]).all() and (B[b][:3] - G < B[a][3:]).all()):
                continue
            pairs += 1; spots = {}
            for u in np.vstack([np.eye(3), -np.eye(3)]):
                w = S[a].translate((u * G).tolist()) ^ S[b]
                if w.volume() < LEAST:
                    continue
                for c in w.decompose():
                    if c.volume() > LEAST:
                        k = np.array(c.bounding_box()); key = tuple(np.round((k[:3] + k[3:]) / 4).astype(int)); spots[key] = max(spots.get(key, (0,)), (round(c.volume(), 2), np.round(k, 1).tolist()))
            R += [(v, a, b, k) for v, k in spots.values()]
    return pairs, sorted(R, reverse=True)


if __name__ == '__main__':
    n, R = run(sys.argv[1]); print(f'{n} neighbouring pairs, spots closer than {G} mm: {len(R)}')
    for v, a, b, k in R:
        print(f'{a} / {b}: {v} mm3 at {k}')
