"""Does every joint hold its part?  Each moving part is pushed off its parent, D mm each way along the parent's six axes, in the truck and on the robot. A push that
meets nothing but air means the part could drop off that way. Directions a part may move in on purpose (its own slide, or straight along a hinge's play) are named, not counted.
python hold_i.py CACHE.pkl"""
import sys, os, pickle
import numpy as np
H = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [H, H + '/../d', H + '/../f']
import kin, model_i as mi
from manifold3d import Manifold as M, Mesh64

D, LEAST = 1.6, .25
DIRS = {'+x': (1, 0, 0), '-x': (-1, 0, 0), '+y': (0, 1, 0), '-y': (0, -1, 0), '+z': (0, 0, 1), '-z': (0, 0, -1)}


def run(path):
    d = pickle.load(open(path, 'rb')); m = kin.Model('I')
    for n, (par, v, f) in d['p'].items():
        m.add(n, par, [(M(Mesh64(v, f)), (0, 0, 0))])
    m.strokes = d['s']; P = kin.run(m); out = {}
    slides = {k[0]: [np.array(k[1]) / np.linalg.norm(k[1])] for k in mi.LOCKS.values()}      # the hip's and the knee's lock keys are pulled by hand
    for _, lab, mv in m.strokes:
        for a in mv:
            if a[0] == 'slide':
                v = np.array(a[2], float); slides.setdefault(a[1], []).append(v / np.linalg.norm(v))
    for tag, q in (('truck', P[0]), ('robot', P[-1])):
        S = {n: kin.placed(m, q, n) for n in m.parts}; B = {n: np.array(s.bounding_box()) for n, s in S.items()}
        R0 = {}
        rest = lambda a, o: R0[a, o] if (a, o) in R0 else R0.setdefault((a, o), (S[a] ^ S[o]).volume())
        for n, p in m.parts.items():
            if n.endswith('B') or not p.parent:
                continue
            T = q[p.parent]; free = []; own = {n}
            while True:                                      # what hangs on the part moves with it; it can hold the part only by hitting something else
                more = {k for k, r in m.parts.items() if r.parent in own} - own
                if not more:
                    break
                own |= more
            if (S[n] ^ S[p.parent]).volume() > 2:
                continue                                     # printed in one piece with its parent

            def meets(w, only=None):
                """how much the part and what hangs on it run into the rest when pushed by w (the most of any pair)"""
                top = 0.0
                for a in sorted(own, key=lambda k: k != n):
                    s = S[a].translate(w.tolist()); b = np.array(s.bounding_box())
                    for o in ([p.parent] if only else m.parts):
                        if o in own or not ((b[:3] < B[o][3:]).all() and (B[o][:3] < b[3:]).all()):
                            continue
                        top = max(top, (s ^ S[o]).volume() - rest(a, o))
                        if top > LEAST:
                            return top
                return top

            for k, u in DIRS.items():
                w = T[:3, :3] @ np.array(u, float)
                if meets(w * D) < LEAST:
                    key = n[:-1] if n.endswith('A') and '_' in n else n
                    sl = any(abs(np.dot(v, u)) > .3 for v in slides.get(key, []))
                    end = ''
                    if sl:                                    # along its own slide: how far on is the end stop?
                        end = '(slide, never stops)'
                        for far in (2.4, 3.2, 4, 5, 6, 8, 10, 13, 17, 21, 26, 32, 40, 48, 56):
                            if meets(w * far) > LEAST:
                                end = f'(slide, stops within {far} mm)'; break
                    free.append(k + end)
            if free:
                out[(tag, n)] = free
    return out


if __name__ == '__main__':
    r = run(sys.argv[1])
    for (t, n), f in r.items():
        print(t, n, ' '.join(f))
    print('parts that could come off:', sorted({n for (t, n), f in r.items() if any('slide' not in x or 'never' in x for x in f)}) or 'none')
    # the exhausts are meant to be pulled out, but only along their pin: any second way out means a socket is open at its side
    print('exhausts, more than one way out:', sorted(f'{t} {n} {" ".join(f)}' for (t, n), f in r.items() if n in ('chim_A', 'stack_A') and len(f) > 1) or 'none')
