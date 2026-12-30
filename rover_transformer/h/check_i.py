"""Checks for model I (model H's upper body on the legs of legs_i.py).
    python check_i.py CACHE static            loose bits, size, overlaps in truck and robot mode (rebuilds the legs)
    python check_i.py CACHE strokes 0 18      every fold step in the range, a sample every 4 degrees or 1.5 mm
    python check_i.py CACHE joints hip,knee   leg joints swept over their range from two stances; 'presets' = the named poses
    python check_i.py CACHE gaps              closest gap of every jointed pair, truck and robot
CACHE: made once by  python -c "import model_i; model_i.save_cache('CACHE')"  (parts above the legs; some minutes).
Every pair of parts is tested. A pair that has not moved relative to each other keeps its answer, so ten steps take about ten seconds; run ranges side by side.
Each run ends with the line 'done': a run without it was cut off and proves nothing."""
import os, pickle, sys, time
sys.path[:0] = [os.path.join(os.path.dirname(os.path.abspath(__file__)), p) for p in ('.', '../d', '../f')]
import manifold3d as m3d
import numpy as np
import kin
import model_i as mi

PAIRS = [('hipj', 'waist'), ('tcap', 'hipj'), ('thigh', 'tcap'), ('kneeb', 'thigh'), ('klock', 'kneeb'), ('klock', 'thigh'), ('rbody', 'kneeb'), ('rbody', 'thigh'), ('rbody', 'hipj'), ('ax1', 'rbody'),
         ('calf1', 'rbody'), ('calf2', 'rbody'), ('calf1', 'calf2'), ('calf2', 'ax1'), ('ax1', 'heel'), ('ax1', 'tail'), ('rwh1', 'ax1'), ('rwh2', 'ax1'), ('rwh1', 'rbody'), ('rwh2', 'rwh1'), ('anklb', 'rbody'), ('tail', 'anklb'), ('tail', 'rbody'),
         ('toe', 'tail'), ('claw1', 'toe'), ('claw2', 'toe'), ('claw1', 'tail'), ('heel', 'tail'), ('heel', 'toe'), ('heel', 'rbody')]


def load(cache, fresh):
    quick = cache + '.solids'
    if fresh or not os.path.exists(quick):
        m = mi.build(cache); d = {}
        for n, p in m.parts.items():
            k = p.solid.to_mesh64(); d[n] = (p.parent, np.asarray(k.vert_properties)[:, :3], np.asarray(k.tri_verts).astype(np.uint64))
        mesh = lambda q: (lambda k: (np.asarray(k.vert_properties)[:, :3], np.asarray(k.tri_verts)))(q.to_mesh())
        pickle.dump(dict(p=d, s=m.strokes, log=m.log, c={n: [(*mesh(q), c) for q, c in p.pieces if not q.is_empty()] for n, p in m.parts.items()}), open(quick, 'wb'))      # (the other tests read this file)
    d = pickle.load(open(quick, 'rb')); m = kin.Model('I')
    for n, (par, v, f) in d['p'].items():
        m.add(n, par, [(m3d.Manifold(m3d.Mesh64(v, f)), (0, 0, 0))])
    m.strokes, m.log = d['s'], d['log']
    return m


SEEN = {}


def overlaps(m, pose, tol=0.05):
    names = list(m.parts); O, B, r = {}, {}, {}
    put = lambda n: O.setdefault(n, None) or O.update({n: kin.placed(m, pose, n)}) or O[n]
    for n in names:
        b = np.array(m.parts[n].solid.bounding_box()); c = np.array([(x, y, z) for x in b[[0, 3]] for y in b[[1, 4]] for z in b[[2, 5]]]) @ pose[n][:3, :3].T + pose[n][:3, 3]; B[n] = c.min(0), c.max(0)
    for i, a in enumerate(names):
        inv = np.linalg.inv(pose[a])
        for b in names[i + 1:]:
            if a.endswith('B') and b.endswith('B') or not ((B[a][0] < B[b][1]).all() and (B[b][0] < B[a][1]).all()):
                continue
            k = (a, b, (np.round((inv @ pose[b])[:3], 5) + 0.0).tobytes())
            if k not in SEEN:
                SEEN[k] = (put(a) ^ put(b)).volume()
            if SEEN[k] > tol: r[(a, b)] = round(SEEN[k], 2)
    return r


def main():
    cache, mode, t0 = sys.argv[1], sys.argv[2], time.time()
    m = load(cache, mode == 'static'); P = kin.run(m)
    if mode == 'static':
        print('loose bits', {k: v for k, v in m.log.items() if v} or 'none')
        split = [n for n in m.parts if len([d for d in m.parts[n].solid.decompose() if d.volume() > 1e-3]) != 1]
        print('one solid each:', not split, split)
        bb = np.array([kin.placed(m, P[0], n).bounding_box() for n in m.parts]); print('truck', (bb[:, 3:].max(0) - bb[:, :3].min(0)).round(1))
        bb = np.array([kin.placed(m, P[-1], n).bounding_box() for n in m.parts]); print('robot', (bb[:, 3:].max(0) - bb[:, :3].min(0)).round(1))
        print('overlaps, truck', overlaps(m, P[0]) or 'none'); print('overlaps, robot', overlaps(m, P[-1]) or 'none')
    if mode == 'strokes':
        for i in range(int(sys.argv[3]), min(int(sys.argv[4]), len(m.strokes))):
            w = {}
            far = max([abs(x[4]) / 4 if x[0] == 'rot' else np.linalg.norm(x[2]) / 1.5 for x in m.strokes[i][2]] + [8])      # a look every 4 degrees or 1.5 mm, closer at both ends
            for t in np.unique(np.concatenate([np.linspace(0, 1, int(min(far, 60)) + 1), [.02, .05, .95, .98]])):
                for k, v in overlaps(m, kin.apply(m, P[i], m.strokes[i][2], t)).items(): w[k] = max(w.get(k, 0), v)
            print(i + 1, m.strokes[i][1][:60], w or 'clear')
    if mode == 'joints':
        lim = {q[0]: q[6:9] for q in mi.POSES}; arms = {'arm': (60, 60)}
        for k in sys.argv[3].split(','):
            if k == 'presets':
                for n, v in mi.PRESETS.items(): print('preset', n, overlaps(m, kin.apply(m, P[-1], mi.pose_moves(v), 1.0)) or 'clear')
                continue
            for name, base in (('straight', {'abd': (0, 0), 'ank_z': (0, 0)}), ('stance', {})):
                w = {}
                for a in np.linspace(lim[k][0], lim[k][1], 7):
                    other = 0 if name == 'straight' else mi.STANCE.get(k, 0)
                    for q, v in overlaps(m, kin.apply(m, P[-1], mi.pose_moves({**arms, **base, k: (a, other)}), 1.0)).items():
                        if v > w.get(q, (0,))[0]: w[q] = (v, f'at {a:.0f} deg')
                print(k, name, w or 'clear')
    if mode == 'gaps':
        for a, b in PAIRS:
            f = lambda p: kin.placed(m, p, a + '_A').min_gap(kin.placed(m, p, b if b == 'waist' else b + '_A'), 3.0)
            print(f'{a:6s}{b:6s} truck {f(P[0]):.2f}  robot {f(P[-1]):.2f}')
    print('done', round(time.time() - t0, 1), 's')


if __name__ == '__main__':
    main()
