"""Checks for model H:  python pose_check_h.py [--quick]      (runs its jobs in 3 processes: more run out of memory on a 16 GB machine)
1. transformation: every stroke swept (12 samples, 0.3 mm^3 tolerance), static overlaps in every pose;
2. joints: closest gap of every jointed pair in truck and robot mode, and of every pair of moving neighbours in the truck
   (anything that touches there would print fused);
3. connectivity: every moving part is one solid;
4. posing: each posable joint swept over its range (others neutral and at the ends of the neighbouring joints),
   gaps at every click, and a set of combined poses;
5. locks: knee key and hip dogs.
Leg joints are swept with the arms swung 60 deg forward: hanging arms are beside the thighs, in the legs' way.
Prints a report and writes renders/pose_report.txt."""
import sys, os, time, functools
import multiprocessing as mp
from pathlib import Path
import numpy as np
import model_h as mh, kin

HERE = Path(__file__).resolve().parent
TOL = 0.3
PAWL = {('bshelf', 'waist'): 0.6, ('bskirt', 'waist'): 0.6, ('latch', 'waist'): 0.6, ('chassis', 'waist'): 0.6, ('door', 'fplate'): 0.6, ('chest', 'sarm'): 0.6, ('chest', 'mirr'): 0.6, ('sarm', 'stack'): 0.6, ('pipe', 'stack'): 0.6, ('hipj', 'hpawl'): 1.2, ('kneeb', 'kpawl'): 1.2, ('kpawl', 'thigh'): 1.2, ('farm', 'fender'): 0.6, ('fender', 'slink'): 0.6, ('fender', 'wing'): 0.6, ('fender', 'bump'): 0.6, ('crown', 'fender'): 0.6, ('fender', 'vent'): 0.6, ('farm', 'shell'): 0.6, ('grille', 'lamp'): 0.6, ('pod', 'rbody'): 0.6, ('guard', 'pod'): 0.6, ('hood', 'spine'): 0.6, ('chest', 'spine'): 0.6, ('chest', 'pec'): 0.6, ('door', 'farm'): 0.6, ('door', 'fist'): 0.6, ('cab', 'chest'): 0.6, ('grille', 'hood'): 0.6, ('cab', 'hood'): 0.6,
        ('chest', 'roof'): 0.6, ('chest', 'neck'): 0.6, ('head', 'neck'): 0.6}
      # pawl tooth or detent bump riding over: expected, small
SINGLE = ('ctip', 'latch', 'chassis', 'waist', 'cab', 'chest', 'spine', 'roof', 'neck', 'head', 'hood', 'grille')
JOINTS = [('bshelf', 'waist'), ('bskirt', 'bshelf'), ('bskirt', 'waist'), ('latch', 'waist'), ('latch', 'cab'), ('bshelf', 'cab'), ('bshelf', 'hipj'), ('bskirt', 'hipj'), ('chassis', 'shang'), ('chest', 'pec'), ('chest', 'mirr'), ('hood', 'cab'), ('spine', 'chassis'), ('grille', 'waist'), ('door', 'fplate'), ('chest', 'sarm'), ('sarm', 'stack'), ('stack', 'pipe'), ('sarm', 'pipe'), ('chest', 'stack'), ('chest', 'pipe'), ('pec', 'spine'), ('pec', 'grille'), ('pec', 'lamp'), ('pec', 'wing'), ('cab', 'pec'), ('cab', 'chest'), ('chest', 'spine'), ('spine', 'hood'), ('grille', 'lamp'), ('hood', 'lamp'), ('hood', 'chassis'), ('hood', 'chest'), ('fender', 'wing'), ('fender', 'bump'), ('fender', 'crown'), ('fender', 'vent'), ('wing', 'crown'), ('wing', 'vent'), ('crown', 'fwh'), ('crown', 'cab'), ('wing', 'lamp'), ('vent', 'lamp'), ('bump', 'lamp'), ('farm', 'shell'), ('farm', 'fwh'), ('farm', 'crown'), ('hood', 'wing'), ('grille', 'bump'), ('chassis', 'chest'), ('chest', 'roof'), ('chest', 'neck'), ('neck', 'head'), ('head', 'fin'), ('roof', 'fin'), ('chest', 'head'), ('roof', 'neck'), ('roof', 'head'), ('cab', 'hood'), ('hood', 'grille'), ('waist', 'chassis'), ('waist', 'fskirt'), ('waist', 'ctip'), ('waist', 'shang'), ('shang', 'fskirt'), ('sskirt', 'fskirt'), ('sskirt', 'thigh'), ('shang', 'sskirt'), ('sskirt', 'sblade'),
          ('cab', 'slink'), ('slink', 'fender'), ('fender', 'lamp'), ('chest', 'door'), ('fender', 'farm'), ('farm', 'door'), ('door', 'fist'), ('door', 'fplate'), ('farm', 'shell'), ('fender', 'door'), ('stack', 'sleeve'), ('cab', 'door'), ('fender', 'fwh'), ('fender', 'warm'), ('warm', 'wknk'), ('wknk', 'fwh'), ('cab', 'fender'), ('cab', 'sarm'), ('cab', 'grille'), ('chassis', 'waist'), ('chassis', 'grille'), ('cab', 'waist'),
          ('hipj', 'waist'), ('hpawl', 'hipj'), ('tcap', 'hipj'), ('thigh', 'tcap'), ('kneeb', 'thigh'), ('kpawl', 'thigh'), ('klock', 'kneeb'), ('klock', 'thigh'),
          ('rbody', 'kneeb'), ('rbody', 'thigh'), ('calfo', 'rbody'), ('calfi', 'rbody'), ('thfo', 'thigh'), ('thfi', 'thigh'), ('calfl', 'calfo'), ('calfl', 'rbody'), ('knee', 'rbody'), ('pod', 'rbody'), ('guard', 'pod'), ('guard', 'rbody'), ('guard', 'rwh1'), ('guard', 'rwh2'), ('guard', 'cheek'), ('guard', 'heel'), ('ankle', 'rbody'),
          ('anklb', 'ankle'), ('tail', 'anklb'), ('tail', 'ankle'), ('toe', 'tail'), ('heel', 'tail'), ('cheek', 'tail'), ('cheek', 'toe'), ('cheek', 'pod'), ('rwh1', 'pod'), ('rwh2', 'pod')]
SOLID = ('mirr', 'bshelf', 'bskirt', 'latch', 'pec', 'fplate', 'sarm', 'waist', 'chassis', 'cab', 'chest', 'spine', 'roof', 'neck', 'head', 'hood', 'grille', 'fskirt', 'ctip', 'shang', 'sskirt', 'sblade', 'slink', 'fender', 'wing', 'bump', 'crown', 'vent', 'warm', 'wknk', 'shell', 'lamp', 'farm', 'door', 'fist', 'stack', 'pipe',
         'hipj', 'hpawl', 'tcap', 'thigh', 'kneeb', 'kpawl', 'klock', 'rbody', 'calfo', 'calfi', 'thfo', 'thfi', 'calfl', 'pod', 'guard', 'knee', 'ankle', 'anklb', 'tail', 'toe', 'heel', 'cheek', 'sleeve', 'fin')
ARMS = ('arm', 'elbow')
UPPER = ARMS + ('head',)                                    # joints on the torso: the legs' positions don't matter to them
FREE_ARMS = {'arm': (60, 60)}

def base(n): return n[:-2] if n[-2] == '_' else n
def full(n): return n if n in SINGLE else n + '_A'

def allowed(a, b, v):
    k = tuple(sorted((base(a), base(b))))
    return any(k == tuple(sorted(pq)) and (a[-1] == b[-1] or a in SINGLE or b in SINGLE) and v <= lim for pq, lim in PAWL.items())

@functools.lru_cache(None)
def ctx():
    m = mh.build(); poses = kin.run(m)
    return m, poses, poses[-1], list(m.parts), m.children()

LIM = {p[0]: (p[6], p[7], p[8]) for p in mh.POSES}
KEYS = [p[0] for p in mh.POSES]
def part(key):                                              # the robot's left
    n = [p[2] for p in mh.POSES if p[0] == key][0]
    return n + ('B' if key in mh.TURNED else 'A') if n.endswith('_') else n

def clashes(P, moving):
    m, _, _, names, _ = ctx()
    sub = set(moving)
    hits = kin.overlaps(m, P, [(a, b) for a in sub for b in names if b not in sub], TOL)
    return {k: round(v, 2) for k, v in hits.items() if not allowed(*k, v)}, {k: round(v, 2) for k, v in hits.items() if allowed(*k, v)}

def gap(P, a, b, cap=3.0):
    m = ctx()[0]
    return kin.placed(m, P, a).min_gap(kin.placed(m, P, b), cap)

def posed(values, unlock=(), straight=True):
    """The robot with these joint values. straight: leg joints that aren't named are at 0 (legs straight and parallel), else at the robot's stance."""
    m, _, R, _, _ = ctx()
    v = {**({k: (0, 0) for k in mh.STANCE if k not in UPPER} if straight else {}), **values}
    if not any(k in v for k in ARMS) and any(k not in UPPER for k in values): v.update(FREE_ARMS)
    elif straight: v.setdefault('arm', (0, 0))
    return kin.apply(m, R, mh.pose_moves(v, unlock=unlock), 1.0)

def tree(key):
    m, *_, ch = ctx()
    return set(m.subtree(part(key), ch)) | {'hip': {'fskirt_A', 'bskirt_A'}, 'twist': {'sskirt_A', 'sblade_A'}}.get(key, set())

# ------------------------------------------------------------------ jobs: each returns its report lines
def j_stroke(ks):
    m, poses, _, names, ch = ctx(); out = []
    pairs = kin.rigid_pairs(m, poses)
    rel = lambda Q, a, b: np.linalg.inv(Q[a]) @ Q[b]
    for k in ks:
        phase, label, mv = m.strokes[k]
        mp = [(a, b) for i, a in enumerate(names) for b in names[i + 1:]
              if not np.allclose(rel(poses[k], a, b), rel(poses[k + 1], a, b), atol=1e-6)]
        bad, ok = {}, {}
        for t in np.linspace(0, 1, 13):
            for p, v in kin.overlaps(m, kin.apply(m, poses[k], mv, t, ch), mp, TOL).items():
                d = ok if allowed(*p, v) else bad
                d[p] = max(d.get(p, 0), round(v, 2))
        out.append(f'stroke {k + 1:2d}: {"clear" if not bad else bad}{f"  (click ride-over {max(ok.values())} mm^3)" if ok else ""}  {label[:78]}')
        for i in (k, k + 1):
            b2 = {p: round(v, 2) for p, v in kin.overlaps(m, poses[i], pairs, TOL).items() if not allowed(*p, v)}
            if b2: out.append(f'pose {i} static overlaps {b2}')
    return out

def j_gaps():
    _, poses, R, _, _ = ctx()
    return [f'{full(a):9s} {full(b):9s} {gap(poses[0], full(a), full(b)):5.2f} / {gap(R, full(a), full(b)):5.2f}' for a, b in JOINTS]

def j_seams():
    m, poses, _, names, _ = ctx(); out = []
    B = {n: np.array(m.parts[n].solid.bounding_box()) for n in names}
    def rigid(a, b): return all(np.allclose(np.linalg.inv(Q[a]) @ Q[b], np.linalg.inv(poses[0][a]) @ poses[0][b], atol=1e-6) for Q in poses)
    fused = {('hpawl', 'waist'), ('kneeb', 'kpawl')}
    tight = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if a.endswith('_B') or b.endswith('_B') or rigid(a, b) or tuple(sorted((base(a), base(b)))) in fused: continue
            if (B[a][:3] > B[b][3:] + .2).any() or (B[b][:3] > B[a][3:] + .2).any(): continue
            g = gap(poses[0], a, b, 1.0)
            if g < 0.17: tight.append(f'{a}/{b} {g:.2f}')
    return ['truck mode, moving neighbours closer than 0.17 mm: ' + (', '.join(tight) or 'none')]

def j_solid():
    m, poses, _, _, _ = ctx(); out = []
    for n in SOLID:
        vols = sorted((round(u.volume()) for u in kin.placed(m, poses[0], full(n)).decompose()), reverse=True)
        out.append(f'{n:7s} {"one solid" if len(vols) == 1 else "SPLIT " + str(vols)}  {vols[0]}')
    return out

def sweep_joint(key, others, n):
    lo, hi, _ = LIM[key]; worst, pawl = {}, 0.0
    for v in np.linspace(lo, hi, n):
        bad, ok = clashes(posed({**others, key: (v, 0.0)}), tree(key))
        for k2, v2 in bad.items(): worst[k2] = max(worst.get(k2, 0), v2)
        if ok: pawl = max(pawl, max(ok.values()))
    return worst, pawl

def j_stance(key):
    """The joint swept while the others are as in the robot's stance."""
    w, _ = sweep_joint(key, {**{k: (v, v) for k, v in mh.STANCE.items() if k not in UPPER and k != key}}, 13)
    return [f'{key:6s} from the stance: {"clear" if not w else w}']

def j_joint(key, quick):
    lo, hi, step = LIM[key]; m = ctx()[0]
    w, pw = sweep_joint(key, {}, 4 if quick else 13)
    out = [f'{key:6s} {lo:+4d}..{hi:+4d} deg: {"clear" if not w else w}{f"  (click ride-over {pw})" if pw else ""}']
    clicks = list(range(lo, hi + 1, step if key not in ('fskirt', 'sskirt', 'bskirt') else 20)); gaps = []
    for v in clicks: gaps.append(round(float(gap(posed({key: (v, v)}), part(key), m.parts[part(key)].parent)), 2))
    return out + [f'        gap to its parent at each click {dict(zip(clicks, gaps))}']

def j_neigh(key):
    i = KEYS.index(key); out = []
    group = [k for k in KEYS if (k in UPPER) == (key in UPPER) and k not in ('fskirt', 'sskirt', 'bskirt')]
    if key not in group: return out
    i = group.index(key)
    for nb in ARMS if key == 'head' else group[max(0, i - 1):i] + group[i + 1:i + 2]:
        for end in (LIM[nb][0], LIM[nb][1]):
            w, _ = sweep_joint(key, {nb: (end, 0)}, 7)
            if w: out.append(f'{key} swept with {nb}={end:+d}: {w}')
    return out

def j_locks(key):
    m, _, _, _, _ = ctx(); out = []
    a_, b_ = {'knee': ('klock_A', 'thigh_A'), 'hip': ('hipj_A', 'waist')}[key]
    _, _, _, pnt, ax, sg = [p[:6] for p in mh.POSES if p[0] == key][0]
    ovl = lambda P: (kin.placed(m, P, a_) ^ kin.placed(m, P, b_)).volume()
    for v in mh.LOCKS[key][2]:
        P = posed({key: (v, 0)})
        nudge = lambda d: kin.apply(m, P, [('rot', part(key), pnt, ax, sg * d, None, False)], 1.0)
        play = [next((d for d in np.arange(0.25, 10.01, 0.25) if ovl(nudge(s * d)) > 0), None) for s in (-1, 1)]
        out.append(f'{key:5s} locked at {v:+3d}: gap {gap(P, a_, b_):.2f} mm, free play -{play[0]} / +{play[1]} deg, '
                   f'forced 8 deg: {"BLOCKED" if min(ovl(nudge(8)), ovl(nudge(-8))) > 0.3 else "NOT BLOCKED"}')
    lo, hi, _ = LIM[key]; bad = {}
    for v in np.arange(lo, hi + 0.01, 2.5):
        b2, _ = clashes(posed({key: (v, 0)}, unlock=(key,)), tree(key) | ({'klock_A'} if key == 'knee' else set()))
        for k2, v2 in b2.items(): bad[k2] = max(bad.get(k2, 0), v2)
    return out + [f'{key:5s} unlocked, swept {lo:+d}..{hi:+d} every 2.5 deg: {"free" if not bad else bad}']

def j_arm_locks():
    """The shoulder shaft's wing in its keyway / socket, the shoulder plate's key in its two slots (truck, robot) and its captive head, and the fist."""
    m, poses, R, _, _ = ctx(); out = []
    def forced(P, part_, other, p, ax, d):
        Q = kin.apply(m, P, [('rot', part_, p, ax, d, None, False)], 1.0)
        return (kin.placed(m, Q, part_) ^ kin.placed(m, Q, other)).volume()
    d = np.array([0.0, 1.0, -1.0])
    for lab, P in (('truck', poses[0]), ('robot', R)):
        for part_, other, p, ax, what in (('slink_A', 'cab', (0.0, *mh.SHP), (1, 0, 0), 'shoulder link'), ('wing_A', 'fender_A', (*mh.WPIV, 0.0), (0, 0, 1), 'shoulder plate')):
            v = [forced(P, part_, other, p, ax, s * 8.0) for s in (1, -1)]
            out.append(f'{what} in {lab} mode, forced 8 deg either way: {"BLOCKED" if min(v) > 0.3 else "NOT BLOCKED"} ({v[0]:.1f} / {v[1]:.1f} mm^3)')
    n = next(i for i, x in enumerate(m.strokes) if x[1].startswith('shoulder plates: turn'))
    v = [forced(P, 'wing_A', 'fender_A', (*mh.WPIV, 0.0), (0, 0, 1), d) for P, d in ((poses[n], np.sign(mh.WSWING) * 8.0), (poses[n + 1], -np.sign(mh.WSWING) * 8.0))]
    pull = lambda P, d: (lambda Q: (kin.placed(m, Q, 'wing_A') ^ kin.placed(m, Q, 'fender_A')).volume())(kin.apply(m, P, [('slide', 'wing_A', (0.0, 0.0, d), None, None, None, False)], 1.0))
    out.append(f'shoulder plate lifted, turned 8 deg on from either end: {v[0]:.1f} / {v[1]:.1f} mm^3 ({"free to turn" if max(v) <= 0.6 else "NOT FREE"}); lifted plate pulled 1.5 mm further: {pull(poses[n], 1.5):.1f} mm^3 ({"BLOCKED" if pull(poses[n], 1.5) > 0.3 else "NOT BLOCKED"} by its captive head); its click ride-over lifting out in robot mode {max(pull(R, h) for h in (0.4, 0.8, 1.2, 1.6)):.2f} mm^3')
    v = [(kin.placed(m, Q, 'vent_A') ^ kin.placed(m, Q, 'fender_A')).volume() for Q in (kin.apply(m, R, [('slide', 'vent_A', (0.0, -h, 0.0), None, None, None, False)], 1.0) for h in (1.6, -0.9, -1.4, -2.0))]
    out.append(f'vent housing on the robot, pulled 1.6 mm further up: {v[0]:.1f} mm^3 ({"BLOCKED" if v[0] > 0.3 else "NOT BLOCKED"} by the end of its groove); its click ride-over going down {max(v[1:]):.2f} mm^3')
    def ends(part_, other, v, back):
        """A sliding part pushed 1.5 mm on past its place in the truck and on the robot, and how much its click holds on the way back."""
        w = np.array(v, float); hit = lambda P, k: (lambda Q: (kin.placed(m, Q, part_) ^ kin.placed(m, Q, other)).volume())(kin.apply(m, P, [('slide', part_, tuple(w * k), None, None, None, False)], 1.0))
        a, b = hit(poses[0], -1.5), hit(back, 1.5); ride = [max(hit(P, s_ * k) for k in (0.4, 0.8, 1.2, 1.6)) for P, s_ in ((poses[0], 1), (back, -1))]
        return f'past its end in the truck {a:.1f} mm^3 ({"BLOCKED" if a > 0.3 else "NOT BLOCKED"}), on the robot {b:.1f} ({"BLOCKED" if b > 0.3 else "NOT BLOCKED"}); its click ride-over {ride[0]:.2f} / {ride[1]:.2f}'
    out.append('mudguard top pushed 1.5 mm ' + ends('crown_A', 'fender_A', (-1.0, 0.0, 0.0), R))
    u = np.array(mh.LAMP_SL, float); u /= np.linalg.norm(u)
    out.append('headlight block pushed 1.5 mm ' + ends('lamp_A', 'grille', tuple(u), R))
    out.append('exhaust pipe pushed 1.5 mm ' + ends('pipe_A', 'stack_A', (0.0, 0.0, -1.0), R))
    v = [forced(P, 'pipe_A', 'stack_A', (mh.STK_X, mh.STK_Y, 0.0), (0, 0, 1), s * 8.0) for P in (poses[0], R) for s in (1, -1)]
    out.append(f'exhaust pipe turned 8 deg in its shield: {"BLOCKED" if min(v) > 0.3 else "NOT BLOCKED"} (at least {min(v):.1f} mm^3)')
    n = next(i for i, x in enumerate(m.strokes) if x[1].startswith('elbow guards'))
    v = [max((kin.placed(m, Q, 'shell_A') ^ kin.placed(m, Q, 'farm_A')).volume() for Q in (kin.apply(m, P, [('rot', 'shell_A', (mh.SHX, mh.SHY, 0.0), (0, 0, 1), a, None, False)], 1.0) for a in s)) for P, s in ((poses[n], (8.0, 14.0, 20.0)), (R, (-8.0, -14.0, -20.0)))]
    out.append(f'tank face opened up to 20 deg from the truck / from the robot: its click ride-over {v[0]:.2f} / {v[1]:.2f} mm^3 ({"free to flip" if max(v) <= 0.6 else "NOT FREE"})')
    out.append('lower section of the heat shield pushed 1.5 mm ' + ends('sleeve_A', 'stack_A', (0.0, 0.0, 1.0), R))
    out.append('fist pushed 1.5 mm ' + ends('fist_A', 'door_A', (0.0, -1.0, 0.0), R))
    out.append('helmet fin pushed 1.5 mm ' + ends('fin_A', 'head', (0.0, -mh.FIN_U[1], mh.FIN_U[0]), R))
    push = lambda P, d: (lambda Q: (kin.placed(m, Q, 'fender_A') ^ kin.placed(m, Q, 'slink_A')).volume())(kin.apply(m, P, [('slide', 'fender_A', (d, 0.0, 0.0), None, None, None, False)], 1.0))
    n, n2 = (next(i for i, x in enumerate(m.strokes) if x[1].startswith(w)) + 1 for w in ('arms: each side of', 'shoulder lock'))
    out.append(f'side pushed 4 mm back in along the shoulder pin: {push(poses[n], -4.0):.1f} mm^3 before the link swings (free), {push(poses[n2], -4.0):.1f} after, {push(R, -4.0):.1f} with the arm down ({"BLOCKED" if min(push(poses[n2], -4.0), push(R, -4.0)) > 0.3 else "NOT BLOCKED"})')
    return out

def j_body_locks():
    """The upper cab with the nose on it, the whole torso on the skirt, the windshield halves and the stacks: each forced past where it should hold."""
    m, poses, R, _, ch = ctx(); out = []
    vol = lambda Q, part_, others: sum((kin.placed(m, Q, n) ^ kin.placed(m, Q, o)).volume() for n in m.subtree(part_, ch) for o in others)
    turn = lambda P, part_, others, p, ax, d: vol(kin.apply(m, P, [('rot', part_, p, ax, d, None, False)], 1.0), part_, others)
    push = lambda P, part_, others, v: vol(kin.apply(m, P, [('slide', part_, v, None, None, None, False)], 1.0), part_, others)
    say = lambda v: f'{"BLOCKED" if min(v) > 0.3 else "NOT BLOCKED"} ({v[0]:.1f} / {v[1]:.1f} mm^3)'
    n = next(i for i, x in enumerate(m.strokes) if x[1].startswith('nose: the rear half'))
    for lab, P in (('in the truck', poses[0]), ('turned, before the nose swings down', poses[n]), ('on the robot', R)):
        v = [turn(P, 'chest', ('cab', 'chassis', 'waist', 'fender_A', 'fender_B'), (0.0, mh.CHEST_Y, 0.0), (0, 0, 1), s * 5.0) for s in (1, -1)]
        out.append(f'upper cab {lab}, forced 5 deg either way: ' + (f'held by its click only ({v[0]:.1f} / {v[1]:.1f} mm^3)' if P is poses[n] and 0.1 < min(v) <= 0.6 else say(v)))
    for lab, P in (('in the truck', poses[0]), ('before the nose swings down', poses[n]), ('on the robot', R)):
        out.append(f'whole torso on the skirt {lab}, forced 5 deg either way: ' + say([turn(P, 'chassis', ('waist',), (0.0, mh.POST_Y, 0.0), (0, 0, 1), s * 5.0) for s in (1, -1)]))
    open_ = lambda P: kin.apply(m, P, [('rot', 'latch', (0.0, *mh.LATCH), (1, 0, 0), mh.LATCH_OPEN, None, False)], 1.0)
    v = [push(P, 'chassis', ('latch',), (0.0, 0.0, 1.5)) for P in (R, open_(R))]
    out.append(f'torso pulled 1.5 mm up on the robot: waist latch shut {v[0]:.1f} mm^3 ({"BLOCKED" if v[0] > 0.3 else "NOT BLOCKED"}), latch open {v[1]:.1f} ({"free" if v[1] < 0.3 else "NOT FREE"})')
    v = [push(P, 'chassis', ('shang_A', 'shang_B'), (0.0, 0.0, 16.0)) for P in (poses[0], poses[next(i for i, x in enumerate(m.strokes) if x[1].startswith('waist: the torso lifts'))])]
    out.append(f'torso lifted 16 mm in the truck: side skirts in {v[0]:.1f} mm^3 ({"BLOCKED" if v[0] > 0.3 else "NOT BLOCKED"} by their pins), side skirts out {v[1]:.1f} ({"free" if v[1] < 0.3 else "NOT FREE"})')
    v = [turn(R, 'bshelf_A', ('cab', 'waist'), (0.0, *mh.BSH), (1, 0, 0), s * 5.0) for s in (1, -1)]
    out.append(f'back skirt arm under the torso, forced 5 deg up / down: {say(v)}')
    v = [turn(R, 'spine', ('cab', 'chest', 'chassis', 'waist'), (0.0, *mh.NOSE), (1, 0, 0), s * 8.0) for s in (1, -1)]
    out.append(f'nose on the robot, forced 8 deg out / in: {v[0]:.1f} / {v[1]:.1f} mm^3')
    pv = tuple(mh.PEC_C); pa = tuple(mh.PEC_N)
    for lab, P in (('closed (truck)', poses[0]), ('open (robot)', R)):
        v = [turn(P, 'pec_A', ('chest',), pv, pa, d) for d in (-6.0, 6.0)]
        out.append(f'windshield half {lab}, forced 6 deg back / forward: {v[0]:.1f} / {v[1]:.1f} mm^3')
    v = [push(P, 'stack_A', ('sarm_A',), (0.0, 0.0, d)) for P, d in ((poses[0], -1.5), (R, 1.5))]
    out.append(f'stacks pushed 1.5 mm past their stops, down in the truck / up on the robot: {say(v)}')
    ride = lambda part_, other, p, ax, ds, P: max(turn(P, part_, (other,), p, ax, d) for d in ds)
    out.append(f'click ride-over: stack arm {ride("sarm_A", "chest", (*mh.SARM, 0.0), (0, 0, 1), (20, 30, 45), R):.2f} mm^3, windshield half {ride("pec_A", "chest", pv, pa, (-4, -8, -12, -19), R):.2f}')
    return out

def j_head_locks():
    """The raised head and the open roof pushed past their stops, the clicks that hold them, and the head pulled off its post."""
    m, poses, R, _, ch = ctx(); out = []
    def hit(P, part_, other, mv):
        Q = kin.apply(m, P, [mv], 1.0)
        return sum((kin.placed(m, Q, n) ^ kin.placed(m, Q, other)).volume() for n in m.subtree(part_, ch))
    turn = lambda P, part_, p, d: hit(P, part_, 'chest', ('rot', part_, (0.0, *p), (1, 0, 0), d, None, False))
    top = lambda P, part_, p, ds: max(turn(P, part_, p, d) for d in ds)
    say = lambda v: f'{v:.1f} mm^3 ({"BLOCKED" if v > 0.3 else "NOT BLOCKED"})'
    n = next(i for i, x in enumerate(m.strokes) if x[1].startswith('head: it swings'))
    out.append(f'raised head pushed 8 deg further up: {say(turn(R, "neck", mh.NECK, -8.0))}; its click ride-over folding back {top(R, "neck", mh.NECK, (3, 4, 5)):.2f} mm^3, leaving the cab {top(poses[n], "neck", mh.NECK, (-3, -4, -5)):.2f}')
    out.append(f'open roof pushed 8 deg further: {say(turn(R, "roof", mh.HATCH, -8.0))}; its click ride-over closing {top(R, "roof", mh.HATCH, (10, 14, 18)):.2f} mm^3, opening {top(poses[0], "roof", mh.HATCH, (-1, -2, -3, -10, -14, -18)):.2f}; closed roof pushed 4 deg in: {say(turn(poses[0], "roof", mh.HATCH, 4.0))}')
    out.append(f'head pulled 1.5 mm off its post: {hit(R, "head", "neck", ("slide", "head", (0.0, -1.5, 0.0), None, None, None, False)):.1f} mm^3 (held by the flange)')
    return out

def j_twist(ab):
    def free(vals_of):
        ok = [t for t in range(-30, 31, 5) if not clashes(posed(vals_of(t)), tree('twist'))[0]]
        return f'{min(ok):+d}..{max(ok):+d}' if ok else 'none'
    return [f'legs out {ab:2d}: one leg twisting {free(lambda t: {"abd": (ab, ab), "twist": (t, 0)})}, '
            f'both twisting {free(lambda t: {"abd": (ab, ab), "twist": (t, t)})}']

def j_ankle():
    lo, hi, st = LIM['ank_z']; Z = range(lo, hi + 1, st)
    out = ['ankle tilt x roll at the clicks (one foot; . = clear, X = clash)', '        roll ' + ' '.join(f'{z:+4d}' for z in Z)]
    for x in range(-15, 16, 15):
        out.append(f'tilt {x:+4d}  ' + ' '.join('   X' if clashes(posed({'ank_x': (x, 0), 'ank_z': (z, 0)}), tree('ank_x'))[0] else '   .' for z in Z))
    return out

def j_arms_down():
    """How far the legs may move while the arms hang straight down."""
    out = []
    for key in ('hip', 'abd', 'twist', 'knee'):
        lo, hi, step = LIM[key]
        ok = [v for v in range(lo, hi + 1, step) if not clashes(posed({key: (v, v), 'arm': (0, 0)}), tree(key))[0]]
        out.append(f'arms hanging: {key} clear at {ok}')
    return out

COMBOS = dict(mh.PRESETS)
_leg = [k for k in KEYS if k not in UPPER]
COMBOS.update({'legs all max': {k: (LIM[k][1],) * 2 for k in _leg}, 'legs all min': {k: (LIM[k][0],) * 2 for k in _leg},
               'twist in, leg out': {'twist': (-30, -30), 'abd': (LIM['abd'][1],) * 2, 'knee': (45, 45)}, 'arms max': {'arm': (90, 90), 'elbow': (LIM['elbow'][1],) * 2, 'head': (60, 60)}})

def j_combo(name):
    m, _, R, names, _ = ctx(); P = posed(COMBOS[name], straight=False)
    bad = {p: round(v, 2) for p, v in kin.overlaps(m, P, [(a, b) for i, a in enumerate(names) for b in names[i + 1:]
           if not np.allclose(np.linalg.inv(R[a]) @ R[b], np.linalg.inv(P[a]) @ P[b], atol=1e-6)], TOL).items() if not allowed(*p, v)}
    low = min(kin.placed(m, P, n).bounding_box()[2] for n in names)
    return [f'{name:18s} {"clear" if not bad else bad}   lowest point z {low:.1f}']

def j_balance():
    m, _, R, names, _ = ctx(); c, V = np.zeros(3), 0.0
    for n in names:
        me = kin.placed(m, R, n).to_mesh(); v = np.asarray(me.vert_properties)[:, :3].astype(float); f = np.asarray(me.tri_verts)
        a, b, d = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]; w = np.einsum('ij,ij->i', a, np.cross(b, d)) / 6
        c += (w[:, None] * (a + b + d) / 4).sum(0); V += w.sum()
    c /= V
    bb = np.array([kin.placed(m, R, n + '_A').bounding_box() for n in ('tail', 'toe', 'heel', 'cheek')])
    return [f'centre of mass (solid) x {c[0]:.1f}, y {c[1]:.1f}; the feet reach from y {bb[:, 1].min():.1f} to {bb[:, 4].max():.1f}: '
            f'{"stands" if bb[:, 1].min() < c[1] < bb[:, 4].max() else "FALLS"}']

def run(job):
    t = time.time(); r = globals()[job[0]](*job[1:])
    if "--time" in sys.argv: print(f"{time.time() - t:6.1f} s  {job}", file=sys.stderr, flush=True)
    return r

def main(quick=False):
    n = len(ctx()[0].strokes)
    S = [('== 1. transformation', [('j_stroke', (k,)) for k in range(n)]),
         ('== 2. joint gaps (mm), truck / robot', [('j_gaps',), ('j_seams',)]),
         ('== 3. connectivity (volume, mm^3)', [('j_solid',)]),
         ('== 4. posing (robot left moves, right stands straight; right is the mirror)', [('j_joint', k, quick) for k in KEYS])]
    if not quick:
        S += [('-- each joint swept with its neighbours at their ends (nothing listed = clear)', [('j_neigh', k) for k in KEYS]),
              ('-- each leg joint swept from the robot\'s stance', [('j_stance', k) for k in KEYS if k not in UPPER]),
              ('-- limits', [('j_twist', a) for a in (0, 11, 22, 33)] + [('j_ankle',), ('j_arms_down',)])]
    S += [('== 5. locks (knee key, hip stance dogs, shoulders, shoulder plates, vents, fists, chest, nose, roof, head)', [('j_locks', 'knee'), ('j_locks', 'hip'), ('j_arm_locks',), ('j_body_locks',), ('j_head_locks',)]),
          ('-- combined poses', [('j_combo', c) for c in COMBOS]), ('== 6. balance', [('j_balance',)])]
    for q in ctx()[0].parts.values(): q.solid.num_tri()     # built once here; the workers share it (memory) and are replaced often
    jobs = [j for _, js in S for j in js]; out = []; res = {}
    with mp.get_context('fork').Pool(int(os.environ.get('NP', min(3, os.cpu_count()))), maxtasksperchild=3) as pool:
        for j, r in zip(jobs, pool.imap(run, jobs, 1)): res[j] = r; print('.', j, *r, sep='\n', file=sys.stderr, flush=True)
    for title, js in S: out += [title] + [l for j in js for l in res[j]]
    print('\n'.join(out))
    (HERE / 'renders' / 'pose_report.txt').write_text('\n'.join(out) + '\n')

if __name__ == '__main__':
    main('--quick' in sys.argv)
