"""Checks for model H's legs:  python pose_check_h.py [--quick]
1. transformation: every stroke swept (12 samples, 0.3 mm^3 tolerance), static overlaps in every pose;
2. joints: closest gap of every jointed pair in truck and robot mode;
3. connectivity: every leg part is one solid;
4. posing: each posable joint swept over its range (others neutral and at the ends of the neighbouring joints),
   gaps at every click, and a set of combined poses.
Prints a report and writes renders/pose_report.txt."""
import sys, itertools
from pathlib import Path
import numpy as np
import model_h as mh, kin

HERE = Path(__file__).resolve().parent
TOL = 0.3
PAWL = {('hipj', 'hpawl'): 1.2, ('kneeb', 'kpawl'): 1.2, ('kpawl', 'thigh'): 1.2}
      # pawl tooth riding over a tooth crest: expected, small
JOINTS = [('hipj', 'waist'), ('waist', 'chassis'), ('waist', 'cab'), ('hpawl', 'hipj'), ('tcap', 'hipj'), ('thigh', 'tcap'), ('kneeb', 'thigh'), ('kpawl', 'thigh'), ('klock', 'kneeb'), ('klock', 'thigh'),
          ('rbody', 'kneeb'), ('rbody', 'thigh'), ('tarm', 'thigh'), ('tfront', 'thigh'), ('knee', 'rbody'), ('ankle', 'rbody'),
          ('anklb', 'ankle'), ('tail', 'anklb'), ('tail', 'ankle'), ('toe', 'tail'), ('heel', 'tail'), ('rwh1', 'rbody'), ('rwh2', 'rbody')]
LEG = ('hipj', 'hpawl', 'tcap', 'thigh', 'tarm', 'tfront', 'kneeb', 'kpawl', 'klock', 'rbody', 'knee', 'ankle', 'anklb', 'tail', 'toe', 'heel')

def base(n): return n[:-2] if n[-2] == '_' else n

def allowed(a, b, v):
    k = tuple(sorted((base(a), base(b))))
    for (p, q), lim in PAWL.items():
        if k == tuple(sorted((p, q))) and a[-1] == b[-1]:
            return v <= lim
    return False

def clashes(m, P, moving, names):
    sub = set(moving)
    pairs = [(a, b) for a in sub for b in names if b not in sub]
    hits = kin.overlaps(m, P, pairs, TOL)
    return {k: round(v, 2) for k, v in hits.items() if not allowed(*k, v)}, {k: round(v, 2) for k, v in hits.items() if allowed(*k, v)}

def gap(m, P, a, b, cap=3.0):
    return kin.placed(m, P, a).min_gap(kin.placed(m, P, b), cap)

def posed(m, R, values):
    return kin.apply(m, R, mh.pose_moves(values), 1.0)

def main(quick=False):
    out = []
    say = lambda *a: (print(*a), out.append(' '.join(str(x) for x in a)))
    m = mh.build(); poses = kin.run(m); R = poses[-1]; names = list(m.parts); ch = m.children()
    say('== 1. transformation')
    sw = kin.sweep(m, poses, samples=12, tol=TOL)
    for k, label, w in sw:
        bad = {p: round(v, 2) for p, v in w.items() if not allowed(*p, v)}
        ok = {p: round(v, 2) for p, v in w.items() if allowed(*p, v)}
        say(f'stroke {k + 1}: {"clear" if not bad else bad}{"  (pawl ride-over " + str(max(ok.values())) + " mm^3)" if ok else ""}  {label[:70]}')
    pairs = kin.rigid_pairs(m, poses)
    for i, P in enumerate(poses):
        bad = {p: round(v, 2) for p, v in kin.overlaps(m, P, pairs, TOL).items() if not allowed(*p, v)}
        if bad: say(f'pose {i} static overlaps', bad)
    say('== 2. joint gaps (mm), truck / robot')
    for a, b in JOINTS:
        a_, b_ = (a + '_A' if a not in ('chassis', 'waist', 'cab') else a), (b + '_A' if b not in ('chassis', 'waist', 'cab') else b)
        say(f'{a_:8s} {b_:8s} {gap(m, poses[0], a_, b_):5.2f} / {gap(m, R, a_, b_):5.2f}')
    say('== 3. connectivity (volume of each separate body, mm^3)')
    for n in LEG:
        vols = [round(u.volume()) for u in kin.placed(m, poses[0], n + '_A').decompose()]
        say(f'{n:7s} {"one solid" if len(vols) == 1 else "SPLIT " + str(vols)}  {vols[0]}')
    say('== 4. posing (side A moves, side B stands straight; B is the mirror of A)')
    keys = [p[0] for p in mh.POSES]
    lim = {p[0]: (p[6], p[7], p[8]) for p in mh.POSES}
    part = {p[0]: p[2] + 'A' for p in mh.POSES}
    def sweep_joint(key, others):
        lo, hi, step = lim[key]
        worst, pawl = {}, 0.0
        mov = m.subtree(part[key], ch)
        for v in np.linspace(lo, hi, 4 if quick else 13):
            vals = dict(others); vals[key] = (v, 0.0)                # one leg moves, the other stands straight
            P = posed(m, R, vals)
            bad, ok = clashes(m, P, mov, names)
            for k2, v2 in bad.items(): worst[k2] = max(worst.get(k2, 0), v2)
            if ok: pawl = max(pawl, max(ok.values()))
        return worst, pawl
    for key in keys:
        lo, hi, step = lim[key]
        w, pw = sweep_joint(key, {})
        say(f'{key:6s} {lo:+4d}..{hi:+4d} deg: {"clear" if not w else w}{f"  (pawl ride-over {pw})" if pw else ""}')
        clicks = list(range(lo, hi + 1, step))
        gaps = []
        for v in clicks:
            P = posed(m, R, {key: (v, v)})
            mov = set(m.subtree(part[key], ch)); par = m.parts[part[key]].parent
            gaps.append(round(gap(m, P, part[key], par), 2))
        say(f'        gap to its parent at each click {dict(zip(clicks, gaps))}')
    if not quick:
        say('-- each joint swept with its neighbours at their ends')
        for i, key in enumerate(keys):
            for nb in keys[max(0, i - 1):i] + keys[i + 1:i + 2]:
                for end in (lim[nb][0], lim[nb][1]):
                    w, _ = sweep_joint(key, {nb: (end, 0)})
                    if w: say(f'{key} swept with {nb}={end:+d}: {w}')
        say('   (no line above = all clear)')
    say('== 5. locks (knee key, hip stance dogs)')
    def nudge(key, v, d):
        P = posed(m, R, {key: (v, 0)})
        pt_, pnt, ax, sg = [(p[2], p[3], p[4], p[5]) for p in mh.POSES if p[0] == key][0]
        return kin.apply(m, P, [('rot', pt_ + 'A', pnt, ax, sg * d, None, False)], 1.0)
    def ovl(P, a, b): return (kin.placed(m, P, a) ^ kin.placed(m, P, b)).volume()
    for key, a_, b_ in (('knee', 'klock_A', 'thigh_A'), ('hip', 'hipj_A', 'waist')):
        for v in mh.LOCKS[key][2]:
            P = posed(m, R, {key: (v, 0)})
            play = [next((d for d in np.arange(0.25, 10.01, 0.25) if ovl(nudge(key, v, sg_ * d), a_, b_) > 0), None) for sg_ in (-1, 1)]
            say(f'{key:5s} locked at {v:+3d}: gap {gap(m, P, a_, b_):.2f} mm, free play -{play[0]} / +{play[1]} deg, '
                f'forced 8 deg: {"BLOCKED" if min(ovl(nudge(key, v, 8), a_, b_), ovl(nudge(key, v, -8), a_, b_)) > 0.3 else "NOT BLOCKED"}')
    for key in ('knee', 'hip'):
        lo, hi, _ = lim[key]
        bad = {}
        for v in np.arange(lo, hi + 0.01, 2.5):
            P = kin.apply(m, R, mh.pose_moves({key: (v, 0)}, unlock=(key,)), 1.0)
            b2, _ = clashes(m, P, set(m.subtree(part[key], ch)) | ({'klock_A'} if key == 'knee' else set()), names)
            for k2, v2 in b2.items(): bad[k2] = max(bad.get(k2, 0), v2)
        say(f'{key:5s} unlocked, swept {lo:+d}..{hi:+d} every 2.5 deg: {"free" if not bad else bad}')
    if not quick:
        say('-- twist: free range (in 5 degree steps)')
        def free(vals_of):
            ok = []
            for t in range(-30, 31, 5):
                P = posed(m, R, vals_of(t))
                bad, _ = clashes(m, P, set(m.subtree('tcap_A', ch)), names)
                if not bad: ok.append(t)
            return f'{min(ok):+d}..{max(ok):+d}' if ok else 'none'
        for ab in (0, 15, 30):
            say(f'legs out {ab:2d}: one leg twisting {free(lambda t: {"abd": (ab, ab), "twist": (t, 0)})}, '
                f'both twisting {free(lambda t: {"abd": (ab, ab), "twist": (t, t)})}')
        say('-- ankle: tilt x roll at the clicks (one foot; . = clear, X = clash)')
        say('        roll ' + ' '.join(f'{z:+4d}' for z in range(-15, 16, 15)))
        for x in range(-15, 16, 15):
            row = []
            for z in range(-15, 16, 15):
                P = posed(m, R, {'ank_x': (x, 0), 'ank_z': (z, 0)})
                bad, _ = clashes(m, P, set(m.subtree('anklb_A', ch)), names)
                row.append('   X' if bad else '   .')
            say(f'tilt {x:+4d}  ' + ' '.join(row))
    say('-- combined poses')
    COMBOS = dict(mh.PRESETS)
    COMBOS.update({
        'all max': {k: (lim[k][1], lim[k][1]) for k in keys},
        'all min': {k: (lim[k][0], lim[k][0]) for k in keys},
        'twist in, leg out': {'twist': (-30, -30), 'abd': (30, 30), 'knee': (45, 45)},
    })
    for name, vals in COMBOS.items():
        P = posed(m, R, vals)
        bad = {p: round(v, 2) for p, v in kin.overlaps(m, P, [(a, b) for i, a in enumerate(names) for b in names[i + 1:]
               if not np.allclose(np.linalg.inv(R[a]) @ R[b], np.linalg.inv(P[a]) @ P[b], atol=1e-6)], TOL).items() if not allowed(*p, v)}
        low = min(np.array(kin.placed(m, P, n).bounding_box()[2]) for n in names)
        say(f'{name:18s} {"clear" if not bad else bad}   lowest point z {low:.1f}')
    (HERE / 'renders' / 'pose_report.txt').write_text('\n'.join(out) + '\n')

if __name__ == '__main__':
    main('--quick' in sys.argv)
