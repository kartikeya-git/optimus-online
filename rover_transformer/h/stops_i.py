"""What keeps the parts of model I on: hinge pins that a later clearance cut had taken away (the nose, the fold of the hood), and hard end stops for the slides that only had a click.
A stop is a peg on one part that runs in a closed groove of the other; the groove is as long as the travel."""
import numpy as np
from chest_i import C
from legs_i import M, hull

CLEAR = .3
# holder (has the peg), runner (has the groove), a point on the runner's face, that face's normal, the runner's travel seen from the holder, radius and depth of the peg, gap between the two
STOPS = [('kneeb', 'rbody', (35.5, 217.5, 29.8), (-1, 0, 0), (0, 52.0, 4.8), 1.0, 1.2, .3), ('kneeb', 'rbody', (7.3, 210.9, 42.1), (1, 0, 0), (0, 52.0, 4.8), 1.0, 1.2, .3),        # the shin on the knee
         ('toe', 'tail', (36.3, 245.4, 42.9), (-1, 0, 0), (0, 0, 29.0), 1.0, 1.2, .4), ('toe', 'tail', (6.5, 243.2, 43.6), (1, 0, 0), (0, 0, 29.0), 1.0, 1.2, .4),                       # the claws in the foot
         ('tail', 'heel', (4.6, 253.6, 41.9), (0, -1, 0), (0, 0, 15.0), .9, 1.0, .3), ('tail', 'heel', (38.3, 253.6, 42.6), (0, -1, 0), (0, 0, 15.0), .9, 1.0, .3),                     # the heel in the foot
         ('ax1', 'rbody', (37.8, 215.8, 18.9), (1, 0, 0), (0, 0, -20.0), 1.0, 1.2, .4), ('ax1', 'rbody', (37.8, 172.2, 19.1), (1, 0, 0), (0, 0, -20.0), 1.0, 1.2, .4)]                  # the wheels' carriage on the shin


def rod(a, b, r, n=36):
    a, b = np.array(a, float), np.array(b, float); d = b - a; L = np.linalg.norm(d); d /= L; u = np.cross(d, (0, 0, 1) if abs(d[2]) < .9 else (1, 0, 0)); u /= np.linalg.norm(u); v = np.cross(d, u)
    return hull([p + r * (np.cos(t) * u + np.sin(t) * v) for p in (a, b) for t in np.linspace(0, 2 * np.pi, n + 1)[:-1]])


def change(m, name, add=None, cut=None, colour='steel'):
    """for both sides, or for one part in the middle"""
    for suf in (('_A', '_B') if name + '_A' in m.parts else ('',)):
        f = (lambda q: q.mirror([1, 0, 0])) if suf == '_B' else (lambda q: q); p = m.parts[name + suf]; S = p.solid; P = list(p.pieces); key = name + suf if name + suf in m.mats else name + '_'
        mats = m.mats.get(key)
        if suf == '_A':
            both = mats                                      # (one list serves both sides)
        elif suf == '_B' and key == name + '_':
            mats = both
        if cut is not None:
            S = S - f(cut); n = [q - f(cut) for q, _ in P]; keep = [i for i, q in enumerate(n) if not q.is_empty()]; P = [(n[i], P[i][1]) for i in keep]; mats = [mats[i] for i in keep] if mats else mats
        if add is not None:
            P.append((f(add) - S, C[colour])); S = S + f(add); mats = mats + [colour] if mats else mats
        S.num_tri(); D = S.decompose(); big = max(D, key=lambda d: d.volume()); lost = [round(d.volume(), 1) for d in D if d is not big and d.volume() > .001]
        if lost:
            m.log[f'{name}{suf} stops'] = lost
        p.solid, p.pieces = big, P
        if mats is not None:
            m.mats[key] = mats


def apply(m):
    import model_h as mh
    for holder, runner, p, n, v, r, d, g in STOPS:
        p, n, v = (np.array(q, float) for q in (p, n, v)); a, b = p + n * .5, p - n * (d + CLEAR); u = v / np.linalg.norm(v)
        G = hull(np.vstack([np.asarray(rod(a - v * s, b - v * s, r + CLEAR).to_mesh().vert_properties)[:, :3] for s in (0, 1)]))
        change(m, runner, cut=G); change(m, holder, add=rod(p + n * (g + 1.6), p - n * d, r))
    change(m, 'chest', add=rod((-6.6, *mh.NOSE), (6.6, *mh.NOSE), 1.45), colour='silver')                                          # the nose's hinge
    pin = rod((3.6, *mh.FOLD), (8.4, *mh.FOLD), .75); change(m, 'hood', add=pin + pin.mirror([1, 0, 0]), colour='silver')          # the fold of the hood
    x, y = mh.WPIVOT; z0, z1, r = mh.WHEAD                                                                                         # the wheel arm's pin: a longer head in the shoulder
    change(m, 'fender', cut=rod((x, y, z0 - 4.3), (x, y, z0 + .1), r + CLEAR)); change(m, 'warm', add=rod((x, y, z0 - 4.0), (x, y, z0 + .1), r) - hull([(a, b, c) for a in (31.2, 40) for b in (0, 60) for c in (0, 40)]), colour='black')
