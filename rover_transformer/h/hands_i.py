"""Hands and gauntlets (user, 2027-01-01). Hand: four fingers, each in three flat segments round a 5 mm grip hole, a thumb across them, an armoured back, a wrist; drawn inside the old fist's outline, so it still slides in and out of the forearm.
The hole is plain and round, for toy accessories (it runs from front to back when the arm hangs).
Gauntlet: a long angular side panel with slanted windows, flat on the forearm and one piece with it (the side tank in the truck). Runs before exhaust_i, in the drawing of compact_i. Side A, as in the truck."""
import numpy as np
import front_i as F
import free_i
from front_i import M, ev, put, names, bx, hull, cyl, uni, C, layers, plain

GRIP = (24.9, 83.2, 2.6)                    # the hole's middle (X, Y) and its radius: a 5 mm rod with .1 of play
Z0, WF = 39.3, 4.62                         # the first finger starts here; how wide a finger is
mir = lambda q: q.mirror([1, 0, 0])


def hand(old):
    solid = ev(uni(q for q, _ in old)); env = ev(uni(M.hull(ev(solid ^ bx(0, 60, a, b, 0, 90))) for a, b in ((70, 92.6), (92.0, 101)))); zb, zt = env.bounding_box()[2], env.bounding_box()[5]; P = []
    poly = lambda pts, z0, z1: hull([(x, y, z) for x, y in pts for z in (z0, z1)]); gx, gy, gr = GRIP
    for i in range(4):
        z0, z1 = Z0 + i * WF + .36, Z0 + (i + 1) * WF - .36; d = (.9, 0, .25, 1.5)[i]; e = .45          # the middle fingers reach furthest
        ring = [[(32.5, 92.0), (32.5, 81.6), (28.6, 82.6), (28.6, 92.0)], [(32.5, 82.0), (31.0, 77.0 + d), (27.0, 75.0 + d), (25.6, 79.6), (28.9, 82.6)], [(27.4, 75.0 + d), (20.6, 75.0 + d), (18.1, 78.2 + d), (21.6, 80.4), (26.0, 79.8)], [(18.0, 77.8 + d), (18.0, 86.8), (20.4, 88.4), (22.0, 86.6), (21.8, 80.0)]]
        for k, q in enumerate(ring):
            c = np.mean(q, axis=0); inn = [tuple(c + (np.array(p) - c) * (1 - e / max(np.linalg.norm(np.array(p) - c), 1))) for p in q]; P.append((hull([(x, y, z) for x, y in q for z in (z0 + e, z1 - e)] + [(x, y, z) for x, y in inn for z in (z0, z1)]), 'steel' if k != 1 else 'silver'))
    core = poly([(31.6, 92.0), (31.6, 82), (30, 77.6), (26.6, 76.4), (21.0, 76.4), (19.2, 79.0), (19.2, 86.0), (22.6, 87.6), (22.6, 92.0)], Z0 + .6, zt - .5); P = [(core, 'dark')] + P
    P += [(poly([(20.0, 88.9), (32.2, 88.9), (32.2, 93.0), (21.0, 93.0), (19.2, 91.0)], zb + .6, zt), 'steel'), (poly([(21.0, 92.6), (29.0, 92.6), (29.0, 96.0), (21.0, 96.0)], 47.6, 57.6), 'dark')]          # palm, neck
    P += [(poly([(18.6, 91.6), (22.4, 91.9), (21.8, 85.6), (18.1, 84.6)], zb, Z0 + .4), 'silver'), (poly([(18.1, 85.2), (21.6, 85.8), (22.2, 79.4), (19.0, 78.4)], zb + .1, Z0 + .4), 'steel'), (poly([(19.0, 79.0), (21.9, 80.2), (27.4, 78.9), (26.8, 76.6), (20.6, 76.6)], zb + .2, Z0 + .4), 'steel')]          # the thumb lies across the first finger
    P += [(hull([(x, y, z) for x, y0, y1, a, b in ((31.6, 83.6, 92.4, Z0 + 1.0, zt - 1.0), (32.6, 84.6, 91.4, Z0 + 2.4, zt - 2.4)) for y in (y0, y1) for z in (a, b)]), 'orange')]          # the plate on its back
    P += [(cyl((gx, gy, 0), (gx, gy, 90), gr, n=40), 'cut')] + [(cyl((gx, gy, zb - 1), (gx, gy, zb + .45), gr + .45, n=40), 'cut')]
    P = [(plain(q), c) for q, c in layers([(ev(q ^ env) if c != 'cut' else q, c) for q, c in P]) if ev(q).num_tri()]; back = bx(0, 60, 95.0, 101, 0, 90); wrist = plain(ev(solid ^ back)); P = [(plain(ev(q - back)), c) for q, c in P] + [(wrist, 'dark')]
    big = plain(max(ev(uni(q for q, _ in P)).decompose(), key=lambda d: d.volume())); return [(plain(q), c) for q, c in ((ev(q ^ big), c) for q, c in P) if q.num_tri()]


XI, XO = 46.25, 49.3                         # the side panel, inner and outer face (X)


def panel():
    """-> (pieces of the forearm's side panel, its outline, what the forearm loses for it). It lies flat on the side tank, in the truck and on the robot, and is fused to it in close(). (Until 2027-01-01 it swung out at the
    wrist and a second plate folded into the gap; the user had it removed: "the weird plate coming out from the gauntlet".)"""
    o = [(79.7, 11.6), (81.2, 10.2), (126.0, 10.2), (132.4, 15.6), (132.4, 26.6), (127.4, 31.6), (88.6, 31.6), (86.4, 30.4)]; c = np.mean(o, axis=0); i_ = [tuple(np.array(p) + (c - p) / np.linalg.norm(c - p) * 1.5) for p in o]
    P = [(hull([(x, y, z) for y, z in o for x in (XI, XO - 1.1)] + [(XO, y, z) for y, z in i_]), 'orange')]
    sl = lambda y, z: (y - (z - 20.9) * -.42, z); w = [(y0, y1) for y0, y1 in ((89.6, 98.6), (99.5, 108.5), (109.4, 118.4))]
    for (y0, y1), c_ in zip(w, ('silver', 'green', 'silver')):          # three slanted windows
        q = [sl(y0, 13.6), sl(y1, 13.6), sl(y1, 28.2), sl(y0, 28.2)]; q = [(max(y, 86.5), z) for y, z in q]; m_ = np.mean(q, axis=0); q2 = [tuple(m_ + (np.array(p) - m_) * .93) for p in q]; P += [(hull([(x, y, z) for y, z in q for x in (XO - .75, XO + 2)]), 'cut'), (hull([(x, y, z) for y, z in q2 for x in (XO - 1.3, XO - .55)]), c_)]
    P += [(hull([(x, y, z) for y, z in ((121.6, 11), (122.3, 11), (122.3, 31), (121.6, 31)) for x in (XO - .7, XO + 2)]), 'cut'), (hull([(x, y, z + k) for y in (124.4, 130.4) for k in (0, 1.3) for z in (17.6,) for x in (XO - .8, XO + 2)]), 'cut'), (hull([(x, y, z + k) for y in (124.4, 130.4) for k in (0, 1.3) for z in (21.0,) for x in (XO - .8, XO + 2)]), 'cut')]
    P += [(cyl((XO - .5, y, z), (XO + .4, y, z), .85, n=6), 'silver') for y, z in ((126.4, 13.4), (126.4, 28.2))]
    loss = bx(43.0, 60, 78, 110.4, 0, 60) + bx(45.85, 60, 110.3, 140, 0, 60) + bx(41.0, 60, 109.9, 121.5, 32.0, 60); return layers(P), o, ev(loss)


def apply(m):
    H = hand(names(m.parts['fist_A'].pieces))
    for s, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'fist_' + s, P=[(f(q), c) for q, c in H])
    # the old folding face and its hinge go; the tank gets one flat panel
    for n in ('shell_A', 'shell_B'):
        m.parts.pop(n); m.mats.pop(n, None)
    m.mats.pop('shell_', None); m.strokes = [s for s in ((ph, lab, [q for q in mv if q[1] != 'shell_']) for ph, lab, mv in m.strokes) if s[2]]
    big = lambda P_: (lambda D: [(plain(q), c) for q, c in ((ev(q ^ D), c) for q, c in P_) if not q.is_empty()])(plain(max(ev(uni(q for q, _ in P_)).decompose(), key=lambda d: d.volume())))
    P, _, loss = panel(); fa, P = big([(ev(q - loss), c) for q, c in names(m.parts['farm_A'].pieces)]), big(P)
    for s, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'farm_' + s, P=[(f(q), c) for q, c in fa]); m.add('shell_' + s, 'farm_' + s, [(f(q), C[c]) for q, c in P], 'side panel'); put(m, 'shell_' + s, P=[(f(q), c) for q, c in P])
    room = free_i.Room(m); v = m.parts['shell_A'].solid.volume(); B = room.block('shell_A', m.parts['shell_A'].solid.bounding_box(), .3, keep=('farm_A', 'shell_A', 'chim_A', 'stack_A', 'sarm_A', 'pipe_A'))
    if B is not None:          # where another part passes, the panel gives way
        J = big([(plain(ev(q - B)), c) for q, c in names(m.parts['shell_A'].pieces)])
        for s, f in (('A', lambda q: q), ('B', mir)):
            put(m, 'shell_' + s, P=[(f(q), c) for q, c in J])
    m.log['hands shell_A'] = (round(v), round(m.parts['shell_A'].solid.volume()))


def close(m):
    """after the exhausts have their places in the tank: panel and forearm become one piece. Between them a core, set back 1.2 mm all round, so a shadow line stays and nothing gapes"""
    import body_i
    o = panel()[1]; c = np.mean(o, axis=0); in_ = [tuple(np.array(p) + (c - p) / np.linalg.norm(c - p) * 1.7) for p in o]; J = {s: names(m.parts['shell_' + s].pieces) for s in 'AB'}
    for s in 'AB':
        m.parts.pop('shell_' + s); m.mats.pop('shell_' + s, None)
    m.mats.pop('shell_', None); room = free_i.Room(m); core = hull([(x, y, z) for y, z in in_ for x in (42.4, XI + .3)])
    rest = ev(core - m.parts['farm_A'].solid); B = room.block('farm_A', rest.bounding_box(), .3); rest = plain(ev(rest - B) if B is not None else rest)
    for s, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'farm_' + s, add=[(f(rest), 'silver')]); put(m, 'farm_' + s, add=J[s])
    m.log['hands close'] = [round(d.volume(), 1) for d in m.parts['farm_A'].solid.decompose()]
