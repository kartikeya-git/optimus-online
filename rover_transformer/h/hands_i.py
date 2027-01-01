"""Hands and gauntlets (user, 2027-01-01). Hand: four fingers, each in three flat segments round a 5 mm grip hole, a thumb across them, an armoured back, a wrist; drawn inside the old fist's outline, so it still slides in and out of the forearm.
The hole is plain and round, for toy accessories (it runs from front to back when the arm hangs).
Gauntlet (after the user's three pictures): a long angular side panel with slanted windows swings out from the wrist, and a plate that lay behind it folds across the gap in front. In the truck both lie flat on the side tank. Runs before exhaust_i, in the drawing of compact_i. Side A, as in the truck."""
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


SX, SY, SWING = 47.7, 134.6, 16.0            # the side panel's hinge at the wrist (X, Y) and how far it swings out
FX, FZ, FOLD = 45.1, 30.0, 90.0              # the front plate's hinge along the panel's front edge (X, Z), and its turn
SEG1 = ((10.6, 14.0), (27.9, 31.3))          # the forearm's knuckles on the first (Z); the panel's is between
SEG2 = ((84.0, 88.0), (102.6, 106.6))        # the panel's knuckles on the second (Y); the plate's is between


def panel():
    """-> (pieces of the side panel, pieces of the front plate, what the forearm gets, what it loses). In the truck both lie flat on the side tank, the plate behind the panel"""
    ax1 = lambda r, a, b: cyl((SX, SY, a), (SX, SY, b), r, n=32); ax2 = lambda r, a, b: cyl((FX, a, FZ), (FX, b, FZ), r, n=28); xi, xo = 46.25, 49.3
    o = [(79.7, 11.6), (81.2, 10.2), (126.0, 10.2), (132.4, 15.6), (132.4, 26.6), (127.4, 31.6), (88.6, 31.6), (86.4, 30.4)]; c = np.mean(o, axis=0); i_ = [tuple(np.array(p) + (c - p) / np.linalg.norm(c - p) * 1.5) for p in o]
    P = [(hull([(x, y, z) for y, z in o for x in (xi, xo - 1.1)] + [(xo, y, z) for y, z in i_]), 'orange')]
    sl = lambda y, z: (y - (z - 20.9) * -.42, z); w = [(y0, y1) for y0, y1 in ((89.6, 98.6), (99.5, 108.5), (109.4, 118.4))]
    for (y0, y1), c_ in zip(w, ('silver', 'green', 'silver')):          # three slanted windows
        q = [sl(y0, 13.6), sl(y1, 13.6), sl(y1, 28.2), sl(y0, 28.2)]; q = [(max(y, 86.5), z) for y, z in q]; m_ = np.mean(q, axis=0); q2 = [tuple(m_ + (np.array(p) - m_) * .93) for p in q]; P += [(hull([(x, y, z) for y, z in q for x in (xo - .75, xo + 2)]), 'cut'), (hull([(x, y, z) for y, z in q2 for x in (xo - 1.3, xo - .55)]), c_)]
    P += [(hull([(x, y, z) for y, z in ((121.6, 11), (122.3, 11), (122.3, 31), (121.6, 31)) for x in (xo - .7, xo + 2)]), 'cut'), (hull([(x, y, z + k) for y in (124.4, 130.4) for k in (0, 1.3) for z in (17.6,) for x in (xo - .8, xo + 2)]), 'cut'), (hull([(x, y, z + k) for y in (124.4, 130.4) for k in (0, 1.3) for z in (21.0,) for x in (xo - .8, xo + 2)]), 'cut')]
    P += [(cyl((xo - .5, y, z), (xo + .4, y, z), .85, n=6), 'silver') for y, z in ((126.4, 13.4), (126.4, 28.2))]
    # two ears beside the forearm's knuckles: a bump on each clicks into a dimple at both ends of the swing
    EARS = ((SEG1[0][1] + .3, SEG1[0][1] + 2.9), (SEG1[1][0] - 2.9, SEG1[1][0] - .3)); KNOBS = (EARS[0][0], EARS[1][1]); arm = lambda r_, deg: (SX + r_ * np.cos(np.radians(deg)), SY + r_ * np.sin(np.radians(deg))); ear = lambda z0, z1: hull([(*arm(4.3, d_), z) for d_ in (146, 154, 162, 170) for z in (z0, z1)] + [(SX + 1.6 * np.cos(t), SY + 1.6 * np.sin(t), z) for t in np.linspace(0, 2 * np.pi, 13) for z in (z0, z1)]); knob = lambda z, t=0.0, r_=.5: M.sphere(r_, 18).translate([*arm(3.75, 158 + t), z])
    a, b = SEG1[0][1] + .3, SEG1[1][0] - .3; barrel = ax1(1.75, a, b) + hull([(x, y, z) for z in (a, b) for x, y in ((xi, 131.0), (49.0, 131.0), (49.3, SY), (SX, SY), (xi, SY - 1))])
    P += [(ax1(2.08, z0 - .3, z1 + .3) + hull([(x, y, z) for z in (z0 - .3, z1 + .3) for x in (40, 50) for y in (132.3, 139)]), 'cut') for z0, z1 in SEG1] + [(barrel, 'orange')] + [(ear(z0, z1), 'orange') for z0, z1 in EARS] + [(uni(knob(z) for z in KNOBS), 'steel'), (ax1(1.07, 5, 40), 'cut')]
    for y0, y1 in SEG2:
        P += [(ax2(1.7, y0, y1) + hull([(x, y, z) for y in (y0, y1) for x, z in ((FX + .4, FZ + 1.6), (xi + .3, FZ + 1.6), (xi + .3, FZ - 1.6), (FX + .4, FZ - 1.6))]), 'orange')]
    y0, y1 = SEG2[0][1] + .3, SEG2[1][0] - .3; P += [(ax2(2.05, y0 - .0, y1 + .0), 'cut'), (ax2(.75, SEG2[0][0] + .6, SEG2[1][1] - .6), 'steel')]
    P += [(bx(44.35, xi + .3, 108.55, 110.0, 23.2, 26.8), 'steel'), (M.sphere(.55, 18).translate([45.0, 108.52, 25.0]), 'steel')]          # a lip on the panel: the folded plate clicks in beside it
    # the front plate: folded it hangs from its hinge; turned it closes the wedge between panel and forearm, a hair short of the forearm
    tan, cos = np.tan(np.radians(SWING)), np.cos(np.radians(SWING)); wide = lambda y: (SY - y) * tan + (FX - 43.0) / cos - .75; A_, B_ = 83.6, 108.2
    Q = [(hull([(x, y, z) for x, e in ((43.75, .5), (44.3, 0), (45.75, 0)) for y, z in ((A_ + e, FZ - 1.0), (B_ - e, FZ - 1.0), (B_ - e, FZ - wide(B_) + e), (A_ + 3.0, FZ - wide(A_ + 3.0) + e), (A_ + e, FZ - wide(A_) + 4.0 + e))]), 'orange')]
    Q += [(ax2(2.05, a_ - .3, b_ + .3) + hull([(x, y, z) for y in (a_ - .3, b_ + .3) for x in (FX, 48) for z in (FZ - 1.95, FZ + 2)]), 'cut') for a_, b_ in SEG2] + [(ax2(1.7, y0, y1) + hull([(x, y, z) for y in (y0, y1) for x, z in ((43.75, FZ - 1.2), (45.75, FZ - 1.2), (FX + .9, FZ), (43.6, FZ))]), 'orange'), (ax2(1.07, 60, 140), 'cut')]
    Q += [(hull([(x, y, z) for x in (43, 44.25) for y, z in ((88.6, FZ - 3.2), (89.2, FZ - 3.2), (95.4, FZ - 9.4), (94.8, FZ - 9.4))]), 'cut'), (hull([(x, y, z) for x in (43, 44.25) for y, z in ((94.6, FZ - 9.4), (95.4, FZ - 8.9), (104.6, FZ - 8.9), (104.6, FZ - 9.5))]), 'cut'), (cyl((44.4, 99.0, FZ - 5.0), (43.45, 99.0, FZ - 5.0), 1.0, n=6), 'silver'), (M.sphere(.64, 18).translate([45.0, 108.52, 25.0]), 'cut'), (M.sphere(1.42, 20).translate([42.95, 96.0, 27.7]), 'cut')]
    lug = [(ax1(1.75, z0, z1) + hull([(x, y, z) for z in (z0, z1) for x, y in ((SX, SY + 1.75), (SX, SY - 1.6), (44.5, 132.9), (42.0, 132.9), (42.0, 137.4), (45.5, 137.4))]), 'orange') for z0, z1 in SEG1] + [(ax1(.75, SEG1[0][0] + .5, SEG1[1][1] - .5), 'steel'), (M.sphere(1.25, 20).translate([42.95, 96.0, 27.7]), 'steel')]          # (the last: the unfolded plate clicks in over it)
    dents = uni(knob(z, t, .56) for z in KNOBS for t in (0, SWING)); lug = [(ev(q - dents), c_) for q, c_ in lug]
    loss = bx(43.0, 60, 78, 110.4, 0, 60) + bx(45.85, 60, 110.3, 140, 0, 60) + bx(41.0, 60, 109.9, 121.5, 32.0, 60) + bx(42.9, 60, 132.3, 140, 9, 33) - bx(42, 46.5, 133.1, 140, 0, 9.0)
    return layers(P), layers(Q), lug, ev(loss)


def apply(m):
    import kin
    H = hand(names(m.parts['fist_A'].pieces))
    for s, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'fist_' + s, P=[(f(q), c) for q, c in H])
    # the old face and its hinge go; the tank gets a panel that swings out and a plate that folds in front of the gap
    for n in ('shell_A', 'shell_B'):
        m.parts.pop(n); m.mats.pop(n, None)
    m.mats.pop('shell_', None); old = [s for s in m.strokes if any(q[1] == 'shell_' for q in s[2])]; k = next(i for i, s in enumerate(m.strokes) if any(q[1] == 'fist_' for q in s[2])); S = [(ph, lab, [q for q in mv if q[1] != 'shell_']) for ph, lab, mv in m.strokes]
    S[k:k] = [('Arms', f'gauntlets: swing the long side panel of each forearm {SWING:.0f} degrees out at the elbow until it clicks', [('rot', 'shell_', (SX, SY, 0.0), (0, 0, 1), SWING, None, True)]),
              ('Arms', 'gauntlets: fold the front plate out from behind the panel until it clicks: it closes the gap between panel and forearm', [('rot', 'gplate_', (FX, 0.0, FZ), (0, 1, 0), FOLD, None, True)])]
    m.strokes = [s for s in S if s[2]]; P, Q, lug, loss = panel(); old = [(ev(q - loss), c) for q, c in names(m.parts['farm_A'].pieces)]; fa = layers([(q, c) for q, c in old if not q.is_empty()] + lug)
    for y in np.arange(84.0, 108.0, 3.0):          # ribs on the tank's side, seen through the open back
        fa = [(ev(q - bx(42.3, 44, y, y + 1.3, 12.0, 27.0)), c) for q, c in fa]
    big = lambda P_: (lambda D: [(plain(q), c) for q, c in ((ev(q ^ D), c) for q, c in P_) if not q.is_empty()])(plain(max(ev(uni(q for q, _ in P_)).decompose(), key=lambda d: d.volume())))
    fa, P, Q = big(fa), big(P), big(Q)
    for s, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'farm_' + s, P=[(f(q), c) for q, c in fa]); m.add('shell_' + s, 'farm_' + s, [(f(q), C[c]) for q, c in P], 'side panel'); put(m, 'shell_' + s, P=[(f(q), c) for q, c in P]); m.add('gplate_' + s, 'shell_' + s, [(f(q), C[c]) for q, c in Q], 'front plate'); put(m, 'gplate_' + s, P=[(f(q), c) for q, c in Q])
    # where another part passes, panel and plate give way
    room = free_i.Room(m)
    for n in ('shell_A', 'gplate_A'):
        v = m.parts[n].solid.volume(); B = room.block(n, m.parts[n].solid.bounding_box(), .3, keep=('farm_A', 'shell_A', 'gplate_A', 'chim_A', 'stack_A', 'sarm_A', 'pipe_A'))
        if B is not None:
            J = big([(plain(ev(q - B)), c) for q, c in names(m.parts[n].pieces)])
            for s, f in (('A', lambda q: q), ('B', mir)):
                put(m, n[:-1] + s, P=[(f(q), c) for q, c in J])
        m.log['hands ' + n] = (round(v), round(m.parts[n].solid.volume()))
