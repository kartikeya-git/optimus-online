"""The core (user, 2027-01-01): more detail, and its place in the truck. There it lies flat under the belly between the rear wheels, its front down, pressed onto two studs (one on each leg) that go through its handles; on the robot they are two bolts on the shins' front.
To transform: pull it down, lay it behind the truck, and push it into the open chest as before. Our own design, in our colours. Runs late, in the truck's drawing."""
import math
import numpy as np
import front_i as F
import free_i
from front_i import M, ev, put, names, bx, hull, cyl, uni, C, layers, plain

mir = lambda q: q.mirror([1, 0, 0])
Y0, AWAY = 196.0, 150.0                     # where it lies (Y); how far behind it waits
STUD = ((7.6, 2.55), (11.6, 1.32), (9.4, 2.17))          # a stud's two ends (X, half height), in the handle's opening; its click


OVER = 215.0                                # how high it is carried over the head


def detail():
    """-> (pieces that join, pieces cut away), in the core's own drawing: standing, its front to -Y"""
    A, K = [], []
    for k in range(12):                     # cooling slots round the ring
        a = math.pi * (k + .5) / 6; c, s = math.cos(a), math.sin(a); K.append(hull([(r * c - w * s, y, r * s + w * c) for r in (5.45, 7) for w in (-.28, .28) for y in (-2.0, .3)]))
    K.append(cyl((0, 1.45, 0), (0, 3, 0), 3.6, n=48) - cyl((0, 1, 0), (0, 4, 0), 3.0, n=48)); K.append(cyl((0, 1.45, 0), (0, 3, 0), 1.9, n=6))          # the back: a groove and a hexagon
    A.append((cyl((0, -3.3, 0), (0, -2.9, 0), 5.0, n=48) - cyl((0, -4, 0), (0, -2, 0), 4.35, n=12), 'steel'))
    for s in (1, -1):
        for t in (1, -1):
            K.append(hull([(s * x, y, t * z) for x, z in ((8.9, 4.45), (13.9, 3.3), (13.9, 2.85), (8.9, 4.0)) for y in (-4, -2.75)])); A.append((cyl((s * 7.3, -3.0, t * 4.1), (s * 7.3, -3.65, t * 4.1), .75, n=6), 'chrome'))
            K.append(hull([(s * x, y, t * z) for x in (5.4, 6.1) for z in (3.3, 5.6) for y in (-4, -2.85)]))
        for z in (-2.0, 2.0):
            K.append(bx(*sorted((s * 14.4, s * 18)), -4, -2.8, z - .25, z + .25)); K.append(bx(*sorted((s * 16.35, s * 18)), -4, 1, z - .25, z + .25))
        K.append(bx(*sorted((s * 14.9, s * 16.0)), -.65, 1, -2.0, 2.0))
    return A, K


def apply(m):
    import kin, doors_i as D
    o = np.array(D.PARK); q = kin.run(m)[-1]; end = (np.linalg.inv(q['waist']) @ q['core'] @ np.array([*o, 1]))[:3]; old = [(q.translate((-o).tolist()), c) for q, c in names(m.parts['core'].pieces)]; A, K = detail(); ring = ev(uni(q for q, c in old if c == 'white')); new = layers([(ev(q - ev(uni(K) - ring)), c) for q, c in old] + A)
    for s in (1, -1):                       # a dent for the stud's click in the handles' inner edges
        new = [(ev(q - uni(M.sphere(.56, 16).translate([s * STUD[2][0], -1.7, t * STUD[2][1]]) for t in (1, -1))) if c == 'silver' else q, c) for q, c in new]
    S = ev(uni(q for q, _ in new)); big = plain(max(S.decompose(), key=lambda d: d.volume())); new = [(plain(ev(q ^ big)), c) for q, c in new]; new = [(q, c) for q, c in new if not q.is_empty()]
    # --- its place under the legs: as high as they allow
    legs = plain(ev(uni(p.solid ^ bx(-18, 18, Y0 - 7, Y0 + 7, 0, 30) for n, p in m.parts.items() if n != 'core'))); R = lambda q: q.rotate([90, 0, 0]); lie = R(big); fat = F.fat(big, .25).rotate([90, 0, 0]); z = 20.0
    while (fat.translate([0, Y0, z]) ^ legs).volume() > .02:
        z -= .1
    m.log['core'] = (round(z, 2), 'lowest', round(z + lie.bounding_box()[2], 2)); to = np.array([0, Y0, z])
    place = [(q.translate(to.tolist()), c) for q, c in ((R(q), c) for q, c in new)]; put(m, 'core', P=place)
    a, b, n_ = STUD; tip = z - 3.0; stud = lambda: hull([(x - c * np.sign(x - 9), Y0 + t * (w - c), zz) for x, w in (a, b) for t in (1, -1) for zz, c in ((z + 9, 0), (tip + .5, 0), (tip, .4))]); nub = uni(M.sphere(.5, 16).translate([n_[0], Y0 + t * n_[1], z - 1.7]) for t in (1, -1))
    room = free_i.Room(m); own = plain(m.parts['rbody_A'].solid); st = ev(ev(stud() ^ bx(0, 30, 180, 210, 0, z + 9)) + nub); ok = room.fit('rbody_A', ev(st), gap=.3, keep=('core',)); J = ev(ok - own); main = max(ev(ok + own).decompose(), key=lambda d: d.volume()); J = ev(J ^ main) ^ bx(0, 30, 180, 210, 0, z + 4.5); m.log['core studs'] = (round(J.volume(), 1), round(ev(st - own).volume(), 1))
    put(m, 'rbody_A', add=[(ev(J), 'steel')]); put(m, 'rbody_B', add=[(ev(mir(J)), 'steel')])
    steps(m, to, end)
    q = kin.run(m)[-1]                      # the chamber: room for the core and its way in
    for n in ('chest',):
        c_ = plain(m.parts['core'].solid.transform(q['core'][:3].tolist())); s_ = m.parts[n].solid.transform(q[n][:3].tolist()); way = uni(c_.translate([0, -d, 0]) for d in (0, 1, 2, 4, 6, 9)); x = ev(way ^ s_)
        if not x.is_empty():
            v = m.parts[n].solid.volume(); put(m, n, cut=F.fat(plain(ev(way ^ bx(-20, 20, *[float(k) for k in (x.bounding_box()[1] - 1, x.bounding_box()[4] + 1)], *[float(k) for k in (x.bounding_box()[2] - 1, x.bounding_box()[5] + 1)]))), .25).transform(np.linalg.inv(q[n])[:3].tolist())); m.log['core chamber'] = round(v - m.parts[n].solid.volume(), 1)


def steps(m, to, end):
    down = np.array([0, 0, -8.4]); off = np.array([0, AWAY, 0]); S = [s for s in m.strokes if not any(q[1] == 'core' for q in s[2])]; k = next(i for i, s in enumerate(m.strokes) if any(q[1] == 'core' for q in s[2])); k = sum(1 for s in m.strokes[:k] if not any(q[1] == 'core' for q in s[2]))
    now = to + down + off; hold = end - [0, 45.0, 0]
    over = now * [1, 1, 0] + [0, 0, OVER]; front = np.array([hold[0], hold[1], OVER])          # (the preview carries it over the head; by hand you simply take it)
    S[k:k] = [('Chest', 'core: turn it upright and lift it', [('rot', 'core', tuple(map(float, now)), (1, 0, 0), -90.0, None, False), ('slide', 'core', tuple(map(float, over - now)), None, None, None, False)]),
              ('Chest', 'core: bring it round to the front', [('slide', 'core', tuple(map(float, front - over)), None, None, None, False)]),
              ('Chest', 'core: hold it in front of the open chest', [('slide', 'core', tuple(map(float, hold - front)), None, None, None, False)]),
              ('Chest', 'core: push it between the two side plates until it clicks: it sits right behind the doors', [('slide', 'core', (0, 45.0, 0), None, None, None, False)])]
    S[0:0] = [('Chest', 'core: pull it down off its two studs under the truck', [('slide', 'core', tuple(down), None, None, None, False)]), ('Chest', 'core: lay it aside', [('slide', 'core', tuple(off), None, None, None, False)])]
    m.strokes = S
