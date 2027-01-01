"""Armour and mechanics (user, 2027-01-01): the back of the shoulders covered, robotic insides at the waist, the elbows and the upper arms. Everything is drawn where it stands on the robot; free_i.Room takes away what another part needs at any
moment of the fold or in a pose. Runs after exhaust_i. Robot's pose: -Y is the front; the right arm (side A) stands at x < 0, so arm pieces are drawn with |x| and turned over."""
import numpy as np
import front_i as F
import free_i
from front_i import M, ev, put, names, bx, hull, cyl, uni, C, layers, plain

mir = lambda q: q.mirror([1, 0, 0])


def plate(pts, y0, y1, bev=1.0):
    """a plate seen from behind or in front: outline (x, z), from y0 (its root) to y1 (its face), its face bevelled"""
    c = np.mean(pts, axis=0); inn = [tuple(np.array(p) + (c - p) / max(np.linalg.norm(c - p), 1e-6) * bev) for p in pts]; s = np.sign(y1 - y0); return hull([(x, y, z) for x, z in pts for y in (y0, y1 - s * bev)] + [(x, y1, z) for x, z in inn])


def rod(p, q, r, n=20):
    return cyl(p, q, r, n=n)


def piston(p, q, r=1.5):
    """a cylinder and its bright rod, with an eye at both ends"""
    p, q = np.array(p, float), np.array(q, float); a = p + (q - p) * .56; u = (q - p) / np.linalg.norm(q - p)
    return [(rod(p, a, r), 'dark'), (rod(a - u * 1.2, a, r + .35), 'steel'), (rod(a, q, r * .58), 'chrome'), (M.sphere(r * 1.05, 20).translate(p.tolist()), 'steel'), (M.sphere(r * .95, 20).translate(q.tolist()), 'steel')]


def hose(pts, r=.8, pitch=1.5):
    """a ribbed hose along points"""
    P = [np.array(p, float) for p in pts]; out = [rod(a, b, r * .78, 14) for a, b in zip(P, P[1:])]
    for a, b in zip(P, P[1:]):
        L = np.linalg.norm(b - a); u = (b - a) / L; out += [rod(a + u * t, a + u * (t + pitch * .5), r, 14) for t in np.arange(0, L, pitch)]
    return [(uni(out), 'black')]


def bolt(x, y, z, r=.9, s=1):
    return (cyl((x, y - s * 1.0, z), (x, y + s * .55, z), r, n=6), 'silver')


def finned(m, room, n, box, pitch=2.5, fin=1.55, gap=.35, least=25.0, both=False, back='black', c='steel', axis=2):
    """all the room part n has inside a box (robot's pose, robot's axes) becomes a block of cooling fins: silver plates, a darker body set back between them"""
    T = room.P[-1][n]; iT = np.linalg.inv(T)[:3].tolist(); f = room.fit(n, ev(bx(*box)).transform(iT), gap=gap, least=least)
    if f.is_empty():
        m.log[f'fins {n}'] = 0; return
    own = plain(m.parts[n].solid); J = ev(f + own); main = max(J.decompose(), key=lambda d: d.volume()); f = ev(ev(f ^ main) - own); f = uni(d for d in f.decompose() if d.volume() > least)
    if f.is_empty():
        m.log[f'fins {n}'] = 0; return
    f = plain(ev(f.transform(T[:3].tolist()))); lo, hi = np.array(box[0::2], float), np.array(box[1::2], float); S = []
    for t in np.arange(lo[axis], hi[axis], pitch):
        a, b = lo - 1, hi + 1; a[axis], b[axis] = t, t + fin; S.append(bx(a[0], b[0], a[1], b[1], a[2], b[2]))
    body = f; e = .85
    for v in ((e, 0, 0), (-e, 0, 0), (0, e, 0), (0, -e, 0), (0, 0, e), (0, 0, -e)):
        body = body ^ f.translate(v)
    fins = ev(f ^ ev(uni(S))); body = ev(ev(body) - fins); P = [(plain(ev(q.transform(iT))), k) for q, k in ((fins, c), (body, back)) if not q.is_empty()]
    whole = max(ev(own + ev(uni(q for q, _ in P))).decompose(), key=lambda d: d.volume()); P = [(plain(ev(ev(q ^ whole) - own)), k) for q, k in P]; P = [(q, k) for q, k in P if not q.is_empty()]; m.log[f'fins {n}'] = m.log.get(f'fins {n}', 0) + round(sum(q.volume() for q, _ in P))
    put(m, n, add=P)
    if both:
        put(m, n[:-1] + 'B', add=[(mir(q), k) for q, k in P])


def add(m, room, n, P, gap=.35, least=3.0, both=True, whole=.0):
    """P: pieces in the robot's pose (arm parts with |x|). They go onto part n where there is room, and only what hangs on it stays"""
    arm = n.startswith(('fender', 'slink', 'farm', 'door', 'shell', 'fist', 'crown')); f = mir if arm else (lambda q: q); J = layers([(f(q), c) for q, c in P]); T = np.linalg.inv(room.P[-1][n])[:3].tolist(); J = [(ev(q.transform(T)), c) for q, c in J]
    ok = room.fit(n, ev(uni(q for q, _ in J)), gap=gap)
    if whole:                               # a small piece that does not fit whole is left out
        J = [(q, c) for q, c in J if (q ^ ok).volume() > whole * q.volume()]; ok = room.fit(n, ev(uni(q for q, _ in J)), gap=gap)
    own = plain(m.parts[n].solid); joined = ev(ok + own); main = max(joined.decompose(), key=lambda d: d.volume()); ok = ev(ok ^ main)
    J = [(ev((q ^ ok) - own), c) for q, c in J]; J = [(plain(q), c) for q, c in J if not q.is_empty() and q.volume() > .05]; m.log['mech ' + n] = m.log.get('mech ' + n, 0) + round(sum(q.volume() for q, _ in J))
    put(m, n, add=J)
    if both and n.endswith('_A'):
        put(m, n[:-1] + 'B', add=[(mir(q), c) for q, c in J])
    return J


def apply(m):
    room = free_i.Room(m)
    # --- the shoulder's back: an armour plate over the whole mechanism, with a green field, a vent and a joint cap
    A = [(plate([(46, 105), (72.5, 105), (76, 100), (76, 72), (71, 62), (71, 50), (51, 50), (46, 57)], 155, 163.2, 1.6), 'orange'), (plate([(52, 99), (68, 99), (70.5, 95), (70.5, 85), (66, 80), (52, 80)], 162.0, 164.4, .7), 'green')]
    A += [(hull([(x, y, z) for x in (54, 67) for z in (88.5, 89.6) for y in (163.6, 170)]), 'cut'), (hull([(x, y, z) for x in (54, 67) for z in (91.5, 92.6) for y in (163.6, 170)]), 'cut')]
    A += [(hull([(x, y, z0 + k) for x in (54.5, 67.5) for k, y in ((0, 162.1), (1.5, 162.1), (1.5, 170), (0, 170))]), 'cut') for z0 in (53.5, 56.5, 59.5)] + [(bx(54.4, 67.6, 161.4, 162.15, 53.4, 61.1), 'black')]
    A += [(cyl((60.5, 161, 71.0), (60.5, 164.0, 71.0), 5.6, n=8), 'steel'), (cyl((60.5, 163.2, 71.0), (60.5, 170, 71.0), 4.3, n=40), 'cut'), (cyl((60.5, 162, 71.0), (60.5, 164.5, 71.0), 2.7, n=6), 'silver')] + [bolt(x, 163.0, z) for x, z in ((49.0, 102), (49.0, 76), (73, 98), (73, 76), (54, 65.5), (67, 65.5))]
    A += [(hull([(x, y, z) for x, z in ((46.0, 83.4), (77, 83.4), (77, 82.7), (46.0, 82.7)) for y in (162.6, 170)]), 'cut')] if False else []
    add(m, room, 'fender_A', A)
    # --- the shaft the shoulder swings on: a ribbed actuator instead of a bare tube
    s = m.parts['slink_A']; P = room.P[-1]; T = np.linalg.inv(P['slink_A'])[:3].tolist(); ax0 = (P['slink_A'] @ np.array([0, 64.7, 40.4, 1]))[:3]; ring = uni(ev(cyl((-x, ax0[1], ax0[2]), (-x - 1.5, ax0[1], ax0[2]), 9, n=48) - cyl((-x + 1, ax0[1], ax0[2]), (-x - 3, ax0[1], ax0[2]), 5.5, n=48)) for x in (34.6, 37.4, 40.2, 43.0, 45.8)); rg = ev(ring.transform(T))
    for sd, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'slink_' + sd, cut=f(rg), tint=[(f(ev(uni(cyl((-x + .1, ax0[1], ax0[2]), (-x - 1.6, ax0[1], ax0[2]), 5.65, n=48) for x in (34.6, 37.4, 40.2, 43.0, 45.8)).transform(T))), 'black', None), (f(ev(cyl((-41.9, ax0[1], ax0[2]), (-42.9, ax0[1], ax0[2]), 9, n=48).transform(T))), 'orange', None)])
    # the link's own back: a panel line and two bolts
    bk = ev(uni([bx(-50, -44.2, 168.55, 171, z, z + .6) for z in (62.0, 66.0, 79.5)]).transform(T))
    for sd, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'slink_' + sd, cut=f(bk))
    # --- the upper arm's front: an armour strip between two pistons
    U = [(plate([(52, 71), (66, 71), (67, 66), (64, 52), (54, 52), (51, 66)], 128, 121.5, 1.2), 'steel'), (plate([(55, 68.5), (63, 68.5), (62, 57), (56, 57)], 122.2, 120.4, .6), 'orange')] + [(hull([(x, y, z + k) for x in (56.5, 61.5) for k in (0, .8) for y in (121.0, 110)]), 'cut') for z in (60.0, 62.4, 64.8)]
    U += piston((49.2, 124, 52), (49.2, 124, 71), 1.5) + piston((69.6, 125, 52), (69.6, 125, 71), 1.5); add(m, room, 'fender_A', U, whole=.6)
    # --- the waist: a spine at the back, ribs and hoses at the sides, pistons beside the abs
    W = []
    for k, z in enumerate(np.arange(40.0, 60.0, 3.3)):
        w = 6.6 - .35 * k; W += [(hull([(x, y, zz) for x, y in ((-w, 139), (w, 139), (w, 145.5), (w * .55, 149.5), (-w * .55, 149.5), (-w, 145.5)) for zz in (z, z + 2.5)]), 'steel'), (hull([(x, y, zz) for x, y in ((-1.3, 148), (1.3, 148), (.8, 151.6), (-.8, 151.6)) for zz in (z + .5, z + 2.0)]), 'silver')]
    W += [(rod((0, 143, 38), (0, 143, 62), 3.4), 'dark')]
    for sx in (1, -1):
        W += hose([(sx * 9.5, 144, 40), (sx * 10.5, 147, 48), (sx * 9.0, 145, 58)], 1.1) + [(q, c) for q, c in piston((sx * 24, 148.0, 44), (sx * 17, 148.0, 59), 1.6)] + [(q, c) for q, c in piston((sx * 21.5, 98.5, 45), (sx * 26.5, 97.0, 61), 1.6)] + hose([(sx * 29.0, 99, 44), (sx * 31.5, 97, 52), (sx * 30.0, 99, 61)], 1.1) + hose([(sx * 32.5, 103, 44), (sx * 34.5, 102, 52), (sx * 33.0, 103, 61)], 1.1)
        W += [(hull([(sx * x, y, z + k) for x in (19.5, 34.5) for k in (0, 1.6) for y in (104.5, 109)]), 'steel') for z in (45.0, 48.2, 51.4, 54.6, 57.8)] + [(bx(*sorted((sx * 20.5, sx * 33.5)), 106, 111, 44, 60.5), 'dark')]
    add(m, room, 'waist', W, least=4.0, whole=.45)
    # --- the elbow: hubs on both sides of the joint, as in the truck's drawing (side A)
    e = (88.0, 22.5); J = [(cyl((14.2, *e), (17.2, *e), 6.2, n=8), 'steel'), (cyl((13.0, *e), (15.0, *e), 3.4, n=6), 'silver')] + [(cyl((13.6, e[0] + 4.7 * np.cos(a), e[1] + 4.7 * np.sin(a)), (15.0, e[0] + 4.7 * np.cos(a), e[1] + 4.7 * np.sin(a)), .7, n=10), 'silver') for a in np.arange(.4, 6.3, 2 * np.pi / 6)]
    J += [(hull([(x, y, z) for x in (18.0, 30.0) for y, z in ((97.0, 9.0), (100.5, 12.0), (100.5, 17.0), (97.0, 18.6))]), 'steel')] + [(hull([(x + k, y, z) for k in (0, 1.0) for y, z in ((99.5, 6), (99.5, 22), (103, 22), (103, 6))]), 'cut') for x in (20.2, 23.5, 26.8)]
    J = layers(J); ok = room.fit('farm_A', ev(uni(q for q, _ in J))); own = plain(m.parts['farm_A'].solid); main = max(ev(ok + own).decompose(), key=lambda d: d.volume()); ok = ev(ok ^ main); J = [(ev((q ^ ok) - own), c) for q, c in J]; J = [(q, c) for q, c in J if not q.is_empty() and q.volume() > .05]; m.log['mech elbow'] = round(sum(q.volume() for q, _ in J))
    for sd, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'farm_' + sd, add=[(f(q), c) for q, c in J])
    # --- what is still hollow behind the pistons: cooling fins, as deep as the room there is
    for box in ((-33, -15, 102.5, 118, 44.4, 61.5), (15, 33, 102.5, 118, 44.4, 61.5), (-8.5, 8.5, 138, 149.5, 42.4, 60.6)):
        finned(m, room, 'waist', box, gap=1.3)          # (well clear: they must not carry the torso)
