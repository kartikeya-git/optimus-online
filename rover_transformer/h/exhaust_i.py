"""The exhausts (user, 2027-01-01): in the truck two a side stand on the side tank, the long one in front, the short one behind it, barely higher than the roof, as on the user's truck pictures.
On the robot the short one sits on the side of the shoulder and the long one stands upright on the back, lower than the short one. All four are plugged by hand; nothing swings or slides any more (two arms, two rails and two pipes less).
How they hold: a round pin in the tank (truck); on the robot square studs. The stud for the short one stands on the fender's corner: in the truck it is the side marker lamp. The studs for the long ones stand on the back plate (`bplate`):
a guard that frames the cab's rear louvres in the truck and folds down over the shoulder shafts on the robot; the studs then point back. Runs after compact_i, in its drawing. Side A."""
import numpy as np
import front_i as F
import arms_i as AR
import free_i
from front_i import M, ev, put, names, bx, hull, cyl, uni, C, layers, plain

BASE = 32.3                                 # the shields stand on the tank (Z)
PS = 122.7                                 # the short one's pin: 4 mm in front of its middle, so that the tank can end at the robot's wrist
XE, YL, YS = 46.2, 109.7, 126.9             # their middle: both in one line; the long one, the short one (Y)
SQ, FIT = 5.0, .17                          # the square studs; the play round them
HIGH = 7.0                                  # the long one's hole, above its foot, in the side that faces the cab
LOWH = 4.6                                  # the short one's hole, above its foot
MARK = (57.3, 26.7, 38.0)                   # the marker lamp on the fender's corner
STAND = (28.4, 80.5)                        # the studs on the back plate, on the robot (X, Z)
BACK1 = 173.45                              # the long ones' inner face there (Y)
BH = (139.7, 61.6)                          # the back plate's hinge along the backpack's lower edge (Y, Z)
TO = np.array([0, 29.2, 24.0])              # the backpack's drawing -> the robot
OUT = 14.0
AWAY = 34.0                                 # so far behind the back they are turned
mir = lambda q: q.mirror([1, 0, 0])
AXS = np.array([0, 1, -1]) / 2 ** .5        # the short one turns half round about this


def square(x0, x1, y, z, s, c=0.0):
    """a square bar along X; c: its ends are bevelled by this much"""
    return hull([(x, y + a * (s / 2 - e), z + b * (s / 2 - e)) for x, e in ((x0, 0), (x1 - c, 0), (x1, c)) for a in (1, -1) for b in (1, -1)])


def bumps(x, y, z, s, r=.42, into=.34):
    """two bumps on a stud's sides"""
    return uni(M.sphere(r, 16).translate([x, y + k * (s / 2 - r + into), z]) for k in (1, -1))


def squeeze(P, z0, z1):
    """takes out what lies between z0 and z1 and closes the gap"""
    A = bx(-99, 99, -99, 399, -99, z0); B = bx(-99, 99, -99, 399, z1, 399); return [(q, c) for q, c in [(ev(q ^ A), c) for q, c in P] + [(ev(q ^ B).translate([0, 0, z0 - z1]), c) for q, c in P] if not q.is_empty()]


def pin(x, y):
    """-> the pin under a shield and its bore: it clicks at half depth"""
    p = cyl((x, y, BASE - 7.0), (x, y, BASE + 2), 2.45, n=40) + cyl((x, y, BASE - 7.8), (x, y, BASE - 7.0), 2.45, n=40); ring = cyl((x, y, BASE - 4.1), (x, y, BASE - 3.1), 4, n=40) - cyl((x, y, BASE - 5), (x, y, BASE - 2), 2.15, n=40)
    return ev(p - ring), cyl((x, y, BASE - 8.2), (x, y, BASE + .3), 2.7, n=40), uni(M.sphere(.45, 16).translate([x + 2.72 * np.cos(a), y + 2.72 * np.sin(a), BASE - 3.6]) for a in (.8, .8 + 2 * np.pi / 3, .8 + 4 * np.pi / 3))


def apply(m):
    import kin
    old = [(q.translate([0, 0, BASE - 41.0]), c) for q, c in names(m.parts['chim_A'].pieces) if not (c == 'steel' and q.bounding_box()[2] < 36)]
    # --- the long one
    p, bore, nub = pin(42.6, YL + 5.3); z = BASE + HIGH; x0, x1 = XE - 4.4, XE + 4.4
    long_ = layers(old + [(square(x0 + .05, x1 - .4, YL, z, SQ + 2.6), 'silver'), (hull([(x, YL + a * (SQ / 2 + FIT), z + b * (SQ / 2 + FIT)) for x in (x0 - 1, x0 + 8.1) for a in (1, -1) for b in (1, -1)]), 'cut'), (p, 'steel')]); long_ = [(ev(q - uni(M.sphere(.5, 16).translate([x0 + 5.6, YL + k * (SQ / 2 + .22), z]) for k in (1, -1))), c) for q, c in long_]
    # --- the short one: 7 mm less shield, 9 mm less pipe
    sh = squeeze(squeeze(old, BASE + 14.0, BASE + 21.0), 84.0, 93.0); sh = [(q.translate([0, YS - YL, 0]), c) for q, c in sh]; p2, bore2, nub2 = pin(42.2, PS); zs = BASE + LOWH
    short = layers(sh + [(square(x0 + .4, x1 - .05, YS, zs, SQ + 2.6), 'silver'), (square(x1 - .6, x1 + .15, YS, zs, SQ + 2.6), 'steelL'), (hull([(x, YS + a * (SQ / 2 + FIT), zs + b * (SQ / 2 + FIT)) for x in (x1 - 5.6, x1 + 1) for a in (1, -1) for b in (1, -1)]), 'cut'), (p2, 'steel')]); short = [(ev(q - uni(M.sphere(.5, 16).translate([x1 - 3.0, YS + k * (SQ / 2 + .22), zs]) for k in (1, -1))), c) for q, c in short]
    big = lambda P: (lambda D: [(q, c) for q, c in ((ev(q ^ D), c) for q, c in P) if not q.is_empty()])(max(ev(uni(q for q, _ in P)).decompose(), key=lambda d: d.volume()))
    long_, short = big(long_), big(short)
    # --- the tank: flat on top, two bores
    f = m.parts['farm_A']; top = bx(38.0, 51.5, 109.0, 131.5, BASE - .3, 36) + bx(41.0, 51.5, 101.3, 121.0, BASE - .3, 60); fill = bx(38.6, 45.85, 110.4, 131.0, 22.6, BASE - .3)
    for s, g in (('A', lambda q: q), ('B', mir)):
        put(m, 'farm_' + s, cut=g(top)); put(m, 'farm_' + s, add=[(ev(g(fill) - m.parts['farm_' + s].solid), 'orange')]); put(m, 'farm_' + s, tint=[(ev(g(uni(cyl((cx, cy, BASE - .9), (cx, cy, BASE), 3.9, n=40) for cx, cy in ((42.6, YL + 5.3), (42.2, PS))))), 'silver', None)]); put(m, 'farm_' + s, cut=ev(g(bore + bore2))); put(m, 'farm_' + s, add=[(ev(g(nub + nub2) - m.parts['farm_' + s].solid), 'steel')])
    # --- the marker lamp on the fender's corner; the old bracket is closed
    lamp = ev(square(MARK[0] - 1.5, MARK[0] + 4.9, MARK[1], MARK[2], SQ, .6) + bumps(MARK[0] + 2.9, MARK[1], MARK[2], SQ)); plug = cyl((52.4, 31.6, 42.6), (52.4, 41.0, 42.6), 3.5, n=32)
    for s, g in (('A', lambda q: q), ('B', mir)):
        put(m, 'crown_' + s, add=[(ev(g(lamp) - m.parts['crown_' + s].solid), 'amber')]); put(m, 'fender_' + s, add=[(ev(g(ev((plug ^ bx(0, 60, 31.9, 50, 38.2, 46.9)) - F.fat(plain(m.parts['crown_A'].solid), .32))) - m.parts['fender_' + s].solid), 'orange')])
    # --- parts
    for n in ('sarm_A', 'sarm_B', 'stack_A', 'stack_B', 'chim_A', 'chim_B', 'pipe_A', 'pipe_B'):
        if n in m.parts:
            m.parts.pop(n)
        m.mats.pop(n, None)
    for k in ('sarm_', 'stack_', 'chim_', 'pipe_'):
        m.mats.pop(k, None)
    for s, g in (('A', lambda q: q), ('B', mir)):
        for n, par, P, what in (('chim_', 'waist', long_, 'long exhaust'), ('stack_', 'fender_' + s, short, 'short exhaust')):
            m.add(n + s, par, [(g(q), C[c]) for q, c in P], what); put(m, n + s, P=[(g(q), c) for q, c in P])
    # --- where the short one sits on the shoulder, nothing may be in its way as it is pushed on
    steps(m); P = kin.run(m); q = P[-1]; iv = np.linalg.inv
    for n in ('fender_', 'crown_'):
        R_ = (iv(q[n + 'A']) @ q['stack_A'])[:3].tolist(); seat = plain(ev(uni(k_ for k_, _ in short)).transform(R_)); body_ = plain(ev(ev(uni(k_ for k_, _ in short)) ^ bx(0, 60, 100, 140, 0, BASE + 46)).transform(R_)); way = F.fat(plain(ev(uni(M.hull(d + d.translate([OUT, 0, 0])) for d in (body_ ^ bx(-99, 99, -99, 99, -99, 99)).decompose()))), .25); way = ev(way - F.fat(plain(lamp.translate([-17.0 if n == 'fender_' else 0, 0, 0])), .05)) if n == 'crown_' else way
        put(m, n + 'A', cut=way if n == 'fender_' else ev(F.fat(seat, .15) - lamp)); put(m, n + 'B', cut=mir(way if n == 'fender_' else ev(F.fat(seat, .15) - lamp)))
    # --- the backpack: no posts for swing arms any more; the back plate hangs on its lower edge
    put(m, 'pack', cut=bx(-40, 40, 100, 140, 82.85, 120)); B, lugs, clear = back_plate(); B = big(B); px, pz = STAND[0], 2 * BH[1] - (STAND[1] - TO[2]); post_ = bx(px - 2.95, px + 2.95, 126.9, 138, pz - 2.9, pz + 2.9); collar_ = bx(px - 4.65, px + 4.65, 134.9, 138, pz - 4.65, pz + 4.65); swing = lambda q, a: q.transform(AR.about((0, *BH), (1, 0, 0), -a)); pit = ev(uni(M.hull(swing(q, a) + swing(q, a + 9)) for q in (post_, collar_) for a in range(0, 117, 9))); put(m, 'pack', cut=ev(clear + pit + mir(pit))); put(m, 'pack', add=[(ev(q - m.parts['pack'].solid), c) for q, c in layers(lugs)])
    m.add('bplate', 'pack', [(q, C[c]) for q, c in B], 'back plate'); put(m, 'bplate', P=B); steps(m); room = free_i.Room(m); N = room.block('bplate', m.parts['bplate'].solid.bounding_box(), .3, keep=('pack', 'chim_A', 'chim_B')); v = m.parts['bplate'].solid.volume()
    if N is not None:
        put(m, 'bplate', P=big([(plain(ev(q - N)), c) for q, c in names(m.parts['bplate'].pieces)]))
    m.log['back plate'] = (round(v), round(m.parts['bplate'].solid.volume()))
    import hands_i; hands_i.close(m)          # the forearm's side panel becomes one piece with the tank, now that the exhausts have their places



def back_plate():
    """as in the truck: a U that stands behind the cab, its band below, its legs beside the louvres. Folded down by half a turn the legs hang over the shoulder shafts -> (pieces, the backpack's knuckles, what they need cut)"""
    hy, hz = BH; y0, y1 = 136.9, 139.1; ax = lambda r, a, b: cyl((a, hy, hz), (b, hy, hz), r, n=32); two = lambda q: ev(q + mir(q)); pr = lambda pts, a, b: hull([(x, y, z) for x, z in pts for y in (a, b)])
    band = [(0, 64.0), (39.3, 64.0), (40.5, 65.2), (40.5, 69.0), (0, 69.0)]; leg = [(29.0, 68.9), (30.8, 66.0), (40.5, 66.0), (40.5, 79.6), (37.2, 83.0), (32.0, 83.0), (30.8, 81.8)]
    P = [(two(pr(band, y0, y1) + pr(leg, y0, y1)), 'orange')]
    # its face in the truck: a rail of steps on each leg, a groove along the band, two lamps
    P += [(two(pr([(32.4, 73.0), (38.9, 73.0), (38.9, 79.0), (36.5, 81.5), (32.4, 81.5)], y1 - .7, y1 + 3)), 'cut'), (two(pr([(32.5, 73.1), (38.8, 73.1), (38.8, 78.9), (36.4, 81.4), (32.5, 81.4)], y1 - 1.1, y1 - .68)), 'black')] + [(two(pr([(32.5, zz), (e_, zz), (e_, zz + 1.2), (32.5, zz + 1.2)], y1 - 1.0, y1 - .05)), 'silver') for zz, e_ in ((74.0, 38.8), (76.2, 38.8), (78.4, 38.6))]
    P += [(two(pr([(12, 66.3), (28.5, 66.3), (28.5, 66.9), (12, 66.9)], y1 - .5, y1 + 3)), 'cut'), (two(pr([(32.4, 66.2), (38.0, 66.2), (38.0, 69.2), (32.4, 69.2)], y1 - .5, y1 + .35)), 'amber')]
    # its face on the robot: a green field, grooves, the stud on a collar
    P += [(two(pr([(32.4, 72.4), (38.9, 72.4), (38.9, 79.0), (36.5, 81.5), (32.4, 81.5)], y0 - 1, y0 + .55)), 'cut'), (two(pr([(32.7, 72.7), (38.6, 72.7), (38.6, 78.9), (36.4, 81.2), (32.7, 81.2)], y0 + .05, y0 + .9)), 'green')]
    P += [(two(pr([(9.0, zz), (29.0, zz), (29.0, zz + .6), (9.0, zz + .6)], y0 - 1, y0 + .5)), 'cut') for zz in (65.6,)] + [(two(cyl((11.0, y0 - .5, 67.4), (11.0, y0 + .5, 67.4), .85, n=6)), 'silver')]
    zs = 2 * hz - (STAND[1] - TO[2]); ys = 2 * hy + TO[1] - BACK1; x = STAND[0]; st = lambda a, b, s, e=0: hull([(x + i * (s / 2 - k), yy, zs + j * (s / 2 - k)) for yy, k in ((a, 0), (b + e, 0), (b, e)) for i in (1, -1) for j in (1, -1)])
    P += [(two(st(y0 + .5, ys + .25, 8.6)), 'silver'), (two(st(y0 + .8, ys + .1 - 7.7, SQ, .6) + uni(M.sphere(.42, 16).translate([x + k * (SQ / 2 - .08), ys + .1 - 5.6, zs]) for k in (1, -1))), 'steel')]
    own = ((9.6, 13.6), (17.6, 21.6)); mine = ((-9.3, 9.3), (13.9, 17.3), (21.9, 31.0)); P += [(two(ax(2.15, a - .3, b + .3) + hull([(x_, y, z) for x_ in (a - .3, b + .3) for y in (136, 142) for z in (60, 65.2)])), 'cut') for a, b in own]
    kn = lambda a, b: ax(1.75, a, b) + hull([(x_, y, z) for x_ in (a, b) for y, z in ((y0 + .1, 64.6), (y1, 64.6), (hy + 1.6, hz + .6), (hy - 1.7, hz + .3), (y0 + .1, 63.2))]); P += [((kn(a, b) if a < 0 else two(kn(a, b))), 'orange') for a, b in mine] + [(ax(1.1, -40, 40), 'cut')]
    lugs = [(two(ax(1.75, a, b) + hull([(x_, y, z) for x_ in (a, b) for y, z in ((hy, hz - 1.75), (hy + 1.0, hz - 1.4), (hy, hz + 1.0), (135.2, 63.4), (133.6, 61.45), (135.6, 60.2))])), 'orange') for a, b in own] + [(two(ax(.78, own[0][0] - 1.5, own[1][1] + 2.5)), 'steel')]
    clear = ev(two(uni(ax(2.1, a - .3, b + .3) for a, b in mine[1:])) + ax(2.1, -9.6, 9.6)); return layers(P), lugs, clear


def steps(m):
    """by hand: the long ones off first (they stand aside), the short ones onto the shoulders once the mudguards are in, the long ones onto the back at the end"""
    a = 2 ** -.5; S = [(ph, lab, [q for q in mv if q[1] not in ('chim_', 'stack_', 'sarm_', 'pipe_', 'chim_A', 'chim_B', 'bplate')]) for ph, lab, mv in m.strokes]; S = [s for s in S if s[2]]
    # the long one: a quarter turn, so that the side with its hole faces the back plate and its curve points outwards
    w, th = np.array([0, 0, 1.0]), 90.0
    c0 = np.array([XE - 4.4, YL, BASE + HIGH]); aside = np.array([128.0, 0.0, -BASE + 8.0]); up = np.array([0, 0, 13.0]); here = c0 + up + aside
    S.insert(0, ('Exhausts', 'long exhausts: pull the front one of each side up out of the side tank and set it aside', [('slide', 'chim_', tuple(up), None, None, None, True)])); S.insert(1, ('Exhausts', 'long exhausts: they wait beside the truck', [('slide', 'chim_', tuple(aside), None, None, None, True)]))
    k = next(i for i, s in enumerate(S) if any(q[1] == 'crown_' for q in s[2])) + 1
    h = np.array([XE + 4.4, YS, BASE + LOWH]); lift = np.array([0, 0, 13.0]); goal = np.array([MARK[0] - 17.0 + .2 + OUT, MARK[1], MARK[2]]); now = h + lift; d = AXS; along = float((goal - now) @ d); x_shift = goal[0] + now[0]
    # half a turn about d through p takes 'now' to: 2 p + 2 d (d.(now - p)) - now; p is chosen so that it lands on the goal, apart from the slide along d
    want = goal - along * d; p = (want + now) / 2
    S[k:k] = [('Arms', 'short exhausts: pull the rear one of each side up out of the side tank', [('slide', 'stack_', tuple(lift), None, None, None, True)]),
              ('Arms', 'short exhausts: turn it round, its curve to the back, and hold it beside the shoulder', [('rot', 'stack_', tuple(map(float, p)), tuple(map(float, d)), 180.0, None, True), ('slide', 'stack_', tuple(map(float, along * d)), None, None, None, True)]),
              ('Arms', 'short exhausts: push it onto the square marker lamp on the side of the shoulder until it clicks', [('slide', 'stack_', (-OUT, 0, 0), None, None, None, True)])]
    back = np.array([0.0, 118.0, 0.0]); here = here + back; S.append(('Exhausts', 'long exhausts: take them round behind the robot', [('slide', 'chim_', tuple(back), None, None, None, True)]))
    if 'bplate' in m.parts:
        k = next(i for i, s in enumerate(S) if any(q[1] == 'pack' for q in s[2])) + 1; S = [s for s in S if not any(q[1] == 'bplate' for q in s[2])]; S.insert(k, ('Head', 'back plate: fold the guard on the backpack half a turn down until it clicks. It covers the shafts of the shoulders; its two studs now point back', [('rot', 'bplate', (0.0, *BH), (1, 0, 0), -180.0, None, False)]))
    for s, sx in (('A', 1), ('B', -1)):
        end = np.array([-sx * STAND[0], BACK1, STAND[1]]); hold = end + [0, AWAY, 0]; st = here * [sx, 1, 1]; ax = w * [1, sx, sx]; side = 'right' if s == 'A' else 'left'
        S.append(('Exhausts', f'long exhausts: turn the one for the {side} side a quarter and hold it behind the back', [('rot', 'chim_' + s, tuple(map(float, st)), tuple(map(float, ax)), float(th), None, False), ('slide', 'chim_' + s, tuple(map(float, hold - st)), None, None, None, False)]))
        S.append(('Exhausts', f'long exhausts: push it onto the {side} stud of the back plate until it clicks: it stands upright on the back', [('slide', 'chim_' + s, (0.0, -AWAY, 0.0), None, None, None, False)]))
    m.strokes = S
