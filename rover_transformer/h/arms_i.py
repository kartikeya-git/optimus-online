"""Shoulders and arms of model I, resculpted: a sloping two-layer shoulder with a riveted silver band under it, a silver upper arm with rams, round elbow caps, and a gauntlet
whose outer plate flares out at the elbow.  The truck looks as before: only faces that are hidden in the truck change, plus one diagonal seam with two small hinges on the hood's side.
Coordinates: truck frame, side A (X out, Y back, Z up).  On the robot the shoulder is this view turned nose up: -Y is up, +Z is the front."""
import numpy as np
import leg_exact as L
import legs_i as I
from legs_i import bx, clean, M
from leg_exact import hull, ch, cyl, uni, slot

C = I.COL
OP = I.m3d.OpType

# ---- the fold in the shoulder plate: its axis runs aslant across the hood's side piece
F0, F1, FZ = np.array([6.0, 20.0]), np.array([47.4, 29.0]), 55.5
FD = (F1 - F0) / np.linalg.norm(F1 - F0); FN = np.array([-FD[1], FD[0]])          # along the axis; away from it to the rear
FOLD = 176.0
KN = ((12.9, 18.5), (20.6, 26.2))          # the two hinges (distance along the axis)
CAP_UP = 20.0
FIST = 17.4                                # the fist slides this far out
FLARE = 26.0                               # the front tank's face swings this far out: the gauntlet's flare
SHX, SHY = 47.0, 108.8


def at(s, t, z):
    p = F0 + FD * s + FN * t
    return (p[0], p[1], z)


def slab(s0, s1, t0, t1, z0, z1):
    return hull([at(s, t, z) for s in (s0, s1) for t in (t0, t1) for z in (z0, z1)])


def about(p, d, deg):
    d = np.array(d, float) / np.linalg.norm(d); a = np.radians(deg); K = np.array([[0, -d[2], d[1]], [d[2], 0, -d[0]], [-d[1], d[0], 0]])
    R = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K; p = np.array(p, float)
    return np.c_[R, p - R @ p]


def folded(q, a=FOLD):
    return q.transform(about((*F0, FZ), (*FD, 0), a))


def whole(P):
    return M.batch_boolean([q for q, _ in P], OP.Add)


NAMES = [((.92, .45, .18), 'orange'), ((.13, .29, .235), 'green'), ((.07, .17, .14), 'bell'), ((.7, .72, .72), 'steelL'), ((.74, .76, .8), 'silver'), ((.43, .47, .49), 'steel'),
         ((.2, .22, .25), 'dark'), ((.28, .3, .31), 'dark'), ((.09, .1, .12), 'black'), ((.05, .06, .08), 'black'), ((1., .7, .26), 'amber'), ((.25, .27, .29), 'dark'), ((.86, .88, .92), 'chrome')]


def named(P):
    """model H's pieces with their raw colours -> this model's colour names"""
    return [(q, min(NAMES, key=lambda k: sum(abs(a - b) for a, b in zip(k[0], c)))[1]) for q, c in P]


# ------------------------------------------------------------------ shoulder plate: front half fixed to the shoulder, rear half folds up over it
def hinge(moving, c=0.0):
    """the knuckles of the fixed half (moving: of the folding half) on the fold's axis, grown by c"""
    q = M()
    for a, b in KN:
        w = (b - a) / 3
        R = [(a + w - .2, b - w + .2)] if moving else [(a, a + w - .45), (b - w + .45, b)]
        for s0, s1 in R:
            if c:
                s0, s1 = s0 - c, s1 + c
            q += cyl(at(s0, 0, FZ), at(s1, 0, FZ), 1.75 + c, n=40)
            t0, t1 = (0, 4.2) if moving else (-4.2, 0)
            q += hull([at(s, t, z) for s in (s0, s1) for t, z in ((0, FZ - 1.75 - c), (0, FZ + .2), ((4.2 if moving else -4.2) + (c if moving else -c), FZ - 2.6 - c), ((4.2 if moving else -4.2) + (c if moving else -c), FZ - .6))])
    return q


def pins(c=0.0):
    return uni(cyl(at(a + 1.0 - c, 0, FZ), at(b - 1.0 + c, 0, FZ), .85 + c, n=32) for a, b in KN)


def plate(old):
    """-> (pieces for the shoulder, pieces of the folding half)"""
    P = named(old); U = whole(P)
    fill = cyl((27, 27, 47.0), (27, 27, 53.6), 5.0, n=40) + bx(24.2, 29.8, 17.0, 24.5, 47.0, 53.0)      # where the old plate's post and key were: closed again
    top = U + fill; top.num_tri()
    cut = lambda s: slab(-30, 80, .16 if s > 0 else -60, 60 if s > 0 else -.16, 30, 80)
    body = [(top, 'orange')] + [(q, c) for q, c in P if c in ('black', 'dark', 'green', 'bell', 'steelL', 'steel')]
    fix = [(q ^ cut(-1), c) for q, c in body]
    mov = [(q ^ cut(1), c) for q, c in body]
    # --- the folding half's underside is the front of the robot's shoulder: bevelled edges, louvres, two bolts, a silver strip along its top
    w = 47.0
    H = lambda pts: (hull(pts), 'cut')
    mov.append(H([(x, y, z) for y in (10, 60) for x, z in ((3, w - .1), (14.0, w - .1), (3, w + 6.6))]))
    mov.append(H([(x, y, z) for x in (0, 60) for y, z in ((46.2, w - .1), (51, w - .1), (51, w + 3.0))]))
    mov.append(H([(x, y, z) for y in (10, 60) for x, z in ((43.0, w - .1), (49, w - .1), (49, w + 1.7))]))
    mov.append((hull([(x, y, z) for x, y in BAND for z in (w - 1, w + .9)] + [(x, y, w + 1.75) for x, y in offs(BAND, -.8)]), 'cut'))                                        # the step the band lies in
    mov.append((hull([(x, y, z) for x in (13.6, 46.0) for y in (30.0, 38.1) for z in (w - 1, 49.05)]), 'cut'))
    mov.append((slab(-4, 46, -1, 4.4, 40, w + 2.0), 'cut'))                    # its lip in front of the band would catch on it as the plate lifts
    vent = lambda d, z0, z1: hull([(32.0 + (x - 32.0) * d, 41.0 + (y - 41.0) * d, z) for x, y in ((22.4, 39.2), (41.0, 39.2), (40.2, 42.9), (24.0, 42.9)) for z in (z0, z1)])
    mov.append((vent(1.0, 40, w + 1.9), 'cut')); mov.append((vent(1.0, w + 1.8, w + 2.6) ^ top, 'black'))
    for k in range(5):
        x = 24.4 + k * 3.2
        mov.append((hull([(x + a, y, z) for a, z in ((0, w + 2.0), (1.7, w + 2.0), (1.35, w + .15), (.3, w + .15)) for y in (38, 46)]) ^ vent(.985, 40, 52), 'steel'))
    for x, y in ((12.4, 41.0), (17.6, 41.4)):
        mov.append((cyl((x, y, w - 9), (x, y, w + 1.5), 2.0, n=36), 'cut')); mov.append((cyl((x, y, w + .1), (x, y, w + 2.2), 1.65, n=6, c=.3), 'steelL'))
    st = lambda e, z0, z1: hull([(x, y, z) for x, y in ((16.0 - e, 44.2 - e), (45.4 + e, 44.2 - e), (45.4 + e, 45.8 + e), (16.0 - e, 45.8 + e)) for z in (z0, z1)])
    mov.append((st(.22, w - 1, w + 2.2), 'cut')); mov.append((st(0, w + .3, w + 2.4) ^ top, 'silver'))
    for x0, y0, x1, y1 in ((20.9, 38.0, 20.9, 44.4),):
        mov.append((hull([(x + a, y + b, z) for x, y in ((x0, y0), (x1, y1)) for a in (-.28, .28) for b in (-.28, .28) for z in (w - 1, w + .75)]), 'cut'))
    # --- hinge
    room_f = uni(folded(hinge(True, .3), a) for a in np.linspace(0, 180, 13)); room_m = uni(folded(hinge(False, .3), -a) for a in np.linspace(0, 180, 13))
    fx = [(q - room_f, c) for q, c in fix if c != 'cut'] + [(hinge(False), 'orange')]
    dims = lambda a: M.sphere(.5, 16).transform(about((*F0, FZ), (*FD, 0), a))
    fx.append((pins(), 'silver'))
    mv = [(q if c == 'cut' else q - room_m, c) for q, c in mov] + [(hinge(True), 'orange'), (pins(.28), 'cut')]
    return fx, mv


# ------------------------------------------------------------------ shoulder block: silver band with rivets
BAND = [(7.0, 23.2), (40.6, 30.6), (45.6, 32.6), (44.4, 33.8), (7.6, 33.8), (5.4, 31.8), (5.4, 25.0)]


def offs(pts, d):
    c = np.mean(pts, 0); return [tuple(np.array(p) + (np.array(p) - c) / np.linalg.norm(np.array(p) - c) * d) for p in pts]


def band():
    z = 46.9
    P = [(hull([(x, y, zz) for x, y in offs(BAND, -.5) for zz in (z - 1.0, z + .5)] + [(x, y, z + 1.3) for x, y in offs(BAND, -1.4)]), 'silver')]
    for x, y in ((11.4, 28.9), (18.6, 29.8)):
        P.append((cyl((x, y, z), (x, y, z + 1.45), 2.3, n=44, c=.3), 'steelL')); P.append((cyl((x, y, z + 1.1), (x, y, z + 3), 1.3, n=6), 'cut'))
    P.append((hull([(x + a, y, zz) for x, y in ((23.2, 22), (24.4, 36)) for a in (-.3, .3) for zz in (z + .4, z + 3)]), 'cut'))
    P.append((slot((31.4, 31.6, z + 1.3), (0, 0, 1), (0, 1, 0), 9.0, 1.7, (-.7, 2)), 'cut')); P.append((slot((31.4, 31.6, z + 1.3), (0, 0, 1), (0, 1, 0), 9.0, 1.7, (-1.3, -.6)), 'amber'))
    P.append((rail(), 'silver'))
    return P


def rail(c=0.0):
    """the band's lower rim: a rail that the mudguard's top runs in, in the truck and when it has slid inwards"""
    top = hull([(x, y, z) for x, y in ((14.2 - c, 32.4 - c), (45.4 + c, 32.4 - c), (45.4 + c, 34.0), (42.2 + c, 37.7 + c), (17.6 - c, 37.7 + c), (14.2 - c, 34.4)) for z in (46.0, 48.7 + c)])
    q = top - bx(0, 60, 33.8, 36.75 - c, 40, 47.8) - bx(0, 60, 36.0, 40, 40, 46.85)
    if not c:                                                # chiselled face: a step along it, notches, two bolt heads
        q -= hull([(x, y, z) for x in (10, 50) for y, z in ((36.7, 49), (38, 49), (38, 48.05))]) + uni(hull([(x + a, y, z) for a, y in ((0, 35.2), (1.1, 35.2), (1.7, 38), (.6, 38)) for z in (48.35, 49)]) for x in (19.6, 22.4, 25.2, 34.0, 36.8))
        q -= hull([(x, y, z) for x, y in ((27.6, 33.6), (32.6, 33.6), (31.8, 35.4), (28.4, 35.4)) for z in (48.3, 49)])
    return q


def tint(P, zone, colour, only=None):
    """everything of P inside the zone in another colour"""
    zone.num_tri(); out = []
    for q, c in P:
        if c == 'cut' or only and c not in only:
            out.append((q, c)); continue
        a = q ^ zone; a.num_tri(); b = q - zone; b.num_tri(); out += [(b, c), (a, colour)]
    return out


# ------------------------------------------------------------------ upper arm: silver, with two rams and a clamp; round caps on the joints
def upper_arm(P):
    U = whole(P)
    P = tint(P, bx(14, 31.5, 55.0, 79.0, 10, 32), 'silver', ('dark',))
    sec = lambda y: hull([(x, y + a, z) for x in (12, 34) for z in (8, 34) for a in (-.35, .35)]) - (hull([(x, y + a, z) for x, z in ((16.0, 13.2), (16.0, 29.6), (30.4, 29.6), (30.4, 13.2)) for a in (-1, 1)]))
    P += [(sec(58.6), 'cut'), (sec(76.6), 'cut')]
    # inner side: a sunk bay with a brass ram
    P.append((ch([(x, y, z) for x in (12, 17.4) for y, z in ((61.0, 16.0), (72.0, 16.0), (74.0, 18.0), (74.0, 26.0), (72.0, 28.0), (61.0, 28.0), (59.8, 26.6), (59.8, 17.4))], .1), 'cut'))
    P.append((bx(17.3, 18.4, 59.9, 73.9, 16.1, 27.9) ^ U, 'black'))
    P += I.take(L.ram, (16.9, 60.6, 24.9), (16.9, 73.4, 24.9), 1.55, ('silver', 'bronze', 'bronze'), (1, 0, 0))
    P += I.take(L.ram, (16.9, 73.4, 19.2), (16.9, 60.6, 19.2), 1.35, ('silver', 'steel', 'steel'), (1, 0, 0))
    # front: louvres between the plate above and the elbow
    P.append((slot((23.0, 69.0, 31.4), (0, 0, 1), (0, 1, 0), 9.0, 9.0, (-1.6, 3)), 'cut')); P.append((slot((23.0, 69.0, 31.4), (0, 0, 1), (0, 1, 0), 9.0, 9.0, (-2.6, -1.5)) ^ U, 'black'))
    for k in range(4):
        P.append((slot((23.0, 65.7 + k * 2.2, 31.4), (0, 0, 1), (0, 1, 0), 9.0, 1.2, (-1.7, -.35)) ^ U, 'steelL'))
    return [(q if c == 'cut' else q ^ bx(15.2, 60, -20, 120, 0, 90) if i >= 0 and c in ('bronze',) else q, c) for i, (q, c) in enumerate(P)]


def lower_plate(old):
    """the mudguard's top: the part of it that lies under the hood gets a step, a bolt and louvres; it hangs in front of the robot's upper arm"""
    P = named(old); U = whole(P); w = 46.55
    P.append((bx(34.8, 50.0, 35.3, 36.4, w - .3, 47.5), 'dark'))                       # the rib that runs in the rail on the shoulder: it can't lift off or drop out
    P.append((slot((42.0, 43.6, w), (0, 0, 1), (0, 1, 0), 9.6, 5.0, (-1.3, 3)), 'cut')); P.append((slot((42.0, 43.6, w), (0, 0, 1), (0, 1, 0), 9.6, 5.0, (-2.0, -1.2)) ^ U, 'black'))
    for k in (-1, 0, 1):
        P.append((slot((42.0, 43.6 + k * 1.6, w), (0, 0, 1), (0, 1, 0), 9.6, .85, (-1.4, -.2)) ^ U, 'silver'))
    return P


# ------------------------------------------------------------------ cap: slopes down outwards behind the plate
def cap(old):
    """drawn in the truck (its place under the hood); on the robot it stands CAP_UP higher"""
    P = named(old); U = whole(P)
    line = lambda x: 10.0 + max(0.0, x - 13.0) * .34           # its top edge on the robot
    keep_ = hull([(x, y, z) for x, y in ((0, line(0)), (13, line(13)), (50, line(50)), (50, 60), (0, 60)) for z in (0, 47)])
    Q = [(q ^ keep_, c) for q, c in P if c != 'cut']
    # top face: a long dark intake with bars, silver lip on the front edge
    d = np.array([1, .34, 0]) / np.hypot(1, .34); n = np.array([.34, -1, 0]) / np.hypot(1, .34); o = np.array([29.0, line(29.0), 34.0])
    Q.append((slot(o, n, (0, 0, 1), 22.0, 9.0, (-2.2, 3)), 'cut')); Q.append((slot(o, n, (0, 0, 1), 22.0, 9.0, (-3.2, -2.1)) ^ U, 'black'))
    for k in range(6):
        Q.append((slot(o + d * (k - 2.5) * 3.6, n, (0, 0, 1), 1.3, 9.0, (-2.3, -.3)) ^ U, 'dark'))
    Q.append((hull([(x, line(x) + a, z) for x in (14.0, 42.5) for a, z in ((-.05, 43.0), (2.6, 43.0), (.6, 45.25), (2.6, 45.25))]) ^ keep_ ^ U, 'silver'))
    return Q


# ------------------------------------------------------------------ gauntlet
def cam(c=0.0, a=0.0):
    """a sector on the tank face's barrel with a bump: clicks closed and flared"""
    t = np.radians(np.linspace(120, 236, 14) + a)
    q = hull([(SHX, SHY, z) for z in (19.2 - c, 23.8 + c)] + [(SHX + (3.0 + c) * np.cos(u), SHY + (3.0 + c) * np.sin(u), z) for u in t for z in (19.2 - c, 23.8 + c)])
    u = np.radians(178 + a)
    return q, M.sphere(.5 + (.12 if c else 0), 16).translate([SHX + 3.0 * np.cos(u), SHY + 3.0 * np.sin(u), 21.5])


def tank_face(old):
    q, b = cam(); t = np.radians(np.linspace(0, -FLARE, 6))
    groove = uni(M.sphere(.56, 16).translate([SHX + 1.35 * np.sin(-a) * -1, SHY - 1.35 * np.cos(a), z]) for a in t for z in (16.2,))      # for the old click bump on the hinge's end
    return named(old) + [(groove, 'cut'), (q + b - cyl((SHX, SHY, 0), (SHX, SHY, 60), 1.15, n=40), 'dark')]


def forearm(old):
    P = named(old); U = whole(P)
    P = tint(P, bx(30, 45.2, 110.4, 140, 28.9, 40), 'orange', ('silver',))                       # the rear tank's top: the front of the outer blade
    P = tint(P, bx(16.0, 19.2, 80, 97, 14, 31), 'silver', ('steel', 'dark'))                      # the elbow's round cap
    P.append((hull([(x, 88.0 + a, 22.5 + b) for x in (15, 17.9) for a, b in ((-4.4, -.5), (4.4, -.5), (-4.4, .5), (4.4, .5))]), 'cut'))
    room = uni(cam(.28, a)[0] for a in np.linspace(0, FLARE, 7)) + uni(cam(.28, a)[1] for a in (0, FLARE))
    return [(q if c == 'cut' else q - room, c) for q, c in P]


def cuffed_door(old):
    """the lower door is the inner half of the forearm: silver wrist cuff with bolts, a bay with round studs on the body side. Its outer skin (the truck's side) stays."""
    P = named(old); U = whole(P)
    hidden = bx(10, 32.6, 70, 110, 28, 61) - bx(31.4, 40, 70, 110, 50, 61)
    P = tint(P, hidden ^ bx(10, 40, 70, 81.6, 28, 61), 'silver', ('orange', 'dark', 'black', 'steel'))
    P.append((bx(10, 32.6, 81.4, 82.0, 28, 34.4), 'cut')); P.append((bx(10, 16.7, 81.4, 82.0, 28, 61), 'cut')); P.append((bx(10, 31.0, 81.4, 82.0, 59.2, 61), 'cut'))
    for z in (41.0, 48.0, 55.0):
        P.append((cyl((14, 78.4, z), (16.5, 78.4, z), 1.5, n=30), 'cut')); P.append((cyl((16.05, 78.4, z), (17.2, 78.4, z), 1.25, n=6) ^ bx(16.02, 18, 70, 90, 30, 60), 'steelL'))
    for x in (20.6, 29.4):
        P.append((cyl((x, 78.2, 62), (x, 78.2, 59.4), 1.5, n=30), 'cut')); P.append((cyl((x, 78.2, 59.9), (x, 78.2, 58.8), 1.2, n=6), 'steelL'))
    P.append((ch([(x, y, z) for x in (12, 17.0) for y, z in ((84.4, 40.0), (96.0, 40.0), (98.6, 42.6), (98.6, 53.4), (96.0, 56.0), (84.4, 56.0))], .1), 'cut'))
    P.append((bx(16.95, 17.5, 84.4, 98.6, 40.0, 56.0) ^ U, 'black'))
    for y, z, r in ((88.6, 51.6, 3.1), (88.6, 44.4, 3.1), (95.0, 48.0, 2.5)):
        P.append(((cyl((16.05, y, z), (17.3, y, z), r, n=40, c=.25) - cyl((14, y, z), (16.5, y, z), r - .8, n=40)), 'silver')); P.append((cyl((16.2, y, z), (17.2, y, z), .7, n=6), 'steelL'))
    # the fist stops 1.2 mm earlier than before: its wrist stays in the mouth of the sleeve and can't shift sideways
    P = [(bx(32.32, 33.2, 77.9, 79.4, 51.0, 53.0), 'orange')] + P + [(M.sphere(.7, 16).translate([32.15, 97.6 - FIST, 52.0]), 'cut')]
    return P


def guard_plate(old):
    """the plate on the front of the forearm: a faceted shield that points to the wrist, an amber chevron in it"""
    P = named(old); U = whole(P); z0 = 30.05
    keep_ = [(q, c) for q, c in P if q.bounding_box()[5] > 34.6]
    base = hull([(x, y, z) for z, e in ((35.2, 0), (33.6, 0)) for x, y in ((18.75, 76.3), (30.95, 76.3), (30.95, 94.8), (28.4, 94.8), (22.4, 89.8), (18.75, 89.8))])
    P = keep_ + [(base, 'orange')]
    f = [(18.9, 77.0, 33.7), (30.8, 77.0, 33.7), (30.8, 90.8, 33.7), (24.8, 94.0, 33.7), (18.9, 87.4, 33.7), (20.8, 78.6, 31.0), (29.0, 78.6, 31.0), (29.2, 88.2, 31.5), (25.0, 91.4, 31.5), (21.0, 86.0, 31.6), (25.0, 79.8, 30.05), (25.2, 84.0, 30.6), (25.4, 89.0, 31.25)]
    P.append((ch(f, .3), 'orange'))
    for sgn, x1 in ((-1, 21.8), (1, 28.4)):
        P.append((hull([(x, y + d, z) for x, y in ((25.1, 81.4), (x1, 85.2)) for d in (-.75, .75) for z in (28, 31.5)]), 'cut')); P.append((hull([(x, y + d, z) for x, y in ((25.1, 81.4), (x1, 85.2)) for d in (-.75, .75) for z in (31.4, 32.4)]) ^ hull(f), 'amber'))
    return [(q if c == 'cut' else q ^ (U + bx(18.4, 31.2, 75.9, 95.0, z0, 35.3)), c) for q, c in P]


def hand(old):
    P = named(old); U = whole(P); b = U.bounding_box()
    P = [(q, 'steelL' if c == 'dark' and q.volume() < 26 else c) for q, c in P]
    P.append(((U ^ bx(0, 60, 92.45, 93.35, 0, 90)).translate([0, .5, 0]) - bx(0, 60, 93.55, 99, 0, 90), 'dark'))
    return P


def apply(m):
    old = {n: m.parts[n + '_A'].pieces for n in ('wing', 'fender', 'vent', 'farm', 'shell', 'crown', 'door', 'fplate', 'fist')}

    def put(name, P):
        Q, log = clean(P); m.log[name + '_'] = log
        for suf in 'AB':
            f = (lambda q: q) if suf == 'A' else (lambda q: q.mirror([1, 0, 0]))
            p = m.parts[f'{name}_{suf}']; p.pieces = [(f(q), C[c]) for q, c in Q]; p.solid = f(Q.solid); m.mats[f'{name}_{suf}'] = [c for _, c in Q]
    fx, mv = plate(old['wing'])
    F = named(old['fender'])
    bnd = band(); B = whole([b for b in bnd if b[1] != 'cut'])
    pocket = rail(.35) + uni(B.translate(d) for d in ((.3, 0, 0), (-.3, 0, 0), (0, .3, 0), (0, -.3, 0), (0, 0, .3)))
    sockets = bx(4, 48, 5.5, 34, 46.85, 60)                     # the old plate's bed gear goes
    F = [(q - (cyl((27, 27, 46.95), (27, 27, 60), 6, n=40)), c) for q, c in F]
    weld = slab(-3, 48, -16, -.5, 45.0, 48.0) ^ bx(6.4, 46.6, 12.4, 33, 45, 48) - bx(11.0, 41.2, 0, 26.0, 40, 45.65)
    put('fender', upper_arm(F) + [(weld, 'orange')] + fx + bnd)
    put('wing', [(q if c == 'cut' else q - pocket, c) for q, c in mv])
    put('vent', cap(old['vent'])); put('shell', tank_face(old['shell'])); put('farm', forearm(old['farm']))
    put('crown', lower_plate(old['crown'])); put('door', cuffed_door(old['door'])); put('fplate', guard_plate(old['fplate'])); put('fist', hand(old['fist']))


def strokes(S, kin):
    """the arms' steps: one fold for the shoulder plate instead of lift, turn, press; the tank's face flares instead of folding right back"""
    out = []
    for ph, lab, mv in S:
        if lab.startswith('shoulder plates: lift'):
            out.append((ph, f'shoulder plates: the rear half of each one (the hood\'s side piece) folds {FOLD:.0f} degrees up over the front half; its hidden side is the sloping front of the shoulder, and the silver band under it comes free', [('rot', 'wing_', (*F0, FZ), (*FD, 0), FOLD, None, True)]))
        elif lab.startswith('shoulder plates: turn') or lab.startswith('plate lock:'):
            continue
        elif any(a[1] == 'shell_' for a in mv):
            out.append((ph, f'gauntlets: the silver face of each front tank swings {FLARE:.0f} degrees out on its upright hinge, wide at the elbow, tight at the wrist', [mv[0][:4] + (FLARE,) + tuple(mv[0][5:])]))
        elif any(a[1] == 'fist_' for a in mv):
            out.append((ph, f'fists: each fist slides {FIST:.0f} mm out of the end of the forearm', [('slide', 'fist_', (0, -FIST, 0), None, None, None, True)]))
        else:
            out.append((ph, lab, mv))
    return out


# ------------------------------------------------------------------ a stronger shoulder joint than model H's
def stronger_shoulder(mh):
    """The raised arm hung on 9 mm of a grooved 10 mm shaft and turned on a 6 mm pin: a hand pulled sideways with 10 N would have cracked it. Now: a smooth 11.8 mm shaft that stays 3 mm deeper in
    the body (the side slides 24.2 mm on the shaft and 15 mm along the shoulder pin, together as before), a 9 mm pin, a wider bar and eye.  Changes model H's functions before the build."""
    union, box, SC, WING = mh.union, mh.box, mh.SC, mh.WING
    mh.SH_OUT, mh.SH_TEL, mh.HUB_X, mh.WALL_X, mh.PIN_S, mh.TURN_R = 24.2, 15.0, 5.9, 12.4, 4.5, (14.4, 27.6)
    mh.PIN_R, mh.HIP_DET = 3.0, 4.15                         # the hip pin in the waist: 6 mm, was 4.8; its click bump moves out of the pin's way
    RS, RE, HB = 5.9, 7.2, 4.4                               # radius of the shaft, of the eye; half width of the bar
    SHP, SHT = mh.SHP, mh.SHT
    mcyl = mh.cyl

    def link():
        y, z = SHP
        b = union([mh.bar_x(21.2, 27.0, SHP, SHT, HB), mcyl((24.1, *SHT), 'x', RE, 5.8, 72), mcyl((13.8, y, z), 'x', RS, 26.4, 80), mh.radial_box((0.0, y, z), WING, 0.6, 3.4, 0.0, 8.3, 3.0)])
        b = b - mcyl((24.0, *SHT), 'x', mh.PIN_S + SC, 12.0, 64); n = (np.array(SHP) - SHT) / np.hypot(*(np.array(SHP) - SHT))
        b = b + (mh.joint_arm() - mcyl((24.0, *SHT), 'x', mh.PIN_S + SC, 12.0, 64))
        return [(b, mh.DARK), (M.sphere(0.55, 16).translate([27.0, *(np.array(SHT) + n * mh.CLICK_R)]), mh.GREY_D)] + mh.joint_cover()

    def cut(s):
        y, z = SHP
        c = union([mcyl((20.0, y, z), 'x', RS + SC, 40.4, 80), mh.radial_box((0.0, y, z), WING, -0.1, 27.9, 0.0, 8.6, 3.6), mcyl((26.2, y, z), 'x', 8.6, 3.4, 80),
                   mh.radial_box((0.0, y, z), WING + mh.SH_SWING, 22.0, 25.7, 0.0, 8.6, 3.3), mh.bar_x(20.9, 40.0, SHP, SHT, HB + .35, RE + .4)])
        return c if s > 0 else c.mirror([1, 0, 0])

    def turn():
        wy, wz = SHT; HX_, WX_, TR = mh.HUB_X, mh.WALL_X, mh.TURN_R
        a0 = np.degrees(np.arctan2(SHP[1] - wz, SHP[0] - wy)); a1, a2 = a0 - 16.0, a0 + mh.SH_SWING + 106.0
        n = np.array([np.cos(np.radians(a0)), np.sin(np.radians(a0))]) * mh.CLICK_R
        return union([mh.sector_x((0.0, wy, wz), *TR, a1, a2, 0.0, WX_, 40), mh.sector_x((0.0, wy, wz), 0.0, TR[0] + 0.2, a1, a2, HX_, WX_, 40),
                      mh.bar_x(HX_, 27.4, SHT, SHP, HB + .4), mcyl(((HX_ + 27.4) / 2, wy, wz), 'x', RE + .4, 27.4 - HX_, 72), mcyl((13.7, *SHP), 'x', RS + .4, 27.4, 80), mcyl((27.2, wy + n[0], wz + n[1]), 'x', 0.95, 1.4, 24)] +
                     [M.sphere(0.95, 20).translate([WX_, wy + mh.CLICK_R * np.cos(np.radians(t)), wz + mh.CLICK_R * np.sin(np.radians(t))]) for t in a0 + mh.SH_SWING + np.arange(0, 91, 15)])

    def pins_():
        y, z = SHT; r = mh.PIN_S - .05
        grip = [M.sphere(0.5, 16).translate([20.4, y + r * np.cos(t), z + r * np.sin(t)]) for t in np.radians((70.5, 250.5))]
        return [(union([mcyl((15.7, y, z), 'x', mh.PIN_S, 24.6, 64)] + grip), mh.BLACK)]
    mh.shoulder_link, mh.shoulder_cut, mh.shoulder_turn, mh.arm_pins = link, cut, turn, pins_
