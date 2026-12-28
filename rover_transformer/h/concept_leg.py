"""Free-sculpted concept of the robot's legs and hips, ignoring the truck (shape study only,
not printable parts and not wired into model_h).  Run from this folder:
    PYTHONPATH=../d:../f:. python concept_leg.py out.png
Robot faces -Y, Z up, mm.  Legs are built upright (x = outward from the leg's own centre line)
and then sheared into the stance."""
import sys
import numpy as np
import manifold3d as m3d

M = m3d.Manifold
GREEN = (0.11, 0.27, 0.20); GREEN2 = (0.08, 0.20, 0.155); SILVER = (0.58, 0.59, 0.60)
STEEL = (0.33, 0.35, 0.37); DARK = (0.12, 0.13, 0.145); ORANGE = (0.82, 0.28, 0.06)
AMBER = (0.98, 0.68, 0.10); BRONZE = (0.66, 0.51, 0.23); TYRE = (0.085, 0.09, 0.095)


def hull(pts):
    return M.hull_points([[float(a) for a in p] for p in pts])


def union(ms):
    ms = list(ms)
    out = ms[0]
    for m in ms[1:]:
        out += m
    return out


def inset(poly, k):
    p = np.asarray(poly, float)
    c = p.mean(0)
    v = c - p
    n = np.linalg.norm(v, axis=1, keepdims=True)
    return p + v / n * np.minimum(k, n * 0.6)


def slab(face, poly, surf, t, bev=1.6, peak=0.0):
    """Chiselled armour plate. poly = convex outline in the two in-plane axes, surf(u, v) = depth
    of its bevel line, t = thickness behind it.  face '-y' / '+y' (outline x,z) or '+x' / '-x'
    (outline y,z).  The front is the outline inset by bev; peak raises its middle to a ridge."""
    s = 1 if face[0] == '+' else -1
    ax = 'xyz'.index(face[1])

    def p(u, v, d):
        q = [u, v]
        q.insert(ax, d)
        return q
    pts = []
    for u, v in poly:
        d = surf(u, v)
        pts += [p(u, v, d - s * t), p(u, v, d)]
    for u, v in inset(poly, bev):
        pts.append(p(u, v, surf(u, v) + s * bev * 0.8))
    if peak:
        c = np.mean(poly, axis=0)
        for u, v in inset(poly, bev * 2.6):
            a = np.array([(u + c[0]) / 2, v])
            pts.append(p(a[0], a[1], surf(*a) + s * (bev * 0.8 + peak)))
    return hull(pts)


def interp(z, table):
    zs = [a[0] for a in table]
    return float(np.interp(z, zs, [a[1] for a in table]))


def cylx(x0, x1, y, z, r, n=24):
    return M.cylinder(x1 - x0, r, r, n).rotate([0, 90, 0]).translate([x0, y, z])


def cylz(x, y, z0, z1, r, n=18):
    return M.cylinder(z1 - z0, r, r, n).translate([x, y, z0])


def rod(a, b, r, n=14):
    a, b = np.array(a, float), np.array(b, float)
    d = b - a
    L = np.linalg.norm(d)
    d /= L
    u = np.cross(d, [1, 0, 0] if abs(d[0]) < 0.9 else [0, 1, 0]); u /= np.linalg.norm(u)
    v = np.cross(d, u)
    ring = [u * np.cos(t) + v * np.sin(t) for t in np.linspace(0, 2 * np.pi, n, endpoint=False)]
    return hull([a + r * q for q in ring] + [b + r * q for q in ring])


def piston(P, a, b, r):
    """Closed sculpted ram: sleeve, collar, thinner rod, eyes at both ends."""
    a, b = np.array(a, float), np.array(b, float)
    m = a + (b - a) * 0.55
    P.append((rod(a, m, r), STEEL))
    P.append((rod(m - (b - a) * 0.05, m + (b - a) * 0.04, r * 1.3), BRONZE))
    P.append((rod(m, b, r * 0.62), BRONZE))
    for q in (a, b):
        P.append((cylx(q[0] - r * 1.1, q[0] + r * 1.1, q[1], q[2], r * 1.15), DARK))


def hub(P, centre, r, direction, sides=24, gold=False):
    """Stepped round joint: flange, sunk ring, boss, cap and bolts, facing `direction`."""
    d = np.array(direction, float); d /= np.linalg.norm(d)
    c = np.array(centre, float)
    u = np.cross(d, [0, 0, 1]); u /= np.linalg.norm(u)
    v = np.cross(u, d)

    def disc(r0, a, b, n=sides, bev=0.8):
        pts = []
        for t in np.linspace(0, 2 * np.pi, n, endpoint=False) + np.pi / n:
            w = u * np.cos(t) + v * np.sin(t)
            pts += [c + d * a + w * r0, c + d * (b - bev) + w * r0, c + d * b + w * (r0 - bev)]
        return hull(pts)
    ring = disc(r, -5, 2.4, bev=1.2) - disc(r * 0.74, 0.6, 4, n=sides)
    P.append((ring, STEEL if not gold else BRONZE))
    P.append((disc(r * 0.76, -5, 0.8), DARK))
    P.append((disc(r * 0.55, 0, 2.6) - disc(r * 0.34, 1.4, 4), BRONZE if gold else STEEL))
    P.append((disc(r * 0.24, 0, 3.0), SILVER if gold else DARK))
    for t in np.linspace(0, 2 * np.pi, 6 if r >= 6 else 0, endpoint=False):
        q = c + (u * np.cos(t) + v * np.sin(t)) * r * 0.87 + d * 2.0
        P.append((rod(q, q + d * 1.2, r * 0.065, 8), DARK))


def chain(sections):
    """Faceted limb mass through cross-sections (z, x_in, x_out, y_front, y_back): a twelve-sided
    outline with a front ridge and a back spine."""
    def ring(z, xi, xo, yf, yb):
        w, c = xo - xi, (xo + xi) / 2
        d = yb - yf
        return [(x, y, z) for x, y in (
            (c, yf), (c + w * .30, yf + d * .07), (xo, yf + d * .30), (xo, yf + d * .68),
            (c + w * .30, yb - d * .06), (c + w * .12, yb), (c - w * .12, yb),
            (c - w * .30, yb - d * .06), (xi, yf + d * .68), (xi, yf + d * .30),
            (c - w * .30, yf + d * .07))]
    R = [ring(*s) for s in sections]
    return union(hull(a + b) for a, b in zip(R[:-1], R[1:]))


def tyre(x, y, z, r, w, side=1):
    P = []
    prof = [(-w / 2, r - 3.2), (-w / 2 + 2.4, r - 1.1), (w / 2 - 2.4, r - 1.1), (w / 2, r - 3.2)]
    body = hull([(x + a, y + rr * np.cos(t), z + rr * np.sin(t)) for a, rr in prof
                 for t in np.linspace(0, 2 * np.pi, 36, endpoint=False)])
    hole = cylx(x + w / 2 - 3.5, x + w, y, z, r * 0.56) if side > 0 else cylx(x - w, x - w / 2 + 3.5, y, z, r * 0.56)
    P.append((body - hole, TYRE))
    for i in range(18):
        for j, (a, dt) in enumerate(((-w * 0.24, 0), (w * 0.24, 10))):
            blk = M.cube([w * 0.42, 4.2, 2.4], True).translate([0, 0, r - 0.6])
            blk = blk.rotate([i * 20 + dt, 0, 0]).translate([x + a, y, z])
            P.append((blk, TYRE))
    s = side
    face = x + s * (w / 2 - 3.5)
    def ax(a, b, rr, n=24):
        return cylx(min(a, b), max(a, b), y, z, rr, n)
    P.append((ax(face, face + s * 2.0, r * 0.53) - ax(face + s * 0.6, face + s * 4, r * 0.40), STEEL))
    P.append((ax(face - s, face + s * 1.4, r * 0.22, 10), SILVER))
    P.append((ax(face, face + s * 3.0, r * 0.10, 8), DARK))
    for t in np.linspace(0, 2 * np.pi, 8, endpoint=False):
        P.append((rod((face, y, z), (face + s * 1.0, y + r * 0.45 * np.cos(t), z + r * 0.45 * np.sin(t)), 1.2, 8), STEEL))
    return P


# ---------------------------------------------------------------- shin
# x < 0 is the inner side of the leg, x > 0 the outer side.
YF = [(18, -19), (32, -23), (44, -21), (62, -22), (88, -23), (100, -20), (112, -17), (124, -14)]


def yf(z):
    return interp(z, YF)


def shin():
    P = []
    # dark mechanical core, ribbed where it shows between the plates
    core = chain([(20, -13, 13, -12, 16), (40, -13, 13, -15, 15), (75, -11, 11, -15, 12),
                  (100, -8.5, 8.5, -11, 9), (120, -7, 7, -8, 7)])
    for z in np.arange(30, 118, 5.0):
        core -= M.cube([40, 40, 1.4], True).translate([0, -28, z])
    P.append((core, DARK))

    # calf: dark swelling frame carrying shingled armour tiers, each lapping the one below
    calf = chain([(16, -13, 15, 2, 19), (34, -15, 18, 1, 22), (58, -12, 16, 1, 18),
                  (82, -10, 12, 1, 13), (100, -8, 9, 0, 9), (112, -6, 6, -1, 6)])
    for z in np.arange(24, 100, 5.5):
        calf -= M.cube([60, 30, 1.6], True).translate([0, 34, z])
    P.append((calf, DARK))
    back = lambda z: interp(z, [(8, 27), (24, 30), (42, 31), (60, 27), (80, 21), (96, 15), (108, 10)])
    for z0, z1, wt, wb, c in ((80, 108, 6.5, 10, GREEN), (54, 87, 9, 14, GREEN2), (28, 62, 11, 17, GREEN)):
        for s in (-1, 1):   # split tier: two wings either side of the spine, pointed downward
            poly = [(s * 2.6, z0 + 7), (s * wb * .75, z0), (s * wb, z0 + 10), (s * wt, z1), (s * 2.6, z1 - 2)]
            plate = slab('+y', poly, lambda x, z, z0=z0, z1=z1: back(z) - 2 - abs(x) * .42 + (z1 - z) * .07, 7, 1.8, 0.8)
            P.append((plate, c))
    for z0, w in ((22, 7.5), (44, 6.5), (68, 5), (90, 3.6)):   # spine vertebrae
        P.append((slab('+y', [(-w * .4, z0 - 7), (w * .4, z0 - 7), (w, z0 + 9), (-w, z0 + 9)],
                       lambda x, z: back(z) - 1.5, 9, 1.4, 1.2), STEEL))
        P.append((slab('+y', [(-1.2, z0 - 2), (1.2, z0 - 2), (1.6, z0 + 6), (-1.6, z0 + 6)],
                       lambda x, z: back(z) + 1.4, 3, 0.4), DARK))
    for s in (-1, 1):   # achilles rams down to the heel
        piston(P, (s * 7.5, 25, 48), (s * 9, 24, 8), 2.6)
    P.append((slab('+y', [(-13, 14), (13, 14), (10, 30), (-10, 30)], lambda x, z: back(z), 9, 2.4, 1.0), STEEL))

    # flanks: great chiselled green wings, narrow at the top, flaring past the ankle
    for s, k in ((1, 1.0), (-1, 0.86)):
        def side(y, z, s=s, k=k):
            return s * k * interp(z, [(20, 22), (36, 25.5), (55, 22.5), (78, 18), (96, 13), (112, 9.5)])
        fc = '+x' if s > 0 else '-x'
        P.append((slab(fc, [(-12, 66), (0, 60), (10, 92), (-3, 106), (-12, 96)], side, 8, 2.0, 0.8), GREEN))
        P.append((slab(fc, [(-6, 44), (10, 38), (17, 72), (7, 84), (-4, 66)],
                       lambda y, z, side=side, s=s: side(y, z) + s * 1.6, 9, 2.2, 0.6), GREEN))
        P.append((slab(fc, [(-16, 30), (-2, 22), (6, 46), (-7, 62), (-17, 50)],
                       lambda y, z, side=side, s=s: side(y, z) - s * 0.8, 9, 2.4, 1.0), GREEN2))
        P.append((slab(fc, [(2, 18), (24, 20), (22, 40), (8, 44)],
                       lambda y, z, side=side, s=s: side(y, z) - s * 1.0, 9, 2.2, 0.8), GREEN))
        # forward-facing edge of the flare: the wing seen from the front
        P.append((slab('-y', [(s * 9 * k, 56), (s * 18 * k, 48), (s * 21 * k, 58), (s * 14 * k, 86), (s * 8 * k, 92)],
                       lambda x, z: yf(z) + 6 + abs(x) * .22, 8, 2.0), GREEN))
        P.append((slab('-y', [(s * 12 * k, 36), (s * 22 * k, 44), (s * 24 * k, 52), (s * 18 * k, 64), (s * 11 * k, 54)],
                       lambda x, z: yf(z) + 10 + abs(x) * .15, 7, 1.8), GREEN2))

    # angular shoulders under the knee
    for s, k in ((1, 1.0), (-1, 0.9)):
        P.append((slab('-y', [(s * 8, 84), (s * 16 * k, 88), (s * 19 * k, 99), (s * 14 * k, 107), (s * 7, 98)],
                       lambda x, z: yf(z) + 1.5 + abs(x) * .28, 9, 2.2, 0.8), GREEN))
        P.append((slab('-y', [(s * 10, 93), (s * 15 * k, 96), (s * 15 * k, 101), (s * 11, 99)],
                       lambda x, z: yf(z) - 1.2 + abs(x) * .28, 3, 0.5), DARK))

    for s, k in ((1, 1.0), (-1, 0.9)):   # silver rim running from the knee down the flank
        P.append((slab('-y', [(s * 14 * k, 107), (s * 19.8 * k, 99), (s * 18 * k, 90), (s * 16.4 * k, 98), (s * 12.5 * k, 104)],
                       lambda x, z: yf(z) - 0.6 + abs(x) * .28, 5, 0.8), SILVER))
        P.append((slab('-y', [(s * 15 * k, 88), (s * 19.5 * k, 89), (s * 15 * k, 68), (s * 10, 66)],
                       lambda x, z: yf(z) - 0.4 + abs(x) * .24, 7, 0.9), SILVER))

    # panel gaps: slanted cuts that split the green masses into separate plates
    cuts = []
    for s in (-1, 1):
        for (y0, z0, ang) in ((0, 52, 34), (6, 76, -28)):
            cuts.append(M.cube([20, 60, 1.3], True).rotate([ang, 0, 0]).translate([s * 24, y0, z0]))
        cuts.append(M.cube([1.3, 60, 26], True).rotate([0, s * 24, 0]).translate([s * 14, -20, 38]))
    bay = hull([(x, y, z) for x, z in ((-40, 40), (-13, 46), (-11, 76), (-40, 84)) for y in (-40, -1)])
    gaps = union(cuts) + bay
    P = [(m - gaps, c) if c in (GREEN, GREEN2) else (m, c) for m, c in P]
    P.append((slab('-x', [(-14, 44), (-2, 44), (-3, 80), (-12, 76)], lambda y, z: -10, 4, 0.8), DARK))
    for z in (50, 62, 74):
        P.append((cylx(-14, -9, -6, z, 3.4), STEEL))

    # knee collar: green V lip with a silver rim, and the raised cap with its recess
    for s in (-1, 1):
        P.append((slab('-y', [(s * 2, 90), (s * 14, 103), (s * 13, 112), (s * 8, 110), (s * 1.5, 99)],
                       lambda x, z: yf(z) - 1.0 + abs(x) * .35, 7, 1.4), SILVER))
        P.append((slab('-y', [(s * .5, 85), (s * 10, 91), (s * 15, 103), (s * 9, 99), (s * .5, 93)],
                       lambda x, z: yf(z) + 1.0 + abs(x) * .3, 8, 1.6), GREEN))
    cap = slab('-y', [(-6.5, 100), (6.5, 100), (8, 121), (4, 126), (-5, 126), (-8, 121)],
               lambda x, z: yf(z) - 0.5 + abs(x) * .2, 9, 2.0, 0.8)
    well = hull([(x, y, z) for x, z in ((-2.6, 104), (2.6, 104), (3.6, 118), (-3.6, 118)) for y in (-26, -14.5)])
    P.append((cap - well, GREEN))
    piston(P, (0, -13.5, 103), (0, -12.5, 119), 1.8)

    # front spine: silver grille frame, slats, ankle block
    front = lambda x, z: yf(z) - 3.0 + abs(x) * .18
    frame = union([slab('-y', [(-9.5, 82), (9.5, 82), (7, 93), (-7, 93)], front, 8, 1.6, 0.6),
                   slab('-y', [(-9.5, 48), (-5.4, 48), (-5.4, 84), (-9.5, 84)], front, 8, 1.2),
                   slab('-y', [(5.4, 48), (9.5, 48), (9.5, 84), (5.4, 84)], front, 8, 1.2),
                   slab('-y', [(-9.5, 42), (9.5, 42), (9.5, 51), (-9.5, 51)], front, 8, 1.4)])
    frame -= slab('-y', [(-3.5, 84.5), (3.5, 84.5), (2.6, 88.5), (-2.6, 88.5)], lambda x, z: -40, -28, 0.3)
    P.append((frame, SILVER))
    P.append((slab('-y', [(-6, 50), (6, 50), (6, 83), (-6, 83)], lambda x, z: front(0, z) + 3.6, 3, 0.3), DARK))
    for z in np.arange(53, 81, 4.4):
        P.append((slab('-y', [(-5.6, z), (5.6, z), (5.6, z + 2.4), (-5.6, z + 2.4)],
                       lambda x, zz, z=z: front(0, zz) + 1.6 - (zz - z) * .5, 3, 0.5), STEEL))
    block = slab('-y', [(-11, 29), (-7, 26), (7, 26), (11, 29), (10, 43), (-10, 43)],
                 lambda x, z: yf(z) - 3.5 + abs(x) * .2, 12, 2.2, 0.8)
    block -= M.cube([8, 8, 3], True).translate([0, -27, 36])
    P.append((block, SILVER))

    # orange pointed guards either side of the grille
    for s in (-1, 1):
        P.append((slab('-y', [(s * 10, 33), (s * 16.5, 38), (s * 17.5, 53), (s * 12, 67), (s * 9.8, 58)],
                       lambda x, z: yf(z) - 1.6 + (abs(x) - 10) * .55, 6, 1.6, 1.0), ORANGE))
    # inner side: rams; outer side: amber canister
    piston(P, (-16, -12, 36), (-13.5, -11, 82), 3.0)
    piston(P, (-15, -4, 40), (-12, -4, 86), 1.9)
    P.append((rod((-17, -8, 42), (-14, -2, 80), 1.0), BRONZE))
    piston(P, (-20, -5, 34), (-16.5, -5, 72), 2.4)
    piston(P, (16, -14, 34), (14, -12, 60), 2.0)
    can = union([cylz(15, -15, 62, 78, 3.6), cylz(15, -15, 78, 81, 2.4), cylz(15, -15, 59, 62, 2.4)])
    P.append((can, AMBER))
    for z in (63, 74):
        P.append((cylz(15, -15, z, z + 2.4, 4.2), STEEL))
    piston(P, (-6, 9, 92), (-12, 14, 40), 2.2)
    piston(P, (6, 9, 92), (13, 16, 40), 2.2)

    # knee: axle drum with a gold-ringed disc each side
    P.append((cylx(-9, 9, -2, 119, 8.5), DARK))
    for x in (-6, -2, 2, 6):
        P.append((cylx(x - 1.2, x + 1.2, -2, 119, 9.6), STEEL))
    hub(P, (-11.5, -3, 118), 9, (-0.75, -0.65, 0))
    hub(P, (-13.6, -5, 118), 4.2, (-0.75, -0.65, 0), gold=True)
    hub(P, (10.5, -2, 119), 7, (1, -0.15, 0))

    # ankle: the big octagonal hub, inner side, turned to the front
    hub(P, (-20.5, -14, 27), 17, (-0.55, -0.83, 0), sides=8)
    hub(P, (22, 2, 24), 9, (1, -0.2, 0), sides=8)
    return P


def foot():
    P = []
    ankle = chain([(10, -15, 15, -20, 20), (22, -14, 14, -19, 18), (34, -9, 9, -14, 10)])
    P.append((ankle, DARK))
    # silver-steel instep dome running down to the toes
    dome = hull([(x, y, z) for x, y, z in (
        (-8, -16, 34), (8, -16, 34), (-12, -22, 27), (12, -22, 27), (-13, -30, 17), (13, -30, 17),
        (-8, -38, 8), (8, -38, 8), (-15, -14, 14), (15, -14, 14), (0, -29, 26), (0, -42, 10),
        (-11, -30, 5), (11, -30, 5), (-14, -10, 24), (14, -10, 24))])
    P.append((dome, STEEL))
    for s in (-1, 1):
        P.append((slab('+x' if s > 0 else '-x', [(-24, 8), (-4, 4), (4, 26), (-14, 30)],
                       lambda y, z, s=s: s * (17.5 - (z - 8) * .28), 6, 2.0, 0.8), GREEN))
    # claw toes: knuckle drum, humped upper claw, pointed tip, sole pad
    def toe(root, ang, length, wid):
        parts = []
        u = np.array([np.sin(ang), -np.cos(ang), 0.0])
        v = np.array([np.cos(ang), np.sin(ang), 0.0])
        o = np.array(root, float)

        def pt(l, s, z):
            return o + u * l + v * s + np.array([0, 0, z])

        def seg(a, b):
            return hull([pt(l, s * k, z) for l, hw, lo, hi in (a, b)
                         for s in (-1, 1) for k, z in ((hw, lo + 1.2), (hw * .55, hi), (hw * .8, lo))])
        parts.append((seg((0, wid * .50, 4, 13), (length * .34, wid * .46, 6, 17)), ORANGE))
        parts.append((seg((length * .34, wid * .40, 5, 16), (length * .62, wid * .36, 2, 9)), SILVER))
        parts.append((seg((length * .66, wid * .48, 0, 9.5), (length, wid * .20, 0, 3.2)), ORANGE))
        parts.append((rod(pt(length * .65, -wid * .55, 4.6), pt(length * .65, wid * .55, 4.6), 4.0, 16), ORANGE))
        parts.append((rod(pt(length * .65, -wid * .62, 4.6), pt(length * .65, wid * .62, 4.6), 1.8, 10), STEEL))
        parts.append((hull([pt(l, s * wid * .3, z) for l in (-1, length * .6) for s in (-1, 1) for z in (0, 5)]), DARK))
        return parts
    P += toe((-10, -23, 0), np.radians(-26), 34, 13.5)
    P += toe((9, -24, 0), np.radians(14), 36, 14)
    P += toe((16, -8, 0), np.radians(72), 26, 11)
    for s in (-1, 1):   # raised orange instep plates
        P.append((hull([(s * 2, -18, 33), (s * 9, -17, 31), (s * 3, -34, 21), (s * 12, -30, 18),
                        (s * 2, -18, 28), (s * 9, -17, 26), (s * 3, -32, 17), (s * 11, -28, 14), (s * 6, -28, 26.5)]), ORANGE))
    # heel: two angled steel blocks and toe-side chocks
    for x, y, w, h, c in ((-11, 24, 9, 17, STEEL), (10, 25, 9, 19, STEEL), (-18, 3, 6, 11, STEEL),
                          (19, 7, 6, 12, STEEL), (0, 31, 7, 12, DARK)):
        P.append((hull([(x + sx * w, y + sy * w * .9, 0) for sx in (-1, 1) for sy in (-1, 1)] +
                       [(x + sx * w * .55, y + sy * w * .5 - 2, h) for sx in (-1, 1) for sy in (-1, 1)]), c))
        P.append((rod((x, y - 2, h - 3), (x * .6, y * .3, h + 8), 2.4), DARK))
    return P


# ---------------------------------------------------------------- thigh
def thigh():
    P = []
    core = chain([(116, -7, 7, -8, 8), (138, -10, 10, -10, 10), (168, -7, 7, -7, 7)])
    for z in np.arange(120, 166, 4.2):
        core -= M.cube([50, 50, 1.4], True).translate([0, -25, z])
    P.append((core, DARK))
    # front armour: one long plate from hip to knee, broad and proud low down, ridge to outside
    front = lambda x, z: interp(z, [(126, -14.5), (137, -18.5), (150, -17), (170, -10.5)]) + abs(x - 7) * .28
    plate = slab('-y', [(-1, 141), (4, 128), (13, 127), (19, 139), (15, 160), (9, 172), (0, 169)],
                 front, 8, 2.4, 1.4)
    plate -= hull([(x, y, z) for x, z in ((9, 142), (13, 143), (11.6, 156), (8.6, 155)) for y in (-30, -14)])
    plate -= M.cube([60, 60, 1.1], True).rotate([0, 24, 0]).translate([8, 0, 137])
    P.append((plate, SILVER))
    for z in (146, 149, 152):
        P.append((slab('-y', [(9, z), (12.4, z), (12.4, z + 1.3), (9, z + 1.3)], lambda x, z: -15, 3, 0.3), DARK))
    P.append((slab('+x', [(-13, 140), (-4, 127), (8, 130), (9, 152), (-3, 170), (-9, 164)],
                   lambda y, z: interp(z, [(127, 14.5), (139, 18), (152, 16.5), (170, 10)]), 9, 2.4, 0.8), SILVER))
    # knee yoke: a V cradle wrapping the lower thigh from inner side to outer
    for poly in ([(-14, 133), (-8, 126), (2, 124), (3, 132), (-9, 141)],
                 [(2, 124), (11, 125), (17, 133), (12, 136), (3, 132)]):
        P.append((slab('-y', poly, lambda x, z: -17.5 + abs(x - 2) * .3, 11, 1.8, 0.6), SILVER))
    P.append((slab('-x', [(-11, 127), (5, 126), (7, 140), (-6, 143)],
                   lambda y, z: -13.5, 7, 1.8), STEEL))
    # back of the thigh: split hamstring plates, a sunk spine and two rams
    back = lambda x, z: interp(z, [(126, 10), (140, 17), (152, 15.5), (168, 9.5)]) - abs(x) * .3
    for sg in (-1, 1):
        P.append((slab('+y', [(sg * 2, 134), (sg * 8, 126), (sg * 13, 141), (sg * 9, 164), (sg * 2.5, 158)],
                       back, 9, 2.2, 1.4), SILVER if sg > 0 else STEEL))
        P.append((slab('+y', [(sg * 3.5, 140), (sg * 6, 137), (sg * 7, 152), (sg * 4, 153)],
                       lambda x, z: back(x, z) + 2.6, 3, 0.8), DARK))
    piston(P, (0, 11, 127), (0, 9, 166), 2.4)
    P.append((slab('+y', [(-10, 127), (0, 122), (10, 127), (7, 135), (-7, 135)], back, 8, 1.8, 0.8), STEEL))
    for z, r in ((163, 3.4), (156.5, 2.6)):
        hub(P, (7.5, -14.5 - (163 - z) * .5, z), r, (0.2, -1, 0.1))
    piston(P, (-6, -10, 141), (-2.5, -8, 167), 2.6)
    piston(P, (-11.5, -3, 139), (-7, -4, 167), 1.9)
    P.append((rod((-9.5, -9, 142), (-5, -9, 163), 1.2), STEEL))
    P.append((cylx(-9, 9, 0, 170, 6.5), DARK))
    hub(P, (9.5, 0, 170), 6, (1, -0.2, 0))
    return P


# ---------------------------------------------------------------- hips
HIPX = 19.0


def hips():
    P = []
    pelvis = chain([(170, -13, 13, -8, 10), (182, -20, 20, -11, 12), (192, -16, 16, -10, 11), (200, -10, 10, -8, 9)])
    P.append((pelvis, DARK))
    P.append((cylz(0, 0, 180, 202, 5.5), DARK))
    for x in (-1, 1):   # round hip joints showing beside the codpiece
        hub(P, (x * 17, -10, 172), 8, (x * 0.35, -1, -0.1))
    # codpiece: deep pointed silver keel with a sunk loop and a chin plate
    cod = hull([(x, y, z) for x, y, z in (
        (-9, -15, 191), (9, -15, 191), (-9.5, -19, 185), (9.5, -19, 185), (-8, -21, 170), (8, -21, 170),
        (-4, -18, 160), (4, -18, 160), (0, -23, 174), (0, -20, 163), (-6, -6, 193), (6, -6, 193),
        (-7, -6, 168), (7, -6, 168), (0, -8, 155))])
    loop = hull([(x, y, z) for x, z in ((-3, 176), (3, 176), (4.2, 184), (2.5, 188), (-2.5, 188), (-4.2, 184)) for y in (-30, -18.5)])
    P.append((cod - loop, SILVER))
    P.append((slab('-y', [(-1.6, 177.5), (1.6, 177.5), (2.2, 185), (-2.2, 185)], lambda x, z: -19.5, 3, 0.7), STEEL))
    P.append((slab('-y', [(-4, 164), (4, 164), (5, 171), (-5, 171)], lambda x, z: -22 + (171 - z) * .35, 4, 1.2, 0.8), STEEL))
    for s in (-1, 1):
        # hip blocks with recess and twin bolts
        blk = slab('-y', [(s * 9, 176), (s * 21, 178), (s * 24, 190), (s * 19, 195), (s * 9, 192)],
                   lambda x, z: -15 + (abs(x) - 9) * .25, 8, 2.0, 0.8)
        blk -= M.cube([7, 8, 3.2], True).translate([s * 15, -19, 182])
        P.append((blk, SILVER))
        P.append((slab('-y', [(s * 12, 181), (s * 18, 181), (s * 18, 183), (s * 12, 183)], lambda x, z: -13.6, 3, 0.3), DARK))
        hub(P, (s * 20, -14.5, 188), 2.6, (s * .2, -1, 0))
        piston(P, (s * 7, -9, 168), (s * 17, -7, 180), 1.8)
        # skirts: two layered green blades each side, curving down and out, with a silver rim
        fc = '+x' if s > 0 else '-x'
        blade1 = [(s * 22, 196), (s * 31, 192), (s * 40, 172), (s * 41, 150), (s * 33, 160), (s * 25, 178)]
        P.append((slab('-y', blade1, lambda x, z: -13 + (abs(x) - 22) * .55, 6, 2.0, 1.2), GREEN))
        blade2 = [(s * 19, 195), (s * 27, 196), (s * 34, 178), (s * 30, 165), (s * 24, 180)]
        P.append((slab('-y', blade2, lambda x, z: -17 + (abs(x) - 19) * .5, 4, 1.4), GREEN2))
        P.append((slab('-y', [(s * 29, 193), (s * 33, 191), (s * 42, 170), (s * 42.5, 157), (s * 39, 168)],
                       lambda x, z: -11 + (abs(x) - 22) * .55, 5, 0.9), SILVER))
        P.append((slab(fc, [(-7, 196), (8, 195), (13, 168), (3, 146), (-6, 170)],
                       lambda y, z, s=s: s * interp(z, [(146, 41), (170, 38), (196, 26)]), 4, 1.8, 0.8), GREEN))
        P.append((slab(fc, [(-2, 190), (10, 189), (11, 176), (2, 168)],
                       lambda y, z, s=s: s * interp(z, [(146, 43), (170, 40.5), (196, 28.5)]), 3, 1.0), GREEN2))
        P.append((rod((s * 18, 0, 188), (s * 33, 0, 178), 2.6), DARK))
        # back skirt plates with amber lamps
        P.append((slab('+y', [(s * 3, 196), (s * 20, 197), (s * 24, 172), (s * 12, 158), (s * 5, 170)],
                       lambda x, z: 12 + (196 - z) * .16, 5, 2.0, 1.0), GREEN))
        P.append((slab('+y', [(s * 9, 186), (s * 17, 188), (s * 17, 183), (s * 9, 182)],
                       lambda x, z: 15.5 + (196 - z) * .16, 3, 0.6), AMBER))
    P.append((slab('+y', [(-5, 160), (5, 160), (7, 192), (-7, 192)], lambda x, z: 14, 6, 2.0, 1.0), STEEL))
    # waist stack, chrome pipe bar
    P.append((chain([(196, -12, 12, -9, 9), (204, -9, 9, -8, 8), (210, -13, 13, -10, 10)]), DARK))
    for z in (200, 206):
        P.append((cylz(0, 0, z, z + 3, 11.5, 20), STEEL))
    P.append((cylx(-18, 18, -15, 199, 2.6), SILVER))
    for s in (-1, 1):
        P.append((cylx(s * 16 - 2, s * 16 + 2, -15, 199, 3.8), STEEL))
        P.append((rod((s * 16, -15, 199), (s * 7, -5, 206), 2.0), SILVER))
    return P


def whole_leg():
    """One upright leg (x>0 outward), sheared into the stance, wheels added."""
    def stance(x_of_z):
        return lambda p: [p[0] + x_of_z(p[2]), p[1], p[2]]
    low, up = shin() + foot(), thigh()
    KX = 30.0
    AX = 38.0
    out = []
    for m, c in low:
        out.append((m.warp(stance(lambda z: float(np.interp(z, [25, 119], [AX, KX])))), c))
    for m, c in up:
        out.append((m.warp(stance(lambda z: float(np.interp(z, [119, 170], [KX, HIPX])))), c))
    # outboard wheels, tucked behind the shin, with their stub arms
    for x, y, z in ((60, 14, 96), (65, 17, 50)):
        out += tyre(x, y, z, 22, 17)
        out.append((rod((x - 6, y, z), (x - 24, y - 6, z), 4.5), DARK))
        out.append((rod((x - 10, y, z), (x - 22, y - 8, z + 14), 2.4), STEEL))
    return out


def mirror(parts):
    return [(m.mirror([1, 0, 0]), c) for m, c in parts]


def build():
    leg = whole_leg()
    return leg + mirror(leg) + hips()


# ---------------------------------------------------------------- render
def scene(parts):
    import trimesh
    from trimesh.ray.ray_pyembree import RayMeshIntersector
    V, F, C, off = [], [], [], 0
    for m, c in parts:
        mm = m.to_mesh()
        v, f = np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts)
        if not len(f):
            continue
        V.append(v); F.append(f + off); off += len(v)
        C.append(np.tile(np.array(c, np.float32), (len(f), 1)))
    t = trimesh.Trimesh(np.vstack(V), np.vstack(F), process=False)
    return t, np.vstack(C), RayMeshIntersector(t)


def main(out):
    import os
    sys.path.insert(0, os.environ.get('RV', '.'))
    from rv import shot
    from PIL import Image, ImageDraw
    sc = scene(build())
    views = [('front', 0, 6), ('three-quarter', -32, 10), ('side', 90, 4), ('back', 180, 8)]
    ims = [shot(sc, az, el, (0, 0, 111), 200, px=900, aspect=1.22, ao=10) for _, az, el in views]
    for n, az, el in (('hips front', 0, 8), ('hips three-quarter', -35, 14)):
        views.append((n, az, el))
        ims.append(shot(sc, az, el, (0, 0, 171), 105, px=900, aspect=1.22, ao=10))
    W = Image.new('RGB', (1800, 3294), (236, 241, 239))
    for i, ((n, _, _), im) in enumerate(zip(views, ims)):
        W.paste(im, ((i % 2) * 900, (i // 2) * 1098))
        ImageDraw.Draw(W).text(((i % 2) * 900 + 14, (i // 2) * 1098 + 12), n, fill=(0, 0, 0))
    W.save(out, quality=92)


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'renders/concept_leg.jpg')
