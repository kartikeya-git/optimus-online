"""Lower leg sculpted to match the reference picture (shape study: no truck limits, not wired into model_h).
Canonical upright leg: x = outward (wheel side), -y = front, z up, mm, knee axis at z 113.
    python leg_exact.py out.npz      (then render with render_leg.py)"""
import sys
import numpy as np
import manifold3d as m3d
from scipy.spatial import ConvexHull, HalfspaceIntersection
from scipy.interpolate import PchipInterpolator

M = m3d.Manifold
KZ = 113.0
LEAN = 11.0      # the leg stands feet-out
SPH = np.array([(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) != (0, 0, 0)], float)
SPH /= np.linalg.norm(SPH, axis=1, keepdims=True)
PARTS = []


def add(m, mat):
    PARTS.append((m, mat))
    return m


def hull(p):
    return M.hull_points([[float(a) for a in q] for q in p])


def uni(ms):
    out = M()
    for m in ms:
        out += m
    return out


def inset_pts(p, k):
    """vertices of the convex hull of p moved in by k on every face"""
    p = np.asarray(p, float)
    h = ConvexHull(p)
    eq = h.equations.copy()
    eq[:, 3] += k
    c = p[h.vertices].mean(0)
    for t in (c, p.mean(0)):
        if (eq[:, :3] @ t + eq[:, 3] < -1e-6).all():
            return np.unique(np.round(HalfspaceIntersection(eq, t).intersections, 5), axis=0)
    return c + (p[h.vertices] - c) * 0.8


def ch(p, b=0.6):
    """hull with softened, chamfered edges"""
    q = inset_pts(p, b)
    return hull(np.concatenate([q + s * b for s in SPH]))


def cutline(p, o, n, w=0.45, d=0.5):
    """panel seam: a groove of width w, depth d round the hull of p in the plane (o, n)"""
    n = np.array(n, float); n /= np.linalg.norm(n)
    a = np.cross(n, [0, 0, 1] if abs(n[2]) < .9 else [1, 0, 0]); a /= np.linalg.norm(a); b = np.cross(n, a)
    o = np.array(o, float)
    s = hull([o + n * i * w / 2 + a * j * 90 + b * k * 90 for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)])
    return s - hull(inset_pts(p, d))


def cyl(a, b, r, r2=None, n=40, c=0.0):
    """solid from a to b, radius r to r2, end chamfer c"""
    a, b = np.array(a, float), np.array(b, float)
    r2 = r if r2 is None else r2
    d = b - a; L = np.linalg.norm(d); d /= L
    u = np.cross(d, [0, 0, 1] if abs(d[2]) < .9 else [0, 1, 0]); u /= np.linalg.norm(u); v = np.cross(d, u)
    P = []
    for t in np.arange(n) * 2 * np.pi / n + np.pi / n:
        w = u * np.cos(t) + v * np.sin(t)
        if c:
            P += [a + w * (r - c), a + d * c + w * r, b - d * c + w * r2, b + w * (r2 - c)]
        else:
            P += [a + w * r, b + w * r2]
    return hull(P)


def tube(pts, r, n=16):
    return uni(hull(np.concatenate([p + SPH * r, q + SPH * r])) for p, q in zip(np.array(pts[:-1], float), np.array(pts[1:], float)))


def sx(p, s):
    return [(s * a[0], a[1], a[2]) for a in p]


def lerp(a, b, t):
    return np.array(a, float) * (1 - t) + np.array(b, float) * t


# ------------------------------------------------------------------ spine: yoke, grille, ankle plate
def spine():
    # yoke base
    base = [(s * x, y, z) for s in (-1, 1) for x, y, z in (
        (8.6, -20.5, 95.5), (9.6, -17, 95.5), (8.9, -23.2, 91.5), (10.4, -17, 90), (7.0, -22.0, 84.2), (8.2, -15, 84.0),
        (8.0, -10, 95), (8.0, -10, 85))]
    b = ch(base, .7)
    b -= hull([(s * x, y, z) for s in (-1, 1) for x, y, z in ((3.0, -26, 86.3), (3.5, -26, 89.9), (3.0, -21.4, 86.3), (3.5, -21.4, 89.9))])
    add(b, 'silver')
    add(ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((2.5, -21.9, 86.7), (3.0, -22.3, 89.5), (2.5, -19, 86.7), (3.0, -19, 89.5))], .25), 'steel')
    for s in (-1, 1):
        # prong: leans back and out, broad outer chamfer, slanted tip
        A = [(8.6, -9.0, 118.0), (12.2, -7.5, 114.5), (13.4, -3.0, 113.0), (9.2, -3.5, 117.5)]
        B = [(8.2, -17.5, 106.0), (11.6, -16.6, 104.5), (14.0, -10.0, 102.5), (8.8, -9, 105)]
        C = [(4.6, -22.6, 95.2), (8.7, -22.8, 92.6), (11.2, -16.0, 91.0), (6.0, -14, 95)]
        p = ch(sx(A + B, s), .55) + ch(sx(B + C, s), .55)
        add(p, 'silver')
        # dark liner plate behind the prong
        add(ch(sx([(9.6, -6, 115), (13.6, -1, 111), (9.4, -13, 103), (14.4, -6, 99), (7, -13, 92), (11.6, -10, 88), (8.6, 0, 100), (12, 1, 100)], s), .4), 'dark')
    # grille block
    g = [(s * x, y, z) for s in (-1, 1) for x, y, z in (
        (5.9, -20.6, 82.4), (7.6, -18.4, 82.8), (7.6, -11, 82.8), (5.1, -17.6, 57.6), (6.7, -15.4, 57.2), (6.7, -9, 57.2))]
    G = ch(g, .7)
    fr = lambda z: -20.6 + (82.4 - z) * 3.0 / 24.8
    rec = [(s * x, fr(z) + d, z) for s in (-1, 1) for d in (-3, 3.0) for x, z in ((5.35, 78.4), (4.75, 59.6))]
    G -= hull(rec)
    G -= hull([(s * 2.7, fr(z) + d, z) for s in (-1, 1) for d in (-2, .5) for z in (79.4, 81.6)])
    add(G, 'silver')
    add(ch([(s * 2.35, fr(z) + d, z) for s in (-1, 1) for d in (.15, 2) for z in (79.7, 81.3)], .15), 'steel')
    add(hull([(s * 5.4, fr(z) + d, z) for s in (-1, 1) for d in (2.7, 5) for z in (59.2, 78.8)]), 'black')
    N = 10
    for i in range(N):
        z = 61.0 + i * (77.4 - 61.0) / (N - 1)
        w = np.interp(z, [60, 78.2], [4.95, 5.5])
        add(ch([(s * w, fr(z) + y, z + h) for s in (-1, 1) for y, h in ((.35, .1), (.35, -.55), (2.9, .95), (2.9, .3))], .18), 'steelL')
    # ankle plate: flat face, swept side facets that run down into two legs, notch between them
    a = [(s * x, y, z) for s in (-1, 1) for x, y, z in (
        (6.2, -17.4, 57.4), (7.8, -15.4, 57.4), (7.4, -23.4, 46.0), (12.4, -20.4, 41.6), (14.6, -14.6, 36.4), (13.6, -20.8, 36.0),
        (10.2, -11, 50), (8, -8, 56), (11.5, -9, 40))]
    A = ch(a, .7)
    A -= hull([(s * x, y, z) for s in (-1, 1) for x, y, z in ((11.4, -30, 34), (8.4, -30, 43.0), (11.4, -12, 34), (8.4, -12, 45))])
    fa = lambda z: -17.4 - (57.4 - z) * 5.6 / 12.0
    A -= hull([(s * 3.9, fa(z) + d, z) for s in (-1, 1) for d in (-2.5, .75) for z in (48.6, 51.8)])
    add(A, 'silver')
    add(ch([(s * 3.45, fa(z) + d, z) for s in (-1, 1) for d in (.2, 2.5) for z in (49.0, 51.4)], .2), 'steel')
    add(ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((8.4, -20.4, 43.8), (11.2, -18.0, 37.2), (8.2, -12, 45.5), (11.2, -11, 37))], .4), 'black')
    # narrow dark-green cheeks either side of the grille, stepped
    for s in (-1, 1):
        add(ch(sx([(6.8, -16.6, 84), (9.6, -13, 84), (9.9, -6, 84), (6.4, -13.6, 58), (9.4, -11, 58), (9.6, -5, 58), (6, -6, 84), (6, -5, 58)], s), .5), 'green')
        add(ch(sx([(7.4, -15.7, 72), (10.6, -12.2, 71.4), (10.8, -7, 71.4), (7.2, -15.0, 63), (10.3, -11.4, 63.6), (10.6, -7, 63.6)], s), .45), 'green')


# ------------------------------------------------------------------ knee machinery
def knee():
    z = KZ
    for x0, x1, r, mat in ((-10, 10, 6.8, 'black'), (-9.2, -6.0, 9.2, 'steel'), (-5.2, -3.0, 8.4, 'steel'), (3.0, 5.2, 8.4, 'steel'),
                           (6.0, 9.2, 9.2, 'steel'), (-2.4, 2.4, 7.6, 'dark')):
        add(cyl((x0, 0, z), (x1, 0, z), r, c=.5), mat)
    for x in (-7.6, 7.6):
        r = cyl((x - .5, 0, z), (x + .5, 0, z), 9.8, c=.2)
        add(r, 'silver')
    # big inner disc: conical bronze ring, sunk steel face, eye
    add(ch([(sg * x, y, zz) for sg in (-1, 1) for x, y, zz in ((8.4, -6.5, 115), (8.4, 6.5, 115), (8.6, -9.5, 127), (8.6, 8, 127))], .6), 'dark')
    def disc(sgn, x0, r, mat):
        d = np.array([sgn, -.16 if sgn < 0 else -.1, 0.0]); d /= np.linalg.norm(d)
        c = np.array([sgn * x0, 0, z])
        o = cyl(c, c + d * 3.2, r * .96, r, 56, .3) + cyl(c + d * 3.2, c + d * 5.6, r, r * .74, 56)
        o -= cyl(c + d * 4.2, c + d * 9, r * .66, r * .74, 56)
        add(o, mat)
        f = cyl(c + d * 1, c + d * 4.7, r * .62, n=56, c=.3) - cyl(c + d * 3.7, c + d * 9, r * .40, n=48)
        for k in range(8):
            t = k * np.pi / 4
            q = c + r * .51 * np.array([0, np.cos(t), np.sin(t)])
            f -= cyl(q + d * 4.2, q + d * 7, r * .05, n=10)
        add(f, 'steel')
        add(cyl(c + d * 1, c + d * 4.4, r * .33, n=40, c=.3) - cyl(c + d * 3.2, c + d * 9, r * .17, n=30), 'silver')
        add(cyl(c + d * 1, c + d * 3.7, r * .11, n=20, c=.15), 'bronze')
    disc(-1, 10.8, 8.9, 'bronze')
    disc(1, 10.4, 8.6, 'bronze')
    # bronze ram dropping from a square clevis into the yoke
    top, bot = np.array([0, -11.2, 117.5]), np.array([0, -17.4, 96.5])
    add(ch([(s * 2.9, y, zz) for s in (-1, 1) for y, zz in ((-3, 125.0), (-9.8, 124.6), (-13.2, 119.0), (-13.8, 113.5), (-9, 113), (-8.4, 117), (-4, 119.5))], .5), 'bronze')
    add(ch([(s * 1.7, y, zz) for s in (-1, 1) for y, zz in ((-10.4, 122.6), (-14.2, 117.6), (-14.6, 114.2), (-10, 115))], .3), 'steel')
    add(cyl(lerp(top, bot, .1), bot, 1.95, n=28), 'bronze')
    add(cyl(lerp(top, bot, .24), lerp(top, bot, .34), 2.5, n=28, c=.3), 'bronze')
    add(cyl(lerp(top, bot, .84), lerp(top, bot, 1.02), 2.6, n=28, c=.35), 'bronze')
    add(cyl(lerp(top, bot, .80), lerp(top, bot, .845), 2.3, n=28, c=.1), 'steel')
    # block and cables behind the ram
    add(ch([(s * x, y, zz) for s in (-1, 1) for x, y, zz in ((5.4, -9, 106), (5.0, -14.5, 96), (5.4, 4, 106), (5.0, 4, 94))], .5), 'dark')
    for k in range(5):
        zz = 97.5 + k * 1.9
        y = -14.4 + (zz - 96) * .55
        add(ch([(s * 4.6, y + a, zz + h) for s in (-1, 1) for a, h in ((-.7, 0), (-.7, 1), (2, 0), (2, 1))], .2), 'steel')
    for s in (-1, 1):
        add(tube([(s * 3.8, -8, 117), (s * 4.6, -12.8, 110), (s * 4.0, -15.6, 102), (s * 3.6, -17.0, 96)], .85), 'steel')


# ------------------------------------------------------------------ thigh
TK = np.array([  # z, inner x, front y, outer x, back y
    (117.5, -6.8, -12.4, 10.8, 9.0), (122.0, -8.0, -16.4, 12.0, 11.2), (128.0, -9.2, -20.0, 13.0, 13.0), (135.0, -10.0, -22.8, 13.7, 14.6), (143.0, -10.5, -24.6, 14.0, 15.2),
    (151.0, -10.5, -25.4, 13.8, 15.0), (159.0, -10.0, -25.0, 13.1, 14.0), (165.0, -9.2, -23.8, 12.1, 12.8), (167.2, -8.0, -22.2, 10.8, 11.6)])
TZ = np.unique(np.concatenate([np.linspace(117.5, 165, 26), [165, 167.2]]))
TS = [(z, *[float(PchipInterpolator(TK[:, 0], TK[:, k])(z)) for k in range(1, 5)]) for z in TZ]


def tring(st, g=0.0):
    """thigh section: flat front face, broad bevel on the outer edge, crisp lengthwise creases"""
    z, xi, yf, xo, yb = st
    xi, yf, xo, yb = xi - g, yf - g, xo + g, yb + g
    P = [(xi, yf + 8.4), (xi * .90, yf + 3.6), (xi * .60, yf + .5), (0, yf - .1), (xo * .50, yf + .5), (xo * .90, yf + 5.4),
         (xo, yf + 10.5), (xo * 1.0, yb - 6), (xo * .74, yb - .8), (xo * .3, yb), (xi * .45, yb), (xi * .85, yb - 2), (xi, yb - 6.5)]
    return [(x, y, z) for x, y in P]


def tchain(g=0.0, z0=-1e9, z1=1e9):
    S = [s for s in TS if z0 <= s[0] <= z1]
    return uni(hull(tring(a, g) + tring(b, g)) for a, b in zip(S[:-1], S[1:]))


def half(o, n, big=120):
    """everything on the +n side of the plane through o"""
    n = np.array(n, float); n /= np.linalg.norm(n)
    a = np.cross(n, [0, 0, 1] if abs(n[2]) < .9 else [1, 0, 0]); a /= np.linalg.norm(a); b = np.cross(n, a)
    o = np.array(o, float)
    return hull([o + n * i + a * j + b * k for i in (0, big) for j in (-big, big) for k in (-big, big)])


def slot(c, n, up, w, h, d):
    """box centred on c, facing n, width w, height h, reaching d in and out"""
    c, n, up = (np.array(q, float) for q in (c, n, up))
    n /= np.linalg.norm(n); up -= n * (up @ n); up /= np.linalg.norm(up); r = np.cross(up, n)
    return hull([c + r * i * w / 2 + up * j * h / 2 + n * k for i in (-1, 1) for j in (-1, 1) for k in d])


def thigh():
    n0 = len(PARTS)
    B = tchain()
    core = tchain(-.55)
    knee_room = cyl((-30, 0, KZ - 3.6), (30, 0, KZ - 3.6), 10.8, n=64)
    bay = hull([(x, y, z) for x, y, z in ((-30, -13.5, 131), (-30, 11, 129), (1, -12, 134), (1, 9, 131), (-30, -15.0, 161.5), (-30, 10, 163.5), (1, -12, 161), (1, 8, 163))])
    # outer recess: the front plate stands clear of the rear panel with the frame showing between
    gap = hull([(x, y, z) for x, y, z in ((10.0, -10.6, 126), (10.0, 0.5, 124.5), (10.0, -13.6, 146), (10.0, 1.5, 146), (10.0, -13.0, 170), (10.0, 0.5, 170),
                                        (40, -13.5, 122), (40, 1.5, 120), (40, -14.4, 146), (40, 2.5, 146), (40, -14.0, 170), (40, 1.5, 170))])
    # behind the tall front plate the top steps down to the hip joint
    crown = hull([(x, y, z) for x in (-40, 40) for y, z in ((-15.6, 180), (-14.6, 160.5), (6, 158.6), (40, 155.0), (40, 180))])
    solid = B - knee_room - bay - gap - crown
    # stepped plates: upper front plate laps over the lower one along a slanting edge
    up = tchain(.85) ^ half((-2, -24, 139.0), (.32, 0, 1)) ^ half((0, -9.5, 150), (0, -1, 0)) ^ half((0, 0, 165.4), (0, .12, -1))
    up -= half((-9.9, -14, 150), (-1, .55, 0))
    lowp = tchain(.45) ^ half((-2, -24, 138.4), (-.32, 0, -1)) ^ half((-1.6, -20, 130), (1, 0, -.10)) ^ half((0, -4, 130), (0, -1, 0)) ^ half((0, -15, 119.0), (0, -.2, 1))
    side = tchain(.7) ^ half((8, -3, 140), (1, .25, 0)) ^ half((0, 2.6, 140), (0, 1, .0)) ^ half((0, 12, 140), (0, -1, 0)) ^ half((0, 0, 156), (0, -.1, -1)) ^ half((0, 0, 122), (0, 0, 1))
    side -= half((0, 0, 139.4), (0, 0, 1)) ^ half((0, 0, 140.0), (0, 0, -1))
    rear = tchain(.8) ^ half((0, 8, 140), (0, 1, 0)) ^ half((-7.2, 0, 140), (1, 0, 0)) ^ half((8.6, 0, 140), (-1, 0, 0)) ^ half((0, 0, 153), (0, 0, -1)) ^ half((0, 0, 122.5), (0, 0, 1))
    rear -= slot((.6, 15.2, 130.5), (0, 1, -.25), (0, 0, 1), 7, 8, (-1.4, 9))
    front = (solid + up + lowp) - knee_room - bay - gap - crown
    front -= hull([(x, y, z) for y in (-40, 10) for x, z in ((-2.6, 170), (-1.9, 164.6), (-7.4, 170), (-6.6, 164.6))]) ^ half((0, -15, 0), (0, 1, 0))
    # openings in the front armour
    nF = (.06, -1, -.30)
    cw = np.array([3.4, -21.6, 131.8])
    front -= slot(cw, nF, (0.02, 0, 1), 7.6, 9.6, (-2.6, 9))
    c2 = np.array([-4.4, -24.9, 147.4])
    front -= slot(c2, (-.05, -1, -.06), (.16, 0, 1), 3.0, 8.0, (-1.4, 9))
    c3 = np.array([6.4, -16.2, 123.6])
    for z in (120.2, 122.0, 123.8, 125.6):
        front -= slot((4.2, float(np.interp(z, [117.5, 122, 128], [-12.9, -16.9, -20.5])), z), (.06, -1, -.5), (0, -.5, 1), 7.0, .85, (-.8, 9))
    for t in ((.45, 0, 1), ):
        front -= (half((9.6, 0, 150), t) - half((9.8, 0, 150.35), t)) - core
    add(front, 'silver')
    add(side, 'silver'); add(rear, 'silver')
    # window: dark box, bronze insert, frame bars
    add(slot(cw, nF, (0.02, 0, 1), 7.4, 9.4, (-3.4, -2.2)), 'black')
    add(slot(cw + (0, 0, .3), nF, (0.02, 0, 1), 3.6, 7.4, (-2.6, -1.0)), 'bronze')
    for k in (-1, 0, 1):
        add(slot(cw + (0, 0, .3 + k * 2.1), nF, (0.02, 0, 1), 4.4, .7, (-2.4, -.6)), 'steel')
    for k in (-1, 1):
        add(slot(cw + (k * 2.9, 0, 0), nF, (0.02, 0, 1), .8, 9.0, (-2.6, -.8)), 'steel')
    fr = slot(cw, nF, (0.02, 0, 1), 8.8, 10.8, (-1.6, .55)) - slot(cw, nF, (0.02, 0, 1), 7.4, 9.4, (-9, 9))
    add(fr, 'steelL')
    add(slot(c2, (-.05, -1, -.06), (.16, 0, 1), 2.8, 7.8, (-2, -1.2)), 'black')
    add(slot(c2 + (-.4, 0, -.2), (-.05, -1, -.06), (.16, 0, 1), 1.2, 5.6, (-2, -.2)), 'steel')
    f2 = slot(c2, (-.05, -1, -.06), (.16, 0, 1), 3.9, 8.9, (-1.2, 1.25)) - slot(c2, (-.05, -1, -.06), (.16, 0, 1), 2.8, 7.8, (-9, 9))
    add(f2, 'silver')
    # twin round bosses at the top
    for q, r in (((1.2, -25.0, 161.6), 3.4), ((2.8, -26.0, 154.2), 3.9)):
        q = np.array(q); d = np.array([.05, -1, .22 if q[2] > 157 else .06]); d /= np.linalg.norm(d)
        add(cyl(q - d * 2, q + d * 1.4, r, n=44, c=.45) - cyl(q + d * .8, q + d * 9, r * .74, n=40), 'silver')
        add(cyl(q - d * 1, q + d * 1.5, r * .60, n=36, c=.3) - cyl(q + d * .8, q + d * 9, r * .36, n=28), 'steelL')
        add(cyl(q - d * 1, q + d * 1.5, r * .22, n=20, c=.15), 'dark')
    # inner cradle: scooped collar that wraps from the front plate round to the back above the knee disc
    secs = []
    for z, xi, yf, yb in ((117.5, -9.6, -11.6, 8.4), (120.0, -10.9, -14.0, 9.8), (123.0, -12.0, -16.4, 11.0), (126.0, -12.9, -18.4, 12.2), (129.0, -13.5, -20.0, 13.0), (132.5, -13.9, -21.4, 13.9), (136.0, -14.0, -22.4, 14.6)):
        secs.append([(xi * .30, yf - .6, z), (xi * .62, yf + .8, z), (xi * .88, yf + 4.0, z), (xi, yf + 8.6, z), (xi, yb - 6.5, z), (xi * .84, yb - 2.0, z), (xi * .45, yb + .4, z), (0, 0, z)])
    cr = uni(hull(a + b) for a, b in zip(secs[:-1], secs[1:]))
    crin = uni(hull([(x * .74, y * .80, z) for x, y, z in a + b]) for a, b in zip(secs[:-1], secs[1:]))
    # scooped rim: a leaning cylinder and a slanting plane shape the top edge
    cr -= hull([(x, -4.0 + r * np.cos(t), 139.5 + r * np.sin(t) * 1.0) for x in (-40, 2) for r in (10.8,) for t in np.linspace(0, 2 * np.pi, 48, endpoint=False)])
    cr -= half((0, -12, 135.5), (0, -.9, 1)) + half((0, 9, 134.6), (0, .25, 1))
    cr -= knee_room
    cr -= crin ^ half((0, 0, 124), (0, 0, 1))
    n = (-1, -.45, -.25)
    cv = np.array([-11.7, -9.6, 123.6])
    cr -= slot(cv, n, (-.15, 0, 1), 3.4, 7.6, (-1.0, 9))
    add(cr, 'silver')
    add(slot(cv, n, (-.15, 0, 1), 3.2, 7.4, (-1.8, -.8)), 'black')
    for k in range(1, 6):
        add(slot(cv + (k * -.12, 0, (k - 2.5) * 1.18), n, (-.15, 0, 1), 3.2, .55, (-1.4, -.1)), 'steel')
    cc, dd = np.array([-13.2, 5.2, 128.4]), np.array([-1, .12, -.18]); dd /= np.linalg.norm(dd)
    add(cyl(cc - dd * 1.4, cc + dd * 1.0, 3.5, n=40, c=.35) - cyl(cc + dd * .3, cc + dd * 9, 2.5, n=36), 'silver')
    add(cyl(cc - dd * 1.4, cc + dd * .8, 1.7, n=30, c=.25), 'steel')
    # frame, ribs and a slim ram in the outer recess, and the dark hip block under the crown step
    add(ch([(8.6, y, z) for y, z in ((-10, 127), (0, 126), (-12.5, 158), (0, 158))] + [(10.8, y, z) for y, z in ((-9.6, 128), (0, 127), (-12.0, 157), (0, 157))], .4), 'black')
    for k in range(7):
        z = 129.5 + k * 3.9
        add(ch([(10, y, z + h) for y in (-12.2, .8) for h in (0, 2.6)] + [(12.3, y, z + h) for y in (-11.4, 0) for h in (.5, 2.1)], .3), 'dark' if k % 2 else 'steel')
    ram((12.0, -6.6, 158.0), (12.4, -4.4, 129.5), 1.5, mats=('steelL', 'bronze', 'bronze'), axis=(0, 1, 0))
    add(tube([(12.0, -10.0, 159), (13.0, -10.6, 150), (12.8, -9.4, 140), (11.8, -8.2, 129)], .75), 'dark')
    add(ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((9.0, -13.6, 158), (8.6, 9, 156), (7.6, -13.0, 164.5), (7.4, 6, 163.5))], .6), 'dark')
    for s in (-1, 1):
        add(cyl((s * 6.2, -12.8, 161), (s * 6.2, 6, 160), 1.9, n=24, c=.3), 'steel')
    # machinery in the inner bay
    add(ch([(1.5, -11, 131), (1.5, 8, 131), (1.5, -11, 163), (1.5, 8, 163), (-3.4, -9, 130), (-3.4, 7, 130), (-3.6, -8, 161), (-3.6, 6, 161)], .5), 'black')
    ram((-6.2, -4.6, 160.5), (-10.0, -8.4, 128.5), 2.5, mats=('bronze', 'steel', 'steel'), axis=(1, .2, 0))
    ram((-6.0, 3.6, 158.5), (-9.8, .6, 129.5), 1.55, mats=('steel', 'bronze', 'bronze'), axis=(1, .2, 0))
    for y0, y1, r, m in ((-9.4, -12.6, .9, 'dark'), (-7.4, -3.2, .8, 'dark'), (6.4, 5.0, 1.0, 'dark'), (1.0, -3.0, .65, 'bronze')):
        add(tube([(-3.2, y0, 162), (-7.6, y0 + .3, 154), (-7.2, (y0 + y1) / 2, 144), (-8.6, y1, 136), (-8.0, y1, 129)], r), m)
    for k in range(6):
        z = 134 + k * 3.8
        add(ch([(-3, y, z + h) for y in (-9.5, 6.5) for h in (0, 2.2)] + [(-5.2, y, z + h) for y in (-8.5, 5.5) for h in (.4, 1.8)], .3), 'dark' if k % 2 else 'steel')
    v = np.array([-7.2, -1.0, 157.0])
    add(cyl(v, v + (-3.4, 0, 0), 2.6, n=30, c=.4) - cyl(v + (-2.4, 0, 0), v + (-9, 0, 0), 1.5, n=24), 'steel')
    # inner back rib that closes the bay behind
    add(ch([(-3, 9, 126), (-11.2, 8.0, 127), (-11.6, 11.2, 128), (-3, 15, 126), (-3, 9, 160), (-9.6, 7.6, 158), (-9.6, 10.6, 157), (-3, 14, 159), (-12.0, 8.6, 144), (-11.6, 12.4, 144)], .5), 'silver')
    # hip ball and collar
    add(cyl((0, -2, 163), (-.6, -2, 171), 7.6, 6.2, n=44, c=.5), 'dark')
    add(cyl((-9, -1, 172.5), (8, -1, 172.5), 5.6, n=48, c=.6), 'steel')
    for x in (-6.2, -.5, 5.2):
        add(cyl((x - 1.2, -1, 172.5), (x + 1.2, -1, 172.5), 6.2, n=48, c=.3), 'silver' if x == -.5 else 'dark')
    for i in range(n0, len(PARTS)):          # sit higher so the knee rings show under the armour
        PARTS[i] = (PARTS[i][0].translate([0, 0, 3.6]), PARTS[i][1])
    # links down into the knee, seen from behind
    for s in (-1, 1):
        add(cyl((s * 4.4, 9.5, 131), (s * 4.0, 10.6, 112), 1.5, n=22), 'silver')
        add(cyl((s * 4.4, 9.5, 121.4), (s * 4.3, 9.5, 119.4), 2.0, n=22, c=.15), 'steel')


# ------------------------------------------------------------------ upper green armour
def shoulders_of_shin():
    for s, W in ((-1, 1.0), (1, .84)):
        X = lambda i: i * W
        crest = [(X(20.6), -7.5, 91.5), (X(21.0), 3.5, 94.6), (X(20.4), 13.5, 99.5)]
        front = [(X(10.6), -17.2, 101.5), (X(13.0), -13.0, 103.6), (X(16.5), -6.5, 100.6), (X(17.8), 1.0, 98.6),
                 (X(9.6), -18.6, 92.0), (X(9.8), -15.6, 79.0), (X(12.6), -11.5, 73.6), (X(15.2), -7.5, 75.4), (X(17.6), 1.5, 86.6),
                 (X(9.6), 2, 100), (X(9.6), -10, 74.5), (X(9.6), 2, 86)] + crest[:2]
        rear = [(X(17.8), 1.0, 98.6), (X(18.0), 8.5, 103.6), (X(15.8), 14.5, 113.6), (X(17.8), 18.5, 106.0), (X(16.6), 21.5, 95.5),
                (X(17.6), 11, 90.2), (X(17.6), 1.5, 86.6), (X(9.6), 2, 100), (X(8.6), 11, 113), (X(9.6), 20, 107), (X(9.6), 20, 93),
                (X(9.6), 2, 86)] + crest[1:]
        for pts, seams in ((front, [((X(17), -6, 84.5), (.1, .75, 1))]), (rear, [((X(18), 12, 98), (0, 1, .25))])):
            m = ch(sx(pts, s), .55)
            for o, n in seams:
                m -= cutline(sx(pts, s), (s * o[0], o[1], o[2]), (s * n[0], n[1], n[2]), .3, .4)
            add(m, 'green')
        # raised rim plate along the front edge of the wing, like the layered lip in the picture
        rim = [(X(11.0), -18.3, 100.4), (X(14.2), -13.6, 102.6), (X(17.9), -10.2, 95.0), (X(16.6), -11.6, 84.4), (X(12.6), -15.2, 78.6), (X(10.6), -17.6, 84.0),
               (X(10.2), -15, 99.5), (X(13.6), -8.4, 101.6), (X(16.6), -7.6, 94.5), (X(14.6), -8.2, 84.4), (X(12), -11, 79.4), (X(10), -14, 84.0)]
        if s > 0:
            add(ch(sx(rim, s), .5), 'green')
    # rear box between them: tall back plate with a horizontal crease and a U-notch for the knee
    back = [(s * x, y, z) for s in (-1, 1) for x, y, z in ((11.8, 24.0, 99.5), (10.0, 26.6, 97.0), (11.0, 22.6, 75.0), (9.2, 24.6, 74.0), (13.8, 14, 100), (13.4, 14, 76), (11.4, 17, 109), (9.6, 20.6, 109))]
    B = ch(back, .7)
    B -= hull([(s * x, y, z) for s in (-1, 1) for y in (-5, 60) for x, z in ((7.2, 102.0), (9.0, 125))])
    B -= cutline(back, (0, 30, 86), (0, 0, 1))
    add(B, 'green')
    for s in (-1, 1):
        add(ch(sx([(8.6, 14, 114.5), (11.6, 12.8, 113.0), (12.0, 20.0, 107), (8.6, 21.6, 107.6), (8.6, 16, 99), (12.8, 14, 99), (12.0, 24.4, 99), (8.6, 25.8, 99)], s), .6), 'green')
        add(ch(sx([(10.8, 13.5, 116), (12.6, 12.5, 113), (12.8, 18, 108.5), (10.8, 20, 109.5), (10.8, 14, 105), (13.0, 14, 105)], s), .4), 'silver')
    add(ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((6.6, 10, 104), (6.6, 21, 103), (6.0, 11, 116), (6, 16, 114))], .5), 'dark')
    for s in (-1, 1):
        add(cyl((s * 3.6, 18.6, 103), (s * 3.6, 13.0, 118), 1.4, n=20), 'silver')
    # outer block beside the upper wheel
    add(ch([(16.0, -7.0, 99), (20.0, -4.0, 98), (21.0, 2, 97), (16, 3, 99), (15.6, -8.6, 87), (20.6, -5.4, 88), (21.4, 1, 88), (15, 2, 86), (17.4, -5.6, 80), (19.4, -2, 81), (16, 2, 80)], .55), 'green')


# ------------------------------------------------------------------ core, machinery bay, rams
def ram(a, b, r, mats=('silver', 'bronze', 'bronze'), axis=(1, 0, 0)):
    """closed ram: eye, bronze rod, collar, fluted sleeve, foot"""
    a, b, ax = np.array(a, float), np.array(b, float), np.array(axis, float)
    ax /= np.linalg.norm(ax)
    eye = cyl(a - ax * r * .95, a + ax * r * .95, r * 1.35, n=32, c=.25) - cyl(a - ax * 9, a + ax * 9, r * .52, n=20)
    add(eye, mats[1]); add(cyl(a - ax * r * 1.15, a + ax * r * 1.15, r * .57, n=20, c=.15), 'steel')
    add(cyl(lerp(a, b, .05), lerp(a, b, .40), r * .68, n=24), mats[1])
    add(cyl(lerp(a, b, .16), lerp(a, b, .21), r * .95, n=28, c=.15), 'steel')
    add(cyl(lerp(a, b, .30), lerp(a, b, .40), r * 1.02, n=32, c=.2), mats[2])
    s = cyl(lerp(a, b, .40), lerp(a, b, .90), r * 1.18, n=40, c=.3)
    d = (b - a) / np.linalg.norm(b - a); u = np.cross(d, ax); u /= np.linalg.norm(u)
    for t in np.arange(6) * np.pi / 3:
        w = u * np.cos(t) + ax * np.sin(t)
        s -= tube([lerp(a, b, .50) + w * r * 1.28, lerp(a, b, .82) + w * r * 1.28], r * .2)
    add(s, mats[0])
    add(cyl(lerp(a, b, .43), lerp(a, b, .455), r * 1.27, n=40, c=.08), mats[0])
    add(cyl(lerp(a, b, .88), b, r * .85, n=28, c=.2), 'steel')
    add(cyl(b - ax * r * .9, b + ax * r * .9, r * 1.1, n=28, c=.2), 'dark')


def bay():
    # dark core that everything is mounted on
    add(ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((9.4, -10, 100), (9.4, 20, 104), (7.4, -10, 58), (7.6, 14, 56), (8.6, -9, 38), (8.6, 18, 38), (9.4, 21, 76))], .5), 'black')
    for s in (-1, 1):
        # ribbed machinery on the core sides
        for k in range(7):
            z = 47 + k * 4.4
            add(ch(sx([(7, 3 + (k % 2) * 1.2, z), (9.9, 3 + (k % 2) * 1.2, z), (9.9, 12, z), (7, 12, z), (7, 3, z + 2.8), (9.6, 3.6, z + 2.8), (9.6, 12, z + 2.8), (7, 12, z + 2.8)], s), .35), 'dark')
        # upright silver plate behind the spine
        up = [(8.4, -9.6, 78), (12.2, -5.0, 80), (12.6, -1.4, 78.6), (8.4, -2, 82), (8.4, -9.2, 60), (11.8, -5.6, 59), (12.2, -2.0, 60), (8.4, -1, 58)]
        add(ch(sx(up, s), .5), 'silver')
        add(ch(sx([(9, -8.6, 74), (12.9, -4.4, 73), (13.1, -1.8, 73), (9, -8.6, 65), (12.8, -4.8, 65), (13, -2, 65)], s), .35), 'steel')
        add(tube(sx([(10.6, .6, 82), (12.2, .4, 72), (11.4, .8, 60), (9.6, 2, 50)], s), .8), 'dark')
        add(tube(sx([(9.8, 13.5, 82), (11.0, 14, 70), (10.4, 14.6, 56), (9, 14, 44)], s), .9), 'dark')
    # inner side: the two rams and the bronze ring of the picture
    ram((-15.6, 4.6, 88.5), (-13.6, 1.2, 50.5), 2.75, axis=(1, .35, 0))
    ram((-13.8, 13.6, 82.0), (-12.0, 12.0, 45.5), 1.75, mats=('bronze', 'bronze', 'steel'), axis=(1, .35, 0))
    add(cyl((-13.8, 7.0, 47), (-10, 8, 44), 2.4, n=20), 'dark')
    c, d = np.array([-10.0, .4, 48.0]), np.array([-1, -.28, 0]) / np.linalg.norm([-1, -.28, 0])
    add(cyl(c, c + d * 6.2, 6.0, n=52, c=.7) - cyl(c + d * 4.6, c + d * 9, 3.2, n=36), 'bronze')
    add(cyl(c, c + d * 6.6, 4.5, n=48, c=.25) - cyl(c + d * 4.6, c + d * 9, 2.9, n=36), 'steel')
    # outer side: amber canister on a silver rod, plus a small ram
    a, b = np.array([12.8, -9.6, 82.0]), np.array([13.6, -11.4, 55.0])
    add(cyl(a, lerp(a, b, .3), 1.55, n=28, c=.3), 'silver')
    add(cyl(lerp(a, b, .13), lerp(a, b, .17), 1.95, n=28, c=.1), 'steel')
    add(cyl(lerp(a, b, .20), lerp(a, b, .76), 3.3, 3.3, n=8, c=1.0), 'amber')
    add(cyl(lerp(a, b, .72), lerp(a, b, .86), 2.0, n=24, c=.3), 'steel')
    add(cyl(lerp(a, b, .84), b, 1.35, n=20, c=.2), 'silver')
    for t in (.24, .72):
        add(ch([lerp(a, b, t) + np.array(q) for q in ((-5, .5, -.8), (-5, .5, .8), (-5, 3, -.8), (-5, 3, .8), (0, 1, -.8), (0, 1, .8), (0, 4, .8), (0, 4, -.8))], .25), 'dark')
    ram((14.6, .6, 82.0), (14.2, -1.6, 50.0), 1.7, axis=(1, 0, 0))
    # long green blades running down the back on both sides
    for s, x0 in ((-1, 8.2), (1, 8.2)):
        out = [(12.0, 95.0), (20.5, 95.0), (23.0, 84), (34.6, 47.0), (34.2, 38.5), (30.0, 35.6), (26.0, 41.5), (26.2, 48.5), (20.2, 64), (15.8, 80)]
        cs = m3d.CrossSection([out]) if False else None
        # two convex pieces: head and blade
        def piece(o, t0, t1, b=.7):
            pts = [(s * (x0 + t0), y, z) for y, z in o]
            c0 = np.mean(o, axis=0)
            pts += [(s * (x0 + t1), c0[0] + (y - c0[0]) * .84, c0[1] + (z - c0[1]) * .95) for y, z in o]
            return ch(pts, .45)
        add(piece([out[0], out[1], out[2], out[8], out[9]], 0, 5.4) + piece([out[2], out[3], out[4], out[5], out[6], out[7], out[8]], 0, 5.0), 'green')
        add(ch(sx([(8, 14, 92), (8, 30, 70), (10.4, 30, 66), (10.4, 14, 90), (8, 30, 40), (10.4, 31, 42), (8, 16, 44), (10.4, 20, 48)], s), .4), 'dark')
    # dark vertebrae down the back channel
    for k in range(9):
        z = 40 + k * 4.0
        y = 22.0 - (k % 2) * .8
        add(ch([(sg * x, yy, zz) for sg in (-1, 1) for x, yy, zz in ((4.6, 14, z), (3.6, y, z + .3), (4.6, 14, z + 3.2), (3.0, y - .6, z + 2.8))], .4), 'steel' if k % 2 else 'dark')
    for s in (-1, 1):
        add(tube([(s * 6.0, 22, 76), (s * 6.4, 24, 62), (s * 5.8, 23.4, 48), (s * 5.4, 22, 38)], 1.0), 'dark')


# ------------------------------------------------------------------ pointed side guards
def guards(mat='green'):
    for s, W in ((-1, 1.0), (1, .97)):
        top = (9.6, -11.2, 69.5)
        P = [top, (8.6, -15.4, 62.0), (11.6, -14.4, 63.0), (13.2, -9.4, 63.2), (13.8, -7.2, 57.0), (12.6, -8.4, 51.4), (9.6, -16.6, 53.0), (8.6, -9, 60), (9, -8, 52)]
        add(ch([(s * a * W, b, c) for a, b, c in P], .5), mat)
        P = [(9.8, -16.4, 51.6), (12.6, -8.6, 50.4), (13.2, -10.0, 43.0), (14.6, -12.4, 35.4), (12.6, -18.2, 34.8), (10.6, -18.6, 40.4), (9, -10, 51), (10, -11, 36), (9, -15, 46)]
        add(ch([(s * a * W, b, c) for a, b, c in P], .5), mat)


# ------------------------------------------------------------------ ankle bell, heel, hub, foot
def ankle():
    # metal-green bell flaring forward over the foot
    rings = []
    for z, cy, rx, ry in ((47.0, -4.0, 10.6, 12.4), (42, -5.4, 12.2, 14.4), (36, -7.4, 13.8, 16.6), (29, -10.2, 15.2, 18.4), (22.0, -13.0, 15.8, 19.2)):
        rings.append([(rx * np.cos(t), cy + ry * np.sin(t), z) for t in np.linspace(0, 2 * np.pi, 72, endpoint=False)])
    bell = uni(hull(a + b) for a, b in zip(rings[:-1], rings[1:]))
    inner = uni(hull([(x * .965, -6 + (y + 6) * .965, z) for x, y, z in a + b]) for a, b in zip(rings[:-1], rings[1:]))
    for t in (-62, -118, -20, -160):
        a = np.radians(t)
        n = (-np.sin(a), np.cos(a), 0)
        half = hull([(np.cos(a) * r + q * n[0] * .22, -7 + np.sin(a) * r + q * n[1] * .22, z) for q in (-1, 1) for r in (4, 30) for z in (20, 50)])
        bell -= half - inner
    add(bell, 'bell')
    # faceted green ankle body behind the bell
    for s in (-1, 1):
        body = [(9, -16, 34), (14.8, -13.5, 32), (15.6, -8, 40), (12, 6, 44), (16.8, 4, 36), (17.0, -8, 22), (15.4, -17.5, 21.0), (13.4, -20.5, 14), (17.4, -10, 9.5),
                (17.6, 10, 12), (17.2, 18, 24), (13, 20, 38), (8, 20, 12), (8, -14, 10)]
        m = ch(sx(body, s), .6)
        m -= cutline(sx(body, s), (s * 16, -4, 26), (0, 1, -.35))
        m -= cutline(sx(body, s), (s * 16, -8, 22), (0, .3, 1))
        add(m, 'green')
        add(ch(sx([(15.4, -14.5, 27), (18.4, -9, 26.4), (18.6, -4, 25), (15, -4, 29), (15, -14.5, 17.5), (18.4, -9.6, 16), (18.6, -4, 15), (15, -4, 14)], s), .5), 'green')
        c = np.array([s * 18.2, -6.8, 20.8])
        add(cyl(c, c + (s * 1.3, 0, 0), 2.6, n=32, c=.3) - cyl(c + (s * .6, 0, 0), c + (s * 4, 0, 0), 1.5, n=24), 'steel')
        add(cyl(c, c + (s * 1.0, 0, 0), .8, n=16, c=.15), 'bronze')
        # sweeping green collar that curls over the claws
        col = [(12.6, -21.0, 31.0), (15.0, -18.0, 29.0), (17.2, -17.8, 13.0), (15.4, -22.5, 11.6), (15.0, -25.0, 17.0), (13.2, -25.6, 24.0), (11, -18, 28), (13.5, -15, 12)]
        add(ch(sx(col, s), .5), 'green')
    # dark undercarriage and three rows of ground pads
    add(ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((12, -20, 12), (13, 34, 10), (11, -20, 3), (12, 36, 3), (10, 24, 34))], .6), 'black')

    def pad(cx, cy, w, d, h, mat='steelL', tx=.72, ty=.72, z0=0, lean=(0, 0)):
        P = [(cx + a * w / 2, cy + b * d / 2, z0) for a in (-1, 1) for b in (-1, 1)] + [(cx + a * w / 2 * tx + lean[0], cy + b * d / 2 * ty + lean[1], z0 + h) for a in (-1, 1) for b in (-1, 1)]
        add(ch(P, .7), mat)
    for s in (-1, 1):
        pad(s * 16.6, -9.0, 9.5, 13.5, 11.0, lean=(-s * 1.2, 0))
        pad(s * 16.6, 8.0, 9.0, 11.0, 9.5, 'steel', lean=(-s * 1.2, 0))
        pad(s * 15.6, 27.0, 11, 20, 12.5, lean=(-s * .8, 1.5))
        pad(s * 7.0, 39.5, 11, 18, 12.5, ty=.8, lean=(0, -2))
        # stepped heel tiers seen from behind
        add(ch(sx([(4.4, 45, 14.5), (13.4, 43, 14.5), (13.0, 41, 31), (4.4, 43, 32), (4.4, 28, 14), (15.4, 30, 14), (14.6, 28, 30), (4.4, 28, 33)], s), .8), 'steelL')
        add(ch(sx([(3.8, 39.5, 34), (10.6, 37.5, 34), (10.2, 34, 47.5), (3.8, 36, 48.5), (3.8, 24, 33), (11.6, 26, 34), (11.0, 24, 46), (3.8, 24, 48)], s), .8), 'steelL')
        # heel fin
        add(ch(sx([(13.6, 26, 30), (17.4, 28, 28), (17.8, 35, 26), (14, 37, 28), (14.0, 22, 11), (19.0, 24, 11), (19.2, 36, 11), (14, 38, 12)], s), .6), 'green' if s < 0 else 'steelL')
    add(ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((3.4, 41, 3), (3.4, 40, 30), (3, 34, 46), (3.4, 25, 3), (3, 25, 46))], .5), 'dark')
    for k in range(6):
        z = 8 + k * 6.2
        y = 42.4 - max(0, z - 28) * .4
        add(ch([(s * 2.9, yy, zz) for s in (-1, 1) for yy, zz in ((y, z), (y, z + 3.4), (y - 5, z), (y - 5, z + 3.4))], .45), 'steel')


def octhub():
    """the big stepped octagonal hub on the inner ankle"""
    d = np.array([-1, -.30, .04]); d /= np.linalg.norm(d)
    c = np.array([-15.6, 9.0, 30.0])
    R = 16.4

    def ring(r, a, b, n=8, cc=.5, ph=0):
        u = np.cross(d, [0, 0, 1]); u /= np.linalg.norm(u); v = np.cross(u, d)
        P = []
        for t in np.arange(n) * 2 * np.pi / n + np.pi / n + ph:
            w = u * np.cos(t) + v * np.sin(t)
            P += [c + d * a + w * (r - cc), c + d * (a + cc) + w * r, c + d * (b - cc) + w * r, c + d * b + w * (r - cc)]
        return hull(P)
    add(ring(R * .9, -3.0, .5), 'dark')
    cut = ring(R * .80, 4.6, 20, 8, .01)
    add(ring(R, 0, 1.9), 'silver'); add(ring(R * .965, 1.6, 2.5, cc=.1), 'dark')
    add(ring(R, 2.3, 4.2), 'silver'); add(ring(R * .965, 4.0, 4.9, cc=.1), 'dark')
    add(ring(R, 4.7, 7.0, cc=.9) - cut, 'silver')
    add(ring(R * .79, 3.6, 5.8, cc=.35) - ring(R * .60, 4.8, 20, 48, .01), 'steel')
    add(ring(R * .59, 3.4, 6.6, 56, .6) - ring(R * .44, 4.4, 20, 48, .01), 'steelL')
    add(ring(R * .43, 3.0, 5.4, 48, .4) - ring(R * .30, 3.6, 20, 40, .01), 'steel')
    add(ring(R * .28, 2.6, 4.8, 10, .5) - ring(R * .14, 3.0, 20, 6, .01), 'steelL')
    add(ring(R * .25, 2.0, 4.2, 6, .3), 'black')
    u = np.cross(d, [0, 0, 1]); u /= np.linalg.norm(u); v = np.cross(u, d)
    for k in range(8):
        t = k * np.pi / 4
        w = u * np.cos(t) + v * np.sin(t)
        q = c + d * 5.4 + w * R * .695
        add(cyl(q, q + d * 1.0, .85, n=6), 'silver')
        w2 = u * np.cos(t + np.pi / 8) + v * np.sin(t + np.pi / 8)
        q = c + d * 6.6 + w2 * R * .885
        add(cyl(q, q + d * .8, .6, n=16, c=.1), 'steel')
    for k in range(3):   # spokes in the well
        t = k * 2 * np.pi / 3 + .4
        w = u * np.cos(t) + v * np.sin(t)
        add(tube([c + d * 5.0 + w * R * .26, c + d * 5.8 + w * R * .52], .8), 'steel')


def foot():
    cx = 1.0
    n0 = len(PARTS)
    # silver shank wedges under the bell
    for s in (-1, 1):
        add(ch([(cx + s * x, y, z) for x, y, z in ((3.0, -24, 27), (10.6, -21.5, 25), (13.6, -23.0, 13), (12.6, -30.5, 9.5), (6.6, -35.5, 9.5), (2.6, -32.5, 19), (4, -18, 9), (12, -18, 9))], .6), 'chrome')
        # orange cape sweeping from the crown down the side
        cape = [(4.0, -27.0, 34.4), (9.0, -24.8, 32.0), (12.4, -24.0, 26.6), (15.4, -26.0, 15.6), (13.8, -29.4, 14.6), (9.6, -29.8, 24.0), (5.4, -30.6, 30.0), (4, -23, 31), (12, -21.5, 24)]
        add(ch([(cx + s * a, b, c) for a, b, c in cape], .5), 'orange')
        # crown halves
        crown = [(.9, -28.6, 35.0), (5.6, -28.0, 34.6), (7.6, -32.0, 29.4), (6.6, -35.6, 20.6), (3.4, -37.0, 17.4), (.9, -37.0, 19.6), (.9, -36.4, 27), (4.6, -35.8, 28), (.9, -26, 24), (6.5, -26, 22)]
        m = ch([(cx + s * a, b, c) for a, b, c in crown], .5)
        add(m, 'orange')
        # centre toes
        toe = [(1.0, -36.5, 17.0), (6.0, -35.6, 15.6), (6.6, -41.4, 7.0), (6.0, -45.6, 0), (1.4, -46.8, 0), (1.0, -43.2, 7.4), (1.0, -30, 0), (6.8, -30, 0), (1, -30, 15), (6.6, -30, 14)]
        add(ch([(cx + s * a, b, c) for a, b, c in toe], .55), 'orange')
        add(ch([(cx + s * a, b, c) for a, b, c in ((1.2, -39.6, 14.6), (5.4, -38.6, 13.4), (5.8, -42.6, 7.6), (1.2, -44.0, 8.0), (1.2, -36, 9), (5.6, -36, 8))], .4), 'chrome')
        # splayed outer toes on round pivots
        ang = np.radians(24) * s
        R = np.array([[np.cos(ang), -np.sin(ang), 0], [np.sin(ang), np.cos(ang), 0], [0, 0, 1]])
        o = np.array([cx + s * 12.6, -25.5, 0])
        t3 = [(-3.6, 5.6, 7), (3.6, 5.6, 7), (-3.6, 4.4, 11.0), (3.6, 4.4, 11.0), (-3.8, -2, 13.2), (3.8, -2, 13.2), (-3.9, 3.5, 0), (3.9, 3.5, 0), (-2.6, -26, 3.6), (2.6, -26, 3.6), (-3.0, -27.6, 0), (3.0, -27.6, 0),
              (-3.6, -9, 11.4), (3.6, -9, 11.4)]
        P = [R @ np.array(q) + o for q in t3]
        m = ch(P, .6) - cutline(P, o + R @ np.array([0, -13, 5]), R @ np.array([0, 1, .35]), .4, .4)
        add(m, 'orange')
        add(ch([R @ np.array(q) + o for q in ((-2.9, -24.4, 4.6), (2.9, -24.4, 4.6), (-3.2, -28.6, 0), (3.2, -28.6, 0), (-2.7, -28.2, 2.4), (2.7, -28.2, 2.4), (-3.2, -24, 0), (3.2, -24, 0))], .3), 'chrome')
        for sd in (-1, 1):
            a = R @ np.array([sd * 3.2, -.6, 6.4]) + o
            n = R @ np.array([sd, 0, 0])
            add(cyl(a, a + n * 1.7, 4.4, n=44, c=.4) - cyl(a + n * 1.1, a + n * 5, 3.3, n=40), 'orange')
            add(cyl(a, a + n * 1.5, 2.9, n=36, c=.3), 'steelL')
        add(cyl((cx + s * 5, -24, 6), tuple(o + np.array([0, 0, 6.4])), 3.0, n=24), 'dark')
    add(ch([(cx + s * x, y, z) for s in (-1, 1) for x, y, z in ((1.6, -36.8, 26), (1.6, -44, 6), (1.6, -30, 30), (1.6, -30, 2))], .3), 'black')
    add(cyl((cx, -30.4, 33.2), (cx, -29.2, 36.0), 3.3, n=6, c=.3) - cyl((cx, -30, 34.8), (cx, -28, 40), 2.2, n=6), 'steel')
    for i in range(n0, len(PARTS)):      # squat the claws: they start below the bell in the picture
        m, mat = PARTS[i]
        PARTS[i] = (m.warp(lambda p: [cx + (p[0] - cx) * 1.12, p[1] * 1.04 - 1.0, p[2] * (1 - .20 * min(1, max(0, (p[2] - 8) / 14)))]), mat)


# ------------------------------------------------------------------ wheels and the flame mudguard
def wheel(cx, cy, cz, r=22.0, w=21.0):
    a = np.array([cx, cy, cz])
    ring = lambda prof: hull([(cx + x, cy + q * np.cos(t), cz + q * np.sin(t)) for x, q in prof for t in np.arange(72) * 2 * np.pi / 72])
    h = w / 2
    body = ring([(-h, r - 5.4), (-h + 1.6, r - 2.6), (-h + 4, r - 1.7), (h - 4, r - 1.7), (h - 1.6, r - 2.6), (h, r - 5.4)])
    body -= cyl(a + (h - 4.6, 0, 0), a + (h + 5, 0, 0), r * .60, n=64)
    body -= cyl(a - (h - 3.0, 0, 0), a - (h + 5, 0, 0), r * .60, n=64)
    lugs = []
    C = 2 * np.pi * r
    n = 13
    p = C / n

    def lug(poly, x_shift, u_shift, r0, r1, droop=0.0, k=.80):
        P = []
        c = np.mean(poly, axis=0)
        for x, u in poly:
            for rr, sc in ((r0, 1.0), (r1 - .5, .93), (r1, k)):
                X = x_shift + c[0] + (x - c[0]) * sc
                U = u_shift + c[1] + (u - c[1]) * sc
                th = U / r
                q = rr - droop * max(0, abs(X) - (h - 3.2)) ** 1.3
                P.append((cx + X, cy + q * np.cos(th), cz + q * np.sin(th)))
        return hull(P)
    for i in range(n):
        u = i * p
        # two staggered rows of chunky irregular hexagons and interlocking shoulder blocks
        hexa = [(-2.6, -1.6), (-1.2, -4.1), (1.9, -4.3), (2.9, -1.0), (1.7, 3.9), (-1.4, 4.2)]
        lugs.append(lug(hexa, -2.95, u, r - 3, r))
        lugs.append(lug([(-x, -y) for x, y in hexa], 2.95, u + p / 2, r - 3, r))
        for s in (-1, 1):
            du = u + (p / 2 if s < 0 else 0)
            sh = [(-2.3, -3.4), (3.4, -4.2), (3.9, 3.2), (-1.4, 4.2), (-2.9, .6)]
            lugs.append(lug([(s * x, s * y) for x, y in sh], s * 6.9, du, r - 4, r - .1, droop=.55))
            # side biters
            t = (du + p * .5) / r
            pts = []
            for dt, q in ((-.13, r - 2.2), (.13, r - 2.2), (-.09, r - 6.4), (.09, r - 6.4)):
                for X in (h - 1.6, h + .55 if q < r - 3 else h - .2):
                    pts.append((cx + s * X, cy + q * np.cos(t + dt), cz + q * np.sin(t + dt)))
            lugs.append(hull(pts))
    add(body + uni(lugs), 'rubber')
    # dished steel rim with bolts
    f = h - 4.4
    rim = cyl(a + (f - 1, 0, 0), a + (h - .4, 0, 0), r * .60, n=64, c=.4) - cyl(a + (f + .6, 0, 0), a + (h + 4, 0, 0), r * .46, r * .54, n=64)
    add(rim, 'steelL')
    face = cyl(a + (f - 1, 0, 0), a + (f + 1.0, 0, 0), r * .47, r * .40, n=56)
    for k in range(8):
        t = k * np.pi / 4
        face -= cyl(a + (f - .4, r * .33 * np.cos(t), r * .33 * np.sin(t)), a + (f + 5, r * .33 * np.cos(t), r * .33 * np.sin(t)), r * .068, n=20)
    add(face, 'steel')
    add(cyl(a + (f, 0, 0), a + (f + 2.6, 0, 0), r * .24, r * .20, n=40, c=.3), 'steelL')
    add(cyl(a + (f, 0, 0), a + (f + 3.5, 0, 0), r * .12, n=6, c=.3), 'steel')
    for k in range(8):
        t = (k + .5) * np.pi / 4
        q = a + (f + .5, r * .185 * np.cos(t) * 1.6, r * .185 * np.sin(t) * 1.6)
        add(cyl(q, q + (1.5, 0, 0), .8, n=6), 'steelL')
    add(cyl(a - (h - 2.4, 0, 0), a - (h - 3.6, 0, 0), r * .58, n=56), 'dark')
    # axle stub back to the leg
    add(cyl(a - (h - 2, 0, 0), (min(cx - h - 3, 12), cy - 3, cz), 5.4, 6.4, n=36), 'dark')
    add(cyl(a - (h - .6, 0, 0), a - (h + 1.4, 0, 0), 7.4, n=40, c=.4), 'steel')


WU, WL = (33.5, 9.0, 91.5), (34.5, 15.0, 47.5)


def wheels():
    wheel(*WU); wheel(*WL)
    # swing arm carrying both
    add(ch([(10, 6, 98), (20.5, 2, 97), (10, 24, 98), (20.5, 16, 96), (10, 6, 42), (21.5, 8, 42), (10, 26, 42), (21.5, 22, 44)], .6), 'dark')
    # curved mudguard in front of the lower wheel, flame painted
    cy, cz = WL[1], WL[2] - 1.0

    def bend(outline, r0, r1, n=22):
        """outline in (x, arc degrees below the forward horizontal), wrapped round the wheel centre"""
        o = np.array(outline, float)
        if np.sum(o[:, 0] * np.roll(o[:, 1], -1) - np.roll(o[:, 0], -1) * o[:, 1]) < 0:
            o = o[::-1]
        m = M.extrude(m3d.CrossSection([o]), 1.0).refine_to_length(1.6)

        def f(p):
            r = r0 + (r1 - r0) * p[2]
            t = np.radians(p[1])
            return [p[0], cy - r * np.cos(t), cz - r * np.sin(t)]
        return m.warp(f)
    x0, x1 = 12.8, 28.5
    band = [(x0, -24), (x0 + 6, -27), (x1 - 3.2, -20), (x1, -10), (x1, 44), (x1 - 2, 52), (x0 + 1, 50)]
    add(bend(band, 23.6, 27.2), 'green')
    lip = [(x1 - 1.9, -13), (x1 + .5, -10), (x1 + .5, 44), (x1 - 1.9, 50)]
    add(bend(lip, 23.4, 27.9), 'steelL')
    # flames: one red field at the top breaking into S-shaped tongues, each with a lighter outline
    def tongue(xa, xb, tx, tt, sway, base=-6.0):
        f = np.linspace(0, 1, 15)
        mid = (xa + xb) / 2 + (tx - (xa + xb) / 2) * f + sway * np.sin(f * 2 * np.pi)
        wid = (xb - xa) / 2 * (1 - f) ** .75 * (1 + .35 * np.sin(f * np.pi))
        t = base + (tt - base) * f
        return [(m - w, q) for m, w, q in zip(mid, wid, t)] + [(m + w, q) for m, w, q in zip(mid[::-1], wid[::-1], t[::-1])][1:]
    field = [(13.2, -22), (18.9, -25.2), (25.4, -18), (26.2, -9), (26.2, 22), (25.2, 8), (23.8, -4), (21.4, 0), (18.4, -9), (15.8, 0), (13.2, -5)]
    tongues = [tongue(13.4, 18.0, 15.4, 30, 1.0), tongue(18.6, 24.2, 21.4, 47, -1.5)]
    def cs(o):
        o = np.array(o, float)
        return m3d.CrossSection([o if np.sum(o[:, 0] * np.roll(o[:, 1], -1) - np.roll(o[:, 0], -1) * o[:, 1]) > 0 else o[::-1]])
    # work in millimetres along the arc so the outline is even
    K = 27.2 * np.pi / 180
    mm = lambda o: [(a, b * K) for a, b in o]
    shape = cs(mm(field))
    for q in tongues:
        shape += cs(mm(q))
    limit = cs(mm([(13.0, -23), (18.9, -26.4), (26.5, -19), (26.5, 50), (13.0, 49)]))
    def wrap(c, r0, r1):
        def f(p):
            r = r0 + (r1 - r0) * p[2]
            t = p[1] / 27.2
            return [p[0], cy - r * np.cos(t), cz - r * np.sin(t)]
        return M.extrude(c, 1.0).refine_to_length(1.2).warp(f)
    add(wrap(shape.offset(.85, m3d.JoinType.Round) ^ limit, 26.0, 27.42), 'flame')
    add(wrap(shape ^ limit, 26.0, 27.62), 'orange')
    add(ch([(9, -8, 54), (13.4, -6, 54), (9, 8, 52), (13.4, 8, 52), (9, -6, 32), (13.4, -4, 30), (9, 8, 30), (13.4, 8, 30)], .4), 'dark')


def build():
    PARTS.clear()
    spine(); knee(); thigh(); shoulders_of_shin(); bay(); guards(); ankle(); octhub(); foot(); wheels()
    k = np.tan(np.radians(LEAN))
    return [(m.warp(lambda p: [p[0] + (KZ - p[2]) * k, p[1], p[2]]), mat) for m, mat in PARTS]


def save(path):
    D = {}
    for k, (m, mat) in enumerate(build()):
        mm = m.to_mesh()
        v, f = np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts)
        if len(f):
            D['v%d_%s' % (k, mat)] = v.astype(np.float32); D['f%d_%s' % (k, mat)] = f.astype(np.int32)
    np.savez(path, **D)
    print(len(D) // 2, 'pieces')


if __name__ == '__main__':
    save(sys.argv[1])
