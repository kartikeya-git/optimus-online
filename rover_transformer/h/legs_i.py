"""Folding legs built round the approved sculpt (leg_exact.py).

Authored in the sculpt's own frame: x outward, -y front, z up from the sole, mm, robot pose, side A.
Truck: the leg lies belly down with its back as the deck; the thigh and the knee carriage are pushed DROP mm down into the
hollow shin, claws and heel into the foot, wheels in along their axles and forward to the road.
    to_shin(q)   sculpt frame -> truck frame, for everything from the shin down
    to_thigh(q)  the same for the thigh and the knee carriage, stowed"""
import numpy as np
import manifold3d as m3d
import leg_exact as L
from leg_exact import hull, ch, cyl, uni, slot, half, tube, sx, lerp

M = m3d.Manifold
X0, TAIL, ZS = 21.4, 263.0, 30.7        # truck frame: x = X0 + x, Y = TAIL - z, Z = ZS + y
DROP, SHIFT = 52.0, 4.8                 # knee carriage and thigh: this far down into the shin, and back
KZ, HZ = 113.0, 180.0                   # knee axis, hip pin above the sole
AY, AZ = -4.0, 38.5                     # ankle joint
W2 = 14.2                               # half width of the shin's hollow
WY, WZ, BACK, OUT = -9.7, (91.5, 47.5), 20.0, 6.0      # wheels (truck): y, z; slide back, slide out
WR, WW, WX = 21.0, 15.0, 28.4           # wheel radius, width, centre x (truck)
CLAW, HEEL = 29.0, 15.0                 # claws out, heel out
C = 0.3
ABD = (-1.4, 149.7)                     # abduction pin (x, z), along y


def T(q, t):
    return q.translate([float(a) for a in t])


def frame(q, y0, z0):
    return q.transform(np.array([[1.0, 0, 0, X0], [0, 0, -1.0, z0], [0, 1.0, 0, y0]]))


def to_shin(P):
    return [(frame(q, ZS, TAIL), c) for q, c in P]


def to_thigh(P):
    return [(frame(q, ZS + SHIFT, TAIL + DROP), c) for q, c in P]


def bx(x0, x1, y0, y1, z0, z1):
    return M.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def rotx(q, y, z, deg):
    return q.translate([0, -y, -z]).rotate([deg, 0, 0]).translate([0, y, z])


def roty(q, x, z, deg):
    return q.translate([-x, 0, -z]).rotate([0, deg, 0]).translate([x, 0, z])


def bump(p, r=.62):
    return M.sphere(r, 18).translate([float(a) for a in p])


def dimples(ps, r=.95):
    return uni(M.sphere(r, 18).translate([float(a) for a in p]) for p in ps)


def take(fn, *a):
    """pieces a leg_exact function adds"""
    L.PARTS.clear(); fn(*a)
    P = list(L.PARTS); L.PARTS.clear()
    return P


def less(P, cut, lim=None):
    cut.num_tri()
    out = []
    for q, c in P:
        r = (q if lim is None else q ^ lim) - cut; r.num_tri(); out.append((r, c))
    return out


def join(ds):
    """separate solids as one Manifold, by putting their meshes together (no booleans)"""
    if len(ds) < 2:
        return ds[0] if ds else M()
    V, F, n = [], [], 0
    for d in ds:
        k = d.to_mesh64(); v = np.asarray(k.vert_properties)[:, :3]
        V.append(v); F.append(np.asarray(k.tri_verts).astype(np.uint64) + n); n += len(v)
    return M(m3d.Mesh64(np.vstack(V), np.vstack(F)))


def clean(P, least=0.6):
    """later pieces cut the earlier ones (no shared faces between colours); drop crumbs and whatever is not joined to the main body"""
    out, acc = [], M()
    for q, c in reversed([p for p in P if not p[0].is_empty()]):
        r = q - acc; r.num_tri(); out.append((r, c))      # num_tri() evaluates now: a long chain of lazy cuts eats all memory
        acc = acc + q; acc.num_tri()
    P = out[::-1]
    P = [(join([d for d in q.decompose() if d.volume() > 0.02]), c) for q, c in P if not q.is_empty()]
    for q, _ in P:
        q.num_tri()
    P = [(q, c) for q, c in P if not q.is_empty()]
    D = M.batch_boolean([q for q, _ in P], m3d.OpType.Add).decompose()
    D = sorted(D, key=lambda d: -d.volume())
    loose = [d for d in D[1:] if d.volume() > 0]
    if loose:
        LB = [(np.array(d.bounding_box()), d) for d in loose]

        def off(e):
            b = np.array(e.bounding_box())
            return any((b[:3] >= B[:3] - .01).all() and (b[3:] <= B[3:] + .01).all() and (e ^ d).volume() > .5 * e.volume() for B, d in LB)
        P = [(join([e for e in q.decompose() if not off(e)]), c) for q, c in P]
        P = [(q, c) for q, c in P if not q.is_empty()]
    return P, [round(d.volume(), 1) for d in loose if d.volume() > least]


# ------------------------------------------------------------------ thigh
ZF = 0.79
fz = lambda z: 117.5 + (z - 117.5) * ZF
TK = np.array([(fz(z), max(a * .95, -10.0), b + .5, c * .93, d) for z, a, b, c, d in L.TK])
TZ = np.unique(np.concatenate([np.linspace(TK[0, 0], TK[-2, 0], 20), TK[-2:, 0]]))
TS = [(z, *[float(L.PchipInterpolator(TK[:, 0], TK[:, k])(z)) for k in range(1, 5)]) for z in TZ]


def tchain(g=0.0):
    return [L.tring(a, g) + L.tring(b, g) for a, b in zip(TS[:-1], TS[1:])]


CS = [(117.5, -9.6, -11.2, 8.4), (119.6, -10.9, -13.8, 9.8), (122.0, -12.0, -16.2, 11.0), (124.4, -12.9, -18.2, 12.2), (126.8, -13.4, -19.8, 13.0), (129.6, -13.7, -21.2, 13.9), (132.4, -13.8, -22.2, 14.6)]
CR = [[(xi * .30, yf - .5, z), (xi * .62, yf + .8, z), (xi * .88, yf + 4.0, z), (xi, yf + 8.6, z), (xi, yb - 6.5, z), (xi * .84, yb - 2.0, z), (xi * .45, yb + .3, z), (0, 0, z)] for z, xi, yf, yb in CS]


def thigh_env(g):
    """convex slices of the thigh's envelope, grown by g, for sweeps"""
    lim = bx(-13.8 - g + .8, 13.8 + g - .8, -60, 60, 0, 400)
    E = [hull(p) ^ lim for p in tchain(g)]
    gc = g - .8
    for a, b in zip(CR[:-1], CR[1:]):
        E.append(hull([(x - gc if x < 0 else x, y + (gc if y > 0 else -gc), z) for x, y, z in a + b]))
    return E


def yz(P, x0, x1):
    return hull([(x, y, z) for x in (x0, x1) for y, z in P])


def thigh():
    P = []
    B = uni(hull(p) for p in tchain())
    big = lambda g: uni(hull(p) for p in tchain(g))
    core = big(-.55)
    room = cyl((-30, 0, KZ), (-8.55, 0, KZ), 9.2, n=64) + cyl((8.55, 0, KZ), (30, 0, KZ), 9.2, n=64)
    bay = hull([(x, y, fz(z)) for x, y, z in ((-30, -13.0, 131), (-30, 9.5, 129), (-5.5, -11.5, 134), (-5.5, 7.5, 131), (-30, -14.0, 163), (-30, 9.5, 163), (-5.5, -11.5, 163), (-5.5, 7.5, 163))])
    gap = hull([(x, y, fz(z)) for x, y, z in ((9.4, -10.6, 126), (9.4, 0.5, 124.5), (9.4, -13.6, 146), (9.4, 1.5, 146), (9.4, -13.0, 175), (9.4, 0.5, 175),
                                             (40, -13.5, 122), (40, 1.5, 120), (40, -14.4, 146), (40, 2.5, 146), (40, -14.0, 175), (40, 1.5, 175))])
    cut = room + bay + gap
    up = big(.8) ^ half((-2, -24, fz(139.0)), (.32, 0, 1)) ^ half((0, -9.5, 150), (0, -1, 0)) - half((-9.6, -14, 150), (-1, .55, 0))
    lowp = big(.4) ^ half((-2, -24, fz(138.4)), (-.32, 0, -1)) ^ half((-1.6, -20, 130), (1, 0, -.10)) ^ half((0, -4, 130), (0, -1, 0)) ^ half((0, -15, 118.6), (0, -.2, 1))
    side = big(.7) ^ half((8, -3, 140), (1, .25, 0)) ^ half((0, 2.6, 140), (0, 1, .0)) ^ half((0, 12, 140), (0, -1, 0)) ^ half((0, 0, 148), (0, -.1, -1)) ^ half((0, 0, 121), (0, 0, 1))
    side -= half((0, 0, fz(139.4)), (0, 0, 1)) ^ half((0, 0, fz(140.2)), (0, 0, -1))
    rear = big(.7) ^ half((0, 8, 140), (0, 1, 0)) ^ half((-7.2, 0, 140), (1, 0, 0)) ^ half((8.6, 0, 140), (-1, 0, 0)) ^ half((0, 0, 147), (0, 0, -1)) ^ half((0, 0, 121.5), (0, 0, 1))
    front = (B + up + lowp) - cut
    nF, zu = (.06, -1, -.30), (0.02, 0, 1)
    cw = np.array([3.2, -20.4, fz(131.8)])
    front -= slot(cw, nF, zu, 7.6, 8.4, (-2.2, 9))
    c2, n2, u2 = np.array([-4.3, -24.4, fz(147.4)]), (-.05, -1, -.06), (.16, 0, 1)
    front -= slot(c2, n2, u2, 3.0, 6.8, (-1.4, 9))
    for z in (119.4, 121.0, 122.6):
        front -= slot((4.0, float(np.interp(z, TK[:, 0], TK[:, 2])) - .4, z), (.06, -1, -.5), (0, -.5, 1), 7.0, .8, (-.8, 9))
    s = (.45, 0, 1); o = fz(150)
    front -= (half((9.6, 0, o), s) - half((9.8, 0, o + .35), s)) - core
    P += [(front, 'silver'), (side - cut, 'silver'), (rear, 'silver')]
    P += [(slot(cw, nF, zu, 7.4, 8.2, (-3.2, -2.0)), 'black'), (slot(cw, nF, zu, 3.6, 6.4, (-2.6, -1.0)), 'bronze')]
    for k in (-1, 0, 1):
        P.append((slot(cw + (0, 0, k * 1.9), nF, zu, 4.4, .7, (-2.6, -.6)), 'steel'))
    P.append((slot(cw, nF, zu, 8.8, 9.6, (-1.6, -.25)) - slot(cw, nF, zu, 7.4, 8.2, (-9, 9)), 'steelL'))
    P.append((slot(c2, n2, u2, 2.8, 6.6, (-2, -1.2)), 'black')); P.append((slot(c2 + (-.4, 0, -.2), n2, u2, 1.2, 4.8, (-2, -.2)), 'steel'))
    P.append((slot(c2, n2, u2, 3.9, 7.7, (-1.2, .1)) - slot(c2, n2, u2, 2.8, 6.6, (-9, 9)), 'silver'))
    for q, r in (((1.0, -24.4, 152.4), 2.9), ((2.6, -25.0, 146.4), 3.3)):
        q = np.array(q); d = np.array([.05, -1, .16 if q[2] > 150 else .04]); d /= np.linalg.norm(d)
        P.append((cyl(q - d * 2, q + d * .7, r, n=44, c=.4) - cyl(q + d * .2, q + d * 9, r * .74, n=40), 'silver'))
        P.append((cyl(q - d * 1, q + d * .8, r * .60, n=36, c=.25) - cyl(q + d * .2, q + d * 9, r * .36, n=28), 'steelL'))
        P.append((cyl(q - d * 1, q + d * .8, r * .22, n=20, c=.12), 'dark'))
    # scooped cradle round the inner side
    secs = CR
    cr = uni(hull(a + b) for a, b in zip(secs[:-1], secs[1:]))
    cr -= hull([(x, -3.6 + 9.6 * np.cos(t), 135.2 + 9.6 * np.sin(t)) for x in (-40, -5.4) for t in np.linspace(0, 2 * np.pi, 48, endpoint=False)])
    cr -= half((0, -12, 131.6), (0, -.7, 1)) + half((0, 9, 131.0), (0, .25, 1)) + room
    n = (-1, -.45, -.25); cv = np.array([-11.7, -9.4, 122.6])
    cr -= slot(cv, n, (-.15, 0, 1), 3.2, 6.2, (-1.0, 9))
    P.append((cr, 'silver')); P.append((slot(cv, n, (-.15, 0, 1), 3.0, 6.0, (-1.8, -.8)), 'black'))
    for k in range(5):
        P.append((slot(cv + (0, 0, (k - 2) * 1.15), n, (-.15, 0, 1), 3.0, .55, (-1.4, -.15)), 'steel'))
    cc, dd = np.array([-12.9, 5.2, 126.0]), np.array([-1.0, .0, 0])
    P.append((cyl(cc - dd * 1.4, cc + dd * .8, 3.0, n=40, c=.3) - cyl(cc + dd * .2, cc + dd * 9, 2.2, n=36), 'silver')); P.append((cyl(cc - dd * 1.4, cc + dd * .6, 1.5, n=30, c=.2), 'steel'))
    # machinery in the two bays
    P.append((ch([(x, y, fz(z)) for x in (-3.0, -6.0) for y, z in ((-11.5, 131), (8.0, 131), (-12.0, 160), (8.0, 160))], .4), 'black'))
    for a, b, r, m, ax in (((-9.0, -5.6, 152), (-10.6, -8.0, 126.6), 2.2, ('bronze', 'steel', 'steel'), (1, .2, 0)), ((-8.8, 2.6, 150), (-10.2, .4, 127), 1.45, ('steel', 'bronze', 'bronze'), (1, .2, 0)),
                           ((11.0, -6.6, 151), (11.4, -4.4, 126.5), 1.35, ('steelL', 'bronze', 'bronze'), (0, 1, 0))):
        P += take(L.ram, a, b, r, m, ax)
    P.append((ch([(x, y, fz(z)) for x in (8.0, 10.1) for y, z in ((-9.8, 127), (0, 126), (-12.4, 162), (0, 162))], .3), 'black'))
    for k in range(6):
        z = 126.5 + k * 3.9
        P.append((ch([(x, y, z + h) for x, a in ((-5, 0), (-7.6, .8)) for y in (-10 + a, 6.8 - a) for h in (a * .4, 2.2 - a * .4)], .25), 'dark' if k % 2 else 'steel'))
        P.append((ch([(x, y, z + h) for x, a in ((9.6, 0), (11.4, .8)) for y in (-11.4 + a, .6 - a) for h in (a * .4, 2.2 - a * .4)], .25), 'dark' if k % 2 else 'steel'))
    # links seen from behind, neck and the ringed knee drum
    P.append((yz([(-7.6, 114), (6.6, 114), (-9.4, 124), (7.6, 124)], -8.3, 8.3), 'dark'))
    for x0, x1, r, m in ((-8.5, 8.5, 6.6, 'black'), (-8.4, -5.7, 8.7, 'steel'), (-5.1, -2.9, 8.1, 'steel'), (2.9, 5.1, 8.1, 'steel'), (5.7, 8.4, 8.7, 'steel'), (-2.4, 2.4, 7.3, 'dark'), (-7.5, -6.6, 9.2, 'silver'), (6.6, 7.5, 9.2, 'silver')):
        P.append((cyl((x0, 0, KZ), (x1, 0, KZ), r, n=64, c=.3), m))
    # joint cuts: knee pin, lock-key holes, fan slot and pin for the abduction tongue, room for the carrier
    ax, az = ABD
    holes = cyl((-20, 0, KZ), (20, 0, KZ), 2.35, n=40)
    for a in (0, 30, 60, 90):
        t = np.radians(KEY_A + a)
        q = np.array([0, KEY_R * np.cos(t), KZ + KEY_R * np.sin(t)])
        holes += cyl(q + (4.6, 0, 0), q + (20, 0, 0), 1.35, n=24)
    holes += dimples([(s * 8.55, 6.9 * np.sin(np.radians(a)), KZ - 6.9 * np.cos(np.radians(a))) for s in (-1, 1) for a in range(0, 91, 15)], .85)
    holes += dimples([(ax + 9.0 * np.sin(np.radians(a)), 4.25, az + 9.0 * np.cos(np.radians(a))) for a in (0, 11, 22, 33)], .75)
    tong = bx(ax - 4.4 - C, ax + 4.4 + C, -4.0 - C, 4.0 + C, az, 180) + cyl((ax, -4.0 - C, az), (ax, 4.0 + C, az), 4.7, n=48)
    holes += uni(roty(tong, ax, az, a) for a in np.linspace(-1.5, 34.5, 14))
    car = (bx(ax - 11.1, ax + 11.1, -14.9, 14.9, az, 220) - cyl((ax, -40, az), (ax, 40, az), 13.5, n=120)) + bx(ax - 11.1, ax + 11.1, -14.9, 14.9, az + 12, 220)
    holes += uni(roty(car, ax, az, a) for a in np.linspace(0, 33, 12))
    holes += hull([(x, y, z) for x in (-40, 40) for y, z in ((13.0, 149.5), (40, 146), (40, 200), (13, 200))])      # the deck piece on the hip yoke
    lim = bx(-13.8, 13.8, -25.9, 15.5, 100, 160.0)
    lim = lim ^ (big(.8) + uni(hull(a + b) for a, b in zip(CR[:-1], CR[1:])) + bx(-9.2, 9.2, -9.4, 9.4, 100, 126))
    P = less(P, holes, lim)
    P.append((cyl((ax, -5.6, az), (ax, 5.6, az), 2.0, n=32), 'silver'))
    P.append((M.sphere(0.45, 16).translate([ax, 4.25, az - 9.0]) ^ bx(-20, 20, 0, 40, 0, 300), 'steel')) if False else None
    return clean([p for p in P if p])


KEY_R, KEY_A = 5.2, -100.0


# ------------------------------------------------------------------ knee carriage: V prongs, ram, discs
def prong(s):
    A = [(8.8, -9.0, 118.0), (12.4, -7.5, 114.5), (13.7, -3.0, 113.0), (9.4, -3.5, 117.5)]
    B = [(8.7, -17.0, 107.0), (12.0, -16.0, 105.5), (13.8, -9.0, 102.5), (9.0, -9.4, 105)]
    D = [(9.0, -15.4, 95.4), (10.8, -14.6, 94.6), (13.0, -8.6, 94.2), (9.4, -8.6, 95.4)]
    return [sx(A + B, s), sx(B + D, s)]


def carriage_env(g):
    E = []
    for s in (-1, 1):
        for p in prong(s):
            E.append(hull(np.concatenate([np.array(p) + v * g for v in L.SPH * 1.2])))
        E.append(bx(*sorted((s * (8.9 - g), s * (13.8 + g))), -8.8 - g, 8.8 + g, 93.0 - g, 122.0 + g))
        r = bx(*sorted((s * 13.0, s * (14.8 + g))), -2.0 - g, 1.0 + g, 93.0 - g, 110 + g)
        E.append(r)
    E.append(bx(-9.4, 9.4, -15.4 - g, -9.0, 97.8 - g, 113))
    E.append(cyl((-9, 0, KZ), (9, 0, KZ), 9.3 + g, n=64))
    E.append(bx(-3.2, 3.2, -16.4 - g, -8, 100.4 - g, 119))
    return E


def carriage():
    P = []
    for s in (-1, 1):
        q = uni(ch(p, .5) for p in prong(s))
        P.append((q, 'silver'))
        # side plate with its rail (runs in a groove in the shin's wall)
        P.append((ch([(s * x, y, z) for x in (9.0, 13.8) for y, z in ((-8.4, 96), (-6.8, 94.4), (6.8, 94.4), (8.4, 96), (8.6, 108), (-8.6, 108))], .3), 'dark'))
        P.append((ch([(s * x, y, z) for x in (13.2, 14.7) for y, z in ((-1.9, 95.0), (.9, 95.0), (-1.9, 108.5), (.9, 108.5))], .2) + bump((s * 14.6, -.5, 97.0)), 'steel'))
        # disc
        d = np.array([s, 0, 0]); c = np.array([s * 8.95, 0, KZ]); r = 8.7
        mat = 'bronze'
        P.append((cyl(c, c + d * 3.0, r, n=60, c=.25) + cyl(c + d * 3.0, c + d * 4.85, r, r * .80, 60) - cyl(c + d * 3.6, c + d * 9, r * .64, r * .74, 60), mat))
        f = cyl(c + d * .5, c + d * 4.1, r * .62, n=56, c=.3) - cyl(c + d * 3.3, c + d * 9, r * .40, n=48)
        for k in range(8):
            t = k * np.pi / 4; q = c + r * .51 * np.array([0, np.cos(t), np.sin(t)])
            f -= cyl(q + d * 3.6, q + d * 7, r * .05, n=10)
        P.append((f, 'steel')); P.append((cyl(c + d * .5, c + d * 4.0, r * .33, n=40, c=.3) - cyl(c + d * 2.9, c + d * 9, r * .17, n=30), 'silver'))
        P.append((cyl(c + d * .5, c + d * 3.4, r * .11, n=20, c=.15), 'bronze'))
    P.append((cyl((-13.0, 0, KZ), (13.0, 0, KZ), 2.0, n=40), 'silver'))
    # bridge under the drum's front with ribs, ram and hoses
    P.append((ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((9.6, -14.6, 111), (9.6, -14.6, 97.8), (9.6, -11.2, 97.8), (9.6, -9.7, 104), (9.6, -10.4, 111))], .4), 'dark'))
    for k in range(6):
        z = 98.2 + k * 2.1
        P.append((ch([(s * 7.6, y, z + h) for s in (-1, 1) for y, h in ((-15.3, .1), (-15.3, 1.0), (-13, 0), (-13, 1.1))], .2), 'steel'))
    top, bot = np.array([0, -12.0, 116.0]), np.array([0, -14.0, 101.8])
    P.append((ch([(s * 2.6, y, z) for s in (-1, 1) for y, z in ((-9.9, 116.8), (-13.4, 116.6), (-14.6, 113.2), (-10.2, 112.4))], .4), 'bronze'))
    P.append((cyl(lerp(top, bot, .1), bot, 1.9, n=28), 'bronze')); P.append((cyl(lerp(top, bot, .22), lerp(top, bot, .34), 2.4, n=28, c=.3), 'bronze'))
    P.append((cyl(lerp(top, bot, .78), lerp(top, bot, 1.0), 2.4, n=28, c=.35), 'bronze')); P.append((cyl(lerp(top, bot, .72), lerp(top, bot, .79), 2.15, n=28, c=.1), 'steel'))
    for s in (-1, 1):
        P.append((tube([(s * 5.6, -11.8, 112), (s * 5.0, -14.0, 106), (s * 4.4, -14.2, 100.6)], .8), 'steel'))
    # clearances: the drum, the thigh as it bends back, the lock key
    t = np.radians(KEY_A); q = np.array([0, KEY_R * np.cos(t), KZ + KEY_R * np.sin(t)])
    for s in (-1, 1):
        P.append((bump((s * 9.05, 0, KZ - 6.9)) ^ bx(-12, 12, -20, 20, 90, 130), 'steel'))
    cuts = cyl((-8.75, 0, KZ), (8.75, 0, KZ), 9.5, n=72) - cyl((-9, 0, KZ), (9, 0, KZ), 2.0, n=40)
    cuts += cyl(q + (4, 0, 0), q + (20, 0, 0), 1.4, n=28) + cyl(q + (11.6, 0, 0), q + (20, 0, 0), 2.1, n=32)
    E = thigh_env(1.15); lo = E[:8] + E[len(TS) - 1:][:4]
    cuts += uni(rotx(e, 0, KZ, -a) for a in np.linspace(0, 90, 16) for e in lo)
    B_ = [p for p in P if p[0].volume() < 1.2 and p[1] == 'steel']
    return clean(less(P, cuts) + B_)


def key():
    t = np.radians(KEY_A); q = np.array([0, KEY_R * np.cos(t), KZ + KEY_R * np.sin(t)])
    return [(cyl(q + (5.2, 0, 0), q + (12.0, 0, 0), 1.05, n=24, c=.2) + cyl(q + (11.9, 0, 0), q + (13.7, 0, 0), 1.75, n=28, c=.25), 'amber')]


def group_sweep(g=C, v0=0.0):
    """the hollow of the shin: everything that rides down into it, swept (convex pieces: hull of both ends)"""
    v = np.array([0, SHIFT, -DROP])
    env = thigh_env(g + .8) + carriage_env(g)
    env.append(bx(ABD[0] - 11.4, ABD[0] + 11.4, -15.2, 15.2, 145, 172))
    out = []
    for e in env:
        if e.is_empty():
            continue
        p = np.asarray(e.to_mesh().vert_properties)[:, :3]
        out.append(hull(np.concatenate([p, p + v])))
    return uni(out)


# ------------------------------------------------------------------ shin
BY = 26.0                                 # deck plane


TOP = [(-30, 97), (-24.6, 97.5), (-18, 107.0), (-13, 104.6), (-6.5, 101.2), (1, 98.8), (8.5, 103.8), (14.6, 113.6), (20, 114.4), (26.8, 113.0), (40, 113), (40, 140), (-30, 140)]


def shell():
    """(green shell, dark rail blocks): a wall 1.5 mm thick round the hollow, the box under the deck, blocks for the axle slots"""
    q = group_sweep(C + 1.5) ^ bx(-16.4, 16.5, -30, 24, 44.0, 118)
    q += hull([(x, y, z) for x, y, z in ((-15.9, 10, 45), (16.5, 10, 45), (-15.9, BY, 45), (16.5, BY, 45), (-15.9, 6, 96), (16.5, 6, 96), (-15.9, BY, 96), (16.5, BY, 96))])
    for a, b in ((-20.8, -14.5), (14.5, 18.8)):
        q += ch([(x, y, z) for x in (a, b) for y, z in ((12, 95), (BY + .6, 92), (BY + .6, 112.0), (24, 113.2), (12, 108))], .4)
    prism = M.extrude(m3d.CrossSection([np.array(TOP, float)]), 80).transform(np.array([[0, 0, 1.0, -40], [1.0, 0, 0, 0], [0, 1.0, 0, 0]]))
    q -= prism
    q -= bx(-8.5, 8.5, -40, -9, 95.6, 140)
    rails = uni(ch([(x, y, z + h) for x in (14.0, 19.0) for y in (-14.0, 24.6) for h in (-6.4, 6.4)], .5) for z in WZ)
    return q, rails


def knee_bend_room():
    lo = thigh_env(1.55)
    return uni(rotx(e, 0, KZ, -a) for a in np.linspace(0, 91, 27) for e in lo) + uni(rotx(bx(-9.4, 9.4, -9.6, 9.6, 113, 126), 0, KZ, -a) for a in np.linspace(0, 90, 19))


def deck():
    """the leg's back: flush panels with a louvred spine; it is the truck's deck"""
    P = []
    # blades down both edges and the crossing upper plate, 1 mm proud, bevelled
    for s, xa, xb in ((-1, 15.2, 20.6), (1, 13.2, 18.6)):
        P.append((ch([(s * x, y, z) for x, y, z in ((xa - 6.0, BY - 3, 93.0), (xa - 6.6, BY + .7, 91.4), (xb - .4, BY + .7, 91.4), (xb, BY - 3, 93.6), (xa - 6.0, BY - 3, 58), (xa - 6.6, BY + .7, 59), (xa - 3.4, BY + .7, 49.0), (xa - 3.4, BY - 3, 48.4), (xb, BY - 3, 48.4), (xb - .4, BY + .7, 49))], .45), 'green'))
    P.append((ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((14.4, BY - 3, 96.6), (14.0, BY + .7, 95.8), (14.4, BY - 3, 92), (14.0, BY + .7, 92))], .3), 'green'))
    # louvred channel
    P.append((bx(-5.4, 5.4, BY - 3.4, BY - 2.0, 48.0, 90.4), 'black'))
    for k in range(13):
        z = 50.4 + k * 3.06
        P.append((ch([(s * 5.2, y, z + h) for s in (-1, 1) for y, h in ((BY - 3.0, -.2), (BY - 3.0, 1.0), (BY + .2, .5), (BY + .2, 1.7))], .2), 'steel'))
    fr = ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((8.4, BY - 2.6, 94.4), (7.6, BY + .7, 93.4), (8.4, BY - 2.6, 47.8), (7.6, BY + .7, 48.6))], .4) - bx(-5.4, 5.4, 0, 60, 49.6, 90.2)
    P.append((fr, 'silver'))
    for x0, x1 in ((-19.4, -16.0), (15.8, 17.8)):
        P.append((ch([(x, y, z) for x in (x0, x1) for y, z in ((BY - 2, 108.4), (BY + .75, 107.8), (BY - 2, 99.4), (BY + .75, 100))], .25), 'amber'))
    return P


def bay_inner():
    """the machinery side of the picture, in relief on the hollow shin's inner wall"""
    P = [(bx(-16.4, -14.6, -9.0, 20, 46.0, 88), 'black')]
    for k in range(8):
        z = 47.6 + k * 4.2
        P.append((ch([(x, y, z + h) for x, a in ((-15.8, 0), (-17.4, .7)) for y in (-1 + a, 13 - a) for h in (a * .4, 2.6 - a * .4)], .25), 'dark'))
    P.append((ch([(-15.4, -9.0, 79), (-18.6, -5.4, 80), (-19.0, -2.6, 78.6), (-15.4, -2, 82), (-15.4, -8.6, 59), (-18.2, -5.8, 58), (-18.6, -3.0, 59), (-15.4, -1.6, 57)], .45), 'silver'))
    P.append((ch([(-16, -8, 73), (-19.4, -4.8, 72), (-19.6, -2.8, 72), (-16, -8, 64), (-19.3, -5.0, 64), (-19.5, -3, 64)], .3), 'steel'))
    P += take(L.ram, (-18.0, 5.4, 88.5), (-17.4, 2.2, 53.0), 2.45, ('silver', 'bronze', 'bronze'), (1, .2, 0))
    P += take(L.ram, (-17.6, 12.6, 84.0), (-17.0, 11.2, 49.0), 1.7, ('bronze', 'bronze', 'steel'), (1, .2, 0))
    c, d = np.array([-14.6, 1.0, 51.4]), np.array([-1.0, 0, 0])
    P.append((cyl(c, c + d * 6.2, 5.4, n=52, c=.7) - cyl(c + d * 4.4, c + d * 9, 2.9, n=36), 'bronze')); P.append((cyl(c, c + d * 6.4, 4.1, n=48, c=.25) - cyl(c + d * 4.2, c + d * 9, 2.6, n=36), 'steel'))
    P.append((tube([(-16.4, 9.0, 82), (-17.2, 9.4, 70), (-16.8, 8.6, 56)], .7), 'dark'))
    # long blade down the back edge
    out = [(14.5, 96), (25.6, 97.5), (25.8, 47.2), (21.5, 46.6), (18.6, 52), (15.4, 72), (13.6, 86)]
    P.append((ch([(-14.8, y, z) for y, z in out] + [(-20.8, 19.6 + (y - 19.6) * .82, 72 + (z - 72) * .96) for y, z in out], .45), 'green'))
    return P


def wings():
    P = take(L.shoulders_of_shin)
    keep_ = [P[0], P[1], P[2], P[3], P[4]]                    # inner front and rear lobes; outer front, rear and rim
    lim = bx(-21.0, 19.0, -23.2, BY, 40, 125)
    return [(q ^ lim, c) for q, c in keep_]


def guards():
    P = []
    for q, c in take(L.guards):
        s = -1 if q.bounding_box()[0] < 0 else 1
        P.append((T(q, (s * 3.0, -.6, 1.0)) ^ bx(-21, 19.0, -23.2, 30, 0, 200), 'green'))
    return P


def channels(g=C):
    """T-slots across the outer wall for the two axle slides"""
    q = M()
    for z in WZ:
        q += hull([(x, y, z + h) for y in (-24, WY + BACK + 14 + g) for x, h in ((16.7 - g, -4.2 - g), (16.7 - g, 4.2 + g), (19.2, -3.12 - g), (19.2, 3.12 + g))])
    return q


def shin(tunnel, foot_room):
    SP = take(L.spine)
    P = [SP[0], SP[1]] + SP[6:]                               # without the prongs and their liners: they ride on the knee
    f_ = lambda z: -20.6 + (82.4 - z) * 3.0 / 24.8
    P = [(q, c) for q, c in P if not (c == 'steelL' and q.volume() < 40)]
    for i in range(8):
        z = 61.2 + i * 2.32; w = np.interp(z, [60, 78.2], [4.95, 5.5])
        P.append((ch([(s * w, f_(z) + y, z + h) for s in (-1, 1) for y, h in ((.35, .2), (.35, -.85), (3.0, 1.1), (3.0, .0))], .18), 'steelL'))
    # stubs of the V that stay on the shin, in front of the thigh's bevelled corners
    for s in (-1, 1):
        P.append((ch(sx([(6.4, -23.6, 91), (10.8, -23.0, 90), (14.4, -18.0, 91), (9.0, -18.6, 92), (8.8, -23.8, 107.0), (12.2, -21.8, 106.6), (15.4, -16.0, 105.6), (12.8, -16.6, 109.4), (9.6, -20.8, 110.4)], s), .5), 'silver'))
    sh, rails = shell()
    fr = lambda z: -20.6 + (82.4 - z) * 3.0 / 24.8
    sh -= hull([(s * x, y, z) for s in (-1, 1) for x, y, z in ((3.2, -26, 86.2), (3.6, -26, 90.0), (3.2, -22.0, 86.2), (3.6, -22.0, 90.0))])
    sh -= hull([(s * x, fr(z) + d, z) for s in (-1, 1) for d in (-5, 2.4) for x, z in ((5.35, 78.4), (4.75, 59.6))])
    line = group_sweep(C + .7) ^ bx(-15.0, 15.0, -30, 25, 47, 118)
    P += [(sh - line, 'green'), (sh ^ line, 'black'), (rails, 'dark')]
    P += wings() + bay_inner() + guards() + deck()
    # amber canister and small ram on the outer side, between the two slots
    a, b = np.array([16.6, -7.6, 84.0]), np.array([16.6, -8.2, 55.0])
    P.append((cyl(a, lerp(a, b, .3), 1.3, n=24, c=.2), 'silver')); P.append((cyl(lerp(a, b, .22), lerp(a, b, .80), 2.4, n=8, c=.7), 'amber'))
    P.append((cyl(lerp(a, b, .78), lerp(a, b, .9), 1.7, n=24, c=.2), 'steel')); P.append((cyl(lerp(a, b, .88), b, 1.2, n=20, c=.2), 'silver'))
    P.append((bx(15.6, 16.9, -8.4, 22, 53, 86), 'dark'))
    for k in range(7):
        z = 55.4 + k * 4.2
        P.append((ch([(x, y, z + h) for x, e in ((16.4, 0), (17.8, .7)) for y in (-2 + e, 19 - e) for h in (e * .4, 2.6 - e * .4)], .25), 'steel' if k % 2 else 'dark'))
    # floor over the ankle and the clevis for the pitch pin
    cl = M()
    for s in (-1, 1):
        cl += hull([(s * x, y, z) for x in (6.4, 8.5) for y, z in ((AY - 6, 47), (AY + 6, 47), (AY - 4.4, AZ - 3), (AY + 4.4, AZ - 3), (AY - 2, AZ - 4.6), (AY + 2, AZ - 4.6))])
    floor = bx(-8.5, 8.5, -15.0, 22.0, 44.0, 52.0)
    P.append((cl + floor, 'dark'))
    cuts = tunnel + knee_bend_room() + channels() + foot_room + uni(T(M.cube([12.6, 12.6, 10.6], True).rotate([p, 0, 0]), (0, AY, AZ)) for p in (-16, -8, 0, 8, 16)) + cyl((-20, AY, AZ), (20, AY, AZ), 2.1, n=32)
    cuts += dimples([(s * 14.95, -.5 + a * SHIFT, 97.0 - a * DROP) for s in (-1, 1) for a in (0, 1)])
    cuts += dimples([(16.35, WY + 4 + a * BACK, z) for z in WZ for a in (0, 1)])
    lim = bx(-21.0, 19.0, -24.6, BY + .75, 30, 130)
    cuts += bx(12.0, 30, 21.6, 60, 30, 44.6)                 # the end of the deck (heel) starts here
    cuts.num_tri()
    P = less(P, cuts, lim)
    P.append(((cl - cyl((-20, AY, AZ), (20, AY, AZ), 2.1, n=32) - tunnel), 'dark'))
    return clean(P)


# ------------------------------------------------------------------ wheels, axle slides, fenders
def arc(r0, r1, a0, a1, x0, x1, n=40, cy=0.0, cz=0.0):
    """band round the wheel axis; angles from +y (back / truck top) towards +z"""
    t = np.radians(np.linspace(a0, a1, n))
    return uni(hull([(x, cy + r * np.cos(u), cz + r * np.sin(u)) for x in (x0, x1) for r in (r0, r1) for u in t[i:i + 2]]) for i in range(n - 1))


def flames(cy, cz, flip):
    """flame tongues on a fender, pointing from the +z end (flip=1) or the -z end"""
    X = lambda u: 19.4 + u
    R = 24.9
    def tongue(xa, xb, tx, l, sway):
        f = np.linspace(0, 1, 13); mid = (xa + xb) / 2 + (tx - (xa + xb) / 2) * f + sway * np.sin(f * 2 * np.pi); w = (xb - xa) / 2 * (1 - f) ** .75 * (1 + .35 * np.sin(f * np.pi))
        t = l * f
        return [(m - a, q) for m, a, q in zip(mid, w, t)] + [(m + a, q) for m, a, q in zip(mid[::-1], w[::-1], t[::-1])][1:]
    def cs(o):
        o = np.array(o, float)
        return m3d.CrossSection([o if np.sum(o[:, 0] * np.roll(o[:, 1], -1) - np.roll(o[:, 0], -1) * o[:, 1]) > 0 else o[::-1]])
    S = cs([(.6, -14), (15.6, -14), (15.6, 0), (15.2, 6), (13.8, 1), (11, 3), (8.4, -1), (5.6, 3), (3.0, 0), (.6, 4)])
    for a in ((.8, 5.0, 2.2, 21, .8), (5.4, 10.6, 8.6, 32, -1.3), (10.8, 15.2, 13.6, 18, .7)):
        S += cs(tongue(*a))
    lim = cs([(.45, -13.4), (15.8, -13.4), (15.8, 45), (.45, 45)])
    out = []
    for c, r1, m in ((S.offset(.7, m3d.JoinType.Round) ^ lim, R + .22, 'flame'), (S ^ lim, R + .42, 'orange')):
        q = M.extrude(c, 1.0).refine_to_length(1.4)
        def f(p, r1=r1):
            r = R - .6 + (r1 - R + .6) * p[2]; t = np.radians(35) - p[1] / R
            return [X(p[0]), cy + r * np.cos(t), cz + flip * r * np.sin(t)]
        q = q.warp(f)
        if q.volume() < 0:
            mm = q.to_mesh(); q = M(m3d.Mesh(mm.vert_properties, np.asarray(mm.tri_verts)[:, ::-1].copy()))
        out.append((q, m))
    return out


def axle(k):
    """axle slide: a dovetail tongue in the shin's outer wall, and the axle its wheel turns and slides on"""
    z = WZ[k]
    q = ch([(x, WY + y, z + h) for y in (-6.0, 13.6) for x, h in ((16.8, -4.0), (16.8, 4.0), (19.0, -2.9), (19.0, 2.9))], .15)
    q += bump((16.85, WY + 4, z))
    if k:
        q -= dimples([(19.15, WY + b, z) for b in (-5.4, 5.4)], .8)
    P = [(q, 'dark')]
    c = np.array([0, WY, z])
    P.append((cyl(c + (17.4, 0, 0), c + (32.4, 0, 0), 3.3, n=36), 'steelL')); P.append((cyl(c + (30.9, 0, 0), c + (32.6, 0, 0), 4.3, n=36, c=.4), 'steelL'))
    if k == 0:
        P += fender(k, True)
    else:
        P.append((cyl(c + (20.55, 0, 0), c + (20.8, 0, 0), 3.8, n=36, c=.1), 'steelL'))
    return clean(P)


def fender(k, fixed=False):
    z = WZ[k]
    a0, a1 = -60, 60
    q = arc(22.4, 24.9, a0, a1, 19.4, 35.9, cy=WY, cz=z)
    q += arc(21.6, 24.9, a0, a1, 35.0, 36.4, cy=WY, cz=z) if False else M()
    web = hull([(x, WY + r * np.cos(np.radians(a)), z + r * np.sin(np.radians(a))) for x in (19.4, 20.3) for r, a in ((23.5, -30), (24, 0), (23.5, 30), (6.5, 90), (6.5, -90), (6.5, 45), (6.5, -45), (6.5, 180), (6.5, 135), (6.5, -135))])
    lip = arc(24.0, 25.5, a0, a1, 34.6, 36.4, cy=WY, cz=z)
    P = [(q, 'green'), (web, 'dark'), (lip, 'steelL')] + flames(WY, z, 1 if k == 0 else -1)
    if not fixed:
        P.append((bump((19.45, WY + 5.4, z), .6), 'dark'))
        b = cyl((10, WY, z), (30, WY, z), 3.6, n=40)
        P = less(P, b)
    return P if fixed else clean(P)


def wheel(k):
    P = [(T(q.scale([WW / 21.6, 1, 1]), (WX, WY, WZ[k])), c) for q, c in take(L.wheel, 0.0, 0.0, 0.0, WR, 21.0)[:-2] if c != 'dark']
    c = np.array([WX, WY, WZ[k]]); h = WW / 2
    P.append((cyl(c - (h - .15, 0, 0), c + (h - 1.2, 0, 0), 6.6, n=44, c=.4), 'steel'))
    bore = cyl(c - (h + 2, 0, 0), c + (h - 2.4, 0, 0), 3.6, n=40) + cyl((30.7 - OUT, WY, WZ[k]), (32.9, WY, WZ[k]), 4.65, n=40)
    bore -= cyl((28.0, WY, WZ[k]), (28.6, WY, WZ[k]), 6, n=40) - cyl((27, WY, WZ[k]), (30, WY, WZ[k]), 4.15, n=40)      # the wheel clicks past this ring
    P = less(P, bore)
    return clean(P)


# ------------------------------------------------------------------ foot
def ankle_block():
    P = [(ch([(s * 6.0, AY + a, AZ + b) for s in (-1, 1) for a, b in ((-6, -3.4), (-6, 3.4), (-3.6, 5), (3.6, 5), (6, 3.4), (6, -3.4), (3.6, -5), (-3.6, -5))], .3), 'steel'),
         (cyl((-8.4, AY, AZ), (8.4, AY, AZ), 1.8, n=32), 'silver'), (cyl((0, AY - 10.6, AZ), (0, AY + 10.6, AZ), 1.8, n=32), 'silver')]
    return clean(P)


CAVITY = (-14.9, 14.9, -40.0, 15.4, -1.0, 28.6)


def foot():
    A = take(L.ankle)
    A += [(bx(*sorted((s_ * 14.9, s_ * 19.2)), -9, 18, 1.2, 14), 'dark') for s_ in (-1, 1)]
    H = take(L.octhub)
    P = []
    for q, c in A:
        P.append((q, c))
    lug = M()
    for y0, y1 in ((AY - 11.0, AY - 6.4), (AY + 6.4, AY + 11.0)):
        lug += hull([(x, y, z) for y in (y0, y1) for x, z in ((-6, 28), (6, 28), (-4, AZ + 2.4), (4, AZ + 2.4), (-3, AZ + 3.2), (3, AZ + 3.2))])
    P.append((bx(-16.2, 16.2, -18.5, 17, 28.7, 30.9), 'dark'))
    P.append((bx(-15.6, 15.6, 15.5, 16.4, 2, 30), 'dark'))
    for s_ in (-1, 1):                                   # fuller corners where the bell runs into the claws' opening
        P.append((ch([(s_ * x, y, z) for x, y, z in ((14, -22.4, 13), (16.6, -21.0, 13), (17.0, -12, 13), (14, -12, 13), (14, -19.6, 28.6), (16.4, -17.6, 28.6), (16.8, -10, 28.6), (14, -10, 28.6))], .4), 'green'))
    # room round the ankle block as it pitches and rolls, and the clevis coming down from the shin
    blk = M.cube([12.8, 12.8, 10.8], True)
    free = uni(T(blk.rotate([p, 0, 0]).rotate([0, -r, 0]), (0, AY, AZ)) for p in (-16, 0, 16) for r in (-6, 0, 6, 12, 18, 24))
    cle = uni(hull([(s * x, y, z) for x in (6.1, 9.6) for y, z in ((AY - 7, 50), (AY + 7, 50), (AY - 4.8, AZ - 3.4), (AY + 4.8, AZ - 3.4), (AY - 2.4, AZ - 5.0), (AY + 2.4, AZ - 5.0))]) for s in (-1, 1))
    free += uni(roty(rotx(cle, AY, AZ, p), 0, AZ, -r) for p in (-15, 0, 15) for r in (-6, 0, 6, 12, 18, 24))
    top = hull([(x, y, z) for x in (-40, 40) for y, z in ((-40, FT), (60, FT), (60, 80), (-40, 80))])
    inner = hull([(11.4 * np.cos(t), AY + 12.2 * np.sin(t), 45) for t in np.linspace(0, 6.28, 40)] + [(11.0 * np.cos(t), AY + 11.6 * np.sin(t), 31) for t in np.linspace(0, 6.28, 40)])
    P = [((q - top) - inner, c) for q, c in P[:-2]] + P[-2:]
    P.append((lug - free, 'dark'))
    P = [(q - free, c) for q, c in P]
    # hub, squared up so the two meet flat on the truck's centre line
    d0 = np.array([-1, -.30, .04]); yaw = np.degrees(np.arctan2(.30, 1))
    for q, c in H:
        q = T(q, (15.6, -9.0, -30.0)).rotate([0, 0, 0]).rotate([0, 0, -yaw]).rotate([0, -np.degrees(.04), 0])
        P.append((T(q.scale([1, .93, .93]), (-14.0, 6.8, 27.6)) ^ bx(-21.0, -10, -40, 60, 0, 60), c))
    lim = bx(-21.0, 19.4, -23.4, BY, 0, 60)
    cav = bx(*CAVITY)
    heel_room = bx(-13.2, 40, 16.9, 60, -1, 60) + bx(-40, 40, 22.4, 60, -1, 60) + bx(-40, 40, 16.9, 60, -1, 12.4)
    P = [((q ^ lim) - cav - heel_room, c) for q, c in P]
    P.append((bx(-14.9, 14.9, 15.4, 16.6, .4, 30.6) , 'dark'))
    # rails for the claws along both sides of the cavity, and for the heel
    for s in (-1, 1):
        e = 20.9 if s < 0 else 19.4
        P.append((bx(*sorted((s * 14.0, s * 15.2)), -20.5, 15.6, 13.6, 15.4), 'dark'))
    arms = uni(bx(*sorted((s_ * 15.75, s_ * 17.9)), -7.0, 60, 3.1, 9.7) + bx(*sorted((s_ * 9, s_ * 17.8)), 18.0, 60, 3.1, 9.7) + dimples([(s_ * 17.85, -3.0 + a * HEEL, 6.4) for a in (0, 1)]) for s_ in (-1, 1))
    P = less(P, arms + dimples([(0, -17.4 + a * CLAW, 28.75) for a in (0, 1)]))
    P = [(q - T(cyl((0, AY - 30, AZ), (0, AY + 30, AZ), 2.1, n=32), (0, 0, 0)), c) for q, c in P]
    return clean(P)


def soles(P, h=1.1):
    b = bx(-60, 60, -80, 60, -1, h)
    out = [(q - b, c) for q, c in P] + [(uni(q ^ b for q, _ in P), 'steel')]
    return [(q, c) for q, c in out if not q.is_empty()]


def claws():
    """crown, capes and the two centre toes on a carrier that slides out of the foot"""
    F = take(L.foot)
    side = [i for i, (q, c) in enumerate(F) if abs(np.array(q.bounding_box()).reshape(2, 3).mean(0)[0] - 1.0) > 9.0 and np.array(q.bounding_box()).reshape(2, 3)[1][2] < 14.5]
    P = [(T(q, (-1.0, 3.0, 0)).scale([.86, .93, 1.0]), c) for i, (q, c) in enumerate(F) if i not in side]
    P = [(T(q, (0, 1.6, 0)).warp(lambda p: [p[0], p[1] if p[1] > -24 else -24 + (p[1] + 24) * 1.42, p[2]]), c) for q, c in P]
    P.append((ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((13.4, -22.6, 9), (13.4, -22.6, 26), (13.4, -14.4, 9), (13.4, -14.4, 26), (7, -28, 10), (7, -28, 24))], .4), 'dark'))
    P.append((bx(-14.5, 14.5, -22.6, -14.4, 9.0, 27.6), 'dark'))
    P.append((bx(-6.6, 6.6, -30, -14.4, 1.0, 12), 'dark'))
    rail = uni(bx(*sorted((s * 13.6, s * 16)), -60, 40, 13.3, 15.7) for s in (-1, 1))
    lim = bx(-14.6, 14.6, -70, -14.0, 0.0, 28.3)
    toes = uni(cyl((s * 10.8, -21.0, -2), (s * 10.8, -21.0, 13.2), 4.4, n=40) + uni(T(bx(-3.9, 3.9, -30, .5, -2, 13.2).rotate([0, 0, s * a]), (s * 10.8, -21, 0)) for a in range(0, 23, 2)) for s in (-1, 1))
    P = [((q ^ lim) - rail - toes, c) for q, c in P]
    for s in (-1, 1):
        P.append((cyl((s * 10.8, -21.0, .8), (s * 10.8, -21.0, 13.6), 1.6, n=28), 'steel'))
        P.append((bx(*sorted((s * 7.2, s * 14.4)), -23.8, -16.6, .4, 2.2) - cyl((s * 10.8, -21, -3), (s * 10.8, -21, 20), 1.5, n=24), 'dark'))
        P.append((bx(*sorted((s * 6.0, s * 14.4)), -17.0, -14.4, .4, 12), 'dark'))
    P.append((bump((0, -17.4, 28.25)), 'dark'))
    return clean(soles(P))


def side_toe(s):
    """one splayed claw, turned straight (truck); it swings out about its upright pin"""
    o = np.array([s * 10.8, -21.0, 0])
    w = 3.25
    t3 = [(-w, 2.6, 8), (w, 2.6, 8), (-w, 2.2, 11.0), (w, 2.2, 11.0), (-w, -2, 12.8), (w, -2, 12.8), (-w, 2.4, 2.6), (w, 2.4, 2.6), (-2.4, -28.6, 3.6), (2.4, -28.6, 3.6), (-2.8, -30.2, .1), (2.8, -30.2, .1), (-w, -10, 11.0), (w, -10, 11.0), (-w, -4.6, .1), (w, -4.6, .1)]
    p = [np.array(q) + o for q in t3]
    P = [(ch(p, .5) - L.cutline(p, o + (0, -12, 5), (0, 1, .35), .4, .4), 'orange')]
    P.append((ch([np.array(q) + o for q in ((-2.7, -27.0, 4.4), (2.7, -27.0, 4.4), (-3.0, -31.0, .1), (3.0, -31.0, .1), (-2.5, -30.6, 2.4), (2.5, -30.6, 2.4), (-3, -26.4, .1), (3, -26.4, .1))], .25), 'chrome'))
    for sd in (-1, 1):
        a = o + np.array([sd * (w - .9), -3.4, 6.6]); n = np.array([sd, 0, 0])
        P.append((cyl(a, a + n * 1.2, 3.6, n=40, c=.3) - cyl(a + n * .8, a + n * 5, 2.7, n=36), 'orange')); P.append((cyl(a, a + n * 1.1, 2.3, n=32, c=.25), 'steelL'))
    pin = cyl((o[0], o[1], -3), (o[0], o[1], 20), 1.95, n=32) + bx(o[0] - 8, o[0] + 8, o[1] - 4.6, o[1] + 8, -1, 2.5)
    lim = bx(o[0] - 3.8, o[0] + 3.8, -60, 0, 0, 12.9)
    return clean(soles([((q ^ lim) - pin, c) for q, c in P]))


def heel():
    """the heel block: slides back out of the foot for a longer base; its top is the end of the deck"""
    P = []
    y1, xi, xo = BY + .4, -20.8, 19.0
    P.append((bx(-12.8, 13.2, 17.2, y1 - 2.4, .4, 43.6), 'dark'))
    P.append((ch([(x, y, z) for x in (xi, xo) for y, z in ((22.8, 12.4), (y1, 12.8), (y1, 43.6), (22.8, 44.2))], .5), 'green'))
    P.append((ch([(x, y, z) for x in (xi, xo) for y, z in ((22.8, .2), (y1, .3), (y1, 11.6), (22.8, 12.0))], .5), 'steelL'))
    P.append((ch([(x, y, z) for x in (-12.8, 13.2) for y in (17.2, 23.4) for z in (.2, 12.0)], .4), 'steelL'))
    P.append((ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((8.4, y1 - 2, 43.8), (7.6, y1 + .3, 43.2), (8.4, y1 - 2, 13.2), (7.6, y1 + .3, 13.8))], .35), 'silver'))
    P.append((bx(-5.4, 5.4, y1 - 2.4, y1 + 2, 15.4, 41.8), 'cut')); P.append((bx(-5.4, 5.4, y1 - 3.2, y1 - 2.2, 15.4, 41.8), 'black'))
    for k in range(8):
        z = 16.4 + k * 3.2
        P.append((ch([(s * 5.4, y, z + h) for s in (-1, 1) for y, h in ((y1 - 2.6, -.2), (y1 - 2.6, 1.0), (y1 - .2, .5), (y1 - .2, 1.7))], .2), 'steel'))
    for x0, x1 in ((-20.0, -15.4), (14.2, 18.4)):
        P.append((ch([(x, y, z) for x in (x0, x1) for y in (23.4, y1 - .5) for z in (.05, 1.6)], .15) ^ bx(-40, 40, 0, 60, .2, 9), 'amber'))
    for x0, x1 in ((-11.8, -4.4), (4.8, 12.2)):
        P.append((ch([(x, y, z) for x in (x0, x1) for y in (18.4, y1 - .7) for z in (.05, 1.6)], .2) ^ bx(-40, 40, 0, 60, .2, 9), 'red'))
    P.append((ch([(x, y, z) for x in (-3.4, 3.8) for y in (18.8, y1 - 1.0) for z in (.05, 1.6)], .2) ^ bx(-40, 40, 0, 60, .2, 9), 'black'))
    for s in (-1, 1):
        P.append((ch([(s * x, y, z) for x in (16.05, 17.6) for y in (-6.6, 24.6) for z in (3.4, 9.4)], .3) + ch([(s * x, y, z) for x in (10.0, 17.4) for y in (18.4, 24.6) for z in (3.4, 9.4)], .3) + bump((s * 17.5, -3.0, 6.4)), 'steel'))
    P = [p for p in clean(P)[0] if p[1] != 'cut']
    return clean(P)


# ------------------------------------------------------------------ hip: the yoke and carrier of model H, moved out to the leg's middle
HX = 5.0


def deck_cap():
    """the front end of the deck, over the knee opening: it stands on the hip yoke (stowed coordinates, shin frame)"""
    P = [(ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((13.9, 21.4, 117.6), (13.9, 21.4, 98.4), (13.3, BY + .6, 117.0), (13.3, BY + .6, 98.9))], .4) - bx(-5.6, 5.6, BY - 1.6, 40, 101.4, 116.0), 'green')]
    P.append((bx(-5.4, 5.4, BY - 2.4, BY - 1.4, 101.4, 115.8), 'black'))
    for k in range(5):
        z = 102.0 + k * 2.8
        P.append((ch([(s * 5.3, y, z + h) for s in (-1, 1) for y, h in ((BY - 2.0, -.2), (BY - 2.0, .9), (BY + .2, .4), (BY + .2, 1.5))], .2), 'steel'))
    return P


def foot_env(g=C):
    """the top of the foot as a few convex solids, for sweeping it round the ankle"""
    t = np.linspace(0, 2 * np.pi, 40, endpoint=False)
    E = [hull([((12.6 + g) * np.cos(a), -5.4 + (14.7 + g) * np.sin(a), FT + g) for a in t] + [((15.8 + g) * np.cos(a), -11.5 + (18.4 + g) * np.sin(a), 24) for a in t])]
    E.append(hull([(s_ * (x + g), y, z + g) for s_ in (-1, 1) for x, y, z in ((12.6, 7, FT), (13.4, 17, 38.6), (17.4, 5, 36.6), (16.4, -9, 38.6), (17.8, 0, 24), (17.6, 17, 24), (15.4, -20.5, 31.5), (17.6, -18.5, 22), (15.4, -14.5, 35))]))
    E.append(bx(-5 - g, 5 + g, AY - 11 - g, AY + 11 + g, 28, 41.8 + g))
    a8 = np.arange(8) * np.pi / 4 + np.pi / 8
    E.append(hull([(x, 6.8 + (15.5 + g) * np.cos(a), 27.6 + (15.5 + g) * np.sin(a)) for x in (-21.6, -9.6) for a in a8]))
    E.append(hull([(s_ * (x + g), y, z + g) for s_ in (-1, 1) for x, y, z in ((11.2, 16.9, 40), (17.8, 16.9, 40), (19.6, 16.9, 24), (11.2, 8, 40))]))
    return E


FT = 40.6                                 # top of the foot's bell


def foot_sweep():
    out = []
    for p, r in ((0, 0), (0, 4), (0, 8), (0, 11), (0, 15), (0, 19), (0, 22), (15, 0), (-15, 0), (8, 11), (-8, 11), (15, 11), (-15, 11), (15, 22), (-15, 22), (0, 13), (0, 17), (0, 6), (0, 2)):
        out += [rotx(roty(e, 0, AZ, r), AY, AZ, p) for e in foot_env(.6)]
    return uni(out)


def leg_parts():
    """{name: (pieces in the truck frame, parent, role)}, plus what fell off"""
    log = {}
    tun = group_sweep()
    th, log['thigh_'] = thigh()
    kb, log['kneeb_'] = carriage()
    ft, log['tail_'] = foot()
    room = foot_sweep()
    sh, log['rbody_'] = shin(tun, room)
    ax1, log['ax1_'] = axle(0); ax2, log['ax2_'] = axle(1)
    fl, log['flame_'] = fender(1)
    w1, _ = wheel(0); w2, _ = wheel(1)
    ab, _ = ankle_block()
    cl, log['toe_'] = claws(); tl, _ = side_toe(-1); tr, _ = side_toe(1)
    hl, log['heel_'] = heel()
    stow = (0, CLAW, 0)
    mv = lambda P, v: [(T(q, v), c) for q, c in P]
    return dict(thigh_=(to_thigh(th), 'tcap_', 'leg'), kneeb_=(to_thigh(kb), 'thigh_', 'leg'), klock_=(to_thigh(key()), 'kneeb_', 'leg'), rbody_=(to_shin(sh), 'kneeb_', 'rear'),
                ax1_=(to_shin(ax1), 'rbody_', 'rear'), ax2_=(to_shin(ax2), 'rbody_', 'rear'), flame_=(to_shin(fl), 'ax2_', 'rear'), rwh1_=(to_shin(w1), 'ax1_', 'wheel'), rwh2_=(to_shin(w2), 'ax2_', 'wheel'),
                anklb_=(to_shin(ab), 'rbody_', 'leg'), tail_=(to_shin(ft), 'anklb_', 'rear'), toe_=(to_shin(mv(cl, stow)), 'tail_', 'rear'),
                claw1_=(to_shin(mv(tl, stow)), 'toe_', 'rear'), claw2_=(to_shin(mv(tr, stow)), 'toe_', 'rear'), heel_=(to_shin(hl), 'tail_', 'rear')), log


COL = dict(green=(0.13, 0.29, 0.235), silver=(.72, .73, .74), chrome=(.80, .81, .82), steelL=(.56, .57, .58), steel=(.36, .37, .39), dark=(.20, .21, .225), black=(.09, .095, .10), bronze=(0.72, 0.53, 0.22),
           amber=(0.98, 0.70, 0.12), orange=(0.925, 0.447, 0.176), flame=(0.98, 0.76, 0.14), rubber=(.12, .125, .13), red=(.80, .12, .10), bell=(.16, .27, .23))
