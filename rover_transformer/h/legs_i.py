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
WY, WZ, BACK, OUT = -9.7, (91.5, 47.5), 20.0, 0.0      # wheels (truck): y, z; slide back, slide out
WR, WW, WX = 21.0, 15.0, 28.4           # wheel radius, width, centre x (truck)
CLAW, HEEL = 29.0, 15.0                 # claws out, heel out
C = 0.3
ABD = (-1.4, 149.7)                     # abduction pin (x, z), along y


def T(q, t):
    return q.translate([float(a) for a in t])


def frame(q, y0, z0):
    return q.transform(np.array([[1.0, 0, 0, X0], [0, 0, -1.0, z0], [0, 1.0, 0, y0]]))


def moved(P, f):
    r = Pieces((f(q), c) for q, c in P)
    r.solid = f(P.solid) if getattr(P, 'solid', None) is not None else None
    return r


def to_shin(P):
    return moved(P, lambda q: frame(q, ZS, TAIL))


def to_thigh(P):
    return moved(P, lambda q: frame(q, ZS + SHIFT, TAIL + DROP))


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


class Pieces(list):
    """[(solid, colour)] that share no volume, with .solid = the whole part (made before they were cut to fit each other)"""
    solid = None


WHERE = False                            # True: print where the dropped pieces were


def clean(P, least=0.6):
    """Later pieces cut the earlier ones (no shared faces between colours); a piece coloured 'cut' only cuts. Whatever is not joined to the main body is
    dropped and reported. num_tri() evaluates each step: a long chain of lazy cuts eats all memory."""
    P = [p for p in P if not p[0].is_empty()]
    U = M()
    for q, c in P:
        U = U - q if c == 'cut' else U + q
        U.num_tri()
    D = sorted((d for d in U.decompose() if d.volume() > 0), key=lambda d: -d.volume())
    loose = D[1:]
    LB = [(np.array(d.bounding_box()), d) for d in loose]

    def off(e):
        b = np.array(e.bounding_box())
        return any((b[:3] >= B[:3] - .01).all() and (b[3:] <= B[3:] + .01).all() and (e ^ d).volume() > .5 * e.volume() for B, d in LB)
    out, acc = [], M()
    for q, c in reversed(P):
        if c != 'cut':
            r = q - acc; r.num_tri()
            r = join([d for d in r.decompose() if d.volume() > .02 and not (LB and off(d))])
            if not r.is_empty():
                out.append((r, c))
        acc = acc + q; acc.num_tri()
    res = Pieces(out[::-1])
    res.solid = join([D[0]] + [d for d in U.decompose() if d.volume() < 0]) if any(d.volume() < 0 for d in U.decompose()) else D[0]
    if WHERE:
        print([(round(d.volume(), 1), np.round(d.bounding_box(), 1).tolist()) for d in loose if d.volume() > least])
    return res, [round(d.volume(), 1) for d in loose if d.volume() > least]


# ------------------------------------------------------------------ thigh
ZF = 0.79
fz = lambda z: 117.5 + (z - 117.5) * ZF
TK = np.array([(fz(z), max(a * .95, -10.0), b + .5, c * .93, d) for z, a, b, c, d in L.TK])
TK = np.vstack([TK, [(161.5, -8.2, -23.4, 10.2, 11.0)]])
TZ = np.unique(np.concatenate([np.linspace(TK[0, 0], TK[-3, 0], 20), TK[-3:, 0]]))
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
    holes = cyl((-20, 0, KZ), (20, 0, KZ), KP + .3, n=40)
    for a in (0, 30, 60, 90):
        t = np.radians(KEY_A + a)
        q = np.array([0, KEY_R * np.cos(t), KZ + KEY_R * np.sin(t)])
        holes += cyl(q + (4.6, 0, 0), q + (20, 0, 0), 1.35, n=24)
    holes += dimples([(s * 8.55, 6.9 * np.sin(np.radians(a)), KZ - 6.9 * np.cos(np.radians(a))) for s in (-1, 1) for a in range(0, 91, 15)], .85)
    holes += dimples([(ax + 9.0 * np.sin(np.radians(a)), 4.25, az + 9.0 * np.cos(np.radians(a))) for a in (0, 11, 22, 33)], .75)
    tong = bx(ax - 4.8 - C, ax + 4.8 + C, -5.4 - C, 5.4 + C, az, 180) + cyl((ax, -5.4 - C, az), (ax, 5.4 + C, az), 5.1, n=48)
    holes += uni(roty(tong, ax, az, a) for a in np.linspace(-1.5, 34.5, 14))
    car = (bx(ax - 11.1, ax + 11.1, -14.9, 14.9, az, 220) - cyl((ax, -40, az), (ax, 40, az), 13.5, n=120)) + bx(ax - 11.1, ax + 11.1, -14.9, 14.9, az + 12, 220)
    holes += uni(roty(car, ax, az, a) for a in np.linspace(0, 33, 12))
    holes += hull([(x, y, z) for x in (-40, 40) for y, z in ((12.2, 146.0), (40, 142.0), (40, 200), (12.2, 200))])      # the deck piece on the hip yoke
    holes += bx(-40, 40, -40, -14.9, az, 300) - cyl((ax, -41, az), (ax, 41, az), DOME, n=120)
    ws = waist_sweep(hinge=True); ws.num_tri()
    holes += uni(roty(ws, ax, az, a) for a in (0, 5.5, 11, 16.5, 22))
    lim = bx(-13.8, 13.8, -25.9, 15.5, 100, 164.0)
    lim = lim ^ (big(.8) + uni(hull(a + b) for a, b in zip(CR[:-1], CR[1:])) + bx(-9.2, 9.2, -9.4, 9.4, 100, 126))
    P = less(P, holes, lim)
    P.append((cyl((ax, -7.0, az), (ax, 7.0, az), AP, n=36), 'silver'))
    P.append((M.sphere(0.45, 16).translate([ax, 4.25, az - 9.0]) ^ bx(-20, 20, 0, 40, 0, 300), 'steel')) if False else None
    return clean([p for p in P if p])


KEY_R, KEY_A = 5.2, -100.0
KP, AP = 2.7, 2.5                         # radius of the knee pin, of the pin the leg swings out on
DOME = 13.8


def waist_sweep(g=C, amax=45.0, hinge=False):
    """what hangs from the waist over the thigh, seen from the leg as it swings forward: the skirt's hanger, the front skirt's arm, the waist block"""
    b = lambda X, Y, Z: bx(X[0] - 27.4 - g, X[1] - 27.4 + g, Y[0] - 135 - g, Y[1] - 135 + g, Z[0] + 144.5 - g, Z[1] + 144.5 + g)
    ob = [b((32.9, 37.6), (104.4, 127.0), (38.6, 56)), b((16.6, 22.2), (101.0, 109.7), (36.0, 47)), b((32.0, 35.0), (110, 127), (36.6, 45)),
          hull([(x, y - 135, z + 144.5 - .4) for x in (-15, 15) for y, z in ((128.2, 33.8), (117.0, 45.0), (94.0, 45.0), (94.0, 60.0), (134.0, 60.0), (134.0, 42.0))])]
    if hinge:
        ob = ob + [cyl((9.4 - 27.4, 101.6 - 135, 38 + 144.5), (31 - 27.4, 101.6 - 135, 38 + 144.5), 7.2, n=40)]
    return uni(rotx(o, 0, HZ, a) for o in ob for a in np.linspace(0, amax + .5, 16))


def cuff():
    """Hip cuff: armour round the twist carrier. It hides the turntable and the abduction hinge in every pose: it swings and twists with the leg, and the thigh's
    domed top turns under it as the leg goes out. Sculpt frame of the thigh."""
    ax, az = ABD
    P = []
    fr = [(-13.2, -16.6, 171.2), (13.2, -16.6, 171.2), (-13.7, -17.2, 169.6), (13.7, -17.2, 169.6), (-9.6, -18.3, 169.0), (9.6, -18.3, 169.0), (-13.7, -16.8, 151.0), (13.7, -16.8, 151.0),
          (-9.6, -18.3, 151.0), (9.6, -18.3, 151.0), (-13.7, -14.2, 171.2), (13.7, -14.2, 171.2), (-13.7, -14.2, 151.0), (13.7, -14.2, 151.0)]
    f = ch(fr, .4)
    for s in (-1, 1):
        f -= L.cutline(fr, (s * 5.2, -18, 165), (1, 0, 0), .4, .5)
    P.append((f, 'silver'))
    so = [(8.6, -16.4, 168.6), (13.1, -7, 168.6), (8.6, 4.0, 168.6), (13.1, 4.0, 168.6), (13.7, -9.5, 164), (13.7, 5.4, 165), (13.7, -15.4, 151), (13.7, 3.4, 151), (8.6, -16.4, 151), (8.6, 3.4, 151), (8.6, 5.4, 165)]
    P.append((ch(so, .4) - L.cutline(so, (13, -4, 163), (0, 1, .3), .35, .4), 'steelL'))
    si = [(-x if x > 9 else -11.4, y, z) for x, y, z in so]
    P.append((ch(si, .3), 'steelL'))
    # bolts, louvres and a pin cap on the outside
    for k in range(3):
        P.append((slot((0, -18.0, 165.6 + k * 1.7), (0, -1, 0), (0, 0, 1), 7.6, .8, (-.8, 3)), 'cut')); P.append((slot((0, -18.0, 165.6 + k * 1.7), (0, -1, 0), (0, 0, 1), 7.6, .8, (-1.4, -.7)), 'black'))
    for s in (-1, 1):
        for x, z in ((11.4, 167.6), (12.2, 158.0)):
            q = np.array([s * x, -17.1 if x < 12 else -16.9, z]); d = np.array([s * .28, -1, 0]); d /= np.linalg.norm(d)
            P.append((cyl(q - d, q + d * .55, 1.0, n=6), 'steelL'))
    q = np.array([13.0, -4.0, 158.6])
    P.append((cyl(q, q + (.75, 0, 0), 3.3, n=40, c=.2) - cyl(q + (.35, 0, 0), q + (3, 0, 0), 2.4, n=36), 'silver')); P.append((cyl(q, q + (.7, 0, 0), 1.5, n=6), 'steel'))
    # what turns against it: the thigh as the leg goes out, the hip plate as the leg twists
    t = np.linspace(0, np.pi, 40)
    dome = [(ax + (DOME + .45) * np.cos(a), az + (DOME + .45) * np.sin(a)) for a in t]
    body = hull([(x, y, z) for y in (-40, 40) for x, z in dome + [(-14.2, 120), (14.2, 120), (-14.2, az - 5.0), (14.2, az - 5.0)]])
    cut = uni(roty(body, ax, az, -a) for a in np.linspace(-1, 34, 15))
    cut += cyl((ax, 0, 169.1), (ax, 0, 200), 18.1, n=90)
    cut += bx(-40, 40, 12.0, 60, 100, 200) + waist_sweep()
    cut += hull([(x, y, z) for y in (-30, -5.2) for x, z in ((10.4, 176), (20, 176), (20, 162.2), (11.0, 163.8))])       # the side arm passes here as the leg swings forward
    return clean(less(P, cut))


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
    E.append(bx(-9.4, 9.4, -15.4 - g, -9.0, 99.0 - g, 113))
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
    P.append((cyl((-13.0, 0, KZ), (13.0, 0, KZ), KP, n=40), 'silver'))
    # bridge under the drum's front with ribs, ram and hoses
    P.append((ch([(s * x, y, z) for s in (-1, 1) for x, y, z in ((9.6, -14.6, 111), (9.6, -14.6, 99.0), (9.6, -11.2, 99.0), (9.6, -9.7, 104), (9.6, -10.4, 111))], .4), 'dark'))
    for k in range(6):
        z = 99.4 + k * 1.95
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
    cuts = cyl((-8.75, 0, KZ), (8.75, 0, KZ), 9.5, n=72) - cyl((-9, 0, KZ), (9, 0, KZ), KP, n=40)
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
    env.append(bx(-14.0, 14.0, -19.0, 15.2, 145, 172)); env.append(bx(-10.6, 10.6, -22.6, 0, 151, 172))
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
    rails = uni(ch([(x, y, z + h) for x in (14.0, 19.0) for y in (-14.0, 22.4) for h in (-6.4, 6.4)], .5) for z in WZ)
    return q, rails


def knee_bend_room():
    lo = thigh_env(1.55)
    return uni(rotx(e, 0, KZ, -a) for a in np.linspace(0, 91, 27) for e in lo) + uni(rotx(bx(-9.4, 9.4, -9.6, 9.6, 113, 126), 0, KZ, -a) for a in np.linspace(0, 90, 19))


HY, LANE, TOPY = 25.2, 23.8, 26.4       # calf hinge height, the sunken lane between the plates, the plates' top (the truck's deck)
HXS = {-1: -11.6, 1: 9.6}                # hinge x of the inner and the outer calf plate
CZ = (48.2, 91.8)


def deck():
    """the leg's back between the calf plates: a sunken louvred lane, and the bar across the top"""
    P = [(ch([(x, y, z) for x in (-13.0, 11.0) for y, z in ((LANE - 3, 47.0), (LANE, 47.4), (LANE, 96.4), (LANE - 3, 96.6))], .3), 'green')]
    x0, x1 = -7.6, 5.6
    P.append((ch([(x, y, z) for x, y, z in ((x0 - .8, LANE - 2, 94.6), (x0, LANE + .1, 94.0), (x1 + .8, LANE - 2, 94.6), (x1, LANE + .1, 94.0), (x0 - .8, LANE - 2, 47.6), (x0, LANE + .1, 48.2), (x1 + .8, LANE - 2, 47.6), (x1, LANE + .1, 48.2))], .3), 'silver'))
    P.append((bx(x0 + 1.4, x1 - 1.4, LANE - 1.6, LANE + 2, 49.4, 92.8), 'cut')); P.append((bx(x0 + 1.4, x1 - 1.4, LANE - 2.4, LANE - 1.4, 49.4, 92.8), 'black'))
    for k in range(14):
        z = 50.4 + k * 3.02
        P.append((ch([(x, y, z + h) for x in (x0 + 1.3, x1 - 1.3) for y, h in ((LANE - 1.9, -.2), (LANE - 1.9, 1.0), (LANE - .15, .5), (LANE - .15, 1.7))], .18), 'steel'))
    for a, b in ((-20.6, -13.4), (11.4, 18.6)):          # the ends of the side strips, level with the plates
        P.append((ch([(x, y, z) for x in (a, b) for y, z in ((TOPY - 4, 92.4), (TOPY, 92.6), (TOPY, 97), (TOPY - 4, 97))], .3), 'green'))
    for a, b in ((-19.4, -16.0), (15.8, 17.8)):
        P.append((ch([(x, y, z) for x in (a, b) for y, z in ((BY - 2, 108.4), (BY + .75, 107.8), (BY - 2, 99.4), (BY + .75, 100))], .25), 'amber'))
    P += hinge_pins('calf')
    return P


HR, HP = 1.75, .8                       # the plates' hinges: radius of the knuckles, of the pin
KNUCKLES = {'calf': ((47.4, 54.0), (66.0, 74.0), (86.0, 92.6)), 'heel': ((13.0, 18.6), (37.6, 43.0))}
CZS = {'calf': CZ, 'heel': (13.6, 42.4)}


def calf_hulls(s, kind='calf'):
    """convex lumps of a folding plate, stowed: u = distance from the hinge towards the leg's edge, d = depth under the deck plane. Each: (points, colour)"""
    xh = HXS[s]
    q = lambda L_: [(xh + s * u, TOPY - d, z) for u, d, z in L_]
    z0, z1 = CZS[kind]
    plate = [(1.7, 0, z0 + .2), (9.0, 0, z0 + .2), (9.0, 0, z1 - .2), (1.7, 0, z1 - .2), (1.7, 2.4, z0), (8.6, 2.2, z0), (8.6, 2.2, z1), (1.7, 2.4, z1)]
    if kind == 'heel':          # three steel tiers, each stepping out under the one above
        k = 1.0 if s > 0 else .82
        t = lambda a, b, d, w: [(1.9, 1, a), (w, 1, a), (1.9, 1, b), (w, 1, b), (2.5, d * .62, a + .6), (2.5, d * .5, b - .5), (5.0, d * .96, a + .5), (w - .9, d, a + .8), (w - .7, d * .72, b - .5), (4.6, d * .74, b - .4), (w, d * .6, a + .3)]
        return [(q(plate), 'green'), (q(t(13.9, 23.2, 6.6 * k, 8.8)), 'steelL'), (q(t(23.9, 32.8, 5.9 * k, 8.5)), 'silver'), (q(t(33.5, 42.1, 5.0 * k, 8.1)), 'steelL')]
    head = [(2.2, 1, 80.0), (8.6, 1, 79.0), (8.3, 1, 91.0), (2.4, 1, 91.2), (2.6, 3.6, 82.0), (3.0, 3.2, 90.6), (6.8, 7.9, 80.6), (8.5, 5.2, 80.4), (8.0, 3.6, 90.2), (5.4, 5.4, 88.6), (4.2, 6.2, 81.0)]
    belly = [(1.9, 1, 60.5), (8.7, 1, 62.0), (8.7, 1, 82.0), (1.9, 1, 83.0), (2.4, 3.9, 77.0), (2.6, 3.2, 64.0), (7.2, 9.0, 74.5), (6.6, 8.5, 67.0), (8.6, 6.0, 76.5), (8.5, 5.2, 65.5), (4.0, 6.6, 73.0), (4.4, 5.6, 65.0)]
    shank = [(3.6, 1, 48.8), (8.6, 1, 48.8), (8.7, 1, 66.0), (3.4, 1, 65.0), (4.2, 4.4, 62.5), (6.9, 7.6, 63.6), (6.4, 5.2, 55.0), (5.6, 3.4, 49.4), (8.5, 4.6, 62.0), (8.2, 3.0, 50.6), (4.4, 3.6, 54.0)]
    return [(q(plate), 'green'), (q(shank), 'silver'), (q(belly), 'green'), (q(head), 'silver')]


def calf(s, kind='calf'):
    """a folding plate; its underside, hidden in the truck, is the robot's sculpted calf or heel"""
    xh = HXS[s]
    H = calf_hulls(s, kind)
    X = lambda u, d, z: np.array([xh + s * u, TOPY - d, z])
    P = [(ch(H[0][0], .3), 'green')]
    if kind == 'heel':
        for h, c in H[1:]:
            z_ = np.array(h)[:, 2]
            P.append((ch(h, .4) - L.cutline(h, X(5.6, 4, 28), (1, .5 * s, 0), .35, .4), c))
        for z in (18.4, 28.2, 37.6):
            P.append((slot(X(3.1, 3.5, z), (-s * .55, -1, 0), (0, 0, 1), 1.1, 3.4, (-.8, 2)), 'cut')); P.append((slot(X(3.1, 3.5, z), (-s * .55, -1, 0), (0, 0, 1), 1.1, 3.4, (-1.4, -.7)), 'amber' if z < 20 else 'black'))
    else:
        belly = ch(H[2][0], .4) - L.cutline(H[2][0], X(5, 5, 70.4), (0, .35 * s, 1), .4, .4)
        head = ch(H[3][0], .4) - L.cutline(H[3][0], X(5, 4, 85.4), (0, .3 * s, 1), .35, .4)
        shank = ch(H[1][0], .4) - L.cutline(H[1][0], X(6.6, 4, 56), (1, .4 * s, -.05), .35, .4) - L.cutline(H[1][0], X(6, 4, 58.6), (0, 0, 1), .35, .35)
        P += [(shank, 'silver'), (belly, 'green'), (head, 'silver')]
        # a brass ram along the shank, louvres in the belly, a slot in the head
        a, b = X(2.6, 3.9, 62.0), X(2.9, 3.0, 49.6)
        P.append((cyl(a, b, .75, n=18), 'bronze')); P.append((cyl(a, lerp(a, b, .5), 1.05, n=20, c=.15), 'steel')); P.append((cyl(lerp(a, b, .86), b, 1.05, n=20, c=.15), 'steel'))
        n = (-s * .85, -1, 0); c = X(3.6, 5.6, 72.6)
        P.append((slot(c, n, (0, 0, 1), 2.4, 8.4, (-1.0, 3)), 'cut')); P.append((slot(c, n, (0, 0, 1), 2.4, 8.4, (-1.8, -.9)) ^ hull(H[2][0]), 'black'))
        for k in range(5):
            P.append((slot(c + (0, 0, (k - 2) * 1.65), n, (0, 0, 1), 2.4, .75, (-1.4, -.1)) ^ hull(H[2][0]), 'steel'))
        c = X(5.6, 5.0, 87.4)
        P.append((slot(c, (0, -1, .35), (0, .35, 1), 2.6, 1.3, (-.6, 3)), 'cut')); P.append((slot(c, (0, -1, .35), (0, .35, 1), 2.6, 1.3, (-1.4, -.5)), 'amber'))
    z0, z1 = CZS[kind]
    P = [(q - bx(-40, 40, TOPY - .35, 40, (z0 + z1) / 2 - .2, (z0 + z1) / 2 + .2), c) for q, c in P]      # a fine line across the deck
    K = KNUCKLES[kind]
    for (_, a), (b, _) in zip(K[:-1], K[1:]):
        P.append((cyl((xh, HY, a + .35), (xh, HY, b - .35), HR, n=32) + hull([(xh + s * x, y, z) for x, y in ((0, HY - 1.2), (0, HY + 1.2), (2.4, TOPY - 2.2), (2.4, TOPY - .1)) for z in (a + .35, b - .35)]), 'steel'))
    P.append((bump((xh, HY - 1.4, K[-1][0] - .25), .45), 'steel'))
    bore = cyl((xh, HY, 0), (xh, HY, 100), HP + .25, n=28)
    fixed = uni(cyl((xh, HY, z0 - .3), (xh, HY, z1 + .3), HR + .35, n=28) + bx(min(xh, xh + s * 1.9), max(xh, xh + s * 1.9), LANE - 2, HY, z0 - .3, z1 + .3) for z0, z1 in K)
    return clean(less(P, fixed + bore))


def calf_room(g=.35, kind='calf'):
    out = []
    K = KNUCKLES[kind]
    for s, xh in HXS.items():
        Hs = [h for h, _ in calf_hulls(s, kind)]
        if kind == 'calf':
            Hs.append([(xh + s * u, TOPY - d, z) for u, d, z in ((1.7, 1, 48.9), (3.9, 1, 48.9), (1.7, 4.2, 49.0), (3.9, 4.2, 49.0), (1.5, 1, 62.6), (3.8, 1, 62.6), (1.5, 5.0, 62.5), (3.7, 5.0, 62.5))])
        else:
            Hs = [Hs[0], [p for h in Hs[1:] for p in h] + [(x, y, 44.4) for x, y, z in Hs[3] if z > 41]]
        for h in Hs:
            h = np.array(h); p = np.concatenate([h + v * g * 1.25 for v in L.SPH]); out.append(hull(np.concatenate([p, p + (0, 8, 0)])))
        for h in Hs[1:]:                                       # and the way its ridge swings out
            h = np.array(h); e = hull(np.concatenate([h + v * g for v in L.SPH]))
            out += [e.translate([-xh, -HY, 0]).rotate([0, 0, s * a]).translate([xh, HY, 0]) for a in range(6, 85, 6)]
        for (_, a), (b, _) in zip(K[:-1], K[1:]):              # the plate's own knuckles
            out.append(cyl((xh, HY, a + .05), (xh, HY, b - .05), HR + .35, n=28) + bx(xh - HR - .35, xh + HR + .35, HY, 40, a + .05, b - .05))
    return uni(out)


def lined(P, room, c='dark', only='green'):
    """the walls of a bed in another colour: everything of colour `only` close to the room"""
    room.num_tri()
    out = []
    for q, k in P:
        if k == only:
            a = q ^ room; a.num_tri(); b = q - room; b.num_tri(); out += [(b, k), (a, c)]
        else:
            out.append((q, k))
    return out


def hinge_pins(kind):
    P = []
    K = KNUCKLES[kind]
    for s, xh in HXS.items():
        for z0, z1 in K:
            P.append((cyl((xh, HY, z0), (xh, HY, z1), HR, n=32) + bx(xh - 1.2, xh + 1.2, LANE - 1.5, HY, z0, z1), 'steel'))
    return P


def hinge_rods(kind):
    """the pins themselves: added last, after the room for the plates' knuckles has been cut"""
    K = KNUCKLES[kind]
    return [(cyl((xh, HY, K[0][0] + .2), (xh, HY, K[-1][1] - .2), HP, n=24), 'steel') for xh in HXS.values()]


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
        q += hull([(x, y, z + h) for y in (-24, WY + BACK + 10.4 + g) for x, h in ((16.7 - g, -4.2 - g), (16.7 - g, 4.2 + g), (19.2, -3.12 - g), (19.2, 3.12 + g))])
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
    P += wings() + bay_inner() + guards()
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
    cuts += bx(12.0, 30, 16.9, 60, 30, 43.0)                 # the end of the deck (heel) starts here
    cuts.num_tri()
    P = less(P, cuts, lim)
    calf_ = calf_room(); P = lined(P, calf_room(1.3) ^ bx(-30, 30, 0, BY - .9, 40, 100))
    P = less(P, calf_ + bx(-13.4, 11.4, LANE - 2.9, 60, 46.8, 97) + bx(-14.2, 12.2, 22.4, 60, 47.9, 92.1) + bx(-24, -19.9, 19.4, 60, 47.9, 92.1) + bx(17.9, 24, 22.6, 60, 47.9, 92.1))          # the lane and the calf plates' beds
    P += less(deck(), tunnel + knee_bend_room() + calf_)
    trench = bx(-19.7, -16.5, 13.8, 30, 51, 88.5) + bx(15.7, 18.7, 14.6, 30, 54.6, 84.4)
    P = less(P, trench + bx(-24, -19.5, 19.2, 30, 51, 88.5))                       # (the inner channel is open at its edge: no thin skin there)
    P += hinge_rods('calf')
    P += [(bx(-19.7, -16.0, 12.6, 14.0, 50.6, 89), 'black'), (bx(15.4, 18.7, 13.4, 14.8, 54.2, 84.8), 'black')]
    beds = take(L.ram, (-18.1, 15.6, 85.5), (-18.1, 15.6, 54.0), 1.25, ('silver', 'bronze', 'bronze'), (1, 0, 0)) + take(L.ram, (17.2, 16.2, 82.0), (17.2, 16.2, 57.0), 1.2, ('silver', 'bronze', 'bronze'), (1, 0, 0))
    P += less(beds, calf_ + tunnel)
    P.append(((cl - cyl((-20, AY, AZ), (20, AY, AZ), 2.1, n=32) - tunnel), 'dark'))
    return clean(P)


# ------------------------------------------------------------------ wheels, axle slides, fenders
GP = [(11.0, 113.2), (20.5, 107.5), (25.0, 98.0), (25.0, 41.0), (20.5, 31.5), (12.5, 26.8)]      # mudguard's outer line: (back from the axles, z)


def mudguard():
    """one long guard over both wheels: truck: on top of them; robot: behind them"""
    G = [(WY + a, b) for a, b in GP]
    c = np.array([WY + 2.0, 69.5])
    inn = [tuple(np.array(p) + (np.array([WY + 1.0, min(max(p[1], WZ[1]), WZ[0])]) - np.array(p)) / np.linalg.norm(np.array([WY + 1.0, min(max(p[1], WZ[1]), WZ[0])]) - np.array(p)) * 2.5) for p in G]
    def band(A, B, x0, x1):
        return uni(hull([(x, y, z) for x in (x0, x1) for y, z in (A[k], A[k + 1], B[k], B[k + 1])]) for k in range(len(A) - 1))
    off = lambda d: [tuple(np.array(p) + (np.array(p) - np.array(q)) / np.linalg.norm(np.array(p) - np.array(q)) * d) for p, q in zip(G, inn)]
    P = [(band(G, inn, 19.4, 36.0), 'green')]
    P.append((band(off(.7), inn, 34.7, 36.4), 'steelL'))                                      # rolled steel lip
    # chiselled raised plate along the top, broken into three, with a sunk louvre in the middle one
    y = WY + 25.0
    for z0, z1, h in ((78.0, 97.0, 1.7), (58.4, 77.2, 2.3), (42.0, 57.6, 1.7)):
        P.append((ch([(x, yy, z) for x, yy, z in ((21.4, y - 1, z0), (33.4, y - 1, z0), (21.4, y - 1, z1), (33.4, y - 1, z1), (23.2, y + h, z0 + 1.6), (31.6, y + h, z0 + 1.6), (23.2, y + h, z1 - 1.6), (31.6, y + h, z1 - 1.6))], .4), 'green'))
    P.append((bx(24.6, 30.2, y + 1.0, y + 9, 61.6, 74.0), 'cut')); P.append((bx(24.6, 30.2, y + .4, y + 1.1, 61.6, 74.0), 'black'))
    for k in range(5):
        P.append((ch([(x, y + a, 62.6 + k * 2.4 + h) for x in (24.5, 30.3) for a, h in ((.8, 0), (.8, 1.0), (2.0, .4), (2.0, 1.4))], .15), 'steel'))
    for (a0, b0), (a1, b1) in ((GP[1], GP[2]), (GP[4], GP[3])):                                 # amber markers on the sloping ends
        m0, m1 = np.array([WY + a0, b0]) * .7 + np.array([WY + a1, b1]) * .3, np.array([WY + a0, b0]) * .35 + np.array([WY + a1, b1]) * .65
        nn = np.array([abs((m1 - m0)[1]), (m1 - m0)[0] * -np.sign((m1 - m0)[1])]); nn = nn / np.linalg.norm(nn)
        P.append((hull([(x, *(q + nn * t)) for x in (25.4, 30.0) for q in (m0, m1) for t in (-.8, .6)]), 'amber'))
    web = hull([(x, WY + a, z) for x in (19.4, 20.35) for a, z in ((-5.5, 95), (-5.5, 44), (2, 99.5), (2, 39.5), (14, 106), (14, 33), (22.6, 97), (22.6, 42))])
    P.append((web, 'dark'))
    return less(P, bx(19.0, 20.4, -40, 60, 20, 43.4))                       # the heel passes here as the foot rolls


def axles():
    """both axles on one carriage: two dovetail tongues in the shin's outer wall, joined by the mudguard"""
    P = mudguard()
    for z in WZ:
        q = ch([(x, WY + y, z + h) for y in (-6.0, 10.2) for x, h in ((16.8, -4.0), (16.8, 4.0), (19.0, -2.9), (19.0, 2.9))], .15) + bump((16.85, WY + 4, z))
        c = np.array([0, WY, z])
        P.append((q, 'dark')); P.append((cyl(c + (18.0, 0, 0), c + (32.4, 0, 0), 3.3, n=36), 'steelL')); P.append((cyl(c + (30.9, 0, 0), c + (32.6, 0, 0), 4.3, n=36, c=.4), 'steelL'))
        P.append((cyl(c + (19.25, 0, 0), c + (20.4, 0, 0), 5.0, n=36), 'dark'))
    return clean(P)


def wheel(k):
    P = [(T(q.scale([WW / 21.6, 1, 1]), (WX, WY, WZ[k])), c) for q, c in take(L.wheel, 0.0, 0.0, 0.0, WR, 21.0)[:-2] if c != 'dark']
    c = np.array([WX, WY, WZ[k]]); h = WW / 2
    P.append((cyl(c - (h - .15, 0, 0), c + (h - 1.2, 0, 0), 6.6, n=44, c=.4), 'steel'))
    bore = cyl(c - (h + 2, 0, 0), c + (h - 2.4, 0, 0), 3.6, n=40) + cyl((30.7 - OUT, WY, WZ[k]), (32.9, WY, WZ[k]), 4.65, n=40)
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
        P.append((T(q.scale([1, .93, .93]), (-14.0, 3.0, 27.6)) ^ bx(-21.0, -10, -40, 60, 0, 60), c))
    lim = bx(-21.0, 19.4, -23.4, BY, 0, 60)
    cav = bx(*CAVITY)
    heel_room = bx(-13.2, 40, 16.9, 60, -1, 60) + bx(-40, 40, 18.8, 60, -1, 60) + bx(-40, 40, 16.9, 60, -1, 12.4)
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
    P.append((bx(-12.8, 13.2, 17.2, LANE - 2.6, .4, 42.4), 'dark'))
    P.append((ch([(x, y, z) for x in (xi, -11) for y in (19.15, 24.6) for z in (12.2, 43.4)], .3), 'green')); P.append((ch([(x, y, z) for x in (9, xo) for y in (17.2, 24.6) for z in (12.2, 42.5)], .3), 'green'))
    P += hinge_pins('heel')
    P.append((ch([(x, y, z) for x in (-13, 11) for y, z in ((20.6, 12.4), (LANE, 12.8), (LANE, 43.4), (20.6, 43.8))], .3), 'green'))
    P.append((ch([(x, y, z) for x in (xi, xo) for y, z in ((21.6, .2), (y1 - .6, .3), (y1 + .4, 4.0), (y1 - 1.6, 11.8), (21.6, 12.0))], .5), 'steelL'))
    P.append((ch([(x, y, z) for x in (-12.8, 13.2) for y in (17.2, 23.4) for z in (.2, 12.0)], .4), 'steelL'))
    P.append((ch([(x, y, z) for x, y, z in ((-8.4, LANE - 2, 43.4), (-7.6, LANE + .1, 42.8), (6.4, LANE - 2, 43.4), (5.6, LANE + .1, 42.8), (-8.4, LANE - 2, 13.4), (-7.6, LANE + .1, 14.0), (6.4, LANE - 2, 13.4), (5.6, LANE + .1, 14.0))], .3), 'silver'))
    P.append((bx(-6.2, 4.2, LANE - 1.6, LANE + 6, 15.4, 41.4), 'cut')); P.append((bx(-6.2, 4.2, LANE - 2.4, LANE - 1.4, 15.4, 41.4), 'black'))
    for k in range(8):
        z = 16.6 + k * 3.1
        P.append((ch([(x, y, z + h) for x in (-6.3, 4.3) for y, h in ((LANE - 1.9, -.2), (LANE - 1.9, 1.0), (LANE - .15, .5), (LANE - .15, 1.7))], .18), 'steel'))
    for x0, x1 in ((-20.0, -15.4), (14.2, 18.4)):
        P.append((ch([(x, y, z) for x in (x0, x1) for y in (23.4, y1 - .5) for z in (.05, 1.6)], .15) ^ bx(-40, 40, 0, 60, .2, 9), 'amber'))
    for x0, x1 in ((-11.8, -4.4), (4.8, 12.2)):
        P.append((ch([(x, y, z) for x in (x0, x1) for y in (18.4, y1 - .7) for z in (.05, 1.6)], .2) ^ bx(-40, 40, 0, 60, .2, 9), 'red'))
    P.append((ch([(x, y, z) for x in (-3.4, 3.8) for y in (18.8, y1 - 1.0) for z in (.05, 1.6)], .2) ^ bx(-40, 40, 0, 60, .2, 9), 'black'))
    for s in (-1, 1):
        P.append((ch([(s * x, y, z) for x in (16.05, 17.6) for y in (-6.6, 22.0) for z in (3.4, 9.4)], .3) + ch([(s * x, y, z) for x in (10.0, 17.4) for y in (18.4, 22.0) for z in (3.4, 9.4)], .3) + bump((s * 17.5, -3.0, 6.4)), 'steel'))
    for s, x in ((-1, xi), (1, xo)):                        # its rear corners are cut off: the other foot passes here as a leg turns out
        P.append((hull([(x + s * .1, 22.0, z) for z in (-1, 12.1)] + [(x + s * .1, 30, z) for z in (-1, 12.1)] + [(x - s * 3.6, 30, z) for z in (-1, 12.1)]), 'cut'))
    room = calf_room(kind='heel') + bx(-24, -19.9, 21.6, 60, 13.3, 42.7) + bx(18.2, 24, 20.4, 60, 13.3, 42.7)
    lo = [p for p in P if p[1] != 'cut']; cu = [p for p in P if p[1] == 'cut']
    lo = lined(lo, calf_room(1.4, 'heel') ^ bx(-30, 30, 0, 24.0, 13, 50))
    P = less(lo, room) + cu + hinge_rods('heel')
    return clean(P)


# ------------------------------------------------------------------ hip: the yoke and carrier of model H, moved out to the leg's middle
HX = 5.0


def deck_cap():
    """the front end of the deck, over the knee opening: it stands on the hip yoke (stowed coordinates, shin frame)"""
    P = [(ch([(x, y, z) for x in (-13.8, 13.8) for y, z in ((21.3, 116.8), (21.3, 98.4), (LANE + .1, 98.6), (LANE + .1, 116.4))], .3), 'green')]
    for a, b in ((-13.8, -10.4), (8.4, 13.8)):
        P.append((ch([(x, y, z) for x in (a, b) for y, z in ((22, 116.8), (22, 98.4), (TOPY, 98.9), (TOPY, 116.2))], .5), 'green'))
    P.append((ch([(x, y, z) for x, y, z in ((-8.4, LANE - 2, 116.6), (-7.6, LANE + .25, 116.2), (6.4, LANE - 2, 116.6), (5.6, LANE + .25, 116.2), (-8.4, LANE - 2, 99.6), (-7.6, LANE + .25, 100.0), (6.4, LANE - 2, 99.6), (5.6, LANE + .25, 100.0))], .3), 'silver'))
    for a, b in ((-13.2, -10.9), (9.4, 13.2)):
        P.append((ch([(x, y, z) for x in (a, b) for y, z in ((TOPY - 1.5, 112.6), (TOPY - 1.5, 101.6), (TOPY + .35, 102.4), (TOPY + .35, 111.8))], .25), 'steelL'))
        P.append((bx(a - 2, b + 2, TOPY - .5, 40, 106.8, 107.4), 'cut'))
    P.append((bx(-6.2, 4.2, LANE - 1.0, 40, 101.4, 115.8), 'cut')); P.append((bx(-6.2, 4.2, LANE - 1.7, LANE - .9, 101.4, 115.8), 'black'))
    for k in range(5):
        z = 102.2 + k * 2.75
        P.append((ch([(x, y, z + h) for x in (-6.3, 4.3) for y, h in ((LANE - 1.3, -.2), (LANE - 1.3, .9), (LANE, .4), (LANE, 1.5))], .15), 'steel'))
    return clean(P)[0]


def foot_env(g=C):
    """the top of the foot as a few convex solids, for sweeping it round the ankle"""
    t = np.linspace(0, 2 * np.pi, 40, endpoint=False)
    E = [hull([((12.6 + g) * np.cos(a), -5.4 + (14.7 + g) * np.sin(a), FT + g) for a in t] + [((15.8 + g) * np.cos(a), -11.5 + (18.4 + g) * np.sin(a), 24) for a in t])]
    E.append(hull([(s_ * (x + g), y, z + g) for s_ in (-1, 1) for x, y, z in ((12.6, 7, FT), (13.4, 17, 38.6), (17.4, 5, 36.6), (16.4, -9, 38.6), (17.8, 0, 24), (17.6, 17, 24), (15.4, -20.5, 31.5), (17.6, -18.5, 22), (15.4, -14.5, 35))]))
    E.append(bx(-5 - g, 5 + g, AY - 11 - g, AY + 11 + g, 28, 41.8 + g))
    a8 = np.arange(8) * np.pi / 4 + np.pi / 8
    E.append(hull([(x, 3.0 + (15.5 + g) * np.cos(a), 27.6 + (15.5 + g) * np.sin(a)) for x in (-21.6, -9.6) for a in a8]))
    E.append(hull([(s_ * (x + g), y, z + g) for s_ in (-1, 1) for x, y, z in ((11.2, 18.9, 41.0), (17.8, 18.9, 41.0), (19.6, 18.9, 24), (11.2, 8, 41.0))]))
    return E


FT = 40.6                                 # top of the foot's bell


def foot_sweep():
    out = []
    for p, r in ((0, 0), (0, 4), (0, 8), (0, 11), (0, 15), (0, 19), (0, 22), (15, 0), (-15, 0), (8, 11), (-8, 11), (15, 11), (-15, 11), (15, 22), (-15, 22), (0, 13), (0, 17), (0, 6), (0, 2)):
        out += [rotx(roty(e, 0, AZ, r), AY, AZ, p) for e in foot_env(1.0)]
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
    ax1, log['ax1_'] = axles()
    c1, log['calf1_'] = calf(-1); c2, log['calf2_'] = calf(1)
    h1, log['hpl1_'] = calf(-1, 'heel'); h2, log['hpl2_'] = calf(1, 'heel')
    w1, _ = wheel(0); w2, _ = wheel(1)
    ab, _ = ankle_block()
    cl, log['toe_'] = claws(); tl, _ = side_toe(-1); tr, _ = side_toe(1)
    hl, log['heel_'] = heel()
    stow = (0, CLAW, 0)
    mv = lambda P, v: moved(P, lambda q: T(q, v))
    D = dict(thigh_=(to_thigh(th), 'tcap_', 'leg'), kneeb_=(to_thigh(kb), 'thigh_', 'leg'), klock_=(to_thigh(key()), 'kneeb_', 'leg'), rbody_=(to_shin(sh), 'kneeb_', 'rear'),
                ax1_=(to_shin(ax1), 'rbody_', 'rear'), calf1_=(to_shin(c1), 'rbody_', 'rear'), calf2_=(to_shin(c2), 'rbody_', 'rear'), hpl1_=(to_shin(h1), 'heel_', 'rear'), hpl2_=(to_shin(h2), 'heel_', 'rear'), rwh1_=(to_shin(w1), 'ax1_', 'wheel'), rwh2_=(to_shin(w2), 'ax1_', 'wheel'),
                anklb_=(to_shin(ab), 'rbody_', 'leg'), tail_=(to_shin(ft), 'anklb_', 'rear'), toe_=(to_shin(mv(cl, stow)), 'tail_', 'rear'),
                claw1_=(to_shin(mv(tl, stow)), 'toe_', 'rear'), claw2_=(to_shin(mv(tr, stow)), 'toe_', 'rear'), heel_=(to_shin(hl), 'tail_', 'rear'))
    for n in ('hpl1_', 'hpl2_'):
        D[n] = D.pop(n)
    return D, log


COL = dict(white=(.93, .94, .93), green=(0.13, 0.29, 0.235), silver=(.72, .73, .74), chrome=(.80, .81, .82), steelL=(.56, .57, .58), steel=(.36, .37, .39), dark=(.20, .21, .225), gun=(.27, .29, .31), plate=(.725, .735, .745), black=(.09, .095, .10), bronze=(0.72, 0.53, 0.22),
           amber=(0.98, 0.70, 0.12), orange=(0.925, 0.447, 0.176), flame=(0.98, 0.76, 0.14), rubber=(.12, .125, .13), red=(.80, .12, .10), bell=(.16, .27, .23))
