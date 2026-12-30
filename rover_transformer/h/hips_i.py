"""Hips and skirt of model I, resculpted to go with the legs of legs_i.py: silver hip blocks over the hip cuffs, a side arm that hangs from
its real hinge pin, a louvred centre plate with rams beside it, a chiselled back flap.  Same hinges, same moves as model H: near a hinge the new solids only fill what the old part filled, so nothing new can collide there.
Coordinates: truck frame (= the waist's frame on the robot): X out, -Y front, Z up, side A."""
import numpy as np
import leg_exact as L
import legs_i as I
from legs_i import bx, clean, M
from leg_exact import hull, ch, cyl, uni, slot

C = I.COL


def whole(P):
    return M.batch_boolean([q for q, _ in P], I.m3d.OpType.Add)


def near(P, old, E):
    """inside the box E a piece may only stand where the old part stood"""
    keepout = E - old; keepout.num_tri()
    return [(q if c == 'cut' else q - keepout, c) for q, c in P]


def yzx(S, x0, x1):
    return hull([(x, y, z) for x in (x0, x1) for y, z in S])


# ------------------------------------------------------------------ front: a silver hip block over the hip cuff
def front(old):
    U = whole(old)
    P = []
    f = lambda x: 96.0 + .10 * (x - 12.0)                     # the block's face leans away outwards
    # hip block: bevelled all round, higher at the outer end
    blk = [(10.4, 98.0, 40.6), (10.2, 98.0, 33.8), (13.6, 98.0, 43.6), (28.2, 98.6, 43.9), (30.7, 99.2, 40.9), (30.6, 99.2, 34.4), (27.4, 98.8, 30.4), (13.0, 98.2, 30.2),
           (12.0, f(12), 39.8), (14.6, f(14.6), 41.9), (27.4, f(27.4), 42.2), (29.0, f(29), 40.0), (28.4, f(28.4), 34.4), (26.6, f(26.6), 32.6), (13.4, f(13.4), 32.4), (11.8, f(11.8), 34.4),
           (10.6, 101.6, 40.6), (10.4, 101.6, 33.8), (13.6, 101.6, 43.6), (28.2, 102.2, 43.9), (30.7, 102.4, 40.9), (30.6, 102.4, 34.4), (27.4, 101.8, 30.6), (13.0, 101.4, 30.4)]
    b = ch(blk, .45) - L.cutline(blk, (17.4, 96, 36), (1, 0, -.18), .35, .4) - L.cutline(blk, (20, 96, 33.6), (0, 0, 1), .3, .35)
    P.append((b, 'silver'))
    # lower lip: reaches down over the hip cuff, so the joint stays covered from the front; an amber window in it
    lip = [(12.6, 97.4, 31.6), (28.6, 98.8, 31.8), (12.6, 100.8, 31.6), (28.6, 102.0, 31.8), (13.4, 97.5, 25.6), (28.8, 98.9, 25.4), (13.6, 100.4, 25.8), (28.8, 101.4, 25.6), (16.6, 98.2, 20.2), (26.6, 99.2, 20.2), (16.8, 100.0, 20.4), (26.4, 100.8, 20.4),
           (16.0, 97.0, 28.6), (26.0, 98.0, 28.6)]
    P.append((ch(lip, .35) - L.cutline(lip, (21, 98, 23.0), (0, 0, 1), .3, .35), 'steelL'))
    c = np.array([21.0, 97.6, 26.0])
    P.append((slot(c, (.10, -1, -.12), (0, -.12, 1), 9.6, 2.8, (-.9, 3)), 'cut')); P.append((slot(c, (.10, -1, -.12), (0, -.12, 1), 9.6, 2.8, (-1.6, -.8)), 'amber'))
    for k in (-1, 0, 1):
        P.append((slot(c + (k * 2.4, k * .24, 0), (.10, -1, -.12), (0, -.12, 1), .6, 2.8, (-1.2, .1)), 'dark'))
    for x in (14.6, 27.4):
        q = np.array([x, 97.4 + (x - 13) * .09, 27.0]); P.append((cyl(q + (0, .6, 0), q + (0, -.75, 0), .9, n=6), 'steel'))
    n = (.10, -1, 0)
    c = np.array([22.9, f(22.9), 38.0])                       # window with a steel plate, like the thigh's
    P.append((slot(c, n, (0, 0, 1), 8.6, 4.6, (-1.3, 3)), 'cut')); P.append((slot(c, n, (0, 0, 1), 8.6, 4.6, (-2.0, -1.2)), 'black'))
    P.append((ch_slot(c, n, 7.2, 3.2, -1.5, -.5), 'steelL'))
    for k in (-1, 0, 1):
        P.append((slot(c + (k * 2.1, k * .2, 0), n, (0, 0, 1), .5, 3.4, (-.8, 1)), 'cut'))
    c = np.array([14.2, f(14.2), 37.6]); d = np.array([.10, -1, 0]) / np.linalg.norm([.1, 1, 0])      # pipe end
    P.append((cyl(c - d * 1.6, c + d * .75, 2.75, n=40, c=.3) - cyl(c - d * 1.0, c + d * 5, 1.75, n=36), 'chrome')); P.append((cyl(c - d * 1.8, c - d * .9, 1.85, n=30), 'black'))
    P.append((slot((21.0, f(21), 33.0 + .1), n, (0, 0, 1), 6.0, .7, (-.7, 3)), 'cut'))
    # hinge knuckle, as before
    P.append((bx(14.5, 24.4, 98.6, 103.6, 36.0, 40.0) ^ U, 'dark'))
    P = near(P, U, bx(13.6, 25.2, 99.3, 112, 35.2, 60))
    P = [(q if c == 'cut' else q - bx(29.4, 45, 98.0, 112, 34.3, 42.3), c) for q, c in P]
    P = [(q ^ bx(9.6, 30.8, 95.75, 103.7, 13, 44), c) for q, c in P]
    return clean(P)


def ch_slot(c, n, w, h, d0, d1):
    n = np.array(n, float); n /= np.linalg.norm(n); up = np.array([0, 0, 1.0]); r = np.cross(up, n)
    return ch([np.array(c) + r * a * w / 2 + up * b * h / 2 + n * d for a in (-1, 1) for b in (-1, 1) for d in (d0, d1)], .25)


# ------------------------------------------------------------------ side: upper plate with a window over a long pointed blade
def side(old):
    U = whole(old)
    P = []
    # blade: six-sided sections with a keel down the outer face, narrowing to a point
    S = [(36.0, 111.6, 127.6, 25.6, 33.2, 118.6), (30.0, 110.4, 127.2, 28.0, 33.9, 118.0), (23.0, 109.6, 125.6, 28.6, 34.2, 117.4), (16.6, 110.4, 122.6, 28.6, 33.8, 116.8), (11.8, 112.6, 119.4, 28.8, 32.8, 116.2), (9.8, 114.4, 117.4, 29.4, 31.6, 116.0)]
    sec = lambda z, f, b, xi, xo, k: [(xi, f + 2.6, z), (xi + 2.0, f, z), (xo - 2.4, f + .3, z), (xo, k, z), (xo - 1.6, b - .4, z), (xi + 2.2, b, z), (xi, b - 2.6, z)]
    R = [sec(*q) for q in S]
    bl = uni(hull(a + b) for a, b in zip(R[:-1], R[1:]))
    inn = uni(hull([((x - 31) * .90 + 31, (y - 117.5) * .93 + 117.5, z) for x, y, z in a + b]) for a, b in zip(R[:-1], R[1:]))
    for z, t in ((27.0, .22), (20.4, .22)):
        bl -= (hull([(x, y, z + (y - 117) * t + e) for x in (20, 40) for y in (100, 135) for e in (-.2, .2)])) - inn
    P.append((bl, 'green'))
    P.append((hull([(x, y, z) for x, y, z in ((33.0, 118.2, 31), (34.5, 118.3, 31), (33.0, 119.2, 31), (33.0, 117.0, 20), (34.5, 117.2, 20), (33.0, 118.0, 20), (32.0, 116.1, 11.8), (33.1, 116.3, 11.8), (32.0, 116.8, 11.8))]), 'silver'))
    # upper plate: overlaps the blade, faceted about a ridge
    up = [(29.4, 113.4, 54.6), (29.4, 126.4, 54.6), (31.6, 114.4, 54.4), (31.4, 125.4, 54.4), (33.9, 117.0, 46.5), (33.8, 122.6, 46.0), (34.4, 116.6, 37.0), (34.4, 121.4, 36.0), (32.6, 112.6, 42.0), (32.2, 127.4, 43.0),
          (33.0, 111.4, 33.4), (32.6, 126.8, 37.0), (33.2, 115.6, 29.6), (33.2, 119.6, 30.6), (29.0, 111.8, 34.0), (29.0, 127.4, 38.0), (29.4, 115.6, 29.4)]
    pl = ch(up, .4) - L.cutline(up, (33, 119, 41.6), (0, .28, 1), .35, .4)
    P.append((pl, 'green'))
    c, n, u = np.array([33.6, 120.6, 45.6]), (1, .10, .06), (-.02, .16, 1)      # window
    P.append((slot(c, n, u, 6.2, 8.6, (-.8, .5)), 'silver')); P.append((slot(c, n, u, 4.6, 7.0, (-1.4, 3)), 'cut')); P.append((slot(c, n, u, 4.6, 7.0, (-2.2, -1.3)), 'black'))
    for k in range(3):
        P.append((slot(c + np.array([0, .16 * (k - 1) * 2.3, (k - 1) * 2.3]), n, u, 4.6, .8, (-1.8, -.5)), 'steelL'))
    P.append((slot((33.6, 118.4, 34.2), (1, .02, .05), (0, .3, 1), 5.4, 1.0, (-.7, 3)), 'cut')); P.append((slot((33.6, 118.4, 34.2), (1, .02, .05), (0, .3, 1), 5.4, 1.0, (-1.4, -.6)), 'amber'))
    q = np.array([30.4, 113.2, 50.0])
    P.append((cyl(q, q + (0, 1.6, 0), 3.4, n=40, c=.3) - cyl(q + (0, -1, 0), q + (0, .5, 0), 2.5, n=36), 'silver')); P.append((cyl(q + (0, .3, 0), q + (0, 1.5, 0), 1.6, n=6), 'steel'))
    # what the hinge, the clicks and the front edge had
    P.append((bx(24.0, 31.2, 116.8, 128.3, 32.8, 53) ^ U, 'dark')); P.append((bx(29.6, 33.4, 112.6, 115.0, 44.0, 47) ^ U, 'silver'))
    P = near(P, U, bx(18.0, 31.0, 104, 130, 36.4, 60) + bx(30, 32.6, 113.8, 126.2, 47.4, 52.6))
    P = [(q ^ bx(22.8, 34.7, 107.6, 128.3, 9.4, 55.0), c) for q, c in P]
    return clean(P)


# ------------------------------------------------------------------ centre plate
def centre(old_waist):
    """replaces the waist's silver codpiece, lamp and lamp bed (its pieces 8, 9, 10): faceted, louvres above, chevrons below"""
    P = []
    top = [(s * x, y, z) for s in (1, -1) for x, y, z in ((8.4, 97.6, 43.2), (8.8, 97.8, 37.4), (7.4, 97.8, 28.0), (6.4, 96.6, 41.6), (5.6, 95.9, 36.6), (3.4, 95.8, 30.0), (8.2, 99.7, 43.2), (8.6, 99.7, 37.4), (7.2, 99.7, 28.0), (2.6, 95.9, 27.2), (6.0, 98, 26.4), (6, 99.7, 26.4))]
    low = [(s * x, y, z) for s in (1, -1) for x, y, z in ((7.2, 98.2, 29.0), (4.9, 98.0, 12.6), (3.0, 96.7, 27.6), (1.9, 96.9, 14.2), (7.0, 99.7, 29.0), (4.8, 99.7, 12.4), (6.0, 97.6, 22.0))]
    P.append((ch(low, .35) - L.cutline(low, (0, 96, 20.0), (0, -.2, 1), .35, .4), 'steelL')); P.append((ch(top, .4), 'silver'))
    box_ = lambda k, y0, y1: hull([(s * x * k, y, 36.2 + (z - 36.2) * k) for s in (1, -1) for x, z in ((4.8, 41.0), (4.4, 31.4)) for y in (y0, y1)])
    P.append((box_(1.0, 90, 97.4), 'cut')); P.append((box_(1.0, 97.3, 98.2), 'black'))
    for k in range(5):
        z = 32.3 + k * 1.95
        P.append((ch([(s * 4.7, y, z + h) for s in (1, -1) for y, h in ((95.9, -.2), (95.9, .7), (97.8, .5), (97.8, 1.4))], .15), 'steelL'))
    for z in (24.6, 20.6, 16.6):                               # chevrons
        for s_ in (1, -1):
            P.append((hull([(s_ * x, y, z + a + h) for x, a in ((0, 0), (4.6, 2.3)) for h in (-.55, .55) for y in (90, 97.35)]), 'cut'))
            P.append((hull([(s_ * x, y, z + a + h) for x, a in ((0, 0), (4.6, 2.3)) for h in (-.55, .55) for y in (97.3, 98.2)]), 'black'))
    for s in (1, -1):
        c = np.array([s * 6.7, 97.6, 40.6]); P.append((cyl(c, c + (0, -1.0, 0), .85, n=6), 'steel'))
        c = np.array([s * 6.3, 97.8, 30.2]); P.append((cyl(c, c + (0, -1.0, 0), .85, n=6), 'steel'))
    old = M.batch_boolean([old_waist[i][0] for i in (8, 9, 10)], I.m3d.OpType.Add)
    keepout = bx(-10, 10, 98.4, 104, 9, 45) - old; keepout.num_tri()
    P = [(q if c == 'cut' else q - keepout, c) for q, c in P]
    return clean(P)[0]


def recolour(P, table):
    return [(q, table.get(i, c)) for i, (q, c) in enumerate(P)]


def back_flap(old):
    """chiselled: a silver brow, a raised green keel plate and louvres, inside the old flap's outline"""
    U = whole(old)
    P = [(U, 'green')]
    lo = 54.3                                                # its outer face looks down in the truck
    band = lambda pts, z0, z1: hull([(x, y, z) for x, y in pts for z in (z0, z1)])
    P.append((band([(6, 131), (28.2, 131), (28.2, 125.4), (6, 123.0)], 50, 54.35) ^ U, 'silver'))
    P.append((ch([(x, y, z) for x, y, z in ((9.6, 121.6, 54.6), (24.6, 123.6, 54.6), (21.6, 118.6, 54.6), (11.0, 115.4, 54.6), (11.2, 120.4, 53.62), (22.6, 122.2, 53.62), (20.6, 119.4, 53.62), (12.2, 116.8, 53.62))], .15), 'green'))
    c = np.array([16.6, 119.4, 53.6])
    P.append((slot(c, (0, 0, -1), (-.2, 1, 0), 7.6, 1.5, (-.8, 3)), 'cut')); P.append((slot(c, (0, 0, -1), (-.2, 1, 0), 7.6, 1.5, (-1.4, -.7)), 'amber'))
    for x in (10.4, 13.2, 20.6, 23.4):
        P.append((slot((x, 126.6 + (x - 17) * .1, 53.8), (0, 0, -1), (0, 1, 0), 1.0, 2.6, (-.6, 3)), 'cut'))
    return clean(P)


def tip(old):
    U = whole(old)
    v = hull([(s * x, y, z) for s in (1, -1) for x, y, z in ((0, 99, 7.0), (4.9, 99, 7.0), (4.9, 99, 12.6), (0, 101.4, 7.0), (4.9, 101.0, 7.0))])
    P = [(U, 'steelL'), (v, 'cut')]
    P.append((bx(-3.5, 3.5, 100.0, 101.3, 13.2, 20.4), 'cut')); P.append((bx(-3.5, 3.5, 101.2, 101.9, 13.2, 20.4), 'black'))
    for z in (14.4, 17.6):
        P.append((ch([(s * 3.4, y, z + h) for s in (1, -1) for y, h in ((100.6, 0), (100.6, 1.4), (101.4, .3), (101.4, 1.8))], .12), 'amber'))
    return clean(P)


def apply(m):
    """swap the new hips into a model that has model H's skirt parts"""
    def put(name, r, sides=True):
        P, log = r
        for suf in ('A', 'B') if sides else ('',):
            p = m.parts[name + suf]
            f = (lambda q: q) if suf != 'B' else (lambda q: q.mirror([1, 0, 0]))
            p.pieces = [(f(q), C[c]) for q, c in P]; p.solid = f(P.solid)
            m.mats[(name + suf)] = [c for _, c in P]
        m.log[name] = log
    old = {n: m.parts[n].pieces for n in ('fskirt_A', 'sskirt_A', 'ctip', 'bskirt_A', 'waist')}
    put('fskirt_', front(old['fskirt_A'])); put('sskirt_', side(old['sskirt_A'])); put('bskirt_', back_flap(old['bskirt_A'])); put('ctip', tip(old['ctip']), False)
    w = m.parts['waist']; cen = centre(old['waist'])
    o = M.batch_boolean([old['waist'][i][0] for i in (8, 9, 10)], I.m3d.OpType.Add)
    others = [(q, c) for i, (q, c) in enumerate(old['waist']) if i not in (8, 9, 10)]
    rest = M.batch_boolean([q for q, _ in others], I.m3d.OpType.Add); rest.num_tri()
    mech = I.Pieces()
    for s in (1, -1):
        a, b = (s * 10.2, 100.5, 28.0), (s * 8.6, 100.5, 15.0)
        mech += I.take(L.ram, a, b, 1.15, ('silver', 'bronze', 'bronze'), (0, 1, 0))
        mech.append((bx(*sorted((s * 7.0, s * 10.4)), 99.4, 101.6, 27.2, 28.8), 'dark')); mech.append((bx(*sorted((s * 6.0, s * 8.8)), 99.4, 101.6, 14.2, 15.8), 'dark'))
    mech = I.clean(mech + [(rest ^ bx(-9.5, 9.5, 98, 106, 9, 41), 'cut')])[0]
    w.pieces = others + [(q - rest, C[c]) for q, c in cen] + [(q - rest - cen.solid, C[c]) for q, c in mech]
    w.solid = rest + cen.solid + M.batch_boolean([q for q, _ in mech], I.m3d.OpType.Add)
    for s in 'AB':                                            # model H's lower side plates: the new blade is one piece
        m.parts.pop('sblade_' + s, None)
