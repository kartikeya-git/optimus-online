"""Hips and skirt after the user's pictures (2027-01-02, second round). Bright armour over gunmetal; our own shapes. The front plates could not grow forward (door and fist pass there in the truck), so everything is carved into the thickness that is there.
 fskirt_  a hip box each: a wide box with a dark slot, below it a narrower plate set back
 waist    the belt: a framed window with slats; below it a long tapered plate in green with a ridge; behind a tail plate to match
 sskirt_  long side plates, tapered, with a slit that shows a rod over ribs
 bskirt_  the lower back's flanks: one clean orange plate each
 hipj_    the packs behind: a bright box with a dark window and two small lights. In the truck they are the catwalk behind the cab
Called at the end of body_i, after arms3_i."""
import numpy as np
from front_i import M, ev, put, names, bx, hull, cyl, uni, plain
from arms2_i import tools

mir = lambda q: q.mirror([1, 0, 0])
two = lambda q: ev(q + mir(q))
ANY = ('silver', 'steelL', 'steel', 'dark', 'chrome', 'black', 'green', 'orange', 'white', 'amber', 'bronze', 'plate', 'gun')
xz = lambda pts, y0, y1: hull([(x, y, z) for x, z in pts for y in (y0, y1)])
xy = lambda pts, z0, z1: hull([(x, y, z) for x, y in pts for z in (z0, z1)])
yz = lambda pts, x0, x1: hull([(x, y, z) for y, z in pts for x in (x0, x1)])


def bevel(pts, k):
    """a convex outline drawn in by k"""
    from scipy.spatial import HalfspaceIntersection, ConvexHull
    p = np.array(pts, float); p = p[ConvexHull(p).vertices]; n = len(p); H = []; c = p.mean(0)
    for i in range(n):
        a, b = p[i], p[(i + 1) % n]; e = b - a; u = np.array([e[1], -e[0]]) / np.linalg.norm(e); u = u if (a - c) @ u > 0 else -u; H.append([*u, -(a @ u) + k])
    q = HalfspaceIntersection(np.array(H), c).intersections; return [tuple(v) for v in q[ConvexHull(q).vertices]]


def apply(m, room, grow):
    cut = tools(m, room)
    flanks(m, room, grow, cut); front(m, room, grow, cut); belt(m, room, grow, cut); sides(m, room, grow, cut); behind(m, room, grow, cut)


def flanks(m, room, grow, cut):
    """beside the grille: a silver band under the window and a flank that narrows to the belt, in one plane, drawn inside the room that stays free through the whole fold (chest's drawing on the robot: X out, Y back, Z up)"""
    H = room.P[-1]['chest']; T = lambda n: (np.linalg.inv(room.P[-1][n]) @ H)[:3].tolist(); Y = 63.4
    K = lambda n, q, *a: cut(n, (two(q) if n == 'waist' else q).transform(T(n)), *a); G = lambda n, P, **k: grow(m, room, n, [((two(q) if n == 'waist' else q).transform(T(n)), c) for q, c in P], **k)
    plate = lambda pts, y, k, back: hull([(x, y, z) for x, z in bevel(pts, k)] + [(x, yy, z) for x, z in pts for yy in (y + k, back)])
    K('lamp_A', bx(14, 34, 50, Y + .02, 30, 52)); K('lamp_A', ev(bx(29.0, 40, 50, 70, 30, 52) - xz([(20, 52), (30.4, 52), (30.4, 45.6), (28.9, 40.9), (28.5, 40.0), (25.6, 32.4), (20, 32.4)], 40, 80))); K('lamp_A', bx(14, 31, 50, 67.5, 30, 52), 'gun', ANY)
    band = [(17.3, 49.4), (30.3, 49.4), (30.3, 45.4), (28.9, 41.0), (17.3, 41.0)]; low = [(17.2, 40.0), (28.5, 40.0), (25.7, 32.6), (17.2, 32.6)]
    G('lamp_A', [(ev(plate(band, Y, .9, 66.6) - bx(10, 24.8, 50, 80, 43.3, 48.1)), 'plate')], least=.3); G('lamp_A', [(plate(low, Y, .9, 66.6), 'orange')], least=.3)
    K('lamp_A', ev(plate(band, Y - .5, .4, 66.0) - bx(10, 24.8, 50, 80, 43.3, 48.1)), 'plate', ANY); K('lamp_A', plate(low, Y - .5, .4, 66.0), 'orange', ANY)
    for z in (43.6, 45.2, 46.8):
        K('lamp_A', bx(26.2, 28.6, 50, Y + .7, z, z + .7))
    K('waist', bx(14, 34, 50, Y + .9, 20.3, 32.4)); W = [(17.6, 31.7), (25.4, 31.7), (21.4, 20.9), (17.6, 20.9)]; K('waist', bx(14, 36, 50, 92, 20.3, 38), 'gun', ANY)
    G('waist', [(plate(W, Y + .95, .9, 66.9), 'orange')], least=.3)
    K('waist', ev(bx(17, 34, 50, 66.9, 20.3, 32.4) - xz(W, 40, 80)))
    K('waist', plate(W, Y + .5, .4, 66.0), 'orange', ANY)


def front(m, room, grow, cut):
    """the hip boxes (drawing: X, Y to the back, Z up; front face at Y 95.9)"""
    n = 'fskirt_A'; Y = 95.9; top = [(13.4, 43.9), (27.6, 43.9), (30.5, 41.0), (30.5, 32.6), (28.6, 30.4), (11.6, 30.4), (10.2, 32.0), (10.2, 40.7)]; low = [(12.0, 29.4), (28.0, 29.4), (25.6, 20.4), (13.6, 20.4)]
    body = ev(uni([hull([(x, Y + .05, z) for x, z in bevel(top, 1.5)] + [(x, y, z) for x, z in top for y in (Y + 1.5, 110)]), hull([(x, Y + 2.5, z) for x, z in bevel(low, 1.0)] + [(x, y, z) for x, z in low for y in (Y + 3.5, 110)]), bx(12.6, 27.4, Y + 4.2, 110, 29, 31)]))
    grow(m, room, n, [(ev(body ^ bx(10.2, 30.5, Y, 100.5, 20.2, 43.9)), 'plate')], least=.1)          # (fills the old slots)
    cut(n, ev(bx(5, 36, 90, 103.7, 18, 46) - body)); cut(n, bx(5, 36, 90, 110, 18, 46), 'plate', ANY)
    slot = xz([(13.0, 39.9), (27.8, 39.9), (27.8, 37.2), (26.6, 36.0), (13.0, 36.0)], Y - 1, Y + 1.7); cut(n, slot); cut(n, slot.translate([0, 1.0, 0]), 'gun', ANY)
    grow(m, room, n, [(bx(13.2, 27.4, Y + .9, Y + 2, z, z + .7), 'gun') for z in (36.9, 38.4)], least=.05)
    for x in (13.0, 27.6):
        cut(n, ev(cyl((x, Y - 1, 33.3), (x, Y + .7, 33.3), .95, n=24) - cyl((x, Y - 2, 33.3), (x, Y + 1, 33.3), .5, n=6)))
    cut(n, bx(5, 36, 90, 110, 18, 30.5), 'gun', ANY); cut(n, xz([(15.4, 28.0), (24.6, 28.0), (23.4, 22.2), (16.2, 22.2)], Y, Y + 3.3), 'plate', ANY)
    for z in (23.6, 25.2, 26.8):
        cut(n, bx(17.2, 22.6, Y, Y + 3.4, z, z + .7))


def belt(m, room, grow, cut):
    """the middle, in front and behind (the waist's drawing: Y to the back, Z up; the same place on the robot)"""
    n = 'waist'; Y = 95.2; K = lambda q, *a: cut(n, two(q), *a)
    K(bx(-.1, 10.4, 80, Y + 2.6, -8, 43.6))
    top = [(-9.6, 42.6), (9.6, 42.6), (9.0, 30.6), (7.4, 29.0), (-7.4, 29.0), (-9.0, 30.6)]; win = [(-6.6, 40.6), (6.6, 40.6), (6.2, 32.4), (-6.2, 32.4)]
    P = [(hull([(x, Y, z) for x, z in bevel(top, 1.1)] + [(x, y, z) for x, z in top for y in (Y + 1.1, Y + 5)]), 'plate'), (xz(win, Y - 2, Y + 1.5), 'cut'), (xz(win, Y + 1.5, Y + 2.0), 'gun')] + [(bx(-6.4, 6.4, Y + .6, Y + 1.9, z, z + 1.0), 'gun') for z in (33.2, 35.2, 37.2, 39.2)]
    low = [(-7.6, 28.2), (7.6, 28.2), (4.8, 1.5), (-4.8, 1.5)]; rid = [(-3.4, 27.2), (3.4, 27.2), (2.3, 3.2), (-2.3, 3.2)]; f = Y - 2.2
    P += [(hull([(x, f + .9, z) for x, z in bevel(low, 1.0)] + [(x, y, z) for x, z in low for y in (f + 2.0, Y + 5)]), 'green'), (hull([(x, f, z) for x, z in bevel(rid, .7)] + [(x, f + 1.2, z) for x, z in rid]), 'green')]
    P += [(hull([(s * x + k, y, z) for x, z in ((5.5, 26.4), (3.5, 4.2)) for k in (-.35, .35) for y in (f - 1, f + 1.6)]), 'cut') for s in (1, -1)] + [(bx(-9, 9, f - 1, f + 1.7, 9.0, 9.7), 'cut'), (xz([(-1.5, 25.4), (1.5, 25.4), (1.2, 20.0), (-1.2, 20.0)], f - 1, f + .6), 'cut')]
    grow(m, room, n, P, least=.5)
    K(bx(-.1, 40, 98.4, 160, 0, 62), 'gun', ('green', 'orange', 'silver', 'white', 'steelL', 'steel', 'dark', 'amber', 'bronze'))          # everything behind the plates is mechanics
    # behind: the tail plate
    cut(n, bx(-4.9, 4.9, 130, 160, -2, 26), 'green', ANY)
    cut('latch', bx(-9, 9, 120, 160, 20, 60), 'plate', ANY)


def sides(m, room, grow, cut):
    """the side plates in their own drawing (X outwards, Y to the back, Z up)"""
    n = 'sskirt_A'; X = 34.5; out = [(113.4, 54.4), (124.4, 54.4), (128.2, 48.8), (128.2, 31.0), (121.4, 11.6), (114.6, 10.0), (110.0, 17.4), (110.0, 48.8)]
    body = hull([(X, y, z) for y, z in bevel(out, 1.6)] + [(x, y, z) for y, z in out for x in (X - 1.6, 20)])
    grow(m, room, n, [(ev(body ^ bx(31.0, X, 100, 132, 9, 55)), 'plate')], least=.1); cut(n, ev(bx(20, 40, 100, 135, 5, 60) - body)); cut(n, bx(28.0, 40, 100, 135, 5, 60), 'plate', ANY); cut(n, bx(10, 30.2, 100, 135, 5, 60), 'gun', ANY)
    slit = [(114.6, 46.0), (121.4, 46.0), (121.4, 24.0), (118.6, 17.4), (114.6, 17.4)]; cut(n, yz(slit, X - 1.9, X + 3)); cut(n, yz(slit, X - 2.4, X - 1.85), 'gun', ANY)
    grow(m, room, n, [(bx(X - 2.0, X - 1.1, 114.8, 121.2, z, z + 1.2), 'gun') for z in np.arange(24.6, 45.0, 2.5)] + [(cyl((X - 1.25, 118.0, 20.0), (X - 1.25, 118.0, 32.0), 1.2, n=20), 'gun'), (cyl((X - 1.25, 118.0, 31.6), (X - 1.25, 118.0, 44.6), .75, n=16), 'chrome')], least=.1)
    for q in (hull([(x, y, z + k) for x in (X - .7, X + 3) for y, z in ((123.0, 41.6), (130.0, 36.4)) for k in (0, .8)]), hull([(x, y, z + k) for x in (X - .7, X + 3) for y, z in ((108, 30.0), (113.0, 26.8)) for k in (0, .8)]), bx(X - .7, X + 3, 113.0, 125.4, 49.0, 49.8)):
        cut(n, q)
    for y in (115.2, 122.6):
        cut(n, ev(cyl((X - .7, y, 51.8), (X + 2, y, 51.8), 1.0, n=24) - cyl((X - 1, y, 51.8), (X + 2, y, 51.8), .55, n=6)))
    cut(n, yz([(111.4, 24.4), (113.0, 24.4), (113.0, 18.2), (111.4, 18.2)], X - .6, X + 2)); cut(n, yz([(111.2, 24.6), (113.2, 24.6), (113.2, 18.0), (111.2, 18.0)], X - 1.1, X - .55), 'orange', ANY)


def behind(m, room, grow, cut):
    # the lower back's flanks (their drawing: X, Y up to the hinge, outer face at low Z)
    n = 'bskirt_A'; Z = 53.9; out = [(6.6, 131.4), (27.8, 131.4), (27.8, 123.4), (19.6, 112.4), (6.6, 112.4)]
    body = hull([(x, y, Z) for x, y in bevel(out, .9)] + [(x, y, z) for x, y in out for z in (Z + .9, 60)])
    cut(n, ev(bx(0, 40, 105, 131.4, 50, 60) - body)); cut(n, bx(0, 40, 105, 140, 40, 60), 'orange', ANY); cut('bshelf_A', bx(-5, 45, 100, 160, 20, 70), 'gun', ANY)
    sl = [(10.0, 127.4), (23.4, 127.4), (22.0, 124.6), (10.0, 124.6)]; cut(n, xy(sl, 48, Z + .6)); cut(n, xy(sl, Z + .55, Z + 1.0), 'gun', ANY)
    cut(n, hull([(x, y + k, z) for x, y in ((4, 117.0), (30, 121.6)) for k in (0, .7) for z in (48, Z + .5)]))
    # the packs (their drawing: X, Y down on the robot, the outer face is the deck, Z 57)
    n = 'hipj_A'; Z = 57.0; box = [(12.4, 138.6), (35.8, 138.6), (35.8, 160.0), (32.4, 164.4), (15.8, 164.4), (12.4, 161.0)]
    grow(m, room, n, [(bx(11.6, 36.0, 138.4, 164.5, 54.2, Z), 'plate')], least=.1)
    cut(n, bx(-1, 45, 100, 170, 0, 51.5), 'gun', ANY); cut(n, bx(0, 40, 130, 170, Z, 62)); cut(n, bx(0, 11.7, 130, 170, 51, 60), 'gun', ANY); cut(n, bx(11.7, 40, 137.0, 170, 51, 60), 'plate', ANY)
    edge = ev(xy(box, 50, 60) - xy(bevel(box, .01), Z - 20, 70)); ring = ev(bx(11.7, 36.4, 137.4, 165, Z - .9, 60) - xy(box, 40, 70)); cut(n, ring)
    cut(n, ev(xy(box, Z - .7, 60) - hull([(x, y, Z + .02) for x, y in bevel(box, 1.0)] + [(x, y, Z - .75) for x, y in box])))
    win = [(16.6, 141.6), (31.6, 141.6), (31.6, 149.4), (16.6, 149.4)]; cut(n, xy(win, Z - 1.2, 62)); cut(n, xy(win, Z - 1.7, Z - 1.15), 'gun', ANY)
    grow(m, room, n, [(bx(17.0, 31.2, y, y + .9, Z - 1.3, Z - .5), 'gun') for y in (142.8, 144.9, 147.0)], least=.05)
    for x in (17.0, 28.2):
        w = bx(x, x + 3.0, 157.4, 160.4, Z - .8, 62); cut(n, w); cut(n, bx(x, x + 3.0, 157.4, 160.4, Z - 1.3, Z - .75), 'white', ANY)
    for y in (152.6, 154.0):
        cut(n, bx(16.6, 31.6, y, y + .6, Z - .7, 62))
