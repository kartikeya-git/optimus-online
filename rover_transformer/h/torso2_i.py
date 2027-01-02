"""Chest, waist and back in a V (user, 2027-01-02, after three pictures). Everything is drawn where it stands on the ROBOT, in the chest's drawing ("C": x to the robot's left side A of the torso, front is small y, z up), and carried into the
drawing of the part that holds it. body_i.grow trims every piece to the room it has through the whole fold.
 front   a silver band below each window, its outer corner cut off (on the headlight blocks); below it orange plates that narrow to the waist (blocks and waist), the mechanics behind them dark
 back    shoulder blades with a cap each and a ribbed drum between them (backpack), the guard's legs cut to a V, the lower back's plates orange with a silver spine, flat skirt plates
Called by body_i after the panels."""
import numpy as np
from front_i import M, ev, put, names, bx, hull, cyl, uni, plain
from arms2_i import tools

mir = lambda q: q.mirror([1, 0, 0])
xz = lambda pts, y0, y1: hull([(x, y, z) for x, z in pts for y in (y0, y1)])          # a plate seen from the front or the back


ROOM = [None]


def apply(m, room, grow):
    ROOM[0] = room
    cut = tools(m, room); H = room.P[-1]['chest']; two = lambda q: ev(q + mir(q)); BOTH = ('pack', 'bplate', 'cab', 'waist', 'latch', 'chest')
    T = lambda n: (np.linalg.inv(room.P[-1][n]) @ H)[:3].tolist()
    C = lambda n, P: [((two(q) if n in BOTH else q).transform(T(n)), c) for q, c in P]
    K = lambda n, q, *a: cut(n, (two(q) if n in BOTH else q).transform(T(n)), *a)
    # --- front: the band on the headlight block (its front stands at y 62, the grille's at 58)
    f = lambda pts, pin, y, d, by: hull([(x, y, z) for x, z in pin] + [(x, y + d, z) for x, z in pts] + [(x, by, z) for x, z in pts])
    # (nothing of the block is cut: the wall behind the band holds the end of the slot it slides on. Without it: 77 MPa)
    OLD = ('orange', 'amber', 'silver', 'green', 'white', 'dark', 'black', 'steel', 'steelL'); K('lamp_A', bx(15.5, 28, 55, 65.5, 40.2, 52), 'silver', OLD); K('lamp_A', bx(15.5, 28, 55, 65.5, 30, 40.2), 'orange', OLD)
    # (across the robot is forward on the truck: what is wider than x 30 would stick out of its nose. There they are the cheeks beside the grille)
    band = [(15.6, 49.3), (30.2, 49.3), (30.2, 45.0), (28.6, 40.6), (15.6, 40.6)]; inner = [(16.6, 48.3), (29.2, 48.3), (29.2, 45.2), (27.9, 41.7), (16.6, 41.7)]
    P = [(f(band, inner, 61.8, 1.1, 68.5), 'silver')]
    grow(m, room, 'lamp_A', C('lamp_A', P), least=1.0, gap=.75)
    # below it a plate that narrows to the waist, its line goes on from the band's corner
    # the waist behind it: the loose struts go, all of it dark
    for q in (bx(18.1, 19.7, 16.9, 18.7, 37.9, 39.0), bx(18.05, 19.3, 17.75, 18.7, 30.0, 39.0)):          # (a flap of .4 mm beside the grille's arm)
        cut('lamp_A', q)
    low = [(15.6, 39.9), (28.4, 39.9), (25.0, 31.7), (15.6, 31.7)]; li = [(16.6, 38.9), (27.2, 38.9), (24.3, 32.3), (16.6, 32.3)]
    P = [(f(low, li, 62.6, 1.2, 67.8), 'orange')]
    grow(m, room, 'lamp_A', C('lamp_A', P), least=1.0, gap=.75)
    # (the bumper's half swings through below that: there the waist's own block goes on with the line, orange in front, dark behind)
    K('waist', hull([(x, y, z) for x, z in ((40, 38), (28.4, 38), (25.0, 31.2), (20.4, 20.4), (40, 20.4)) for y in (55, 66.4)])); K('waist', bx(15.55, 36, 55, 63.5, 20.4, 38)); K('waist', bx(15.55, 40, 55, 92, 20.3, 38), 'dark', ('silver', 'chrome', 'steelL', 'steel', 'green', 'orange'))
    K('waist', bx(15.55, 27, 55, 66.2, 20.3, 31.6), 'orange', ('dark', 'steel'))
    K('shang_A', bx(15, 46, 55, 100, 14, 37), 'steel', ('silver', 'chrome', 'steelL', 'green', 'orange'))
    windows(m, grow, C)
    back(m, room, grow, cut, C, K)


def windows(m, grow, C):
    """the windshield's halves: rounded corners and an outer edge that leans in towards the sill, closed with the frame's own colour up to just below its face"""
    X0, X1, Z0, Z1 = 7.6, 37.2, 56.4, 77.8; LOW = 34.2; G = [[1, 0, 0, 0], [.385, 1, .03, 48.15 - 2.1], [0, 0, 1, 0]]; r = 2.8          # (the glass stands at y = 48.15 + .385 x + .03 (z - 70))
    edge = lambda z: LOW + (X1 - LOW) * (z - Z0) / (Z1 - Z0); flat = lambda pts: hull([(x, y, z) for x, z in pts for y in (-.82, .5)]); P = [flat([(edge(Z0), Z0), (X1 + .3, Z0), (X1 + .3, Z1), (edge(Z1) - .01, Z1)])]
    for x, z, i, j in ((X0, Z0, 1, 1), (X0, Z1, 1, -1), (edge(Z0), Z0, -1, 1), (edge(Z1), Z1, -1, -1)):
        o = .35 * (i < 0); P.append(ev(flat([(x - i * .2, z - j * .2), (x + i * r, z - j * .2), (x + i * r, z + j * r), (x - i * .2 + (o if j > 0 else -o), z + j * r)]) - cyl((x + i * r, -3, z + j * r), (x + i * r, 3, z + j * r), r, n=48)))
    grow(m, ROOM[0], 'wind_A', C('wind_A', [(ev(uni(P)).transform(G), 'orange')]), least=.05)


def back(m, room, grow, cut, C, K):
    Y = 138.0                                # further back than anything
    # --- the backpack: louvres and channels become two shoulder blades, between them a ribbed drum
    K('pack', bx(9.8, 32.6, 119.0, Y, 62.9, 82.4)); bl = [(10.4, 81.6), (29.0, 81.6), (32.0, 78.0), (32.0, 69.0), (26.5, 63.4), (10.4, 63.4)]; bi = [(11.8, 80.2), (28.2, 80.2), (30.6, 77.4), (30.6, 69.6), (25.9, 64.8), (11.8, 64.8)]
    lean = lambda x: 127.2 - .12 * (x - 10); disc = lambda r, a, b: cyl((18.6, a, 70.6), (18.6, b, 70.6), r, n=40)
    grow(m, room, 'pack', C('pack', [(hull([(x, 113.6, z) for x, z in bl] + [(x, lean(x) - 1.3, z) for x, z in bl] + [(x, lean(x), z) for x, z in bi]), 'orange'), (ev(disc(4.9, 125.2, Y) - disc(4.3, 120, Y)), 'cut'), (disc(4.2, 124.0, 127.3), 'steel'), (ev(disc(3.0, 126.7, Y) - disc(2.5, 120, Y)), 'cut'), (bx(15.9, 21.3, 126.8, Y, 70.3, 70.9), 'cut'), (xz([(14.0, 79.0), (26.6, 79.0), (28.8, 76.6), (28.8, 76.0), (26.3, 78.4), (14.0, 78.4)][:3] + [(28.4, 76.4), (26.3, 78.5), (14.0, 78.5)], 125.6, Y), 'cut')]), least=1.0)
    K('pack', bx(0, 9.9, 124.6, Y, 62.9, 82.4)); drum = cyl((0, 119.6, 63.2), (0, 119.6, 82.2), 10.2, n=72); drum = ev(drum ^ bx(-9.6, 9.6, 118, Y, 60, 90))
    grow(m, room, 'pack', [(drum.transform((np.linalg.inv(room.P[-1]['pack']) @ room.P[-1]['chest'])[:3].tolist()), 'silver')] + C('pack', [(ev(bx(-.1, 12, 116, Y, z, z + .8) - cyl((0, 119.6, 60), (0, 119.6, 90), 9.6, n=72)), 'cut') for z in (65.0, 67.0, 75.6, 77.6)] + [(bx(-.1, 3.4, 127, Y, 69.2, 73.6), 'cut')] + [(bx(-.1, 3.2, 127.5, 129.0, z, z + .8), 'dark') for z in (69.5, 71.0, 72.5)]), least=1.0)
    # --- the guard: its legs cut off at a slant
    K('bplate', xz([(41.5, 52.5), (33.2, 39.5), (33.2, 30), (50, 30), (50, 52.5)], 120, 141)); K('bplate', bx(0, 42, 126, 131.5, 38, 62), 'orange', ('green', 'amber', 'black', 'silver'))
    # --- the lower back: orange plates, a silver spine
    K('cab', bx(6.2, 40, 127.0, Y, 30, 56), 'orange', ('silver', 'steelL', 'steel')); K('cab', bx(0, 6.2, 127.0, Y, 30, 56), 'steelL', ('silver', 'steel'))
    # --- the back skirt: an orange line along its lower edge, the field in it plain
    K('bskirt_A', bx(0, 40, 90, 120, 4, 8.6), 'orange', ('green',))
