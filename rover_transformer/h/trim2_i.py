"""Second pass over shoulders, elbows and back (user, 2027-01-02: "refine the already done redesigns even more"). Small, crisp details and the right colour on each; no shape here reaches beyond what was there.
Called at the end of body_i, after hips2_i. Side A in the truck's drawing unless it says otherwise."""
import numpy as np
from front_i import M, ev, put, names, bx, hull, cyl, uni, plain
from arms2_i import tools
from hips2_i import ANY, two, xz, xy, yz, bevel


def disc(p, n, r, a, b, k=40):
    """a cylinder on a slanted face: middle p, direction n, from a to b along it"""
    p, n = np.array(p, float), np.array(n, float) / np.linalg.norm(n); return cyl(p + n * a, p + n * b, r, n=k)


def apply(m, room, grow):
    cut = tools(m, room); shoulder(m, room, grow, cut); link(m, room, grow, cut); elbow(m, room, grow, cut); back(m, room, grow, cut); rest(m, room, grow, cut)


def shoulder(m, room, grow, cut):
    """the bonnet's outer piece ends in a slanted edge at the windshield's foot: on the robot that is the shoulder's lower lip, with two round lamps"""
    n = 'crown_A'; a, b = np.array([58.0, 52.4]), np.array([66.6, 41.0]); u = (b - a) / np.linalg.norm(b - a); N = np.array([-u[1], u[0]]); at = lambda s, d: tuple(a + u * s + N * d)
    for x in (43.0, 52.0):
        p, d = (x, *at(6.4, 0)), (0, *N); cut(n, ev(disc(p, d, 3.1, -.7, 3) - disc(p, d, 2.5, -2, 4))); cut(n, disc(p, d, 2.5, -.35, 3)); cut(n, disc(p, d, 2.45, -.9, .5), 'white', ANY)


def link(m, room, grow, cut):
    """the shoulder link's neck between its shaft and the joint: the ribs of an earlier round were cut right through it. Filled again, and a little broader in front (the arms are 15 mm longer now: 26 MPa with the ribs)"""
    grow(m, room, 'slink_A', [(yz([(56.0, 29.0), (55.4, 32.0), (55.8, 35.0), (59.6, 40.0), (69.4, 38.4), (67.2, 34.2), (65.4, 29.6)], 21.35, 27.1), 'gun')], least=.1)


def elbow(m, room, grow, cut):
    """the carriage is mechanics, its cap bright"""
    cut('farm_A', bx(0, 60, 60, 130, 0, 45), 'gun', ANY); c = lambda r, a, b: cyl((a, 88.0, 22.5), (b, 88.0, 22.5), r, n=48)
    cut('farm_A', c(6.4, 11, 15.4), 'plate', ANY); cut('fender_A', bx(8, 40, 61, 81, 8, 38), 'gun', ANY)
    # the sliding half's upper end: one solid, bevelled end instead of what was left of the old elbow guard
    import arms3_i as A3
    grow(m, room, 'tank_A', [(bx(34.7, 45.5, 79.6, 90.2, 9.8, 30.6), 'orange')], least=.05); cut('tank_A', A3.rail(A3.F, True)); cut('tank_A', bx(30, 50, 55, 79.8, 0, 45))
    for q in (hull([(x, y, z) for z in (0, 45) for x, y in ((45.7, 88.0), (45.7, 70), (43.4, 70), (43.4, 79.6))]), hull([(x, y, z) for x in (30, 50) for y, z in ((79.0, 27.6), (79.0, 32), (84.0, 32), (82.6, 30.7))]), hull([(x, y, z) for x in (30, 50) for y, z in ((79.0, 12.0), (79.0, 8), (84.0, 8), (82.2, 9.7))]),
              hull([(x, y, z) for y in (70, 98) for x, z in ((45.7, 26.0), (45.7, 40), (40.6, 40), (40.6, 31.0))]), hull([(x, y, z) for y in (70, 98) for x, z in ((45.7, 13.5), (45.7, 0), (38.0, 0), (38.0, 5.9))])):
        cut('tank_A', q)
    cut('tank_A', bx(30, 43.3, 60, 92, 0, 45), 'orange', ('silver', 'white')); cut('door_A', bx(10, 40, 102.0, 107.0, 20, 62), 'gun', ('silver', 'steelL', 'white'))


def back(m, room, grow, cut):
    H = room.P[-1]['chest']; T = lambda n: (np.linalg.inv(room.P[-1][n]) @ H)[:3].tolist(); K = lambda n, q, *a: cut(n, two(q).transform(T(n)), *a)
    K('bplate', bx(30.0, 44, 124, 134, 30, 62), 'plate', ('green', 'orange', 'white', 'silver'))          # the guard's legs: two bright wings beside the exhausts
    for z in (66.4, 78.6):          # the drum: two dark bands, a row of windows between them
        K('pack', ev(bx(-.1, 9.5, 120, 140, z, z + .7) - cyl((0, 119.6, 60), (0, 119.6, 90), 9.55, n=72)))
    w = ev(uni(bx(x, x + 2.2, 120, 140, 71.0, 76.2) for x in (4.2, 7.0)) - cyl((0, 119.6, 60), (0, 119.6, 90), 9.2, n=72)); K('pack', w); K('pack', ev(w.translate([0, -.5, 0])), 'gun', ANY)


def rest(m, room, grow, cut):
    """leftovers of earlier rounds"""
    H = room.P[-1]['chest']; T = lambda n: (np.linalg.inv(room.P[-1][n]) @ H)[:3].tolist()
    cut('waist', two(bx(15, 40, 52, 94, 34.0, 41)).transform(T('waist')))          # a stack of cut-off fins beside the grille
    cut('chest', two(ev(bx(32.9, 41, 50, 74, 44, 51.6))))          # the wall under the windshield's corner: its bitten lower edge (in the truck the bonnet's outer piece stands before it)
    # the thigh: its joint shows dark above the front plate; the cap at the hip is one clean disc
    cut('thigh_A', bx(4, 40, 150, 161.2, 4, 26), 'gun', ANY); c = lambda a, b, r: cyl((a, 171.5, 30.0), (b, 171.5, 30.0), r, n=56)
    cut('thigh_A', c(34.3, 42, 7.6)); cut('thigh_A', ev(c(33.6, 42, 5.6) - c(33, 43, 4.9))); cut('thigh_A', bx(33.6, 42, 168.6, 174.4, 29.5, 30.5)); cut('thigh_A', c(31, 42, 4.8), 'gun', ANY)
