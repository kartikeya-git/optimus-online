"""More mechanical legs (user, 2027-01-02, after two pictures). Side A, in the truck's drawing (the front of the robot's leg is small z, its outer side large x). No joint changes:
 thigh   armour plates over mechanics: a long flat plate in front between two deep channels with pistons, a cap at the hip's outer side, plates with slots behind, a coil spring on the inner side
 shin    a strut with a coil spring beside the ladder on both flanks, pipes round the knee. Only added, nothing cut: the shin carries the leg
Called by body_i after the panels."""
import numpy as np
from front_i import M, ev, put, names, bx, hull, cyl, uni, plain
from arms2_i import tools

yz = lambda x0, x1, pts: hull([(x, y, z) for x in (x0, x1) for y, z in pts])
xy = lambda z0, z1, pts: hull([(x, y, z) for z in (z0, z1) for x, y in pts])
rod = lambda p, q, r, c, n=20: (cyl(p, q, r, n=n), c)


def spring(p, q, r, wire=.62, pitch=1.9, c='silver'):
    """a coil spring as printed rings on a rod -> pieces"""
    p, q = np.array(p, float), np.array(q, float); L = np.linalg.norm(q - p); u = (q - p) / L; k = int(L / pitch); at = [p + u * (L * (i + .5) / k) for i in range(k)]
    return [(cyl(p, q, r - .55, n=18), 'steel')] + [(cyl(a - u * wire, a + u * wire, r, n=22), c) for a in at]


def apply(m, room, grow):
    cut = tools(m, room); ALL = ('white', 'silver', 'green', 'orange', 'steelL', 'chrome', 'dark')
    # --- thigh, front: one flat face with slanted ends
    for p in ([(150, 2), (150, 17.8), (164.0, 11.4), (164.0, 2)], [(163.9, 2), (163.9, 11.4), (181.1, 11.4), (181.1, 2)], [(181.0, 2), (181.0, 11.4), (193.0, 18.2), (193.0, 2)]):
        cut('thigh_A', yz(0, 42, p))
    for x0, x1, x2 in ((7.0, 13.4, 12.2), (30.0, 37.0, 31.2)):          # the channels beside the plate, 6 mm deep
        q = hull([(x, y, z) for y in (160.5, 191.5) for x, z in ((x0, 2), (x1, 2), (x2, 19.0), (x0, 19.0))]); cut('thigh_A', q); cut('thigh_A', bx(x0, x1 + .2, 159.5, 192.5, 2, 20.2), 'steel', ALL)
    for x in (10.6, 32.4):
        grow(m, room, 'thigh_A', [rod((x, 161.0, 17.6), (x, 176.5, 16.8), 2.0, 'silver'), rod((x, 176.0, 16.8), (x, 190.8, 18.2), 1.25, 'chrome'), rod((x, 175.0, 16.8), (x, 177.4, 16.8), 2.5, 'steelL'), rod((x, 160.0, 17.7), (x, 162.0, 17.6), 2.5, 'steelL')], least=.5)
    P = [(xy(2, 13.0, [(16.6, 162.0), (17.5, 162.0), (17.5, 190.0), (16.6, 190.0)]), 'cut'), (xy(2, 13.0, [(25.9, 162.0), (26.8, 162.0), (26.8, 190.0), (25.9, 190.0)]), 'cut'), (xy(2, 12.6, [(19.2, 166.0), (24.2, 166.0), (24.2, 179.0), (22.7, 180.5), (19.2, 180.5)]), 'cut')]
    for q, _ in P:
        cut('thigh_A', q)
    cut('thigh_A', bx(19.0, 24.4, 165.8, 180.7, 12.4, 13.2), 'steel', ALL)
    grow(m, room, 'thigh_A', [(bx(19.3, 24.1, y, y + 1.3, 11.7, 12.9), 'silver') for y in np.arange(167.0, 179.5, 2.5)] + [(cyl((x, y, 10.9), (x, y, 13), .8, n=6), 'silver') for x in (15.2, 28.2) for y in (165.4, 179.6)], least=.1)
    for q in (bx(13.0, 30.4, 183.2, 184.1, 2, 17.0),):          # the plate's cross seam
        cut('thigh_A', q)
    # --- thigh, outer side: a round cap at the hip
    c = lambda x0, x1, r: cyl((x0, 171.5, 30.0), (x1, 171.5, 30.0), r, n=48)
    grow(m, room, 'thigh_A', [(c(30.5, 34.6, 7.4), 'silver'), (c(34.5, 35.6, 6.0), 'steelL'), (ev(c(35.0, 37, 4.6) - c(34, 38, 3.9)), 'cut'), (bx(35.1, 37, 168.4, 174.6, 29.5, 30.5), 'cut')], least=.5)
    # --- thigh, back: plates with slots, a seam across
    sl = lambda x, z0, z1: xy(z0, z1, [(x, 179.0), (x + 2.2, 179.0), (x + 2.2, 188.0), (x, 188.0)])
    for q in [bx(8, 36, 175.4, 176.2, 46.4, 60)] + [sl(x, 49.0, 60) for x in (14.0, 26.6)] + [bx(18.5, 24.3, y, y + 1.0, 49.8, 60) for y in (180.0, 182.4, 184.8)]:
        cut('thigh_A', q)
    for x in (14.0, 26.6):
        cut('thigh_A', sl(x, 48.2, 49.1), 'steel', ALL)
    # --- thigh, inner side: the lower rod becomes a coil spring
    grow(m, room, 'thigh_A', spring((12.0, 166.5, 28.6), (12.0, 186.0, 28.6), 2.9), least=.5)
    # --- shin: a strut on each flank beside the ladder, pipes at the knee
    for x, s in ((7.6, -1), (33.6, 1)):
        grow(m, room, 'rbody_A', spring((x, 180.5, 16.2), (x + .2 * s, 199.0, 17.2), 2.3) + [rod((x, 177.0, 16.0), (x, 181.5, 16.2), 2.5, 'steelL'), rod((x + .2 * s, 198.0, 17.2), (x + .4 * s, 206.0, 17.8), 1.3, 'chrome'), rod((x + .3 * s, 204.4, 17.6), (x + .4 * s, 208.5, 18.0), 2.3, 'steelL')], least=1.0)
    # --- knee: a broad hub with a ring and a bolt on both sides
    k = lambda x0, x1, r: cyl((x0, 204.9, 35.5), (x1, 204.9, 35.5), r, n=52)
    grow(m, room, 'kneeb_A', [(k(33.5, 35.9, 8.6), 'silver'), (k(35.8, 36.9, 6.6), 'steelL'), (ev(k(36.3, 38, 5.2) - k(35, 39, 4.4)), 'cut'), (k(36.0, 37.4, 2.4), 'orange'), (k(7.0, 9.3, 8.6), 'silver'), (k(6.0, 7.1, 6.6), 'steelL')], least=1.0)
