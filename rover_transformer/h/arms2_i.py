"""Slimmer, more mechanical arms (user, 2027-01-02, after two pictures: "currently they are too bulky"). No joint changes:
 shoulder   the armour behind it ends above the upper arm, cut at a slant, so arm and torso part towards the waist; the wheel arch ends at the shoulder too
 upper arm  the slim column that was hidden below: chamfered, ribbed, with two pistons and a cable
 forearm    narrower, all long edges cut off, tapered to the wrist, a round cap at the elbow, a mechanical field in the outer face, two fins with ribs between them in front
Called by body_i after the panels. Side A, in the truck's drawing (the upper arm runs along Y there, its front is up)."""
import numpy as np
from front_i import M, ev, put, names, bx, hull, cyl, uni, plain
import exhaust_i as EX

mir = lambda q: q.mirror([1, 0, 0])
yz = lambda x0, x1, pts: hull([(x, y, z) for x in (x0, x1) for y, z in pts])
AY, AZ = 198.6, 65.2                        # the door turns half round its hinge: (y, z) on the robot is (AY - y, AZ - z) in the truck
ROB = lambda pts: [(x, AY - y, AZ - z) for x, y, z in pts]
OUTER, WRIST = 45.6, 127.2                  # the forearm's outer face (X), its end (Y)


def tools(m, room):
    def cut(n, q, tint=None, only=None):
        for s, f in ((('A', lambda p: p), ('B', mir)) if n.endswith('_A') else ((None, lambda p: p),)):
            k = n[:-1] + s if s else n; put(m, k, **({'cut': f(q)} if tint is None else {'tint': [(f(q), tint, only)]})); room.S.pop(k, None)
    return cut


def apply(m, room, grow):
    cut = tools(m, room)
    # --- shoulder: the armour behind ends at a slant, the arch at the shoulder
    cut('fender_A', hull([(x, y, z) for x, y in ((10, 60.5), (46, 69.5), (46, 90), (10, 90)) for z in (-2, 12.75)])); cut('crown_A', bx(28, 60, 66.9, 84, 26, 62)); cut('crown_A', bx(31, 36.4, 60, 84, 26, 47.0))
    # --- upper arm: y 62 to 80, x 17 to 33, z 13 to 30
    for a in ([(16, 12), (21.5, 12), (16, 17.5)], [(16, 31), (21.5, 31), (16, 25.5)], [(36, 12), (30.5, 12), (36, 17.5)], [(36, 31.5), (30.5, 31.5), (36, 26)]):          # its long edges
        cut('fender_A', hull([(x, y, z) for x, z in a for y in (62.0, 80.0)]))
    for y in np.arange(64.0, 78.0, 2.8):          # ribs round the front and the back
        cut('fender_A', bx(21.8, 30.2, y, y + 1.2, 28.6, 33)); cut('fender_A', bx(21.8, 30.2, y, y + 1.2, 11, 14.2))
    cut('fender_A', bx(8, 40, 62.5, 97, 12.8, 36), 'steel', ('orange', 'green', 'silver', 'amber', 'steelL'))
    rod = lambda x, z, y0, y1, r, c: (cyl((x, y0, z), (x, y1, z), r, n=20), c)
    grow(m, room, 'fender_A', [rod(18.2, 24.0, 62, 73, 1.9, 'silver'), rod(18.2, 24.0, 72.5, 80.5, 1.1, 'chrome'), rod(18.2, 18.2, 62, 69, 1.9, 'silver'), rod(18.2, 18.2, 68.5, 80.5, 1.1, 'chrome'), rod(33.6, 21.0, 62, 72, 2.1, 'silver'), rod(33.6, 21.0, 71.5, 80.0, 1.2, 'chrome')], least=1.0)
    forearm(m, room, grow, cut)


def forearm(m, room, grow, cut):
    # the two sockets the exhausts stand in (truck) stay closed all round, inside one plain angular block: what is cut off the outer half is cut round it, or the exhausts would fall out sideways.
    # (Round barrels were tried: two open tubes side by side on a forearm look like a gun. The front plate covers the holes instead)
    B_ = EX.BASE; SO = hull([(x, y, z) for x, y, z in ((38.0, 109.0, 20.0), (38.0, 127.0, 20.0), (38.0, 109.0, B_), (38.0, 127.0, B_), (44.6, 109.6, 22.0), (44.6, 126.4, 22.0), (46.5, 111.6, 24.0), (46.5, 125.6, 24.0), (46.5, 111.6, B_ - .6), (46.5, 125.6, B_ - .6), (45.9, 111.2, B_), (45.9, 126.2, B_))])

    def trim(q):
        cut('farm_A', ev(q - SO))
    Y = (70.0, 140.0); edge = lambda pts, ys=Y: hull([(x, y, z) for x, z in pts for y in ys])
    # outer half: filled up to where the exhausts' feet stand in it (truck), then narrower, tapered to the wrist, edges cut off
    grow(m, room, 'farm_A', [(bx(35.4, OUTER + .3, 106.0, WRIST - .2, 9.5, 31.0), 'orange')], least=.1)
    trim(bx(OUTER, 60, 70, 140, 0, 45)); trim(hull([(x, y, z) for x, y in ((OUTER + .01, 108.0), (42.4, 130.0), (60, 130.0), (60, 108.0)) for z in (0, 45)]))
    for p in ([(OUTER + .1, 26.0), (OUTER + .1, 40), (40.6, 40), (40.6, 31.0)], [(OUTER + .1, 13.5), (OUTER + .1, 0), (38.0, 0), (38.0, 5.9)]):
        trim(edge(p))
    trim(hull([(x, y, z) for z in (0, 45) for x, y in ((OUTER + .1, 88.5), (OUTER + .1, 70), (37.5, 70), (37.5, 79.0))]))          # and towards the elbow
    # inner half and front plate (on the door): the same edges
    for p in ([(15, 28.5), (15, 36), (22.0, 36), (20.5, 34.1)], [(15, 7.7), (15, 3), (18.0, 3), (17.7, 5.0)]):
        cut('door_A', hull(ROB([(x, y, z) for x, z in p for y in (96.0, 128.0)])))
    # the front plate: two fins that taper to the wrist, between them a channel with ribs
    for p in ([(45.6, 100.0), (45.6, 130.0), (50, 130.0), (50, 100.0)], [(15.5, 110.0), (20.6, 126.0), (12, 126.0), (12, 110.0)], [(50, 99.0), (50, 109.0), (36.0, 102.0), (36.0, 99.0)], [(12, 99.0), (12, 107.0), (23.0, 103.0), (23.0, 99.0)]):
        cut('door_A', hull(ROB([(x, y, z) for x, y in p for z in (30.6, 38)])))
    cut('door_A', hull(ROB([(x, y, z) for z, k in ((31.5, 0), (36, 1.6)) for x, y in ((23.6 - k, 100), (31.0 + k, 100), (30.2 + k, 127), (24.4 - k, 127))]))); cut('door_A', bx(23.0, 31.8, AY - 124, AY - 102.5, AZ - 32.2, AZ - 30.2), 'steel', ('orange', 'silver', 'white', 'green', 'steelL', 'dark'))
    grow(m, room, 'door_A', [(hull(ROB([(x, y + k, z) for x in (24.0, 30.4) for z, k in ((31.2, 0), (31.2, 1.5), (33.1, .25), (33.1, 1.25))])), 'silver') for y in np.arange(104.6, 121.5, 2.6)], least=.2)
    # the outer half is solid at the wrist and ends at a slant
    trim(yz(34, 60, [(116.5, 40), (116.5, 33.0), (WRIST + 1, 22.0), (WRIST + 1, 40)])); trim(yz(34, 60, [(119.5, 0), (119.5, 5.6), (WRIST + 1, 13.5), (WRIST + 1, 0)]))
    cut('farm_A', bx(37.0, 50, 70, 140, 0, 45), 'orange', ('silver', 'steel', 'green', 'steelL', 'dark'))          # the slab in one colour
    # the field in the outer face: ribs and a piston behind a frame
    f0 = hull([(x, y, z) for x in (OUTER - 2.0, OUTER + 3) for y, z in ((94.0, 14.8), (116.5, 14.8), (113.0, 23.2), (90.5, 23.2))]); trim(f0)
    ribs = [(hull([(x, y + k, z) for x in (OUTER - 2.4, OUTER - .7) for y, z in ((y0, 14.9), (y0 - 1.55, 18.6)) for k in (0, 1.5)]), 'silver') for y0 in np.arange(94.6, 115.0, 2.9)]
    grow(m, room, 'farm_A', ribs + [(cyl((OUTER - 1.6, 92.6, 21.2), (OUTER - 1.6, 104.0, 21.2), 1.35, n=18), 'steelL'), (cyl((OUTER - 1.6, 103.6, 21.2), (OUTER - 1.6, 113.4, 21.2), .8, n=14), 'chrome')], least=.3)
    # the cap at the elbow
    c = lambda x0, x1, r: cyl((x0, 87.0, 19.2), (x1, 87.0, 19.2), r, n=48); grow(m, room, 'farm_A', [(c(36.0, 43.4, 7.6), 'silver'), (c(43.3, 44.6, 6.4), 'steelL'), (ev(c(44.0, 46, 5.4) - c(40, 47, 4.6)), 'cut'), (bx(44.1, 46, 83.4, 90.6, 18.7, 19.7), 'cut')], least=1.0)
    # a line along each fin
    for a, b in (((18.6, 107.5), (20.9, 120.5)), ((42.6, 109.0), (42.6, 121.0))):
        cut('door_A', hull(ROB([(x + k, y, z) for x, y in (a, b) for k in (-.4, .4) for z in (33.3, 36)])))
