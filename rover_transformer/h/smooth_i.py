"""One bonnet and one forearm (user, 2027-01-02: "the hand gauntlet looks like something is attached", "the truck bonnet still looks as if attached in many pieces"). The same parts move as before; only their surfaces change, so that they run on into each other:
 bonnet   the side panel slopes from the middle's edge down to the outer piece instead of standing up as a block; holes, slots, ribs and lines are gone
 door     plain, with its handle
 forearm  one front plate across the inner block and the outer slab (on the door, which lies folded there on the robot); back faces flush, the slit beside the hand closed
Called by body_i, which trims every piece to the room it has and goes over them all at the end. Side A, in the truck's drawing."""
import numpy as np
from front_i import M, ev, put, names, bx, hull, cyl, uni, plain

mir = lambda q: q.mirror([1, 0, 0])
MID = lambda y: 56.42 + .0476 * y           # the bonnet's middle, its old top
LOW = lambda y: 49.15 + .075 * y            # the side panel's underside: the outer piece slides in below it
OUT = lambda x, y: 48.72 + .0725 * y - .03 * (x - 31.5)          # the outer piece's top


def apply(m, room, grow, two):
    def cut(n, q, tint=None):
        for s, f in ((('A', lambda p: p), ('B', mir)) if n.endswith('_A') else ((None, lambda p: p),)):
            k = n[:-1] + s if s else n; put(m, k, **({'cut': f(q)} if tint is None else {'tint': [(f(q), tint, None)]})); room.S.pop(k, None)
    # --- the side panel: one plane from the middle's edge to the outer piece
    e0, e1 = 18.05, 33.0; old = hull([(x, y, z) for x in (e0, 33.4) for y in (9.8, 53.4) for z in (LOW(y) + .35, 63)]); cut('fender_A', old); cut('fender_A', bx(33.25, 41, 47, 57, 52.6, 59))
    prof = lambda y, hi, lo: [(e0, y, hi), (e1, y, lo), (e0, y, LOW(y) + .2), (e1, y, LOW(y) + .05)]; z1 = lambda y: MID(y) - .1
    grow(m, room, 'fender_A', [(hull(prof(17.5, z1(17.5), LOW(17.5) + .85) + prof(53.3, z1(53.3), LOW(53.3) + .85)), 'orange'), (hull(prof(17.5, z1(17.5), LOW(17.5) + .85) + prof(10.1, 53.2, LOW(10.1) + .85)), 'orange')])
    # --- the outer piece: planed level, its slots and its line filled
    prism = lambda d0, d1, x0=33.35: hull([(x, y, OUT(x, y) + d) for x in (x0, 50.45) for y in (10.0, 58.4) for d in (d0, d1)]); cut('crown_A', prism(-.3, 4)); grow(m, room, 'crown_A', [(prism(-1.9, -.3), 'orange')], least=.1)
    # --- the middle: planed level too; a lip on the grille closes the hole behind it
    for n, y0, y1 in (('hood', 19.0, 34.95), ('spine', 35.1, 52.0)):
        pl = lambda d0, d1: hull([(s * 14.6, y, MID(y) + d) for s in (1, -1) for y in (y0, y1) for d in (d0, d1)]); cut(n, pl(0, 3)); grow(m, room, n, [(pl(-.9, 0), 'orange')], least=.1)
    grow(m, room, 'hood', [(hull([(k * x, y, z) for k in (1, -1) for x, y, z in ((15.0, 13.75, 57.05), (15.0, 13.75, 56.3), (15.2, 15.6, 57.7), (16.0, 23.0, MID(23.0)), (16.0, 23.0, MID(23.0) - .6), (15.2, 15.6, 56.4))]), 'orange'), (bx(-2.9, 2.9, 10, 18.0, 50, 60), 'cut')], least=.1)          # its front edge, where the hinge showed through; the middle stays as a small latch: the spine's slot takes it in on the robot
    cut('hood', bx(-5.0, 5.0, 11.0, 13.45, 52.0, 59.0))
    grow(m, room, 'grille', [(hull([(x, y, z) for x in (-3.2, 3.2) for y, z in ((10.6, 55.0), (13.05, 56.95), (12.5, 56.1), (12.2, 55.2), (12.0, 54.0), (11.0, 53.4))]), 'orange')], least=.1)
    # --- the grille's upper corner: a filler of the side panel stood in a notch there like a small pyramid; now the corner is cut off straight
    cut('fender_A', bx(11.0, 17.6, 5.0, 10.75, 45.0, 57.0)); line = lambda y: 13.1 + (y - 9.6) * .737
    for f in (lambda q: q, mir):
        cut('grille', f(hull([(x, y, z) for y in (4.0, 13.3) for x in (line(y), 24.0) for z in (50.55, 60)])))
    # --- the door
    cut('door_A', bx(33.75, 37, 75, 110, 36.0, 60)); grow(m, room, 'door_A', [(bx(32.0, 33.75, 75.6, 109.6, 36.0, 59.4), 'orange')], least=.1); cut('door_A', bx(32.6, 46, 74, 112, 33.5, 61), 'orange')
    cut('door_A', bx(33.1, 36, 84.0, 91.0, 51.0, 53.4)); grow(m, room, 'door_A', [(bx(33.0, 33.7, 84.6, 90.4, 51.9, 52.7), 'silver')], least=.5)
    forearm(m, room, grow, cut)


AY, AZ = 198.6, 65.2                        # the door turns half round its hinge: what is at (y, z) on the robot is at (AY - y, AZ - z) in the truck
ROB = lambda pts: [(x, AY - y, AZ - z) for x, y, z in pts]


def forearm(m, room, grow, cut):
    # the decorated fairing in front of the exhaust makes room for the plate, which lies there in the truck; its hinge stays
    cut('farm_A', bx(34.3, 50, 76, 95.6, 30.85, 40)); cut('door_A', hull(ROB([(x, y, z) for x in (15, 36) for y in (103.6, 122.8) for z in (31.7, 37)])))          # (the small keel on the block's front goes)
    a, b = 31.6, 34.0; pl = hull(ROB([(x, y, a) for x in (16.4, 49.0) for y in (103.6, 122.8)] + [(x, y, b - .9) for x in (16.4, 49.0) for y in (103.6, 122.8)] + [(x, y, b) for x in (18.0, 47.4) for y in (104.8, 121.4)]))
    grow(m, room, 'door_A', [(pl, 'orange')])
    cut('farm_A', bx(36, 49, 118, 133, 15, 33), 'orange')          # the exhausts' sockets, orange like the rest
    from hands_i import END
    for q in (bx(28, 60, END, 145, 0, 45), hull([(x, y, z) for x in (28, 60) for y, z in ((END + .01, 27.0), (END + .01, 40), (117.9, 36.2))]), hull([(x, y, z) for y in (121.0, 140) for x, z in ((49.4, 5), (60, 5), (49.4, 40), (60, 40))])):          # it ends at the wrist, chamfered
        cut('farm_A', q)
    grow(m, room, 'farm_A', [(hull([(x, y, z) for x, z in ((35.0, 9.8), (35.0, 6.0), (46.0, 6.0), (48.8, 9.0), (48.8, 10.6)) for y in (98.0, 122.0)] + [(x, END, 10.0) for x in (35.0, 47.5)]), 'orange')])          # behind: level with the inner block
    grow(m, room, 'farm_A', [(bx(32.4, 35.2, 117.0, END, 10.5, 29.5), 'orange')])          # the slit beside the hand


def melt(m, parts, colour='orange'):
    """the orange pieces of a part become one piece: no border lines between them. (Only orange: paint_i goes by where a piece of another colour lies)"""
    for n in parts:
        p = m.parts[n]; c_ = [c for _, c in names(p.pieces)]; k = [i for i, c in enumerate(c_) if c == colour]
        if len(k) > 1:
            one = plain(ev(uni(p.pieces[i][0] for i in k)).simplify(.008)); keep = [i for i in range(len(c_)) if i not in k]; p.pieces = [(one, p.pieces[k[0]][1])] + [p.pieces[i] for i in keep]; m.mats[n] = [colour] + ['black' if c_[i] == 'glass' else c_[i] for i in keep]; m.mats.pop(n[:-1], None) if n.endswith(('_A', '_B')) else None
