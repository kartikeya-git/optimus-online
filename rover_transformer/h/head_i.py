"""The head of model I, and what kept it out of sight.
1. The roof's light bar (with the roof's front edge) is a flap of its own on the windshield: once the head is up it folds 180 degrees back onto its lamps, into the room the head has left. Its flat underside is the deck in front of the neck.
2. A deep head on a real neck: head, neck and collar are one unit that swings 90 degrees out of the cab in one move; the head turns on the neck. Drawn standing up, face to -Y: (x, depth from the face, height from the chin); it lies in the cab face down, crown forward.
Runs after merge_i: every part here is already what gets printed."""
import numpy as np
import leg_exact as L
import arms_i as AR
import chest_i as CH
from legs_i import M, bx, clean
from leg_exact import hull, cyl, uni
from chest_i import C
import model_h as mh

CHIN, FACE, AX = 97.0, 57.4, 13.8           # where it lies in the truck: the chin's Y, the Z of the foremost point of the face; the neck's axis is this deep behind it
AXIS, CUTZ = (60.7, 82.0), 83.5             # on the robot (chest's frame): the flap's hinge (Y, Z), and the height it is parted from the windshield
LUG, EYE_X = ((14.4, 17.2), (21.8, 24.6)), (17.5, 21.5)          # its two hinges a side... (X)
RP, RE = 1.5, 2.6
big = lambda q: max(q.decompose(), key=lambda d: d.volume())
two = lambda q: q + q.mirror([1, 0, 0])
grow = lambda q, r: M.batch_boolean([q.translate((np.array(d) * r).tolist()) for d in L.SPH[::2]] + [q], CH.OP.Add)
SC, FWD = 1.10, 3.38                        # the head is this much larger than drawn; its crown lies this much further forward
sized = lambda q: q.scale([SC] * 3).translate([0, 0, 28 * (1 - SC) + FWD])
verts = lambda q: np.asarray(q.to_mesh().vert_properties)[:, :3]
mt = lambda P: [{'glass': 'black'}.get(c, c) for _, c in P]
mh_c = lambda c: mh.PANE if c == 'glass' else mh.EYE if c == 'eye' else C[c]
R3 = lambda p, a: np.vstack([AR.about((0, *p), (1, 0, 0), a), [0, 0, 0, 1.0]])


def names(P):
    """pieces with their raw colours -> colour names"""
    back = {tuple(v): k for k, v in C.items()}; back[tuple(mh.PANE)] = 'glass'; back[tuple(mh.EYE)] = 'eye'
    return [(q, back.get(tuple(c)) or AR.named([(q, c)])[0][1]) for q, c in P]


# ------------------------------------------------------------------ the head
# The head after the user's own sheet (front view and turnaround). Measured from it: helmet 18.4 wide over the brow, 22.6 over the ears, chin to crest 22, eyes at 13.2; only the depth is fitted to the cab.
# The helmet in level rings: height, half width, front (in the middle), depth where it is widest, back. A dome of flat planes that meet in creases; everything else stands on it.
RING = np.array([(5.9, 7.2, 6.4, 14.0, 21.0), (8.4, 8.2, 5.0, 14.0, 21.8), (11.0, 8.5, 4.4, 13.8, 22.2), (14.0, 8.5, 4.2, 13.7, 22.1), (16.5, 8.5, 4.0, 13.6, 21.75), (19.4, 7.7, 4.9, 13.4, 20.95), (21.8, 5.9, 7.0, 13.2, 19.0), (23.1, 4.2, 9.0, 13.0, 17.2), (23.6, 3.2, 10.4, 12.9, 15.8)])
SIDE = ((0.0, 0.0), (.56, .14), (1.0, .70))                      # the outline of a ring in front: (share of the width, share of the depth from the front to the widest place): a front plane, a temple plane, a side
BACK = ((1.0, .34), (.56, 1.0))                                 # ... and behind
TOPH = float(RING[-1, 0])
at_ = lambda h: [float(np.interp(h, RING[:, 0], RING[:, i])) for i in (1, 2, 3, 4)]


def ring(h, w, f, mid, b, e=0.0):
    P = [((w + e) * x, f - e + (mid - f + e) * y, h) for x, y in SIDE] + [((w + e) * x, mid + (b - mid + e) * y, h) for x, y in BACK]
    return P + [(-x, y, z) for x, y, z in P]


def shell(lo, hi, e=0.0):
    """the dome between two heights, grown by e"""
    H = [lo] + [h for h in RING[:, 0] if lo < h < hi] + [min(hi, TOPH)]; return hull([p for h in H for p in ring(h + (e if h >= TOPH else 0), *at_(h), e)])


def plate(pts, d0, d1, f, r=0.0):
    """a plate on a face: outline (x, h), its front d0 and its back d1 behind the face"""
    q = hull([(x, f(x, h) + d, h) for x, h in pts for d in (d0, d1)]); return mh.rnd(q, r) if r else q


def plane(*p):
    """the plane through three points (a, b, value): value at (a, b)"""
    k = np.linalg.solve(np.array([(a, b, 1.0) for a, b, _ in p]), np.array([c for _, _, c in p])); return lambda a, b: float(k[0] * a + k[1] * b + k[2])


face0 = lambda x, h: 1.1 + .74 * abs(x) + .09 * (10.3 - h)      # the mask: two flat planes that meet in a ridge ...
MA, MC, MD = (4.62, 9.6), (1.75, 4.35), (4.2, 6.3)                  # ... and folded back below: the two ends of the fold, and the corner of the jaw that lies 1.1 deeper
_f1 = plane(*[(*q, face0(*q) + (1.1 if q is MD else 0)) for q in (MA, MC, MD)])
face = lambda x, h: max(face0(x, h), _f1(abs(x), h))
# a cheek is a block: a front face with the vent, a sharp corner, a side that runs back to the ear
cheek = lambda x, h: 5.1 + .80 * (abs(x) - 5.2) - .037 * (h - 10.8)          # its front face: (x, height) -> depth
side_ = plane((7.02, 10.8, 7.6), (6.58, 5.4, 6.8), (12.2, 12.5, 9.35))       # its side: (depth, height) -> x
CREST = [(-.05, 13.6), (.3, 15.0), (1.9, 18.6), (4.0, 23.6), (5.1, 25.0), (8.6, 25.8), (15.0, 25.6), (19.1, 23.7), (21.6, 21.3), (21.4, 18.6)]          # the crest from the side (depth, height)
EAR = (16.2, 12.1)                                          # the ear's middle (depth, height)
COL = dict(slats='steelL', eye='orange', accent='orange', trim='silver')          # the crest's slats, the eyes, the orange accents, the bright trim


def shape():
    P = []; H = lambda pts, r=0.0: mh.rnd(hull(pts), r) if r else hull(pts); sy = lambda pts: [(s * x, y, z) for s in (1, -1) for x, y, z in pts]; Q = []; T, A = COL['trim'], COL['accent']
    pr = lambda poly, y0, y1: hull([(x, y, h) for x, h in poly for y in (y0, y1)]); slab = lambda poly, y0, y1: two(pr(poly, y0, y1)); axle = lambda r, x0, x1, n=36: cyl((x0, *EAR), (x1, *EAR), r, n=n)
    skin = lambda a, b: shell(5.9, 24, b) - shell(5.0, 24, a)                               # a layer of the dome, from a to b off its surface
    rear = lambda poly, a, b: skin(a, b) ^ slab(poly, 14, 30); fore = lambda poly, a, b: skin(a, b) ^ slab(poly, -2, 12.9)
    # --- the dome
    S0 = shell(5.9, 24); opening = slab([(-.1, -3), (6.4, -3), (6.9, 13.0), (6.6, 15.4), (-.1, 14.6)], -3, 9.8); P.append((S0 - opening, 'green'))
    seam = uni([slab([(x - .11, 17), (x + .11, 17), (x + .11, 30), (x - .11, 30)], -3, 24) for x in (5.55,)] + [two(hull([(x, y, h) for x in (5.4, 12) for y, h in ((9.6, 21.4), (9.9, 21.4), (12.2, 14), (11.9, 14))]))]); P.append((seam - shell(5.0, 24, -.28), 'cut'))
    # over it a bright strap a side, beside the crest, from the brow over the top; in front of it a green panel with a small vent
    P.append((skin(-.4, .32) ^ two(hull([(x, y, h) for x in (3.1, 5.1) for y, h in ((3, 20.4), (3, 30), (17.6, 30), (17.6, 20.4))])), T)); P.append((fore([(2.9, 16), (4.9, 16), (5.15, 20.2), (3.0, 20.2)], -.4, .26), 'green'))
    P.append((fore([(5.75, 18.0), (6.35, 18.0), (6.2, 19.6), (5.75, 19.6)], -.6, 1), 'cut')); P.append((fore([(5.7, 17.9), (6.4, 17.9), (6.3, 19.7), (5.7, 19.7)], -.9, -.55), 'black'))
    # --- behind: a bright band across, a framed vent below it, slanted lamps on either side, plates round them
    P.append((rear([(-.1, 18.7), (2.35, 18.7), (2.35, 20.7), (-.1, 20.7)], -.5, .30), T)); P.append((rear([(2.55, 18.5), (5.6, 18.9), (6.0, 20.4), (5.4, 21.3), (2.55, 21.0)], -.5, .42), T))
    P.append((rear([(5.2, 15.9), (8.8, 15.4), (8.8, 17.9), (6.2, 18.5), (4.9, 17.2)], -.5, .40), 'green')); P.append((rear([(5.6, 10.0), (8.8, 9.4), (8.8, 6.0), (6.9, 5.9), (5.0, 7.6)], -.5, .36), 'green')); P.append((rear([(6.7, 14.9), (8.8, 14.6), (8.8, 10.2), (6.0, 10.6)], -.5, .22), 'green'))
    P.append((rear([(6.35, 15.3), (4.85, 15.3), (4.0, 10.5), (5.35, 10.2)], -.35, 1), 'cut')); P.append((rear([(6.3, 15.25), (4.9, 15.25), (4.05, 10.55), (5.3, 10.25)], -.8, -.05), A)); P.append((rear([(5.75, 13.25), (4.4, 12.95), (4.35, 12.7), (5.7, 13.0)], -.3, 1), 'cut'))
    fr = [(2.0, 18.4), (2.75, 17.6), (2.75, 10.8), (2.2, 9.9)]; P.append((H(sy([(x, y, h) for x, h in fr for y in (20.0, 22.55)] + [(x - .35, 22.9, h + (-.3 if h > 14 else .3)) for x, h in fr])), 'green'))
    P.append((H(sy([(1.75, y, h) for y in (21.6, 25) for h in (11.9, 17.5)])), 'cut')); P.append((H(sy([(1.8, y, h) for y in (20.8, 21.65) for h in (11.8, 17.6)])), 'black'))
    P += [(H(sy([(1.8, 21.4, h + .45), (1.8, 21.4, h + .85), (1.8, 22.6, h), (1.8, 22.6, h + .45)])), COL['slats']) for h in np.arange(12.1, 17.0, .92)]
    P.append((H(sy([(1.7, 23.0, 11.75), (2.2, 23.05, 10.4), (1.7, 21.5, 11.9), (2.2, 21.5, 10.2), (1.7, 22.4, 11.95)]), .05), T))
    # --- the dark inside, seen round the eyes and under the jaw
    P.append((two(hull([(x, y, h) for x, y, h in ((-.1, 4.0, 4.8), (3.0, 5.4, 4.8), (5.0, 7.0, 5.6), (7.0, 7.6, 15.2), (-.1, 3.4, 14.8), (-.1, 12, 4.8), (5.0, 12, 5.0), (7.6, 12, 6.4), (7.6, 12, 16), (-.1, 12, 16))])) ^ (shell(4.6, 24, -.2) + bx(-20, 20, -5, 40, -5, 14.8)), 'black'))
    # --- the brow: a wing a side sweeps from the crest's foot down in the middle, up and round the temple; a bright block at its corner
    st = [((1.4, .55, 13.35), (1.6, .75, 15.6), (1.9, 2.1, 16.7), (1.2, 6, 16.4), (1.2, 6, 14.0)), ((6.8, 4.3, 14.7), (6.6, 4.5, 17.2), (6.1, 6.0, 18.5), (5.2, 8, 18.4), (5.2, 8, 15.0)), ((9.05, 8.3, 15.3), (8.95, 8.3, 18.1), (8.0, 9.2, 19.5), (6.0, 10, 19.4), (6.6, 10, 15.3)), ((9.2, 13.0, 14.2), (9.1, 13.0, 18.5), (8.2, 13.0, 19.8), (6.0, 13, 19.7), (6.6, 13, 14.2))]
    P.append((two(uni([hull(list(a) + list(b)) for a, b in zip(st, st[1:])])), 'green'))
    bv = lambda a, b, k=.34: hull([tuple(np.array(p) + np.array(o) * k) for i in (a, b) for p in (st[i][1], tuple(np.array(st[i][1]) * .62 + np.array(st[i][2]) * .38)) for o in ((0, 0, 0), (.25, -.7, .3))] + [tuple(np.array(st[i][1]) + (-.3, 1.0, -.3)) for i in (a, b)])
    P.append((two(bv(0, 1) + bv(1, 2)), T))                                                 # the edge of its upper bevel
    P.append((two(hull([(7.75, 5.55, 15.35), (7.7, 5.7, 17.75), (7.2, 7.0, 18.85), (9.25, 8.15, 15.6), (9.2, 8.15, 18.1), (8.25, 9.0, 19.7), (9.35, 10.3, 15.3), (9.3, 10.3, 18.2), (8.4, 10.3, 19.8), (7, 9, 16), (7, 9.5, 18.8)])), T))
    P.append((two(uni([hull([(x, y, h) for x, y, h in ((2.6, .7, h0), (5.9, 3.2, h0 + 1.0), (2.6, .7, h0 + .2), (5.9, 3.2, h0 + 1.2), (2.6, 1.72, h0), (5.9, 4.12, h0 + 1.0), (2.6, 1.72, h0 + .2), (5.9, 4.12, h0 + 1.2))]) for h0 in (14.35,)])), 'cut'))
    # --- the pegs: tapered, flat on top, a bright cap
    pg = lambda h, k: [(7.25 + a * k[0], k[2] + b * k[1], h) for a, b in ((1, .55), (.6, 1), (-.6, 1), (-1, .55), (-1, -.55), (-.6, -1), (.6, -1), (1, -.55))]
    P.append((two(hull(pg(17.8, (1.2, 1.75, 9.3)) + pg(23.3, (.78, 1.0, 10.3)))), 'green')); P.append((two(hull(pg(23.2, (.82, 1.04, 10.28)) + pg(23.6, (.80, 1.02, 10.32)) + pg(24.0, (.52, .72, 10.36)))), T))
    # --- the crest: bright rims in front and along the top, green sides, a green frame round the slats
    hw = lambda h: float(np.interp(h, [13.6, 15.4, 17.0, 20.8, 24.0, 25.8], [1.5, 2.1, 2.55, 2.15, 1.95, 1.5])); mid = np.array([12.5, 16.0]); inn = lambda y, h, k: tuple(mid + (np.array([y, h]) - mid) * (1 - k / np.linalg.norm(np.array([y, h]) - mid)))
    P.append((H(sy([(hw(h) - .4, y, h) for y, h in CREST] + [(hw(h), *inn(y, h, .5)) for y, h in CREST] + [(1.9, 20.5, 17.5), (1.9, 6, 15.0)])), T))
    P.append((H(sy([(hw(h) + .13, *inn(y, h, 1.25)) for y, h in CREST[2:]] + [(2.45, 6, 17.0), (2.1, 20, 18.0)])), 'green'))
    cf = lambda x, h: float(np.interp(h, [q[1] for q in CREST[:6]], [q[0] for q in CREST[:6]])) + .12 * max(0, abs(x) - 1.3)
    fm = [(1.18, 24.6), (1.55, 20.6), (1.95, 17.0), (1.45, 14.9)]; g = [(.82, 23.9), (1.12, 20.6), (1.5, 17.0), (1.1, 15.2)]; G = lambda o, a, b, e=0.0: uni(plate([(s * (x + e), h) for x, h in pq for s in (1, -1)], a, b, cf) for pq in zip(o, o[1:]))
    P.append((G(fm, -.12, 1.2), 'green')); P.append((G(g, -2, .85), 'cut')); P.append((G(g, .80, 1.5, .05), 'black'))
    for h in np.arange(15.4, 23.5, .93):
        w = float(np.interp(h + .3, [q[1] for q in g[::-1]], [q[0] for q in g[::-1]])) + .04; P.append((hull([(s_ * w, cf(0, h + a) + d, h + a) for s_ in (1, -1) for a, d in ((0, .45), (.14, .05), (.42, .05), (.56, .40), (0, 1.05), (.56, 1.05))]), COL['slats']))
    P.append((two(plate([(1.95, 20.9), (2.25, 20.4), (2.72, 17.0), (2.12, 17.0)], -.22, 1.2, cf) + plate([(2.12, 17.05), (2.72, 17.05), (2.0, 14.7), (1.52, 15.0)], -.22, 1.2, cf)), A))
    P.append((H(sy([(1.62, -.05, 14.45), (1.62, .5, 15.0), (1.62, 3, 15.0), (1.3, .3, 12.85), (1.55, -.05, 13.9), (1.62, 3, 14), (1.3, 3, 12.85)])), 'green')); P.append((H(sy([(1.66, -.1, 14.35), (1.66, -.08, 14.6), (1.66, .5, 15.05), (1.66, 2, 15.05), (1.66, 2, 14.35)])), T))          # the block at its foot
    tp = lambda x, k, up: H(sy([(x, y, h + d) for y, h in ((9.4, 25.72), (14.9, 25.55)) for d in (k, up)])) + H(sy([(x, y, h + d) for y, h in ((14.8, 25.55), (17.6, 24.35)) for d in (k, up)])); P.append((tp(.9, -.34, 1.5), 'cut')); P.append((tp(.92, -.8, -.32), 'black'))          # (dark: in the truck this lies behind the slot in the windshield's post)
    P.append((H(sy([(.85, y, h) for y, h in ((19.9, 22.3), (21.0, 21.4), (23.6, 23.4), (22.0, 25.2))])), 'cut')); P.append((H(sy([(.88, y, h) for y, h in ((19.2, 21.7), (20.4, 20.7), (21.05, 21.45), (19.95, 22.35))])), 'black'))
    # --- the face: mask with a V lip, darker side panels, a chin block of its own
    m_ = [(0, 10.3), (4.95, 12.2), MA, MC, MD, (0, 5.0)]; P.append((hull([(s_ * x, y, h) for s_ in (1, -1) for x, h in m_ for y in (face(x, h), 8.0)]), 'silver'))
    pl = lambda k: [(4.42 - .3 * k, 8.35 - 1.3 * k), (2.72 + .25 * k, 5.45 + .1 * k), (2.55 + .5 * k, 5.05 + .35 * k), (4.16 - .3 * k, 6.45 + .1 * k)]          # a darker panel let into the folded plane, its outline drawn in by k
    P.append((two(plate(pl(0), -1, .30, face)), 'cut')); P.append((two(plate(pl(-.12), .28, 1.2, face)), 'black')); P.append((two(plate(pl(.5), .06, 1.0, face)), 'steelL'))
    P.append((two(plate([(-.02, 10.32), (-.02, 9.55), (3.35, 10.75), (3.5, 11.6)], -.32, 1.0, face)), T)); P.append((two(plate([(-.02, 9.55), (-.02, 9.36), (3.36, 10.56), (3.36, 10.76)], -1, .3, face)), 'cut'))
    P.append((two(plate([(3.75, 10.55), (4.2, 10.65), (4.1, 9.2), (3.7, 9.2)], -1, .4, face)), 'cut')); P.append((two(plate([(3.72, 10.58), (4.24, 10.68), (4.14, 9.15), (3.66, 9.15)], .38, 1.0, face)), 'black'))
    P.append((H([(s_ * x, y, h) for s_ in (1, -1) for x, y, h in ((0, 1.0, 6.35), (1.75, 2.2, 5.05), (1.35, 2.1, 3.65), (0, 1.35, 3.7), (0, 4, 6.2), (1.75, 4.5, 5.0), (1.35, 4.5, 3.65))], .04), T))
    P.append((two(hull([(x, y, h) for x, y, h in ((-.1, 2.0, 3.8), (1.4, 2.4, 3.8), (4.3, 4.9, 6.2), (4.6, 11.0, 6.2), (-.1, 11.0, 5.0), (-.1, 6, 8), (4.6, 8, 8))])), 'steel'))          # the jaw's underside
    # the bridge of the nose, the lids under the eyes; the eyes deep under the brow
    P.append((H([(s_ * x, y, h) for s_ in (1, -1) for x, y, h in ((.5, 1.45, 10.2), (.5, 1.7, 13.4), (1.15, 2.2, 10.7), (.95, 2.4, 13.4), (1.2, 6, 10.4), (1.0, 6, 13.4))]), 'green'))
    P.append((two(hull([(x, y, h) for x, y, h in ((1.0, 2.7, 10.8), (5.3, 5.7, 12.3), (5.4, 6.2, 12.75), (1.2, 3.1, 11.5), (3.2, 4.3, 11.75), (1.0, 7, 10.9), (5.3, 7.5, 12.4), (5.4, 7.5, 12.95), (1.2, 7, 11.7))])), 'steelL'))
    ey = lambda x, h: 1.6 + .58 * x; Q.append((plate([(1.7, 12.1), (1.8, 13.0), (4.75, 14.4), (5.4, 14.05), (4.75, 12.85), (3.2, 11.95)], .0, 2.0, ey, .05), COL['eye']))
    # --- the cheeks: a green inner edge beside the mask; a bright block with a slanted vent in its front face, a sharp corner, and a thick beam along its side up to the ear; the green jaw lies deeper below it
    on_ = lambda pts, k=0.0: [(side_(y, h) - k, y, h) for y, h in pts]; fr_ = lambda pts, k=0.0: [(x, cheek(x, h) + k, h) for x, h in pts]
    Q.append((H([(4.5, 5.5, 11.4), (5.25, 5.75, 12.0), (4.3, 5.2, 4.6), (4.9, 5.3, 4.2), (4.5, 9, 11.5), (5.6, 9, 12.2), (4.3, 8, 4.9), (5.4, 8, 4.5)]), 'green'))
    Q.append((H(on_([(6.9, 4.75), (7.0, 10.2), (12.0, 12.6), (14.6, 12.6), (14.8, 7.6), (13.4, 6.4)], .75) + [(5.3, 6.1, 4.3), (5.3, 6.4, 10.4), (5.6, 13.0, 6.2), (5.6, 14.5, 12.6), (7.4, 11.5, 13.9), (8.2, 13.5, 13.6)], .05), 'green'))
    Q.append((H(on_([(9.3, 8.0), (12.3, 9.2), (12.3, 7.3), (8.3, 5.75)], .42) + on_([(9.0, 8.25), (12.5, 9.55), (12.5, 7.0), (7.9, 5.4)], .85) + on_([(9.0, 8.25), (12.5, 9.55), (12.5, 7.0), (7.9, 5.4)], 1.6)), 'green'))          # a raised panel on the jaw
    Q.append((H(fr_([(5.2, 10.8), (7.6, 10.8), (6.8, 5.4), (4.85, 4.1)]) + on_([(8.75, 9.0), (7.1, 5.6)]) + on_([(8.75, 9.0), (7.1, 5.6)], 1.5) + [(5.25, 5.9, 11.75), (5.3, 8.4, 11.6), (5.0, 7.6, 4.5), (7.2, 7.6, 11.55)], .05), T))
    Q.append((H(on_([(7.02, 10.8), (11.9, 13.25), (12.5, 12.6), (12.5, 11.0), (11.6, 9.95), (8.4, 8.75)]) + on_([(8.4, 8.9), (11.6, 10.1), (12.4, 11.0), (12.4, 13.0)], 1.5) + [(7.0, 7.6, 11.6), (8.55, 12.0, 14.0), (7.6, 12.0, 13.9), (6.2, 8.0, 11.7)], .05), T))
    Q.append((H(on_([(7.75, 10.35), (11.7, 12.05), (11.7, 11.72), (7.75, 9.98)], .34) + on_([(7.6, 10.4), (11.85, 12.2), (11.85, 11.6), (7.6, 9.9)], -1.0)), 'cut'))
    vt = [(5.65, 10.25), (7.05, 10.25), (6.42, 5.95), (5.3, 5.2)]; vw = lambda e, a, b: H([(x + (e if i in (1, 2) else -e), cheek(x, h) + d, h + (e if i < 2 else -e)) for i, (x, h) in enumerate(vt) for d in (a, b)]); Q.append((vw(0, -2, 1.0), 'cut')); Q.append((vw(.08, .95, 1.6), 'black'))
    for h in np.arange(5.75, 9.9, .84):
        x0, x1 = [float(np.interp(h, [5.4, 10.2], v)) for v in ((5.32, 5.64), (6.36, 7.05))]; Q.append((hull([(x, cheek(x, h) + d, h + a) for x in (x0 - .06, x1 + .06) for a, d in ((0, .22), (.38, .22), (.34, 1.05), (.74, 1.05))]), COL['slats']))
    # --- the ear: a green housing, a bright disc with a bevel, an orange ring let into it, a hub
    Q.append((axle(4.15, 7.2, 8.9), 'green')); Q.append((hull(verts(axle(3.65, 8.4, 10.45)).tolist() + verts(axle(2.95, 10.4, 11.15)).tolist()), T)); Q.append((axle(2.6, 10.75, 13) - axle(1.45, 10, 14), 'cut')); Q.append((axle(2.62, 10.3, 10.78) - axle(1.4, 10, 14), 'black')); Q.append((axle(2.5, 10.5, 11.05) - axle(1.98, 10, 14), A)); Q.append((mh.rnd(axle(1.45, 10.2, 11.3), .12), T))
    Q.append((H([(x, y, h) for x in (8.6, 9.75) for y, h in ((12.1, 10.2), (12.9, 10.2), (13.4, 8.3), (12.6, 7.8), (12.0, 8.3))], .05), A))                      # the clip below it
    # --- the side blades: four-sided, widest low down, a long tip that leans back; an orange panel in the facet that looks forward and out
    F, O, B, I_ = [lambda h, v=v: (float(np.interp(h, [16.2, 19.0, 20.8, 30.4], [q[0] for q in v])), float(np.interp(h, [16.2, 19.0, 20.8, 30.4], [q[1] for q in v])), h) for v in ([(9.9, 14.6), (9.6, 13.5), (9.5, 13.7), (9.72, 15.28)], [(10.3, 15.3), (11.25, 15.7), (11.1, 15.9), (9.98, 15.48)], [(9.95, 16.4), (9.9, 18.0), (9.8, 18.25), (9.8, 15.75)], [(9.6, 15.3), (8.6, 15.9), (8.5, 16.1), (9.58, 15.52)])]
    Q.append((hull([f(h) for f in (F, O, B, I_) for h in (16.2, 19.0, 20.8, 30.4)]), T)); Q.append((hull([(8.3, 14.6, 15.0), (10.1, 14.9, 15.4), (10.1, 17.0, 15.4), (8.3, 17.8, 15.0), (8.6, 14.4, 17.6), (9.9, 14.6, 17.4), (9.9, 17.0, 17.4), (8.6, 17.6, 17.6)]), 'steelL'))
    nn = np.array([.80, -.60, 0]); on = lambda t, h, k: tuple(np.array(F(h)) * (1 - t) + np.array(O(h)) * t + nn * k); pn = [(.22, 18.3), (.80, 18.0), (.84, 20.6), (.62, 27.2), (.40, 27.2), (.20, 20.4)]
    Q.append((hull([on(t, h, k) for t, h in pn for k in (-.26, 1.0)]), 'cut')); Q.append((hull([on(t, h, k) for t, h in pn for k in (-.62, -.10)]), A))
    P += [(f(q), c) for q, c in Q for f in (lambda q: q, lambda q: q.mirror([1, 0, 0]))]
    # --- under the helmet: a flat dark base that turns on the neck
    ax = AX / SC; P.append((hull(np.vstack([verts(M.cylinder(1.1, 7.3, 7.5, 64).translate([0, ax, 5.9])), np.array([(s * x, y, h) for s in (1, -1) for x, y, h in ((7.0, 15, 7.0), (5.6, 20.6, 7.0))])])), 'dark'))
    P.append((M.cylinder(25.9, 7.45, 7.45, 72).translate([0, ax, -20]), 'cut'))
    return P


# ------------------------------------------------------------------ the neck: a post with a flange that keeps the head on. All heights from the chin, as it lies in the truck
def post(c=0.0):
    """c: its bore in the head"""
    b = BASE; F = [(4.6 + c, -1.0), (4.6 + c, b + 1.2 + c), (3.5 + c, b + 1.2 + c), (3.5 + c, b + 5.2 - .4 * c), (5.0 + c, b + 6.7 - .4 * c), (5.0 + c, b + 8.4 + c)]
    return uni(M.cylinder(h1 - h0, r0, r1, 64).translate([0, AX, h0]) for (r0, h0), (r1, h1) in zip(F, F[1:]) if h1 > h0 + 1e-6)


BASE = 28 * (1 - SC) + FWD + 5.9 * SC         # the height of the head's flat base
FOOT = -6.4                                 # the collar's plate


def neck():
    """the neck after the user's sheet: a dark column with stepped throat plates in front and a spine behind, slanted pipes with orange bands and thinner cables round it; at its foot a silver collar whose wings rise beside the throat, green blocks, a silver band round to the back and a green skirt that flares out below it.
    One piece (it carries the head and swings with it). The head's flat base turns .4 mm above it"""
    H = lambda pts, r=0.0: mh.rnd(hull(pts), r) if r else hull(pts); sy = lambda pts: [(s * x, y, z) for s in (1, -1) for x, y, z in pts]; P = [(post(), 'steel')]; TOP = BASE - .35
    dd = lambda h: AX + 1.8 * (TOP - h) / (TOP - FOOT)                       # the column leans: its foot stands 1.8 mm further back than its head
    P.append((H([(5.7 * np.cos(t), dd(h) + 5.7 * np.sin(t), h) for h in (FOOT, TOP - .3) for t in np.linspace(0, 2 * np.pi, 33)[:-1]]), 'black'))
    P.append((M.cylinder(.95, 7.0, 7.3, 64).translate([0, AX, TOP - .95]), 'steelL'))                             # its crown, on which the head turns
    for k in range(6):                                       # rings round the sides
        h = FOOT + .45 + k * 1.95; w = 7.3 - k * .16; D = dd(h)
        P.append((H(sy([(w * .55, D - w + .6, h), (w, D - w * .5, h), (w, D + w * .5, h), (w * .55, D + w - .2, h), (w * .55, D - w + 1.0, h + 1.15), (w - .3, D - w * .5, h + 1.15), (w - .3, D + w * .5, h + 1.15), (w * .55, D + w - .6, h + 1.15)]), .1), 'black'))
        P.append((H(sy([(1.7, D + w - .8, h - .2), (2.5, D + w + min(.1 + k * .3, 1.1), h + .15), (2.1, D + w + min(.45 + k * .35, 1.5), h + .45), (2.1, D + w + min(.4 + k * .35, 1.45), h + 1.15), (2.5, D + w - .1, h + 1.6), (1.7, D + w - .8, h + 1.65)]), .06), 'steelL'))          # the spine's blocks
    for k in range(5):                                       # the throat: plates like shallow steps, a flat middle and two sides that fold back, wider on top
        h = FOOT + .75 + k * 2.3; f = dd(h) - 8.45 + k * .24
        P.append((H(sy([(1.35, f + .25, h), (2.7, f + 1.35, h + .1), (1.75, f, h + .55), (3.45, f + 1.3, h + .75), (1.75, f + .12, h + 1.2), (3.6, f + 1.45, h + 1.3), (1.5, f + .7, h + 1.5), (3.2, f + 1.9, h + 1.6), (1.35, f + 3, h), (3.3, f + 3.4, h + .2), (3.3, f + 3.4, h + 1.5)])), 'steelL'))
    Q = []; tube = lambda a, b, r, n=20: cyl(tuple(a), tuple(b), r, n=n)
    def pipe(a, b, r, bands, barrel=0.0, c='steelL'):
        a, b = np.array(a, float), np.array(b, float); q = lambda t: a + (b - a) * t; O = [(tube(a, b, r), c), (M.sphere(r, 20).translate(b.tolist()), c)]
        if barrel: O.append((tube(a, q(barrel), r + .28), c))
        return O + [(tube(q(t - .035), q(t + .035), r + .42), 'orange') for t in bands]
    Q += pipe((6.45, 9.55, -4.4), (5.75, 14.2, TOP - 1.35), 1.35, (.42, .83), .4)          # the big slanted one beside the throat
    Q += pipe((7.4, 20.2, FOOT + .6), (5.2, 17.2, TOP - 1.3), 1.15, (.55,), .5) + pipe((4.3, 21.6, FOOT + .6), (3.75, 18.5, TOP - 1.25), 1.0, (.50, .86), 0)          # two behind
    a, b = np.array([4.35, 8.1, FOOT + .6]), np.array([4.0, 9.3, TOP - 1.0]); Q.append((tube(a, b, .8, 16), 'black')); Q += [(tube(a + (b - a) * t, a + (b - a) * (t + .075), 1.02, 16), 'steelL') for t in np.arange(.2, .95, .125)]          # a ribbed cable
    # --- the collar
    lo = FOOT - .4; xy = lambda pts, h: [(x, y, h) for x, y in pts]
    P.append((H(sy([(2.9, 5.5, lo), (2.9, 5.35, -4.2), (2.7, 5.9, -3.3), (2.9, 7.6, -3.3), (2.9, 7.8, lo)]), .06), 'silver'))                              # its low bar in the middle
    Q.append((H([(2.5, 5.5, lo), (2.5, 5.3, -4.1), (3.7, 5.75, -1.5), (7.2, 7.4, -1.3), (8.7, 8.5, -3.0), (8.9, 8.5, lo), (2.5, 7.4, lo), (2.5, 7.0, -3.5), (3.8, 7.2, -1.2), (6.9, 9.0, -1.0), (8.0, 10.0, -2.6), (8.2, 10.4, lo)], .06), 'silver'))          # a wing a side
    nw = np.array([.43, -.90, 0]); bo = np.array([5.5, 6.62, -2.85]); Q.append((cyl(tuple(bo - nw * .6), tuple(bo + nw * .16), .95, n=24), 'cut')); Q.append((cyl(tuple(bo - nw * 1.2), tuple(bo - nw * .12), .97, n=24), 'black')); Q.append((cyl(tuple(bo - nw * 1.2), tuple(bo + nw * .1), .66, n=20), 'steelL'))
    Q.append((H([(7.6, 9.6, -.2), (8.9, 10.4, -.3), (8.7, 9.6, -.9), (7.5, 9.1, -.9), (9.3, 9.3, -3.6), (7.1, 8.4, -3.6), (7.7, 11.8, .1), (9.3, 12.2, .1), (9.5, 12.2, -5), (7.4, 11.5, -5)], .08), 'green'))          # a green block behind it
    # the silver band: from there round the side to the back, higher behind; it leans in
    BD = [((8.7, 11.0), .5), ((10.0, 13.2), 1.8), ((10.4, 17.6), 2.8), ((9.6, 20.9), 2.9), ((7.0, 22.8), 2.5), ((3.3, 23.2), 2.2)]; mid = np.array([0, 16.0]); inn = lambda p, k: tuple(np.array(p) + (mid - p) / np.linalg.norm(mid - np.array(p)) * k)
    for (p, h), (q, g) in zip(BD, BD[1:]):
        Q.append((H([(*inn(v, i), z + o) for v, z in ((p, h), (q, g)) for i, o in ((-.25, -3.4), (0, -1.1), (.6, -.15), (.95, 0), (1.7, -.1), (2.1, -3.4))]), 'silver'))
        Q.append((H([(*inn(v, i), z) for v, t in ((p, h), (q, g)) for i, z in ((.35, lo), (.35, t - 3.2), (2.2, t - 3.2), (2.6, lo))]), 'black'))
    for i in (1, 3):
        (x, y), h = BD[i]; e = np.array(inn((x, y), 1)) - (x, y); t = np.array([-e[1], e[0]]); Q.append((H([(x + e[0] * a + t[0] * b, y + e[1] * a + t[1] * b, z) for a in (-.6, .3) for b in (-.13, .13) for z in (h - 3.5, h + .2)]), 'cut'))
    # the green skirt: flares out below the band, flat planes with a bright worn edge between them
    SK = [((8.2, 9.3), (8.2, 10.6), -3.1), ((11.6, 10.7), (9.5, 11.9), -2.6), ((12.85, 14.4), (10.5, 14.4), -1.6), ((12.9, 20.4), (10.4, 19.4), -.9), ((11.0, 23.6), (8.7, 22.2), -1.0), ((6.8, 24.05), (6.3, 23.1), -1.2), ((3.0, 24.1), (3.0, 23.3), -1.3), ((-.1, 24.1), (-.1, 23.3), -1.4)]
    for (o, t, h), (o1, t1, h1) in zip(SK, SK[1:]):
        Q.append((H([v for a, b, z in ((o, t, h), (o1, t1, h1)) for v in ((*a, lo), (*a, lo + .9), (*(np.array(a) * .45 + np.array(b) * .55), z * .5 + lo * .5 + .2), (*b, z - .2), (*inn(b, .3), z), (*inn(b, 1.4), z), (*inn(a, 3.6), lo))]), 'green'))
    Q.append((cyl((11.35, 17.3, lo - 4.6), (14, 17.3, lo - 4.6), 6.2, n=48), 'cut')); Q.append((hull([(x, y, z) for x in (9.0, 11.3) for y in (12.5, 22) for z in (lo, -5.4)]), 'black'))          # an arch in its side, dark behind
    Q += [(H([(x + a, y, z) for a in (-.12, .12) for y, z in ((23.3, 0), (25, 0), (25, lo - 1), (23.75, lo - 1))]), 'cut') for x in (3.0, 6.8)]
    Q.append((H([(x, y, z) for x in (0, 1.7) for y in (23.75, 25) for z in (-3.0, -3.25)]), 'cut'))
    Q.append((hull([(x, y, h) for x in (0, 9.5) for y in (9.2, 14.2) for h in (lo, FOOT + .5)]), 'dark'))                     # the plate's front, under the collar
    return P + [(f(q), c) for q, c in Q for f in (lambda q: q, lambda q: q.mirror([1, 0, 0]))]


LAY = np.array([[1.0, 0, 0, 0], [0, 0, -1.0, CHIN], [0, 1.0, 0, FACE]])
lay = lambda q: q.transform(LAY.tolist())


def head(m):
    ringp = lambda r, h, n, a0=0: [(r * np.sin(np.radians(a0 + 360 / n * i)), AX + r * np.cos(np.radians(a0 + 360 / n * i)), h) for i in range(n)]; balls = lambda pts, r: uni(M.sphere(r, 20).translate(list(p)) for p in pts)
    bore = post(.3) + balls(ringp(4.44, BASE + 5.54, 12), .7)
    V, log = clean([(sized(q), c) for q, c in shape()] + [(bore, 'cut'), (M.cylinder(7.4, 10.55, 7.75, 72).translate([0, AX, -2.0]), 'cut')]          # (and the room its jaw needs to turn past the pistons)
                   ); m.log['head'] = log
    p = m.parts['head']; p.pieces = [(lay(q), mh.EYE if c == 'eye' else C[c]) for q, c in V]; S = uni(q for q, _ in p.pieces); S.num_tri(); D = S.decompose(); p.solid = big(S); m.log['head'] += [round(d.volume(), 2) for d in D if d.volume() > .001 and abs(d.volume() - p.solid.volume()) > 1e-6]
    m.mats['head'] = mt(V)
    n = m.parts['neck']; old = bx(-10.4, 10.4, 60, 103.25, 50, 90) + bx(-5.4, 5.4, 60, 103.4, 50, 90); W, log = clean(neck() + [(balls([(s * 4.15, AX, BASE + 5.83) for s in (1, -1)], .5), 'steel')]); m.log['neck'] = log
    rest = n.solid - old; own = [(lay(q), C[c]) for q, c in W]; add = uni(q for q, _ in own); add.num_tri(); n.pieces = [(q - old - add, c) for q, c in n.pieces]; n.pieces = [(q, c) for q, c in n.pieces if not q.is_empty()] + own; S = rest + add; D = S.decompose(); n.solid = big(S); m.log['neck'] += [round(d.volume(), 2) for d in D if d.volume() > .01 and d.volume() < n.solid.volume()]; m.mats.pop('neck', None)



# ------------------------------------------------------------------ the turntable, upside down: the upper cab's disc hangs through the lower cab's deck into the hollow below, and the face lies in it
TY, TR, TF = 85.5, 11.8, 13.5               # its axis (Y), the radius of its neck and of its flange


def turntable(m):
    rev = lambda F: uni(M.cylinder(z1 - z0, r0, r1, 96).translate([0, TY, z0]) for (r0, z0), (r1, z1) in zip(F, F[1:]) if z1 > z0)
    disc = rev([(TF, 55.4), (TF, 56.8), (TR, 58.6), (TR, 62.4)]); room = rev([(TF + .35, 55.0), (TF + .35, 56.95), (TR + .35, 58.75), (TR + .35, 70)]); c, h = m.parts['cab'], m.parts['chest']
    seat = rev([(19.5, 56.0), (19.5, 58.4)]) ^ bx(-15.2, 15.2, 60, 120, 50, 60);          # (beside it the hands lie in the truck)
    step = bx(-30, 30, 50, 120, 60.02, 70); old = rev([(14.3, 59.9), (14.3, 70)]) ^ step; ball = lambda r, z: uni(M.sphere(r, 20).translate([0, TY + s * 18.0, z]) for s in (1, -1))
    seat_ = seat - c.solid; J = [(q - old - room, c_) for q, c_ in c.pieces]; c.pieces = [(q, k) for q, k in J if not q.is_empty()] + [(seat_ - room, C['dark']), (ball(.65, 59.8) - c.solid, C['dark'])]; c.solid = big(((c.solid + seat) - old - room) + ball(.65, 59.8))
    fill = rev([(14.4, 60.3), (14.4, 62.4)]) + disc; h.pieces = list(h.pieces) + [(fill - h.solid, C['dark'])]; h.solid = big((h.solid + fill) - ball(.8, 59.85)); h.pieces = [(q - ball(.8, 59.85), k) for q, k in h.pieces]
    m.mats.pop('cab', None); m.mats.pop('chest', None)


# ------------------------------------------------------------------ the light bar
def flap(m):
    """-> its hinge in the truck's drawing (Y, Z)"""
    T = R3(CH.HX, CH.OPEN); Ti = np.linalg.inv(T); tr = lambda q: q.transform(Ti[:3].tolist()); ax = (Ti @ np.array([0, *AXIS, 1]))[1:3]; p = m.parts['pec']; J = names(p.pieces)
    rod_ = lambda r, x0, x1: cyl((x0, *AXIS), (x1, *AXIS), r, n=40)
    above = tr(bx(-60, 60, 30, 90, CUTZ, 130)); hi, lo = tr(bx(-60, 60, 30, 90, CUTZ + .15, 130)), tr(bx(-60, 60, 30, 90, 0, CUTZ - .15))
    # all in the robot's position
    web = uni(hull(np.vstack([verts(rod_(RE, *EYE_X))] + [np.array([(x, y, z) for x in EYE_X for y, z in ((56.6, CUTZ + .15), (63.0, CUTZ + 1.2), (57.6, CUTZ + 4.0), (62.0, CUTZ + 5.0))])])) for _ in (0,))
    arms = uni(hull(np.vstack([verts(rod_(RE - .1, *x)), np.array([(a, y, z) for a in x for y, z in ((54.6, 77.6), (54.6, 82.6), (56.2, CUTZ - .5), (56.4, 78.4))])])) for x in LUG) + rod_(RP, LUG[0][0], LUG[1][1])
    room_ = grow(uni(d ^ bx(x[0], x[1], 0, 200, 0, 200) for x in LUG for d in (arms,)), .38)          # what the flap leaves free for the lugs
    eye_room = rod_(RE + .3, EYE_X[0] - .3, EYE_X[1] + .3)
    click = lambda r, a: uni(M.sphere(r, 20).translate([EYE_X[i] + s * .57, AXIS[0] + 1.95 * np.cos(np.radians(a)), AXIS[1] + 1.95 * np.sin(np.radians(a))]) for i, s in ((0, -1), (1, 1)))
    hole = rod_(RP + .3, EYE_X[0] - 1, EYE_X[1] + 1)
    # the hollow behind the roof bar fills up: the flap's underside is a flat deck
    fill = hull([(x, y, z) for x in (-31.5, 31.5) for y, z in ((66.5, 83.0), (66.9, 86.0), (73.0, 86.0), (76.0, 84.0), (76.0, 80.0), (73.0, 80.0), (66.0, 79.0))]) ^ above
    F = [(q ^ hi, c) for q, c in J] + [(fill ^ hi, 'dark')]; F = [(q, c) for q, c in F if not q.is_empty()]
    F += [(tr(two(web)), 'orange'), (tr(two(hole)), 'cut'), (tr(two(room_)), 'cut'), (tr(two(click(.88, 90.0) + click(.88, 270.0))), 'cut')]
    F = AR.tint(F, bx(-13.3, 13.3, 72.5, 83, 79, 90), 'dark', ('orange', 'black')); V, log = clean(F); m.log['lbar'] = log; m.add('lbar', 'pec', [(q, mh_c(c)) for q, c in V]); b = m.parts['lbar']; S = uni(q for q, _ in V); S.num_tri(); b.solid = big(S); m.mats['lbar'] = mt(V); m.log['lbar'] += [round(d.volume(), 2) for d in S.decompose() if d.volume() > .001][1:]
    E_ = [(q ^ lo, c) for q, c in J]; E_ = [(q, c) for q, c in E_ if not q.is_empty()] + [(tr(two(eye_room)), 'cut'), (tr(two(arms + click(.72, 90.0))), 'orange')]
    V, log = clean(E_); m.log['pec'] = m.log.get('pec', []) + log; p.pieces = [(q, mh_c(c)) for q, c in V]; S = uni(q for q, _ in V); S.num_tri(); p.solid = big(S); m.mats['pec'] = mt(V); m.log['pec'] += [round(d.volume(), 2) for d in S.decompose() if d.volume() > .001][1:]
    # the room it needs: as the windshield tips (hinge and arms), and as it folds
    H = [M.hull(d) for d in ((b.solid.transform(T[:3].tolist())) ^ bx(-60, 60, 30, 58.6, 0, 130)).decompose()] + [M.hull(b.solid.transform(T[:3].tolist()) ^ bx(-15, 15, 58.4, 90, 0, 130))]
    sw = lambda q, c, a0, a1, n: (lambda V_: uni(hull(np.vstack([V_ @ R3(c, u)[:3, :3].T + R3(c, u)[:3, 3], V_ @ R3(c, v)[:3, :3].T + R3(c, v)[:3, 3]])) for u, v in zip(np.linspace(a0, a1, n)[:-1], np.linspace(a0, a1, n)[1:])))(verts(grow(q, .35)))
    fold = uni(sw(M.hull(h), AXIS, 0, -180, 25) for h in H) + two(sw(web, AXIS, 0, -180, 19))
    tip = uni(two(sw(q, CH.HX, 0, -CH.OPEN, 8)) for q in (web, *[a for a in arms.decompose()]))
    room = fold + tip; room.num_tri(); ch = m.parts['chest']; ch.pieces = AR.tint(names(ch.pieces), grow(fold, .9), 'dark', ('orange',)); ch.pieces = [(q - room, mh_c(c)) for q, c in ch.pieces]; ch.pieces = [(q, c) for q, c in ch.pieces if not q.is_empty()]
    S = ch.solid - room; D = S.decompose(); ch.solid = big(S); m.log['chest'] = m.log.get('chest', []) + [('flap', round(d.volume(), 1)) for d in D if d.volume() > .01][1:]; m.mats.pop('chest', None)
    return tuple(float(v) for v in ax)


def well(m):
    """the room the head needs in the cab: as it lies, and as it swings up about the collar's hinge"""
    N = lay(uni(q for q, c in neck() if c != 'cut')); S = m.parts['head'].solid + N; c = (99.5, 86.0); w = []
    # the hatch over it was notched for model H's helmet: its underside fills up, and gets the new helmet's shape below
    r = m.parts['roof']; f = hull([(x, y, z) for x in (-12.7, 12.7) for y, a, b in ((81.56, 82.1, 83.6), (84.0, 83.6, 84.9), (86.0, 84.4, 86.2), (88.0, 85.0, 86.8)) for z in (a, b)]); r.pieces = list(r.pieces) + [(f - r.solid, C['dark'])]; r.solid = r.solid + f; r.pieces = [(q, mh_c(c)) for q, c in AR.tint(names(r.pieces), hull([(x, y, z) for x in (-14, 14) for y, a, b in ((81.0, 70, 84.0), (84.5, 70, 85.6), (87.0, 70, 86.6)) for z in (a, b)]), 'dark', ('orange', 'green'))]
    arch = M.hull(S ^ bx(-9.4, 9.4, 80.5, 98, 76, 90))
    for x0, x1 in ((0, 2.9), (2.9, 6.3), (6.3, 9.2), (9.2, 12.7)):
        for y0, y1 in ((60, 74.5), (74.5, 83), (83, 92), (92, 97.2), (97.2, 104.2)):                 # (in lengths: the blades are thin)
            q = S ^ bx(x0 - .4, x1 + .4, y0, y1 + .5, 0, 200)
            if q.is_empty():
                continue
            h = M.hull(q); v = verts(h); yz = np.unique(np.round(v[:, 1:], 2), axis=0); v = np.array([(x, y + .4 * np.cos(t), z + .4 * np.sin(t)) for x in (x0 - .01, x1 + .4 * (x1 > 11)) for y, z in yz for t in np.linspace(0, 2 * np.pi, 9)[:-1]])
            A = [v @ R3(c, a)[:3, :3].T + R3(c, a)[:3, 3] for a in np.linspace(0, -90, 16)]; w += [hull(np.vstack([p, q])) for p, q in zip(A, A[1:])]
    w = two(uni(w)) + bx(-13.2, 13.2, 71.5, 77.4, 74.0, 90); w = w.simplify(.02); w.num_tri(); near_w = M.batch_boolean([w.translate((np.array(d) * .8).tolist()) for d in np.vstack([np.eye(3), -np.eye(3)])], CH.OP.Add).simplify(.05); near_w.num_tri(); still = uni(grow(S + lay(sized(shell(5.9, 25.4))), r) for r in (.36, .22, .1));          # (the panel seams filled: nothing pokes into them)
    roof_ = grow(arch, .36); still.num_tri()
    # where the crest and the blades swing past the raised light bar its edge is notched; tabs on the hatch fill the notches in the truck
    b = m.parts['lbar'].solid; path = w.transform(np.linalg.inv(R3(CH.HX, CH.OPEN))[:3].tolist()); skin = (b - b.translate([0, 0, -.8])) ^ bx(-12.6, 12.6, 72.6, 90, 78, 95); notch = M(); tab = M(); Z = {}
    for d in (path ^ skin).decompose():
        if d.volume() > .05:
            q = d.bounding_box(); q = (q[0] if q[0] > -12 else -14, *q[1:3], q[3] if q[3] < 12 else 14, *q[4:]); k = int(np.digitize((q[0] + q[3]) / 2, (-6, 6))); o = Z.get(k, (99, -99, 99)); Z[k] = (min(o[0], q[0] - .15), max(o[1], q[3] + .15), min(o[2], q[1] - .15))
    for x0, x1, y0 in Z.values():
        notch += bx(x0, x1, y0, 90, 70, 95); tab += mh.rnd(hull([(x, y, z) for x in (max(x0 + .3, -12.7), min(x1 - .3, 12.7)) for y, z in ((y0 + .3, 82.1), (y0 + .3, 83.9), (82.6, 84.5), (82.6, 82.4))]), .2)
    r.pieces = [*r.pieces, (tab - r.solid, C['dark'])]; r.solid = r.solid + tab; m.log['tabs'] = [[round(float(v), 1) for v in q] for q in Z.values()]
    for n, g in (('chest', w), ('roof', still + roof_), ('lbar', still + path + notch), ('pec', still), ('pack', still)):
        p = m.parts[n]; J = names(p.pieces); J = AR.tint(J, near_w, 'dark', ('orange',)) if n == 'chest' else J; J = [(q - g, c) for q, c in J]; J = [(q, c) for q, c in J if not q.is_empty()]; D = (p.solid - g).decompose(); p.solid = max(D, key=lambda d: d.volume()); J = J if len(D) == 1 else [(q, c) for q, c in ((q ^ p.solid, c) for q, c in J) if not q.is_empty()]; p.pieces = [(q, mh_c(c)) for q, c in J]; m.mats[n] = mt(J)
        m.log[n] = m.log.get(n, []) + [('well', round(d.volume(), 1), np.round(d.bounding_box(), 1).tolist()) for d in D if d.volume() > .01 and d.volume() < p.solid.volume()]
    return w


def apply(m):
    turntable(m); ax = flap(m); head(m); well(m); S = []
    for p in m.parts.values():                           # evaluate now: chains of waiting cuts eat all memory
        p.solid.num_tri(); p.pieces = [(q, c) for q, c in p.pieces if q.num_tri() > 0]
    for ph, lab, mv in m.strokes:
        if lab.startswith('head: it swings'):
            S.append((ph, 'head: head, neck and collar swing 90 degrees up out of the cab as one, until the collar clicks level across the opening', mv)); continue
        if lab.startswith('head: it is pulled'):
            S.append((ph, 'light bar: it folds 180 degrees back onto its lamps, into the room the head has left, until it clicks. Its flat underside is the deck in front of the neck', [('rot', 'lbar', (0, *ax), (1, 0, 0), -180.0, None, False)])); continue
        S.append((ph, lab, mv))
    m.strokes = S
