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
SC, FWD = 1.06, 2.5                         # the head is this much larger than drawn; its crown lies this much further forward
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
# the helmet in level rings: height, half width, front (in the middle), depth where it is widest, back. Few rings and straight sides: it is built of flat planes that meet in creases
RING = np.array([(5.9, 6.9, 5.6, 14.2, 22.6), (9.6, 8.3, 2.2, 14.0, 24.4), (13.6, 8.3, 1.0, 13.8, 23.3), (19.8, 7.9, 2.0, 13.4, 21.8), (24.3, 4.6, 7.0, 13.0, 18.2), (25.4, 3.6, 8.6, 12.8, 16.6)])
SIDE = ((0.0, 0.0), (.55, .13), (1.0, .74))                      # the outline of a ring in front: (share of the width, share of the depth from the front to the widest place): a front plane, a cheek plane, a side
BACK = ((1.0, .38), (.56, 1.0))                                 # ... and behind
at_ = lambda h: [float(np.interp(h, RING[:, 0], RING[:, i])) for i in (1, 2, 3, 4)]


def ring(h, w, f, mid, b, e=0.0):
    P = [((w + e) * x, f - e + (mid - f + e) * y, h) for x, y in SIDE] + [((w + e) * x, mid + (b - mid + e) * y, h) for x, y in BACK]
    return P + [(-x, y, z) for x, y, z in P]


def shell(lo, hi, e=0.0):
    """the helmet between two heights, grown by e"""
    H = [lo] + [h for h in RING[:, 0] if lo < h < hi] + [min(hi, 25.4)]; return hull([p for h in H for p in ring(h + (e if h >= 25.4 else 0), *at_(h), e)])


def front(x, h):
    """the helmet's front: its depth at (x, h)"""
    w, f, mid, b = at_(h); return f + (mid - f) * float(np.interp(abs(x) / w, [a for a, _ in SIDE], [b_ for _, b_ in SIDE]))


def plate(pts, d0, d1, f=None, r=0.0):
    """a plate on a curved face: outline (x, h), its front d0 and its back d1 behind the face"""
    f = f or front; q = hull([(x, f(x, h) + d, h) for x, h in pts for d in (d0, d1)]); return mh.rnd(q, r) if r else q


MID = ((.4, 1.55), (2.6, .55), (10.4, .05), (13.5, 1.45))          # the face's centre line (height, depth): chin, jaw, tip of the nose, root of the nose under the brow
SLOPE = .64                                                      # both halves fall back this steeply from it


def face(x, h):
    """the whole face is one folded surface, from the root of the nose between the eyes to the chin: two halves of flat planes that meet in a sharp line"""
    return float(np.interp(h, [a for a, _ in MID], [b for _, b in MID])) + SLOPE * abs(x)


SIDE_X = lambda h: float(np.interp(h, [2.6, 10.6], [4.9, 6.2]))          # the edge of the mask: it narrows a little towards the jaw, and the cheek guards follow it


CREST = [(1.0, 17.0), (2.7, 21.5), (4.0, 24.9), (4.9, 27.2), (6.0, 28.1), (13.8, 28.1), (19.6, 25.0), (22.3, 19.6), (23.3, 15.6)]          # the crest from the side (depth, height): a square ridge over the whole helmet, front to back
RIDGE = [(2.5, 16.6), (3.3, 20.0), (4.7, 23.6), (5.9, 25.2), (12.6, 25.7), (16.6, 23.6), (17.4, 18.0)]          # the two shorter ridges beside it
EAR = (16.4, 12.8)                                          # the ear's centre (depth, height)


JAW = .92                                    # everything of the face below the nose is this much shorter than drawn: the jaw ends well above the collar and the throat shows


def shorter(q, c):
    b = q.bounding_box()
    if c == 'green' or q.is_empty() or b[4] > 12.9 or b[2] > 10.4:
        return q
    def f(v):
        v = np.array(v); v[:, 2] = np.where(v[:, 2] < 10.4, 10.4 - (10.4 - v[:, 2]) * JAW, v[:, 2]); return v
    return q.warp_batch(f)


COL = dict(antenna='green', inlay='orange', slats='bronze', hub='bronze')          # the helmet's accents: antennas, the panels let into all four blades, the crest's slats, the ears' hubs


def shape():
    P = []; H = lambda pts, r=0.0: mh.rnd(hull(pts), r) if r else hull(pts); sy = lambda pts: [(s * x, y, z) for s in (1, -1) for x, y, z in pts]
    slab = lambda poly, y0, y1: two(hull([(x, y, h) for x, h in poly for y in (y0, y1)])); axle = lambda r, x0, x1, n=64: cyl((x0, *EAR), (x1, *EAR), r, n=n)
    # --- the helmet: a round dome with the brow swept back to the ears; panel seams over the top, a raised round plate about each ear
    S0, inner = shell(5.9, 25.9), shell(4.0, 25.9, -.45)
    opening = slab([(-.1, -3), (10, -3), (10, 13.0), (-.1, 13.0)], -3, 9.8) + slab([(-.1, 12), (6.5, 12), (6.5, 14.95), (-.1, 13.5)], -3, 5.4)
    seam = (uni(bx(s * 4.35 - .2, s * 4.35 + .2, -3, 23, 14.5, 30) for s in (1, -1)) + two(axle(11.6, 3.2, 12, 8) - axle(11.2, 3, 13, 8)) ^ bx(-20, 20, -5, 40, 12, 40)) - inner
    P.append((S0 - opening - seam, 'green'))
    P.append((two((shell(9.0, 25.0, .42) ^ axle(8.5, 3.6, 12, 8)) - inner) - opening, 'green'))
    P.append((two(hull([(x, front(x, h) + d, h) for x, h, d in ((.3, 13.55, -.55), (4.6, 14.55, -.85), (7.4, 15.4, -.4), (7.6, 16.9, .1), (4.6, 17.0, -.1), (.3, 16.0, .2), (.3, 13.55, 2.6), (7.4, 15.4, 2.6), (7.6, 16.9, 2.4), (.3, 16.0, 2.4))])), 'green'))
    P.append(((shell(12.0, 18.0, .38) - inner) ^ (slab([(-.1, 13.5), (6.5, 14.95), (6.5, 16.2), (-.1, 14.9)], -3, 5.4) + two(hull([(x, y, h) for x in (.5, 10) for y, h in ((5.35, 14.6), (5.35, 16.0), (6.6, 13.0), (12.6, 13.0), (12.6, 14.2), (7.2, 14.3))]))), 'green'))              # the brow's rim, down in front of the ears
    # behind: a guard that wraps round the nape, with a vent; its upper edge steps down beside the middle
    P.append(((shell(6.1, 13.4, .40) - inner) ^ (bx(-20, 20, 18.5, 40, 5.2, 11.6) + bx(-3.4, 3.4, 18.5, 40, 5.2, 13.2) + two(hull([(x, y, h) for y in (18.5, 40) for x, h in ((3.4, 11.5), (3.4, 13.2), (4.9, 11.5))]))), 'green'))
    P.append((H(sy([(2.5, y, h) for y in (22, 27) for h in (7.2, 10.6)] + [(2.0, y, 11.4) for y in (22, 27)])) - shell(4.0, 14, -.7), 'cut')); P.append((H(sy([(2.6, y, h) for y in (21, 27) for h in (7.0, 11.5)])) ^ shell(4.0, 14, -.65), 'black'))
    P += [(H(sy([(2.6, 21.5, h + .5), (2.6, 21.5, h + 1.0), (2.6, 27, h), (2.6, 27, h + .5)])) ^ shell(4.0, 14, .1), 'steelL') for h in (7.3, 8.3, 9.3, 10.3)]
    # --- the dark inside, seen round the eyes and under the jaw
    P.append((two(hull([(x, y, h) for x, y, h in ((-.1, 3.2, 3.5), (3.2, 5.0, 3.4), (6.4, 7.2, 5.0), (6.6, 7.0, 14.8), (-.1, 3.6, 14.4), (-.1, 12, 2.6), (5.0, 12, 3.4), (7.4, 12, 6), (7.4, 12, 15.4), (-.1, 12, 15.4))])) ^ (shell(4.6, 25.9, -.2) + bx(-20, 20, -5, 40, -5, 12.6)), 'black'))
    # --- the crest: a tall ridge over the whole helmet, a grille of upright bars in its front, a vent in its back
    top = lambda h: float(np.interp(h, [17, 25.5, 28.1], [2.15, 1.95, 1.7])); mid = np.array([13.0, 17.0]); inn = lambda y, h, k: tuple(mid + (np.array([y, h]) - mid) * (1 - k / np.linalg.norm(np.array([y, h]) - mid)))
    body = H(sy([(top(h) - .4, y, h) for y, h in CREST] + [(top(h), *inn(y, h, .45)) for y, h in CREST] + [(top(h) + .1, *inn(y, h, 3.0)) for y, h in CREST]), .08)
    P.append((body, 'green')); P.append((H(sy([(1.02, y, h) for y, h in ((6.6, 27.8), (13.3, 27.8), (6.6, 29), (13.3, 29))])), 'cut')); P.append((H(sy([(1.04, y, h) for y, h in ((6.58, 27.4), (13.32, 27.4), (6.58, 27.81), (13.32, 27.81))])), 'black'))          # (black: in the truck the crest's top lies behind the slot in the windshield's post)
    cf = lambda x, h: float(np.interp(h, [q[1] for q in CREST[:4]], [q[0] for q in CREST[:4]])); g = [(1.55, 17.9), (1.5, 21.5), (1.42, 24.9), (1.38, 26.4)]; G = lambda pts, a, b: uni(plate([(s * x, h) for x, h in pair for s in (1, -1)], a, b, cf) for pair in zip(pts, pts[1:]))
    P.append((G(g, -1, .95), 'cut')); P.append((G([(x + .05, h) for x, h in g], .9, 1.6), 'black'))
    for k in range(7):                                       # slats, level, each leaning back
        h = 18.25 + k * 1.17; w = float(np.interp(h, [17.9, 26.4], [1.56, 1.39])); P.append((hull([(s_ * w, cf(0, h + a) + d, h + a) for s_ in (1, -1) for a, d in ((0, .55), (.16, .12), (.62, .12), (.78, .5), (0, 1.1), (.78, 1.1))]), COL['slats']))
    # --- beside it two shorter ridges, a groove between; their fronts stand forward over the brow
    rx = lambda h: float(np.interp(h, [16, 25.7], [4.75, 4.15])); m2 = np.array([10.5, 17.5]); in2 = lambda y, h, k: tuple(m2 + (np.array([y, h]) - m2) * (1 - k / np.linalg.norm(np.array([y, h]) - m2)))
    P.append((two(H([(x, y, h) for y, h in RIDGE for x in (2.62, rx(h) - .45)] + [(rx(h), *in2(y, h, .5)) for y, h in RIDGE] + [(rx(h) + .7, *in2(y, h, 3.4)) for y, h in RIDGE], .06)), 'green'))
    P.append((two(hull([(x, y, h) for x in (3.0, 3.95) for y, h in ((3.9, 20.2), (4.75, 22.4), (5.6, 22.2), (4.8, 20.0), (3.0, 20.4), (3.9, 22.7))])), 'cut')); P.append((two(hull([(x, y, h) for x in (2.95, 4.0) for y, h in ((4.35, 20.1), (5.2, 22.3), (6.2, 22.0), (5.4, 19.8))])), 'black'))
    P.append((H(sy([(1.3, y, h) for y, h in ((21.9, 17.4), (27, 17.4), (20.4, 21.6), (27, 22.6))])), 'cut')); P.append((H(sy([(1.35, y, h) for y, h in ((19, 17.2), (22.0, 17.2), (18.6, 21.8), (20.5, 21.8))])), 'black'))
    P += [(H(sy([(1.35, 20, h + .5), (1.35, 20, h + 1), (1.35, y, h), (1.35, y, h + .5)])), 'steelL') for h, y in ((17.6, 22.8), (18.7, 22.4), (19.8, 22.0), (20.8, 21.6))]
    # --- two antennas rise from the crown, out of the block ridges: swept back and a little apart, with slanted, pointed tips; taller than the ear blades. In the truck they lie in the free room under the roof's front edge
    out_ = lambda h: 3.55 + (h - 24.0) * .20; thick = lambda h: float(np.interp(h, [24, 33.2], [.95, .5])); an = [(9.3, 23.6), (9.9, 26.6), (12.3, 31.7), (13.9, 33.0), (14.0, 27.0), (13.8, 23.6)]; ac = np.array([12.2, 27.0]); ai = lambda y, h, k: tuple(ac + (np.array([y, h]) - ac) * (1 - k / np.linalg.norm(np.array([y, h]) - ac)))
    P.append((two(H([(out_(h) + s_ * (thick(h) - .3), y, h) for y, h in an for s_ in (1, -1)] + [(out_(h) + s_ * thick(h), *ai(y, h, .45)) for y, h in an for s_ in (1, -1)], .05)), COL['antenna']))
    for s_ in (1, -1):                                       # a bright panel let into both sides
        pn = [(10.8, 26.7), (12.8, 31.0), (13.25, 31.3), (13.2, 26.7)]; P.append((two(hull([(out_(h) + s_ * (thick(h) + e), y, h) for y, h in pn for e in (-.28, 1.2)])), 'cut')); P.append((two(hull([(out_(h) + s_ * (thick(h) + e), y, h) for y, h in pn for e in (-.6, -.26)])), COL['inlay']))
    P.append((two(hull([(x, y, h) for y, h in ((8.4, 23.4), (8.9, 25.7), (14.7, 25.7), (16.2, 23.0)) for x in (2.75, 4.75)])) - inner, 'green'))          # their foot
    # --- the gold V at the brow, an amber lens set in it
    v = [(2.35, 17.7), (2.3, 16.7), (.7, 13.2)]; vf = lambda x, h: .55 + .30 * abs(x) + max(h - 16, 0) * .12
    P.append((H([(s * x, vf(x, h) + d, h) for s in (1, -1) for x, h in v for d in (0, 3)] + [(0, .4, 16.9), (0, .35, 13.2)], .1), 'bronze'))
    P.append((plate([(s * x, h) for s in (1, -1) for x, h in ((1.5, 17.0), (1.4, 16.3), (.42, 14.3))], -.3, .8, vf, .08), 'steel')); P.append((plate([(s * x, h) for s in (1, -1) for x, h in ((.95, 16.65), (.88, 16.2), (.2, 14.9))], -.42, .8, vf, .06), 'amber'))
    # --- the face plate
    Q = []; part = lambda pts, a, b, r=0.0: plate(pts, a, b, face, r)
    # its outline: up between the eyes, along under each eye as the lower lid, down the cheek guard, in along the jaw
    rim = [(0, 13.5), (.95, 13.5), (1.9, 12.35), (5.7, 11.45), (6.2, 10.6), (4.9, 2.6), (2.0, .4), (0, .4)]; mids = [(0, 10.4), (0, 2.6), (6.2, 10.4)]
    P.append((hull([(s_ * x, y, h) for s_ in (1, -1) for x, h in rim + mids for y in (face(x, h), 6.9)]), 'silver'))

    def line(pts, w=.24, d=.30):
        for (x0, h0), (x1, h1) in zip(pts, pts[1:]):                  # a fine engraved line, dark at its bottom
            u = np.array([x1 - x0, h1 - h0]); u = u / np.linalg.norm(u); n = np.array([-u[1], u[0]]) * w / 2; e = u * w / 2; c = [(x0 - e[0] + n[0], h0 - e[1] + n[1]), (x0 - e[0] - n[0], h0 - e[1] - n[1]), (x1 + e[0] + n[0], h1 + e[1] + n[1]), (x1 + e[0] - n[0], h1 + e[1] - n[1])]
            Q.append((part(c, -1.2, d), 'cut')); Q.append((part([(a + (a - (x0 + x1) / 2) * .02, b) for a, b in c], d - .02, d + .4), 'black'))

    ridge = lambda w, up: P.append((hull([(x, face(0, h) + e, h) for h, k in ((.7, .8), (2.6, 1), (10.4, 1), (12.6, .5)) for x, e in ((-w * k, .02), (w * k, .02), (-w * k * .55, -up), (w * k * .55, -up), (-w * k, 1.2), (w * k, 1.2))]), 'chrome'))
    # calm: planes only, one line that follows the face from the nose to the jaw, two short ones on the cheek
    ridge(.30, .14); line([(.55, 11.3), (2.3, 9.2), (2.55, 4.6), (4.3, 2.6)]); line([(3.1, 7.6), (5.65, 7.3)]); line([(3.15, 6.6), (5.5, 6.3)])
    P.append((two(hull([(x, y, h) for x, y, h in ((-.1, 2.2, .45), (1.9, 3.4, .45), (4.7, 4.9, 2.6), (4.9, 11.0, 4.4), (-.1, 11.0, 2.6), (2.0, 11.0, 2.6), (-.1, 6, 7), (4.9, 8, 7))])), 'steel'))          # the jaw's underside
    # the eyes, deep under the brow
    ey = lambda x, h: 2.35 + .62 * x
    Q.append((plate([(1.75, 12.1), (2.3, 13.75), (5.4, 14.5), (6.2, 13.4), (5.2, 11.9)], .1, 2.0, ey), 'black')); Q.append((plate([(2.15, 12.35), (2.6, 13.35), (4.9, 13.95), (5.4, 13.25), (4.5, 12.2)], -.25, 1.5, ey, .1), 'eye'))
    # --- cheek guards: orange, their front an open vent with slats
    inn_ = lambda h: SIDE_X(h) - .25
    out = [(4.6, 11.0, 7.9), (5.0, 2.4, 6.3), (7.6, 1.8, 6.5), (12.0, 4.0, 8.2), (12.4, 9.0, 8.9), (11.4, 13.6, 9.1), (6.4, 12.9, 8.6)]
    Q.append((H([(x, y, h) for y, h, xo in out for x in (inn_(h), xo)], .08), 'orange'))
    vt = lambda y0, y1, e=0.0: hull([(x, y, h) for h, b in ((10.1 + e, 7.0 + e), (6.4 - e, 6.6 + e)) for x in (inn_(h) + .45 - e, b) for y in (y0, y1)])
    Q.append((vt(2, 5.7), 'cut')); Q.append((vt(5.6, 6.5, .1), 'black')); Q += [(hull([(x, y, h + k) for x in (inn_(h) + .35, 7.05) for y, k in ((4.95, 0), (4.95, .42), (5.9, .3), (5.9, .75))]), 'steelL') for h in (6.6, 7.5, 8.4, 9.3)]
    Q.append((hull([(x, y, h) for h, b in ((5.3, 6.45), (3.2, 6.05)) for x in (inn_(h) + .5, b) for y in (2, 5.35)]), 'cut')); Q.append((hull([(x, y, h) for h, b in ((5.4, 6.55), (3.1, 6.15)) for x in (inn_(h) + .4, b) for y in (5.3, 6.2)]), 'steelL'))
    Q.append((H([(x, y, h) for x in (8.4, 9.45) for y, h in ((8.3, 10.7), (8.9, 9.0), (11.6, 8.6), (12.6, 11.6), (10.6, 12.2))], .15), 'steelL')); Q.append((hull([(x, y, h) for x in (9.25, 10) for y, h in ((9.2, 10.5), (9.4, 9.8), (11.0, 9.7), (11.0, 10.5))]), 'cut'))
    # --- the ear: a large ring, a hub with a slot; behind it a tall silver blade between two green fins
    Q.append((mh.rnd(axle(5.1, 7.4, 10.3), .3), 'green')); Q.append((axle(4.15, 10.0, 12), 'cut')); Q.append((axle(4.1, 9.0, 10.05), 'black')); Q.append((mh.rnd(axle(3.85, 9.5, 10.75), .15) - axle(3.15, 10.2, 12), 'orange'))
    Q.append((mh.rnd(axle(2.95, 9.5, 11.2), .2), COL['hub'])); Q.append((H([(x, EAR[0] + a * .72 + b * .3 * .69, EAR[1] - a * .69 + b * .3 * .72) for x in (10.8, 12) for a in (-2.0, 2.0) for b in (-1, 1)]), 'cut'))
    bl = [(11.7, 14.5), (11.9, 19.6), (13.7, 25.4), (15.4, 30.65), (16.0, 30.65), (18.5, 24.2), (19.9, 18.4), (19.7, 14.5)]; bc = np.array([15.8, 19.5]); bi = lambda y, h, k: tuple(bc + (np.array([y, h]) - bc) * (1 - k / np.linalg.norm(np.array([y, h]) - bc))); lean = lambda h: max(0, h - 17) * .03          # (it leans out a little)
    Q.append((H([(9.0 + lean(h), y, h) for y, h in bl] + [(10.45 + lean(h), *bi(y, h, .15)) for y, h in bl] + [(11.0 + lean(h) * .6, *bi(y, h, 1.1)) for y, h in bl], .06), 'green'))
    fc = [(13.0, 17.6), (13.2, 20.4), (14.6, 25.4), (15.75, 29.2), (16.2, 29.0), (17.7, 23.8), (18.6, 18.8), (18.4, 17.6)]; Q.append((hull([(x, y, h) for y, h in fc for x in (10.75, 13)]), 'cut')); Q.append((H([(10.4, y, h) for y, h in fc] + [(10.95 + lean(h) * .5, *bi(y, h, .45)) for y, h in fc], .05), COL['inlay'])); Q.append((hull([(x, y, h) for x in (10.6, 13) for y, h in ((14.7, 19.0), (14.85, 19.0), (15.75, 27.0), (15.9, 27.0), (16.1, 19.0), (16.25, 19.0))][:8]), 'cut'))
    Q.append((H([(x, y, h) for x in (8.6, 9.6) for y, h in ((12.9, 15.0), (13.4, 21.0), (15.0, 23.4), (17.2, 21.0), (18.6, 15.0))], .1), 'green'))
    P += [(f(q), c) for q, c in Q for f in (lambda q: q, lambda q: q.mirror([1, 0, 0]))]
    P = [(shorter(q, c), c) for q, c in P]
    # --- under the helmet: a flat dark base that turns on the neck
    ax = AX / SC; P.append((hull(np.vstack([verts(M.cylinder(1.1, 7.3, 7.5, 64).translate([0, ax, 5.9])), np.array([(s * x, y, h) for s in (1, -1) for x, y, h in ((7.0, 15, 7.0), (5.6, 22.0, 7.0))])])), 'dark'))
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
    """the neck: a column of vertebrae with a throat in front and a spine behind, four pistons round it, a silver V collar at its foot. The head's flat base turns .4 mm above it"""
    H = lambda pts, r=0.0: mh.rnd(hull(pts), r) if r else hull(pts); sy = lambda pts: [(s * x, y, z) for s in (1, -1) for x, y, z in pts]; P = [(post(), 'steel')]; TOP = BASE - .35
    dd = lambda h: AX + 1.8 * (TOP - h) / (TOP - FOOT)                       # the column leans: its foot stands 1.8 mm further back than its head
    P.append((H([(5.5 * np.cos(t), dd(h) + 5.5 * np.sin(t), h) for h in (FOOT, TOP - .3) for t in np.linspace(0, 2 * np.pi, 33)[:-1]]), 'black'))
    P.append((M.cylinder(.95, 7.0, 7.3, 64).translate([0, AX, TOP - .95]), 'steelL'))                             # its crown, on which the head turns
    for k in range(6):                                       # vertebrae: eight-sided plates, each a little smaller than the one below
        h = FOOT + .45 + k * 1.95; w = 7.6 - k * .18; D = dd(h)
        P.append((H(sy([(w * .55, D - w + .1, h), (w, D - w * .5, h), (w, D + w * .5, h), (w * .55, D + w, h), (w * .55, D - w + .5, h + 1.2), (w - .3, D - w * .5, h + 1.2), (w - .3, D + w * .5, h + 1.2), (w * .55, D + w - .4, h + 1.2)]), .12), 'steelL'))
        P.append((H(sy([(2.0, D + w - .8, h - .15), (2.6, D + w + min(.2 + k * .3, 1.2), h + .1), (1.9, D + w + min(.3 + k * .35, 1.4), h + .8), (1.9, D + w - .8, h + 1.6)]), .1), 'silver'))          # the spine's blocks
        P.append((H(sy([(.02, D - w - (.9 if k > 1 else .5), h + .1), (2.8, D - w + .1, h + .5), (2.4, D - w + .2, h + 1.4), (.02, D - w - (.65 if k > 1 else .3), h + 1.0), (2.8, D - w + 1.5, h + .1), (2.4, D - w + 1.5, h + 1.35)]), .06), 'steel'))          # the throat's keel
    Q = []
    for (x0, y0), (x1, y1) in (((9.0, 9.9), (5.7, 11.7)), ((8.8, 21.0), (5.2, 17.1))):          # pistons: a thick barrel below, a bright rod above, an eye at each end
        a, b = np.array([x0, y0, FOOT + .3]), np.array([x1, y1, TOP - 1.3]); q = lambda t: tuple(a + (b - a) * t); mid_ = lambda h: (0, dd(h), h)
        Q += [(cyl(q(0), q(.56), 1.75, n=24), 'dark'), (cyl(q(.48), q(.58), 2.05, n=24), 'steelL'), (cyl(q(.5), q(1), 1.18, n=20), 'chrome'), (M.sphere(1.18, 24).translate(b.tolist()), 'steel')]
        Q.append((M.sphere(2.0, 24).translate([x0, y0, FOOT + .3]) ^ bx(-20, 20, -20, 60, FOOT - .3, 20), 'steel'))
    # the collar: three facets a side, a slit in the middle, bolts
    lo = FOOT - .4; out = [[(x, y + 1.2) for x, y in t] for t in ([(.45, 4.2), (5.0, 4.3), (5.6, 7.3), (.45, 6.8)], [(4.9, 4.3), (11.0, 8.2), (9.6, 10.4), (5.5, 7.3)], [(10.9, 8.1), (12.4, 13.6), (10.9, 14.4), (9.5, 10.4)])]; hi = [[-4.6, -4.5, -4.0, -4.2], [-4.5, -3.8, -2.9, -4.0], [-3.8, -3.0, -1.8, -2.9]]
    for o, h, c in zip(out, hi, ('silver', 'silver', 'green')):
        Q.append((H([(x, y, lo) for x, y in o] + [(x, y, z) for (x, y), z in zip(o, h)] + [(x, y - .5, -5.4) for x, y in o[:2]], .14), c))
    Q.append((hull([(x, y, h) for x, y, h in ((1.6, 4.9, -5.5), (3.6, 4.9, -5.5), (3.6, 5.6, -4.8), (1.6, 5.6, -4.8), (1.6, 5.6, -5.8), (3.6, 5.6, -5.8))]), 'cut')); Q.append((cyl((8.4, 8.6, -5.5), (8.5, 8.8, -3.1), .8, n=20), 'steel'))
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
    w = two(uni(w)) + bx(-13.2, 13.2, 71.5, 77.4, 74.0, 90); w = w.simplify(.02); w.num_tri(); near_w = M.batch_boolean([w.translate((np.array(d) * .8).tolist()) for d in np.vstack([np.eye(3), -np.eye(3)])], CH.OP.Add).simplify(.05); near_w.num_tri(); still = grow(S + lay(sized(shell(5.9, 25.4))), .36);          # (the panel seams filled: nothing pokes into them)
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
