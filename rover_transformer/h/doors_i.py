"""The chest front of model I, rebuilt after the user's pictures of 2027-01-01.
1. The windshield is two doors on a slim frame. The frame (`pec`) tips forward with everything on it, as the whole windshield did. Each door (`wind_`) turns on a hinge at its outer edge, hidden behind its own border:
   closed in the truck (the halves meet in a hairline), 9 degrees open on the robot (a V with the middle forward), 95 degrees to reach the chamber. Thicker borders above and below; the lower one is cut away in the middle for the abs.
2. The slot the nose's arm swings through is filled: the arm wears a plug that lies flush between the doors, and the hood a cowl that fills the cut in their lower border.
3. The light bar and the front of the roof hatch are one cover (`lbar`) on the frame's upper edge. On the robot it turns back only as far as the frame has tipped, so it lies flat from the windshield to the neck. The rear strip of the hatch (`roof`) still folds back.
4. Behind the doors, where the head lay, is a chamber with a cradle for the core (`core`), a loose piece of our own design.
Runs at the end of front_i's work, before the clicks. Windshield coordinates: F.on(x, a, b): across, up the glass from its foot, out of it."""
import numpy as np
import model_h as mh
import arms_i as AR
import front_i as F
import leg_exact as L
from front_i import M, OpType, ev, put, names, bx, two, rod, swept, R3, HX, OPEN, on, hull, cyl, uni, C, clean, layers, plain

VK = .0875                                  # the halves lie in a V: the glass falls back by this much per mm to the side
s_ = lambda x: -VK * abs(x)
A0, A1, GAP = -3.6, 26.35, .28              # the doors' lower and upper edge; the gaps
CUT = ((15.4, A0), (13.3, .6))              # the cut for the abs: half its width at the lower edge, and at its top
DX, DB = 38.7, -3.95                        # the doors' hinge (X, out of the glass)
VEE, WIDE = 16.0, 95.0                      # a little open (the chest's V: with the glass's own 5 degrees the halves stand 21 degrees back from its keel), all open
BROW = lambda x: max(13.0 - .335 * abs(x), .3)          # the header's front, out of the glass: a V that the open doors stand under
KNF = ((7.3, 11.2), (17.3, 21.2))           # the frame's knuckles up the hinge; the door's are between and beside them
CAM = (230.0, 1.85)                         # the cam's direction on the closed door (0: inwards, 90: out of the glass, 180: outwards) and how far from the hinge its click sits
BA, BB = 28.4, -3.0                         # the cover's hinge (up, out of the glass)
EYES = ((20.5, 24.5), (30.0, 34.2))         # its eyes (X): over the side plates, which hold the header on both sides of each slot
DOWN = 53.0                                 # it turns back this far: what the frame tips and a little more, it falls to the neck
SPLIT = 90.0                                # here (Y) the hatch is parted: any longer and the cover's rear edge would sweep through the chin as it comes down
N = mh.NOSE
AXB = tuple(on(0, BA, BB)[1:])
verts_ = lambda q: np.asarray(q.to_mesh().vert_properties)[:, :3]
wedge = lambda poly, b0, b1: hull([on(x, a, s_(x) + b) for x, a in poly for b in (b0, b1)])          # a plate that follows the V
mir = lambda q: q.mirror([1, 0, 0])
turn = lambda q, a: q.transform(AR.about(on(DX, 0, DB), (0, *F.U), a))          # door A, opened by a


def up(x, a, b):
    """windshield coordinates -> where it stands on the robot (chest's frame)"""
    p = R3(HX, OPEN) @ np.array([*on(x, a, b), 1]); return tuple(p[:3])


def door(old):
    """side A"""
    keep = wedge([(.14, -1), (41, -1), (41, A1), (.14, A1)], -2.05, 5); mid = wedge([(-1, -2), (4.75, -2), (4.75, 27), (-1, 27)], -4, 5); P = [(ev(q ^ keep) - mid, c) for q, c in old]; P = [(q, c) for q, c in P if not q.is_empty()]
    # borders: the one in the middle, the outer one over the hinge, the deep lower one with the cut for the abs
    Q = [(wedge([(.14, .6), (4.8, .6), (4.8, A1), (.14, A1)], -2.05, .55), 'orange'), 
         (wedge([(35.9, 1.5), (37.2, 2.0), (40.2, 3.4), (40.2, A1 - .8), (39.6, A1), (35.9, A1)], -2.05, 2.2), 'orange')]
    low = [(CUT[0][0], A0), (32.6, A0), (36.0, -.8), (38.6, 1.9), (40.2, 3.4), (40.2, 5.0), (CUT[1][0] - .4, 1.9), (CUT[1][0], .6)]          # (its outer corner rises: the chest turns over the cab's lower doors)
    slab = lambda P, b0: hull([on(x, a, s_(x) + b) for x, a, b in P] + [on(x, a, s_(x) + b0) for x, a, _ in P])          # a facet: its front is not level
    Q += [(wedge(low, -2.05, .7), 'orange'), (slab([(CUT[0][0] + .6, A0 + .5, 2.0), (32.4, A0 + .5, 2.3), (35.6, -.5, 2.1), (35.3, 1.5, .7), (CUT[1][0] + .8, 1.5, .7), (CUT[1][0] + 1.2, .4, 1.0)], .3), 'orange')]          # the lower border leans back towards the glass
    Q += [(slab([(CUT[0][0] + 2.0, A0 + .9, 2.7), (CUT[0][0] + 7.5, A0 + .9, 2.75), (CUT[0][0] + 5.6, 2.1, 1.5), (CUT[1][0] + 2.0, 2.1, 1.5)], .3), 'green'), (slab([(26.6, A0 + .9, 2.8), (31.6, A0 + .9, 2.8), (33.6, .9, 1.7), (28.8, .9, 1.7)], .3), 'green'), (wedge([(24.2, -2.1), (25.6, -2.1), (26.9, .6), (25.5, .6)], 1.0, 4), 'cut')]
    Q += [(slab([(4.0, A1, 1.9), (36.5, A1, 1.9), (36.5, A1 - 2.4, .5), (4.0, A1 - 2.4, .5)], -.6), 'orange')]          # the upper border, sloped the other way
    for c_, t_ in (((4.6, 2.9), ((11.5, 2.9), (4.6, 7.4))), ((36.1, A1 - 2.0), ((29.2, A1 - 2.0), (36.1, A1 - 6.5))), ((4.6, A1 - 2.0), ((7.6, A1 - 2.0), (4.6, A1 - 5.0))), ((36.1, 2.9), ((32.6, 2.9), (36.1, 6.4)))):          # the window's corners are cut straight, two of them deeper
        Q.append((wedge([c_, *t_], -2.05, .5), 'orange'))
    Q += [(slab([(.5, 2.2, .9), (4.4, 2.2, .5), (4.4, A1 - 1.2, .5), (.5, A1 - 1.2, .9), (2.0, 4.0, 1.9), (2.0, A1 - 2.6, 1.9)], -.4), 'orange')]          # an edge up the middle border: the chest's keel
    # a lip behind the seam in the middle; the dark lining inside
    V = layers(Q); W = ev(uni(q for q, _ in V)); P = [(ev(q - W), c) for q, c in P]; P = [(q, c) for q, c in P if not q.is_empty()] + list(V)
    return AR.tint(P, wedge([(.1, -5), (41, -5), (41, 28), (.1, 28)], -2.1, -1.55), 'dark', ('orange',))


def light_bar():
    """the light bar: four flat lamps, and between them a raised block in flat planes"""
    P = F.bar_shape()[:1]
    for x in (20.4, 31.2):
        w = 4.3; P.append((mh.rnd(hull([on(x + k * w, a, b) for k in (1, -1) for a, b in ((31.7, -1.2), (31.7, .75), (32.5, 1.25), (36.2, 1.25), (38.0, -.3), (38.0, -1.5))] + [(x + k * (w - .5), 75.6, 85.0) for k in (1, -1)]), .3), 'black'))
        P.append((hull([on(x + k * 3.4, a, b) for k in (1, -1) for a, b in ((33.0, .5), (33.2, 1.5), (35.6, 1.5), (35.8, .5))]), 'amber')); P.append((bx(x - .16, x + .16, 60, 80, 78, 90) ^ hull([on(x + k, a, b) for k in (1, -1) for a in (32.6, 36.2) for b in (1.2, 3)]), 'cut'))
    P.append((hull([on(0, 31.2, 1.6), on(11.5, 31.2, .9), on(13.6, 33.0, -.6), on(0, 34.0, 2.9), on(8.5, 34.0, 2.5)] + [(0, 77.9, 88.6), (8.0, 77.9, 88.4), (12.6, 77.9, 85.2), (0, 77.9, 83), (12.6, 77.9, 83), on(0, 31.2, -2), on(13.6, 31.2, -2)]), 'orange'))
    P.append((hull([on(x, a, b) for x, a, b in ((2.2, 34.8, 2.2), (7.4, 34.8, 2.0), (6.6, 37.6, 1.6), (2.2, 37.6, 1.8), (2.2, 34.8, 4.2), (7.4, 34.8, 4.2), (6.6, 37.6, 4.2), (2.2, 37.6, 4.2))]), 'cut')); return P


def hinge_parts():
    """-> (the frame's knuckles with their pins, the door's pocket for them, the door's knuckles, the frame's room for those)"""
    ax = lambda r, a, b: cyl(on(DX, a, DB), on(DX, b, DB), r, n=32); fr = []; pk = []; dr = []; rm = []; ends = [(1.2, KNF[0][0]), (KNF[0][1], KNF[1][0]), (KNF[1][1], 25.2)]
    for a, b in KNF:
        fr.append(ax(1.25, a, b)); fr.append(hull([on(x, t, z) for t in (a, b) for x, z in ((DX - .6, DB - 1.1), (DX + 1.0, DB - .7), (36.4, -5.9), (38.0, -6.6), (36.4, -7.2), (36.2, -4.2))])); pk.append(ax(1.6, a - .3, b + .3)); pk.append(hull([on(x, t, z) for t in (a - .3, b + .3) for x, z in ((DX + 1.6, DB), (DX + 1.6, -9), (34.5, -9), (34.5, DB - .9), (DX - 1.6, DB))]))
    for a, b in ends:
        dr.append(ax(1.25, a + .3, b - .3)); rm.append(ax(1.6, a, b))
    a, b = KNF[0][1] + .3, KNF[1][0] - .3; rim = lambda r, g, ph: [on(min(DX - r * np.cos(np.radians(f)), 40.35 + 9 * (ph > 0) + g), t, DB + r * np.sin(np.radians(f))) for f in (CAM[0] - 17 + ph, CAM[0] + ph, CAM[0] + 17 + ph) for t in (a - g, b + g)]          # a cam on the door's middle knuckle: it clicks against the frame when the door is all the way open
    cam = lambda g, ph: M.hull(ax(1.25 + g, a - g, b + g) + hull(rim(CAM[1] + .5 + g, g, ph))); dr.append(cam(0, 0)); rm += [cam(.3, v) for v in range(0, int(WIDE) + 1, 5)]
    pin = [ax(.75, KNF[0][0] - 1.3, KNF[0][1] + 1.3), ax(.75, KNF[1][0] - 1.3, KNF[1][1] + 1.3)]; bore = [ax(1.03, KNF[0][0] - 1.6, KNF[0][1] + 1.6), ax(1.03, KNF[1][0] - 1.6, KNF[1][1] + 1.6)]
    return fr + pin, pk, dr, rm, bore


def core():
    """our own core: a cut crystal in a ring of three clamps, a handle on either side. Drawn standing, its middle in the origin, front to -Y"""
    import math
    r = 4.55; G = [(r * math.cos(t) * math.cos(p), r * math.sin(p), r * math.sin(t) * math.cos(p)) for p, n, o in ((-1.2, 5, .2), (-.66, 8, 0), (0, 10, .35), (.66, 8, .1), (1.2, 5, 0)) for t in [o + 2 * math.pi * k / n for k in range(n)]]
    P = [(hull(G) ^ bx(-9, 9, -9, 1.9, -9, 9), 'white')]; ring = hull([(rr * math.cos(t), y, rr * math.sin(t)) for rr, y in ((5.6, -3.3), (6.2, -2.5), (6.2, .8), (5.6, 1.9)) for t in [math.pi * k / 8 for k in range(16)]]) - cyl((0, -5, 0), (0, 5, 0), 4.3, n=12); P.append((ring, 'orange'))
    for k in range(3):
        a = math.pi / 2 + k * 2 * math.pi / 3; c, s = math.cos(a), math.sin(a); rot = lambda x, y, z: (x * c - z * s, y, x * s + z * c)
        P.append((hull([rot(*p) for x0, x1, w, y0, y1 in ((3.2, 5.5, .8, -4.2, -3.2), (4.4, 6.0, 1.2, -3.4, 1.9)) for p in ((x0, y0, -w), (x0, y0, w), (x1, y0, -w), (x1, y0, w), (x0 + .5, y1, -w), (x0 + .5, y1, w), (x1, y1, -w), (x1, y1, w))]), 'orange'))
    for s in (1, -1):
        h = lambda pts, y0=-3.2, y1=-.2: hull([(s * x, y, z) for x, z in pts for y in (y0, y1)])
        P += [(h([(2.0, 4.9), (8.5, 5.4), (8.5, 3.0), (4.6, 2.4)]), 'silver'), (h([(8.0, 5.4), (14.2, 4.2), (16.6, 2.2), (14.6, .6), (13.2, 1.8), (8.0, 3.0)]), 'silver'), (h([(2.0, -4.9), (8.5, -5.4), (8.5, -3.0), (4.6, -2.4)]), 'silver'), (h([(8.0, -5.4), (14.2, -4.2), (16.6, -2.2), (14.6, -.6), (13.2, -1.8), (8.0, -3.0)]), 'silver'),
              (h([(14.0, 3.4), (16.8, 2.0), (16.8, -2.0), (14.0, -3.4)]), 'silver'), (h([(14.8, 1.1), (16.0, 1.1), (16.0, .25), (14.8, .25)], -5, -2.6), 'cut'), (h([(14.8, -1.1), (16.0, -1.1), (16.0, -.25), (14.8, -.25)], -5, -2.6), 'cut'), (cyl((s * 5.0, 0, 0), (s * 7.0, 0, 0), 1.6, n=6), 'steelL')]
    return P


CORE = (20.45, -7.5)                        # its middle on the frame (up, out of the glass): the crystal stands right behind the doors
PARK = (0.0, -45.0, 6.2)                    # until then it stands on the table in front of the truck


def apply(m):
    import kin
    pec, lb, rf, ch, sp = (m.parts[n] for n in ('pec', 'lbar', 'roof', 'chest', 'spine')); J = names(pec.pieces); old = [(q, c) for q, c in J]; half = bx(0, 60, 0, 200, 0, 200)
    # ---- doors
    Dp = door([(ev(q ^ half), 'orange' if c == 'black' and q.bounding_box()[3] < 2.6 else c) for q, c in old if not (q ^ half).is_empty()]); fr, pk, dr, rm, bore = hinge_parts()
    # ---- what turns with the nose: the arm with its plug, the hood's cowl
    arm = [(hull([on(x, a, b) for x in (-2.3, 2.3) for a, b in ((.9, -3.6), (.9, .5), (14.6, .5), (14.6, -1.8), (11.0, -4.5))]) - rod(2.75, N, -5, 5), 'orange'), (hull([on(x, a, b) for x in (-2.3, 2.3) for a, b in ((12.0, .5), (18.95, .5), (18.95, -.6), (18.0, -1.9), (12.0, -2.6))]), 'orange'), (hull([on(x, a, b) for x in (-1.5, 1.5) for a in (1.2, 18.2) for b in (.4, 1.0)]), 'orange')]
    near = wedge([(CUT[0][0] - .2, -9), (43, -9), (43, 2.5), (CUT[0][0] - .2, 2.5)], -2.4, 9); near = ev(near + mir(near)); lowb = wedge([(CUT[0][0] - .2, A0), (33, A0), (33, 2), (CUT[0][0] - 1.8, 2)], -2.05, 1.5); rise = two(ev(uni(swept(lowb, N, a, a + 14, 7, .3) for a in range(0, 84, 14)))); put(m, 'spine', cut=ev(near + rise), add=[(ev(q - sp.solid), c) for q, c in arm])
    z_ = m.parts['spine'].solid ^ bx(-2.7, 2.7, 40, 66, 56, 90); W = []
    for y0, y1 in ((40, 45), (45, 49), (49, 53), (53, 57), (57, 62)):
        W += [swept(M.hull(d), N, -90, 90, 7.5, .25) for d in (z_ ^ bx(-5, 5, y0, y1, 0, 100)).decompose() if d.volume() > .02]
    way = ev(uni(W))
    Dp = [(ev(q - way - uni(pk)), c) for q, c in Dp]; Dp = [(q, c) for q, c in Dp if not q.is_empty()] + [(ev(uni(dr) - uni(pk) - uni(bore)), 'dark')]; Dp = [(ev(q - uni(bore)), c) for q, c in Dp]
    far = (bx(30, 60, 20, 70, 40, 60.3)) - M.cylinder(30, 54.1, 54.1, 180).translate([0, 85.5, 35]); Dp = [(ev(q - far), c) for q, c in Dp]
    DS = uni(q for q, _ in Dp); DS.num_tri(); DS = max(DS.decompose(), key=lambda q: q.volume()); m.log['wind_'] = [round(d.volume(), 2) for d in uni(q for q, _ in Dp).decompose()][:6]
    swing = ev(uni(turn(M.hull(d), a) for a in np.arange(0, WIDE + 1, 5.0) for d in (DS ^ hull([on(x, a, b) for x in (33.0, 42) for a in (-6, 28) for b in (-9, 3)])).decompose())); swing = F.fat(plain(swing), .12)
    # ---- the frame
    thin = M.batch_boolean([DS.translate((np.array(v) * GAP).tolist()) for v in L.SPH[::3]] + [DS], OpType.Add); thin.num_tri(); flat_ = wedge([(-.1, -6), (43, -6), (43, A1 + GAP), (-.1, A1 + GAP)], -2.05 - GAP, 9)
    gone = ev(flat_ + hull([on(x, a, b) for x in (-1, 9.2) for a in (-6, A1 + GAP) for b in (-14, 9)]) + hull([on(x, a, b) for x in (-1, 36.2) for a in (20.5, 40) for b in (-14, -4.7)]) + hull([on(x, a, b) for x in (-1, 43) for a in (BA + 1.9, 40) for b in (-14, 9)]))
    Fp = [(ev(q ^ half) - gone, c) for q, c in old]; Fp = [(q, c) for q, c in Fp if not q.is_empty()]
    hd = hull([on(x, a, b) for x in (0, 39.6) for a, b in ((A1 + GAP, .3), (29.6, .3), (30.2, -.4), (30.2, -2.6), (29.7, -4.2), (28.6, -4.75), (A1 + GAP, -4.75))]); brow = hull([on(x, a, b) for x in (0, 38.6) for a, b in ((A1 + GAP, BROW(x)), (A1 + GAP + 1.5, BROW(x)), (30.3, max(BROW(x) - 4.2, .3)), (30.3, -2), (A1 + GAP, -2))])
    groove = [(hull([on(x, A1 + GAP + k, BROW(x) + b) for x in (7.0, 33.0) for k, b in ((1.9, -2.2), (2.5, -2.2), (1.9, 3), (2.5, 3))]), 'cut')]; rail = hull([on(x, a, s_(x) + b) for x in (22.0, 38.0) for a, b in ((.6, -2.05 - GAP), (8.4, -2.05 - GAP), (8.0, -4.6), (1.4, -4.6))]); post = hull([on(x, a, b) for x in (36.35, 38.0) for a, b in ((.6, -5.75), (29.0, -5.6), (29.0, -7.0), (22.0, -7.2), (7.0, -8.2), (1.4, -7.6))]) + hull([on(x, a, b) for x in (36.35, 38.0) for a, b in ((A1 + GAP, -3), (29.5, -3), (29.5, -7), (A1 + GAP, -7))])
    eye = lambda r, x0, x1: cyl(on(x0, BA, BB), on(x1, BA, BB), r, n=32); leg_ = lambda x0, x1, g=0.0: hull([on(x, a, b) for x in (x0 - g, x1 + g) for a, b in ((BA, BB - 1.6 - g), (BA, BB + 1.6 + g), (33.2, -.9 + g), (33.2, -5.2 - g))])
    slots = ev(uni([eye(1.95, a - .3, b + .3) for a, b in EYES] + [swept(leg_(a, b, 0), AXB, 0, -DOWN, 6.6, .3) for a, b in EYES])); pins = uni([eye(.8, a - 1.2, b + 1.2) for a, b in EYES])
    lg = uni(hull(np.vstack([verts_(rod(2.4, HX, *x, 32)), np.array([(a, y, z) for a in x for y, z in ((56.6, 60.4), (66.5, 60.4), (66.5, 64.5), (62.0, 66.0))])])) for x in ((14.0, 17.0), (23.0, 26.0))); lugway = ev(uni(F.fat(lg.transform(R3(HX, -a)[:3].tolist()), .3) for a in np.arange(0, OPEN + 1.5, 1.5))); lugway = plain(lugway); rail = ev(rail - lugway)
    ca, cb = CORE; side = [(18.3, 9.0), (22.0, 7.6), (34.5, 7.6), (34.5, A1 + .6), (21.5, A1 + .6), (18.3, 23.6), (18.3, 17.2), (21.0, 13.4)]; pl = hull([on(x, a, s_(x) + b) for x, a in ((18.3, 17.0), (18.3, A1 + .6), (36.5, A1 + .6), (36.5, 7.6), (26.0, 7.6)) for b in (-2.05 - GAP, -4.5)]); tab = hull([on(x, a, s_(x) + b) for x, a in ((15.6, 25.7), (15.6, A1 + .6), (20.5, A1 + .6), (20.5, 22.8)) for b in (-2.05 - GAP, -4.5)])
    grip = hull([on(x, a, b) for x in (17.1, 19.2) for a in (ca - 3.4, ca + 3.4) for b in (-4.6, cb - 2.4)]) + hull([on(x, a, b) for x in (13.9, 19.2) for a in (ca - 2.0, ca + 2.0) for b in (cb - .1, cb - 2.0)]) + hull([on(x, a, b) for x in (14.2, 19.2) for a in (ca - 5.9, ca - 4.5) for b in (-5.0, cb - 2.0)])
    clamp = [(pl, 'silver'), (tab, 'silver'), (grip, 'silver'), (hull([on(x, a, s_(x) + b) for x, a in ((24.5, 11.0), (22.6, 16.5), (24.2, 19.0), (30.5, 19.0), (30.5, 11.0)) for b in (-3.5, 2)]), 'cut'), (hull([on(x, a, s_(x) + b) for x, a in ((24.4, 10.9), (22.5, 16.5), (24.1, 19.1), (30.6, 19.1), (30.6, 10.9)) for b in (-4.1, -3.45)]), 'black')]
    clamp += [(hull([on(x, a + k, s_(x) + b) for x in (22.5, 32.5) for k in (0, .75) for b in (-2.9, 2)]), 'cut') for a in (21.2, 22.9, 24.6)] + [(cyl(on(33.2, 14.0, s_(33) - 4), on(33.2, 14.0, s_(33) - 2.15), 1.1, n=6), 'steelL')]; kb = M.sphere(.6, 20).translate(list(on(17.24, ca, cb + 1.7)))
    lugway = ev(lugway + rod(1.82, HX, 13, 27))          # and the axle's bore
    clamp = [(ev(q - lugway) if c != 'cut' else q, c) for q, c in clamp]; pl = ev(pl - lugway); tab = ev(tab - lugway); grip = ev(grip - lugway)
    Q = clamp + [(kb, 'steel'), (hd, 'orange'), (brow, 'orange'), *groove, (rail, 'dark'), (post, 'dark')] + [(q, 'steel') for q in fr]; X = ev(uni(q for q, _ in Q)); Fp = [(ev(q - X), c) for q, c in Fp] + [(ev(q), c) for q, c in layers(Q)]
    Fp = [(ev(q - slots - uni(rm) - (swing - uni(fr)) - thin), c) for q, c in Fp] + [(pins, 'steel')]; Fp = [(q, c) for q, c in Fp if not q.is_empty()]
    both = lambda P: [(q, c) for a, c in P for q in (a, mir(a))]
    # ---- the cover: the light bar with its lamps, and the front of the hatch
    bar = [(ev(q - hull([on(x, a, b) for x in (-50, 50) for a, b in ((20, -12), (20, 5), (30.85, 5), (30.85, -2.9), (29.2, -5.3), (29.2, -12))])), c) for q, c in both(light_bar())]; V, log = clean(bar); R_ = names(rf.pieces); front = bx(-30, 30, 0, SPLIT - .14, 0, 200)
    pan = lambda y0, y1, e, z0, z1: hull([(x, y, z) for x, y in ((e * 12.6, y0 + 1), (e * 11.6, y0), (-e * 11.6, y0), (-e * 12.6, y0 + 1), (-e * 12.6, y1 - 1), (-e * 11.6, y1), (e * 11.6, y1), (e * 12.6, y1 - 1)) for z in (z0, z1)])
    ridge = [(hull([(x, y, z) for x, y, z in ((e * 8.0, 77.9, 88.6), (-e * 8.0, 77.9, 88.6), (e * 12.6, 77.9, 86.0), (-e * 12.6, 77.9, 86.0), (e * 6.5, SPLIT - .3, 87.6), (-e * 6.5, SPLIT - .3, 87.6), (e * 11.0, SPLIT - .3, 86.0), (-e * 11.0, SPLIT - .3, 86.0))]), 'orange') for e in (1,)]
    hat = [(hull([(x, y, z) for x in (-13.17, 13.17) for y, z in ((78.3, 82.4), (78.3, F.ROOF), (SPLIT, F.ROOF), (SPLIT, 82.4))]) + bx(-17.3, 17.3, 78.3, SPLIT, F.ROOF - .95, F.ROOF), 'orange')]; hat = layers([(ev(q ^ front), c) for q, c in hat + ridge] + [(hull([(x, y, z) for x, y in ((-5.0, 80.5), (5.0, 80.5), (4.0, 87.6), (-4.0, 87.6)) for z in (87.3, 95)]), 'cut')]) + [(ev(bx(-13.17, 13.17, 77.6, 78.6, 82.6, 86.3) + bx(-17.3, 17.3, 77.6, 78.6, F.ROOF - .95, 86.3)), 'orange')]
    eyes_ = ev(two(uni([eye(1.65, a, b) + leg_(a, b) for a, b in EYES])) - two(uni([eye(1.1, a - 2, b + 2) for a, b in EYES]))); still = F.grow(m.parts['head'].solid + m.parts['neck'].solid, .36); still.num_tri()
    K = [(eyes_, 'orange')] + [(q - eyes_, c) for q, c in list(V) + hat]; K = [(ev(q - still - bx(-60, 60, 70, 100, 50, 82.0)), c) for q, c in K]; K = [(q, c) for q, c in K if not q.is_empty()]
    # on the robot its rear edge follows the collar
    T = R3(AXB, -DOWN); Rb = R3(HX, OPEN); P = kin.run(m); inv = np.linalg.inv; q = P[-1]; Nk = m.parts['neck'].solid.transform((inv(q['chest']) @ q['neck'])[:3].tolist()); back = inv(Rb @ T); col = F.fat(Nk.simplify(.04), .6).transform(back[:3].tolist()); col.num_tri(); hp = m.parts['head'].solid.transform((inv(q['chest']) @ q['head'])[:3].tolist()); m.ROBOT = Rb @ T
    K = [(ev(q - col), c) for q, c in K]; U_ = ev(uni(q for q, _ in K)); big = max(U_.decompose(), key=lambda a: a.volume()); m.log['cover'] = [round(d.volume(), 2) for d in U_.decompose()][:6]; K = [(ev(q ^ big), c) for q, c in K]; K = [(q, c) for q, c in K if not q.is_empty()]
    # ---- put them in
    flat = lambda P: [(plain(ev(q)), c) for q, c in P]; FP = both(flat(Fp)); K = flat(K); Dp = flat(Dp); DS = plain(DS); m.mats.pop('pec', None); m.mats.pop('lbar', None); put(m, 'pec', P=FP); put(m, 'lbar', P=K); put(m, 'roof', add=[(ev(pan(85, 94.6, 1, F.ROOF - 1.25, F.ROOF) - rf.solid), 'orange')]); put(m, 'roof', cut=bx(-30, 30, 0, SPLIT + .14, 0, 200))
    for sd, f in (('A', lambda a: a), ('B', mir)):
        m.add('wind_' + sd, 'pec', [(f(q), F.hd.mh_c(c)) for q, c in Dp], 'windshield door'); put(m, 'wind_' + sd, P=[(f(q), c) for q, c in Dp])
    # ---- the neighbours make room: everything on the frame tips over the cab's front as one piece
    tipping = []
    for q in [hd, brow, rail, post, pl, tab] + grip.decompose() + fr + dr:
        tipping += [plain(ev(swept(plain(M.hull(ev(q))), HX, 0, OPEN + .6, 6.0, .3)))]
    DL = (DS ^ hull([on(x, a, b) for x in (-1, 42) for a in (-6, 2.5) for b in (-9, 3)])) + (DS ^ hull([on(x, a, b) for x in (36.6, 42) for a in (-6, 28) for b in (-9, 3)]))
    tipping += [swept(M.hull(d), HX, 0, OPEN + .6, 6.0, .3) for x0, x1 in ((0, 12.5), (12.5, 20), (20, 30), (30, 42)) for d in (DL ^ bx(x0, x1, 0, 200, 0, 200)).decompose() if d.volume() > .05]; tip = ev(two(uni(tipping)))
    lug = two(uni(rod(2.4, HX, *x, 32) + hull([(a, y, z) for a in x for y, z in ((56.6, 60.4), (66.5, 60.4), (66.5, 64.5), (62.0, 66.0))]) for x in ((14.0, 17.0), (23.0, 26.0))) + rod(1.5, HX, 14, 26)); m.LUGS = lug
    under = hull([on(x, a, b) for x in (-5, 60) for a, b in ((A0 - .45, -5.9), (A0 - .45, 6), (9, 6), (9, -8.6), (.1, -8.6))])
    for n in ('fender_', 'crown_'):
        put(m, n + 'A', cut=ev(under ^ bx(-5, 60, 38, 60, 40, 90))); put(m, n + 'B', cut=ev(mir(under ^ bx(-5, 60, 38, 60, 40, 90))))
    # ---- the chamber and the cradle
    room = bx(-13.4, 13.4, 54, 82, 67.9, 90); cr = core()
    web = ev(uni(swept(M.hull(d), HX, 0, OPEN + .6, 6.0, .3) for x0, x1 in ((9, 13), (13, 17.2), (17.2, 20)) for a0, a1 in ((-2, 4), (4, 9), (9, 14), (14, 21)) for d in (m.parts['pec'].solid ^ hull([on(x, a, b) for x in (x0, x1) for a in (a0, a1) for b in (-14, 0)])).decompose() if d.volume() > .03)); web = two(web)
    put(m, 'chest', cut=ev(room + (tip - lug) + (way - rod(2.75, N, -20, 20))), tint=[(bx(-37.5, 37.5, 54, 78, 61, 82), 'dark', ('orange',))])
    place = clean(cr)[0]; dent = two(M.sphere(.73, 20).translate([17.24, -1.7, 0])); to = np.array(PARK); m.add('core', 'waist', [(ev((q - dent).translate(to.tolist())), C[c]) for q, c in place], 'core'); put(m, 'core', P=[(ev((q - dent).translate(to.tolist())), c) for q, c in place])
    m.CORE_GO = (inv(P[-1]['waist']) @ P[-1]['chest'] @ np.array([*up(0, *CORE), 1]))[:3] - to
    strokes(m); P = kin.run(m); q = P[-1]; W = ev(uni(DS.transform((inv(q['lamp_A']) @ q['wind_' + k])[:3].tolist()) if k == 'A' else mir(DS).transform((inv(q['lamp_A']) @ q['wind_B'])[:3].tolist()) for k in 'AB')); k_ = next(i for i, s in enumerate(m.strokes) if s[1].startswith('windshield:')) + 1
    nose_ = k_ - 1; nose_ = next(i for i, s in enumerate(m.strokes) if s[1].startswith('nose: the rear half')); path = [P[k_], q] + [kin.apply(m, P[nose_], m.strokes[nose_][2], t) for t in np.r_[np.linspace(.70, .86, 41), np.linspace(.88, 1, 7)]]
    rel = lambda a, b, p: (inv(p[a]) @ p[b])[:3].tolist(); cells = lambda q, xs: [M.hull(d) for x0, x1 in zip(xs, xs[1:]) for d in (q ^ bx(x0, x1, -50, 250, -50, 250)).decompose() if d.volume() > .05]; lowd = cells(DS ^ hull([on(x, a, b) for x in (12, 42) for a in (-6, 4) for b in (-9, 3)]), (12, 18, 24, 30, 42)); near = F.fat(plain(ev(uni(k.transform(rel('lamp_A', 'wind_A', p)) for p in path for k in lowd)).simplify(.03)), .25)
    for sd, f in (('A', lambda a: a), ('B', mir)):
        put(m, 'lamp_' + sd, cut=ev(f(near)))
    late = path[2:]; fin = cells(m.parts['spine'].solid ^ bx(-3, 3, 40, 70, 50, 80), (-3, 3)); put(m, 'grille', cut=ev(F.fat(plain(ev(uni(k.transform(rel('grille', 'spine', p)) for p in late for k in fin))), .25) ^ bx(-3.2, 3.2, -50, 250, -50, 250)))          # the grille's hinge passes the arm's plug
    hd_ = plain(ev(m.parts['head'].solid ^ bx(-14, 14, 60, 73, 70, 80))); put(m, 'pec', cut=F.fat(ev(uni(hd_.transform(R3(HX, a)[:3].tolist()) for a in (-3, -2, -1.5, -1, -.5, 0, .5, 1, 1.5, 2, 3))), .2))
    rim = cells(DS ^ hull([on(x, a, b) for x in (34, 42) for a in (-6, 28) for b in (-9, 3)]), (34, 37.5, 42)); T_ = (inv(P[k_]['chest']) @ P[k_]['pec'])[:3].tolist(); wall = F.fat(plain(ev(uni(turn(k, a).transform(T_) for a in np.arange(0, WIDE + 1, 9.5) for k in rim))), .3); wall = ev(wall + mir(wall)); put(m, 'chest', cut=wall)
    mid3 = {n: cells(m.parts[n].solid ^ bx(-3, 3, -50, 250, -50, 250), (-3, 3)) for n in ('hood', 'grille')}; g = F.fat(plain(ev(uni(k.transform(rel('spine', n, p)) for p in [q] + [kin.apply(m, P[nose_], m.strokes[nose_][2], t) for t in np.r_[np.linspace(.74, .96, 111), 1.0]] for n in mid3 for k in (m.parts[n].solid ^ bx(-3, 3, -50, 250, -50, 250)).decompose()))), .25)
    put(m, 'spine', cut=ev(g ^ bx(-3, 3, 41, 70, 50, 80))); edge = cells(m.parts['hood'].solid ^ bx(-40, 40, 24.5, 28, 56.8, 59.5), (-40, 40))
    put(m, 'spine', cut=F.fat(plain(ev(uni(k.transform(rel('spine', 'hood', kin.apply(m, P[nose_], m.strokes[nose_][2], t))) for t in np.linspace(.74, .92, 46) for k in edge))), .15))          # the hood's rear edge comes round close to the arm
    side = ev(m.parts['grille'].solid ^ (bx(12.5, 18, -50, 60, 0, 90) + bx(-18, -12.5, -50, 60, 0, 90))); put(m, 'waist', cut=F.fat(plain(ev(uni(side.transform(rel('waist', 'grille', kin.apply(m, P[nose_], m.strokes[nose_][2], t))) for t in np.linspace(.72, .97, 30)))), .2))


def strokes(m):
    S = []
    for ph, lab, mv in m.strokes:
        if any(q[1] == 'pec' for q in mv):
            S.append((ph, f'windshield: the frame tips {OPEN:.0f} degrees forward on its hinge until it clicks, and stands upright with both doors on it: the chest. The light bar and the front of the roof go with it and stand up over the head', mv))
        elif any(q[1] == 'lbar' for q in mv):
            S.append((ph, f'chest cover: the light bar with the front of the roof turns {DOWN:.0f} degrees back until it clicks. It lies flat from the windshield to the neck and closes the gap', [('rot', 'lbar', (0, *AXB), (1, 0, 0), -DOWN, None, True)]))
            S.append((ph, f'chest doors: pull the two halves of the windshield {VEE:.0f} degrees open until they click: the chest stands in a V', [('rot', 'wind_', on(DX, 0, DB), (0, *F.U), VEE, None, True)]))
        elif any(q[1] == 'roof' for q in mv):
            S.append((ph, 'roof: the rear strip of the hatch opens 180 degrees back on its hinge', mv))
        else:
            S.append((ph, lab, mv))
    g = m.CORE_GO; d_ = ('wind_', on(DX, 0, DB), (0, *F.U)); S += [('Chest', 'core (optional): open both doors all the way', [('rot', *d_, WIDE - VEE, None, True)]),
          ('Chest', 'core (optional): hold it in front of the open chest', [('slide', 'core', (0, float(g[1]) - 45.0, float(g[2])), None, None, None, False)]),
          ('Chest', 'core (optional): push it between the two side plates until it clicks: it sits right behind the doors', [('slide', 'core', (float(g[0]), 45.0, 0), None, None, None, False)]),
          ('Chest', 'core (optional): close the doors to the V', [('rot', *d_, VEE - WIDE, None, True)])]
    m.strokes = S
