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
from front_i import M, OpType, ev, put, names, bx, two, rod, swept, R3, HX, REST, on, hull, cyl, uni, C, clean, layers, plain

VK = .0875                                  # the halves lie in a V: the glass falls back by this much per mm to the side
s_ = lambda x: -VK * abs(x)
A0, A1, GAP = -3.6, 26.35, .28              # the doors' lower and upper edge; the gaps
CUT = ((15.4, A0), (13.3, .6))              # the cut for the abs: half its width at the lower edge, and at its top
DX, DB = 38.7, -3.95                        # the doors' hinge (X, out of the glass)
VEE, WIDE = 16.0, 95.0                      # a little open (the chest's V: with the glass's own 5 degrees the halves stand 21 degrees back from its keel), all open
SIDEX, SIDEA = (36.45, 37.85), 46.0          # the side sectors: where (X), how far round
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
    p = R3(HX, REST) @ np.array([*on(x, a, b), 1]); return tuple(p[:3])


def door(old):
    """side A. The face the user chose (2027-01-01: "keep it as before"), without the wipers"""
    keep = wedge([(.14, -1), (41, -1), (41, A1), (.14, A1)], -2.05, 5); mid = wedge([(-1, -2), (4.75, -2), (4.75, 27), (-1, 27)], -4, 5); wiper = lambda q, c: c == 'black' and q.volume() < 25 and q.bounding_box()[0] > 9 and q.bounding_box()[3] < 28.5; rest = [(q, c) for q, c in old if c != 'glass' and not wiper(q, c)]; old = rest + [(ev(M.hull(ev(uni(q for q, c in old if c == 'glass'))) - uni(q for q, _ in rest)), 'glass')]; P = [(ev(q ^ keep) - mid, c) for q, c in old]; P = [(q, c) for q, c in P if not q.is_empty()]
    # borders: the one in the middle, the outer one over the hinge, the deep lower one with the cut for the abs
    Q = [(wedge([(.14, .6), (4.8, .6), (4.8, A1), (.14, A1)], -2.05, .55), 'orange'), 
         (wedge([(35.9, 1.5), (37.2, 2.0), (40.2, 3.4), (40.2, A1 - .8), (39.6, A1), (35.9, A1)], -2.05, 2.2), 'orange')]
    low = [(CUT[0][0], A0), (32.6, A0), (36.0, -.8), (38.6, 1.9), (CUT[1][0] - .4, 1.9), (CUT[1][0], .6)]          # (its outer corner rises: the chest turns over the cab's lower doors)
    Q.append((wedge([(36.0, -.8), (38.6, 1.9), (40.2, 3.4), (40.2, 5.0), (36.0, 2.0)], -2.05, .7), 'orange'))          # (that corner by itself: as one plate with the rest its edge ran up across the glass)
    slab = lambda P, b0: hull([on(x, a, s_(x) + b) for x, a, b in P] + [on(x, a, s_(x) + b0) for x, a, _ in P])          # a facet: its front is not level
    Q += [(wedge(low, -2.05, .7), 'orange'), (slab([(CUT[0][0] + .6, A0 + .5, 2.0), (32.4, A0 + .5, 2.3), (35.6, -.5, 2.1), (35.3, 1.5, .7), (CUT[1][0] + .8, 1.5, .7), (CUT[1][0] + 1.2, .4, 1.0)], .3), 'orange')]          # the lower border leans back towards the glass
    Q += [(slab([(CUT[0][0] + 2.0, A0 + .9, 2.7), (CUT[0][0] + 7.5, A0 + .9, 2.75), (CUT[0][0] + 5.6, 2.1, 1.5), (CUT[1][0] + 2.0, 2.1, 1.5)], .3), 'green'), (slab([(26.6, A0 + .9, 2.8), (31.6, A0 + .9, 2.8), (33.6, .9, 1.7), (28.8, .9, 1.7)], .3), 'green'), (wedge([(24.2, -2.1), (25.6, -2.1), (26.9, .6), (25.5, .6)], 1.0, 4), 'cut')]
    Q += [(slab([(4.0, A1, 1.9), (36.5, A1, 1.9), (36.5, A1 - 2.4, .5), (4.0, A1 - 2.4, .5)], -.6), 'orange')]          # the upper border, sloped the other way
    Q += [(slab([(.5, 2.2, .9), (4.4, 2.2, .5), (4.4, A1 - 1.2, .5), (.5, A1 - 1.2, .9), (2.0, 4.0, 1.9), (2.0, A1 - 2.6, 1.9)], -.4), 'orange')]          # an edge up the middle border: the chest's keel
    # the wiper: one slim black arm with a 16 mm blade, as it was before; its pivot sits on the outer green plate (user, 2027-01-01: "use the green bottom buttons", "similar as before")
    bar = lambda p, q, w, h: hull([on(x + i * w * n_[0], a + i * w * n_[1], s_(x) + b + k * h) for (x, a, b), n_ in ((p, (q[1] - p[1], p[0] - q[0])), (q, (q[1] - p[1], p[0] - q[0]))) for n_ in (np.array(n_) / np.hypot(*n_),) for i in (-.5, .5) for k in (0, 1)])
    Q += [(cyl(on(30.0, -.5, s_(30.0) + 1.2), on(30.0, -.5, s_(30.0) + 3.1), 1.35, n=24), 'black'), (bar((30.0, -.5, 2.0), (26.6, 2.6, 1.15), 1.2, .9), 'black'), (bar((26.6, 2.6, 1.15), (21.0, 7.9, .5), 1.05, .8), 'black'), (bar((27.8, 8.7, -.2), (11.8, 7.2, -.2), .95, .95), 'black'), (bar((23.0, 8.25, .3), (18.8, 7.85, .3), 1.3, .8), 'black')]
    # a lip behind the seam in the middle; the dark lining inside
    V = layers(Q); W = ev(uni(q for q, _ in V)); P = [(ev(q - W), c) for q, c in P]; P = [(q, c) for q, c in P if not q.is_empty()] + list(V)
    return AR.tint(P, wedge([(.1, -5), (41, -5), (41, 28), (.1, 28)], -2.1, -1.55), 'dark', ('orange',))


def light_bar():
    """the light bar: four flat lamps, its ends cut off at a slant; level with the roof, so the truck has no peak there"""
    P = F.bar_shape()[:1]; P.append((hull([on(x, a, b) for x, a in ((31.0, 37.4), (39.6, 31.0), (46, 31.0), (46, 46), (31.0, 46)) for b in (-4.5, 6)]) ^ bx(0, 60, 0, 77.4, 0, 120), 'cut'))
    for x in (17.6, 27.2):
        w = 4.1; P.append((mh.rnd(hull([on(x + k * w, a, b) for k in (1, -1) for a, b in ((31.7, -1.2), (31.7, .75), (32.5, 1.25), (36.2, 1.25), (38.0, -.3), (38.0, -1.5))] + [(x + k * (w - .5), 75.6, 85.0) for k in (1, -1)]), .3), 'black'))
        P.append((hull([on(x + k * 3.2, a, b) for k in (1, -1) for a, b in ((33.0, .5), (33.2, 1.5), (35.6, 1.5), (35.8, .5))]), 'amber')); P.append((bx(x - .16, x + .16, 60, 80, 78, 90) ^ hull([on(x + k, a, b) for k in (1, -1) for a in (32.6, 36.2) for b in (1.2, 3)]), 'cut'))
    P.append((hull([on(0, 31.4, 1.3), on(9.0, 31.4, 1.0), on(11.4, 33.4, .2), on(9.6, 37.2, .6), on(0, 37.6, .9)] + [on(x, a, -2.5) for x, a in ((0, 31.4), (11.4, 31.4), (11.4, 37.6), (0, 37.6))]), 'orange')); P.append((hull([on(x, a, b) for x, a in ((2.0, 33.0), (7.0, 33.0), (6.4, 35.6), (2.0, 35.6)) for b in (.55, 3)]), 'cut')); return P


AXT = (24.55, -2.95)                        # the hinge of the plate above the door: along its back (up, out of the glass)
TOPX = (3.4, 17.6)                          # how wide it is (further out the open door stands under the header by itself)
KNT = ((4.4, 8.0), (12.4, 16.0))            # its knuckles
LT = 1.4                                    # how thick it is


def plates(frame_b=.75):
    """the plate that folds out of each door: it slopes back from its upper edge to the frame's header (the chest's top). In the truck it lies folded flat behind the glass.
    -> its pieces folded (as in the truck), its turn, its hinge (point, axis), and what it needs cut out of the door"""
    out = {}; v3 = lambda q: np.array(q, float); up_, un = v3((0, *F.U)), v3((0, *F.NN))
    for kind, (a, b), X, KN, t in (('lid', AXT, TOPX, KNT, LT),):
        p0, p1 = v3(on(X[0], a, s_(X[0]) + b)), v3(on(X[1], a, s_(X[1]) + b)); d = (p1 - p0) / np.linalg.norm(p1 - p0); ua = up_ - (up_ @ d) * d; ua /= np.linalg.norm(ua); dn = np.cross(d, ua); dn = dn if dn @ un > 0 else -dn          # out of the glass
        at = lambda x, r0: p0 + (p1 - p0) * (x - X[0]) / (X[1] - X[0]); ax = lambda r0, x0, x1: cyl(tuple(at(x0, 0)), tuple(at(x1, 0)), r0, n=28)
        if kind == 'lid':
            # where it lies on the robot: a plane from .8 above its hinge to the header's front; both in the frame, the door turned open
            O = AR.about(on(DX, 0, DB), (0, *F.U), VEE); I = np.linalg.inv(np.vstack([O[:3], [0, 0, 0, 1]])); loc = lambda q: I[:3, :3] @ v3(q) + I[:3, 3]; R1 = loc(on(.9, 29.9, frame_b)); h = .8
            e = (R1 - p0) - ((R1 - p0) @ d) * d; rr = np.linalg.norm(e); c = np.sqrt(rr ** 2 - h ** 2); ea = e @ ua; eb = e @ dn; v = (c * np.array([eb, ea]) + h * np.array([-ea, eb]) * np.sign(-eb)) / rr ** 2 * 1.0          # in the plane (out, up)
            for sg in (1, -1):
                w_ = (c * np.array([eb, ea]) + sg * h * np.array([ea, -eb])) / rr ** 2; n_ = np.array([-w_[1], w_[0]]); n_ = n_ if n_[1] > 0 else -n_
                if abs(np.array([eb, ea]) @ n_ - h) < 1e-6:
                    v, n = w_, n_
            V3, N3 = v[0] * dn + v[1] * ua, n[0] * dn + n[1] * ua
            # its rear edge: where the plane meets the header's front
            fn = I[:3, :3] @ un; f0 = loc(on(0, 29.9, frame_b)); edge = lambda x: (lambda q: ((f0 - q) @ fn) / (V3 @ fn))(at(x, 0) + h * N3); pts = [(x, max(edge(x), .9)) for x in np.linspace(X[0], X[1], 9)]
            body = [(hull([at(x, 0) + h * N3 - k * N3 + s1 * V3 for x, s1 in [(x, .9) for x, _ in pts] + pts + [(.5, edge(.5))] for k in (0, t)]), 'orange')]          # (its inner corner reaches to the middle)
            body += [(hull([at(x, 0) + (h + k) * N3 + s1 * V3 for x, s1 in ((4.6, .55 * edge(4.6)), (4.6, .55 * edge(4.6) + .5), (14.0, .55 * edge(14.0)), (14.0, .55 * edge(14.0) + .5)) for k in (-.5, 1)]), 'cut')]
            target = -ua
        # turn it round its hinge, by way of the door's back, until it lies along it
        x2, y2 = V3 @ dn, V3 @ ua; a0 = np.degrees(np.arctan2(y2, x2)); a1 = np.degrees(np.arctan2(target @ ua, target @ dn)); turn_ = (a1 - a0) % 360; turn_ = turn_ if kind == 'lid' else turn_ - 360          # (out of the glass = 0, up = 90, behind = 180)
        axis = np.cross(dn, ua); G = AR.about(tuple(p0), tuple(axis), turn_); kn = [ax(1.75, x0, x1) for x0, x1 in KN]; fold = lambda q: ev(q.transform(G[:3].tolist()))
        own = [(KN[i][1] + .3, KN[i + 1][0] - .3) for i in range(len(KN) - 1)] + [(X[0] - .6, KN[0][0] - .3), (KN[-1][1] + .3, X[1] + .4)]; body += [(ax(2.06, x0 - .3, x1 + .3), 'cut') for x0, x1 in own]
        if kind == 'lid':
            body.append((ev(hull([on(x, q_, b_) for x in (-20, 60) for q_ in (20, 45) for b_ in (-14, .62)]).transform(I[:3].tolist())), 'cut'))          # it ends at the header's front
        body = layers(body + [(k, 'orange') for k in kn]); body = [(ev(q - ax(1.05, X[0] - 2, X[1] + 2)), c) for q, c in body]
        out[kind] = dict(P=[(fold(q), c) for q, c in body if not q.is_empty()], angle=-turn_, hinge=(tuple(map(float, p0)), tuple(map(float, axis))), knuckles=[ax(1.75, *k) for k in own], pin=ax(.75, X[0] - .5, X[1] + .3), room=ev(uni([ax(2.08, x0 - .3, x1 + .3) for x0, x1 in KN])), flat=lambda q: q)
    return out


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
    lugs_ = uni(rod(2.4, HX, *x, 32) + hull([(a, y, z) for a in x for y, z in ((56.6, 60.4), (66.5, 60.4), (66.5, 64.5), (62.0, 66.0))]) for x in ((14.0, 17.0), (23.0, 26.0)))
    Dp = [(ev(q - way - uni(pk)), c) for q, c in Dp]; Dp = [(q, c) for q, c in Dp if not q.is_empty()] + [(ev(uni(dr) - uni(pk) - uni(bore)), 'orange')]; Dp = [(ev(q - uni(bore)), c) for q, c in Dp]
    far = (bx(30, 60, 20, 70, 40, 60.3)) - M.cylinder(30, 54.1, 54.1, 180).translate([0, 85.5, 35]); Dp = [(ev(q - far), c) for q, c in Dp]
    PL = plates(); still0 = F.grow(m.parts['head'].solid + m.parts['neck'].solid, .36); ds0 = plain(ev(uni(q for q, _ in Dp)))
    headway = ev(uni(still0.transform(R3(HX, -a)[:3].tolist()) for a in np.arange(0, 17, 2.0)))
    for v in PL.values():          # what a plate would meet of its door once it is folded out, and of the head in the truck
        G = AR.about(*v['hinge'], v['angle']); gone_ = ev(F.fat(ds0, .28).transform(np.linalg.inv(np.vstack([G[:3], [0, 0, 0, 1]]))[:3].tolist())) + headway + way; v['P'] = [(ev(q - gone_), c) for q, c in v['P']]; big = max(ev(uni(q for q, _ in v['P'])).decompose(), key=lambda d: d.volume()); v['P'] = [(ev(q ^ big), c) for q, c in v['P']]; v['P'] = [(q, c) for q, c in v['P'] if not q.is_empty()]
    folded = ev(uni(q for v in PL.values() for q, _ in v['P'])); room_ = F.fat(plain(folded), .28); dk = ev(uni(k for v in PL.values() for k in v['knuckles']) - room_); pins_ = ev(uni(v['pin'] for v in PL.values()))
    Dp = [(ev(q - room_ - uni(v['room'] for v in PL.values())), c) for q, c in Dp]; Dp = [(q, c) for q, c in Dp if not q.is_empty()] + [(ev(dk - way), 'orange'), (pins_, 'steel')]; hidden = F.fat(plain(ev(folded + dk + pins_)), .3)          # the plates that fold out of the doors
    Dp = [(ev(q - headway - F.fat(plain(ev(lugs_)), .3)), c) for q, c in Dp]; DS = uni(q for q, _ in Dp); DS.num_tri(); DS = max(DS.decompose(), key=lambda q: q.volume()); m.log['wind_'] = [round(d.volume(), 2) for d in uni(q for q, _ in Dp).decompose()][:6]
    put(m, 'spine', cut=two(swept(M.hull(DS ^ hull([on(x, a, b) for x in (11.4, 17.0) for a in (-4, 3.4) for b in (-9, 6)])), N, 0, 98, 7, .3)))
    swing = ev(uni(turn(M.hull(d), a) for a in np.arange(0, WIDE + 1, 5.0) for d in (DS ^ hull([on(x, a, b) for x in (33.0, 42) for a in (-6, 28) for b in (-9, 3)])).decompose())); swing = F.fat(plain(swing), .12)
    # ---- the frame
    thin = M.batch_boolean([DS.translate((np.array(v) * GAP).tolist()) for v in L.SPH[::3]] + [DS], OpType.Add); thin.num_tri(); flat_ = wedge([(-.1, -6), (43, -6), (43, A1 + GAP), (-.1, A1 + GAP)], -2.05 - GAP, 9)
    gone = ev(flat_ + hull([on(x, a, b) for x in (-1, 9.2) for a in (-6, A1 + GAP) for b in (-14, 9)]) + hull([on(x, a, b) for x in (-1, 36.2) for a in (20.5, 40) for b in (-14, -4.7)]) + hull([on(x, a, b) for x in (-1, 43) for a in (BA + 1.9, 40) for b in (-14, 9)]))
    Fp = [(ev(q ^ half) - gone, c) for q, c in old]; Fp = [(q, c) for q, c in Fp if not q.is_empty()]
    hd = hull([on(x, a, b) for x in (0, 39.6) for a, b in ((A1 + GAP, .3), (27.4, .3), (27.4, -4.75), (A1 + GAP, -4.75))] + [on(x, a, b) for x in (0, 36.4) for a, b in ((29.6, .3), (30.2, -.4), (30.2, -2.6), (29.7, -4.2), (28.6, -4.75))]); groove = [(hull([on(x, a, b) for x in (4.0, 34.0) for a in (28.5, 29.0) for b in (-.3, 2)]), 'cut')]; rail = hull([on(x, a, s_(x) + b) for x in (22.0, 38.0) for a, b in ((.6, -5.6), (8.4, -5.6), (8.0, -7.9), (1.4, -7.9))]); post = hull([on(x, a, b) for x in (36.35, 38.0) for a, b in ((.6, -5.75), (29.0, -5.6), (29.0, -7.0), (22.0, -7.2), (7.0, -8.2), (1.4, -7.6))]) + hull([on(x, a, b) for x in (36.35, 38.0) for a, b in ((A1 + GAP, -3), (29.5, -3), (29.5, -7), (A1 + GAP, -7))])
    eye = lambda r, x0, x1: cyl(on(x0, BA, BB), on(x1, BA, BB), r, n=32); leg_ = lambda x0, x1, g=0.0: hull([on(x, a, b) for x in (x0 - g, x1 + g) for a, b in ((BA, BB - 1.6 - g), (BA, BB + 1.6 + g), (33.2, -.9 + g), (33.2, -5.2 - g))])
    slots = ev(uni([eye(1.95, a - .3, b + .3) for a, b in EYES] + [swept(leg_(a, b, 0), AXB, 0, -DOWN, 6.6, .3) for a, b in EYES])); pins = uni([eye(.8, a - 1.2, b + 1.2) for a, b in EYES])
    lg = uni(hull(np.vstack([verts_(rod(2.4, HX, *x, 32)), np.array([(a, y, z) for a in x for y, z in ((56.6, 60.4), (66.5, 60.4), (66.5, 64.5), (62.0, 66.0))])])) for x in ((14.0, 17.0), (23.0, 26.0))); lugway = ev(uni(F.fat(lg.transform(R3(HX, -a)[:3].tolist()), .3) for a in np.arange(0, REST + 1.5, 1.5))); lugway = plain(lugway); rail = ev(rail - lugway)
    ca, cb = CORE; side = [(18.3, 9.0), (22.0, 7.6), (34.5, 7.6), (34.5, A1 + .6), (21.5, A1 + .6), (18.3, 23.6), (18.3, 17.2), (21.0, 13.4)]; pl = hull([on(x, a, s_(x) + b) for x, a in ((18.3, 17.0), (18.3, A1 + .6), (36.5, A1 + .6), (36.5, 7.6), (26.0, 7.6)) for b in (-4.3, -6.4)]); tab = hull([on(x, a, s_(x) + b) for x, a in ((15.6, 25.7), (15.6, A1 + .6), (20.5, A1 + .6), (20.5, 22.8)) for b in (-4.3, -6.4)])
    grip = hull([on(x, a, b) for x in (17.1, 19.2) for a in (ca - 3.4, ca + 3.4) for b in (-4.6, cb - 2.4)]) + hull([on(x, a, b) for x in (13.9, 19.2) for a in (ca - 2.0, ca + 2.0) for b in (cb - .1, cb - 2.0)]) + hull([on(x, a, b) for x in (14.2, 19.2) for a in (ca - 5.9, ca - 4.5) for b in (-5.0, cb - 2.0)])
    clamp = [(pl, 'silver'), (tab, 'silver'), (grip, 'silver'), (hull([on(x, a, s_(x) + b) for x, a in ((24.5, 11.0), (22.6, 16.5), (24.2, 19.0), (30.5, 19.0), (30.5, 11.0)) for b in (-5.4, 2)]), 'cut'), (hull([on(x, a, s_(x) + b) for x, a in ((24.4, 10.9), (22.5, 16.5), (24.1, 19.1), (30.6, 19.1), (30.6, 10.9)) for b in (-6.0, -5.35)]), 'black')]
    clamp += [(hull([on(x, a + k, s_(x) + b) for x in (22.5, 32.5) for k in (0, .75) for b in (-4.9, 2)]), 'cut') for a in (21.2, 22.9, 24.6)] + [(cyl(on(33.2, 14.0, s_(33) - 6), on(33.2, 14.0, s_(33) - 4.0), 1.1, n=6), 'steelL')]; kb = M.sphere(.6, 20).translate(list(on(17.24, ca, cb + 1.7)))
    ha = (np.array(HX) - np.array(F.F0)) @ np.array(F.U); hb = (np.array(HX) - np.array(F.F0)) @ np.array(F.NN); arc = lambda R_, a0, a1, n=9: [(ha + R_ * np.cos(np.radians(t)), hb - R_ * np.sin(np.radians(t))) for t in np.linspace(a0, a1, n)]
    sector = lambda g: hull([on(x, a, b) for x in (SIDEX[0] - g, SIDEX[1] + g) for a, b in [(ha + 1.5, hb + g), (ha + 1.5, hb - 2.5 - g)] + arc(18.1 + g, -2 - g, SIDEA + g)]); flank = sector(0)          # on the frame's outer ends: a plate in the shape of a sector round the frame's hinge. In the truck it hides in the cab's pillar, on the robot it closes the chest's side
    fl = [(flank, 'orange'), (hull([on(x, a, b) for x in (SIDEX[1] - .4, 45) for a, b in arc(15.6, 6, SIDEA - 8, 5) + arc(15.0, 6, SIDEA - 8, 5)]), 'cut')]
    lugway = ev(lugway + rod(1.82, HX, 13, 27))          # and the axle's bore
    clamp = [(ev(q - lugway) if c != 'cut' else q, c) for q, c in clamp]; pl = ev(pl - lugway); tab = ev(tab - lugway); grip = ev(grip - lugway)
    Q = clamp + [(kb, 'steel'), (hd, 'orange'), *groove, *fl, (rail, 'dark'), (post, 'dark')] + [(q, 'steel') for q in fr]; X = ev(uni(q for q, _ in Q)); Fp = [(ev(q - X), c) for q, c in Fp] + [(ev(q), c) for q, c in layers(Q)]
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
    T = R3(AXB, -DOWN); Rb = R3(HX, REST); P = kin.run(m); inv = np.linalg.inv; q = P[-1]; Nk = m.parts['neck'].solid.transform((inv(q['chest']) @ q['neck'])[:3].tolist()); back = inv(Rb @ T)
    lie = plain(ev(ev(uni(q for q, _ in K)) ^ bx(-16, 16, 70, 100, 60, 120))); room_ = F.fat(plain(ev(uni(lie.transform((Rb @ R3(AXB, -DOWN + a))[:3].tolist()) for a in (0, 2, 4, 7, 10, 14)))), .35); tr = (inv(q['neck']) @ q['chest'])[:3].tolist(); v0 = m.parts['neck'].solid.volume(); put(m, 'neck', cut=plain(ev(room_ ^ bx(-16, 16, 60, 94.0, 75, 100))).transform(tr)); m.log['neck notch'] = round(v0 - m.parts['neck'].solid.volume(), 1); Nk = m.parts['neck'].solid.transform((inv(q['chest']) @ q['neck'])[:3].tolist())          # the neck's front gives way to the cover
    col = F.fat(Nk.simplify(.04), .6).transform(back[:3].tolist()); col.num_tri(); hp = m.parts['head'].solid.transform((inv(q['chest']) @ q['head'])[:3].tolist()); m.ROBOT = Rb @ T
    meet = F.fat(plain(ev(two(hd + post))), .28).transform(R3(AXB, DOWN)[:3].tolist()); K = [(ev(q - col - (meet - two(uni(hull([on(x, a, b) for x in (e0 - .4, e1 + .4) for a in (24, 40) for b in (-9, 9)]) for e0, e1 in EYES)))), c) for q, c in K]; U_ = ev(uni(q for q, _ in K)); big = max(U_.decompose(), key=lambda a: a.volume()); m.log['cover'] = [round(d.volume(), 2) for d in U_.decompose()][:6]; K = [(ev(q ^ big), c) for q, c in K]; K = [(q, c) for q, c in K if not q.is_empty()]
    # ---- put them in
    Fp = [(ev(q - hidden), c) for q, c in Fp]; Fp = [(q, c) for q, c in Fp if not q.is_empty()]
    flat = lambda P: [(plain(ev(q)), c) for q, c in P]; FP = both(flat(Fp)); K = flat(K); Dp = flat(Dp); DS = plain(DS); m.mats.pop('pec', None); m.mats.pop('lbar', None); put(m, 'pec', P=FP); put(m, 'lbar', P=K); put(m, 'roof', add=[(ev(pan(85, 94.6, 1, F.ROOF - 1.25, F.ROOF) - rf.solid), 'orange')]); put(m, 'roof', cut=bx(-30, 30, 0, SPLIT + .14, 0, 200))
    for sd, f in (('A', lambda a: a), ('B', mir)):
        m.add('wind_' + sd, 'pec', [(f(q), F.hd.mh_c(c)) for q, c in Dp], 'windshield door'); put(m, 'wind_' + sd, P=[(f(q), c) for q, c in Dp])
        for kind, what in (('lid', 'plate above the door'),):
            Z = flat(PL[kind]['P']); m.add(f'{kind}_{sd}', 'wind_' + sd, [(f(q), F.hd.mh_c(c)) for q, c in Z], what); put(m, f'{kind}_{sd}', P=[(f(q), c) for q, c in Z])
    # ---- the neighbours make room: everything on the frame tips over the cab's front as one piece
    tipping = []
    for q in [hd, rail, post, pl, tab, flank] + grip.decompose() + fr + dr:
        tipping += [plain(ev(swept(plain(M.hull(ev(q))), HX, 0, REST + .6, 6.0, .3)))]
    tipping += [plain(ev(swept(plain(M.hull(ev(uni(q for q, _ in v['P'])))), HX, 0, REST + .6, 6.0, .3))) for v in PL.values()]
    DL = (DS ^ hull([on(x, a, b) for x in (-1, 42) for a in (-6, 2.5) for b in (-9, 3)])) + (DS ^ hull([on(x, a, b) for x in (36.6, 42) for a in (-6, 28) for b in (-9, 3)]))
    tipping += [swept(M.hull(d), HX, 0, REST + .6, 6.0, .3) for x0, x1 in ((0, 12.5), (12.5, 20), (20, 30), (30, 42)) for d in (DL ^ bx(x0, x1, 0, 200, 0, 200)).decompose() if d.volume() > .05]; tip = ev(two(uni(tipping)))
    lug = two(uni(rod(2.4, HX, *x, 32) + hull([(a, y, z) for a in x for y, z in ((56.6, 60.4), (66.5, 60.4), (66.5, 64.5), (62.0, 66.0))]) for x in ((14.0, 17.0), (23.0, 26.0))) + rod(1.5, HX, 14, 26)); m.LUGS = lug
    under = hull([on(x, a, b) for x in (-5, 60) for a, b in ((A0 - .8, -9.0), (A0 - .8, 6), (9, 6), (9, -9.6), (.1, -9.6))])
    for n in ('fender_', 'crown_'):
        put(m, n + 'A', cut=ev(under ^ bx(-5, 60, 38, 60, 40, 90))); put(m, n + 'B', cut=ev(mir(under ^ bx(-5, 60, 38, 60, 40, 90))))
    # ---- the chamber and the cradle
    room = bx(-13.4, 13.4, 54, 82, 67.9, 90); cr = core()
    web = ev(uni(swept(M.hull(d), HX, 0, REST + .6, 6.0, .3) for x0, x1 in ((9, 13), (13, 17.2), (17.2, 20)) for a0, a1 in ((-2, 4), (4, 9), (9, 14), (14, 21)) for d in (m.parts['pec'].solid ^ hull([on(x, a, b) for x in (x0, x1) for a in (a0, a1) for b in (-14, 0)])).decompose() if d.volume() > .03)); web = two(web)
    put(m, 'chest', cut=ev(room + (tip - lug) + (way - rod(2.75, N, -20, 20))), tint=[(bx(-37.5, 37.5, 54, 78, 61, 82), 'dark', ('orange',))])
    dz0, dz1 = 78.9, 80.55; deck = [(bx(17.5, 30.5, 78.4, 101.2, dz0, dz1), 'silver'), (bx(20.0, 28.0, 99.2, 101.2, 76.9, dz0 + .1), 'silver')] + [(hull([(x, y, z) for x, y in ((19.3, y0), (28.7, y0), (28.7, y0 + 1.1), (19.3, y0 + 1.1)) for z in (dz1 - .6, 90)]), 'cut') for y0 in (81.0, 83.4, 85.8, 88.2)] + [(bx(19.25, 28.75, y0 - .05, y0 + 1.15, dz1 - 1.0, dz1 - .58), 'black') for y0 in (81.0, 83.4, 85.8, 88.2)] + [(bx(18.3, 29.7, 79.2, 79.7, dz1 - .5, 90), 'cut')]
    way_ = bx(17.2, 30.8, 60, 101.6, dz0 - .3, dz1 + .3) + bx(19.7, 28.3, 86.3 - .3, 101.6, 76.6, dz0); rails = bx(15.2, 18.7, 79.0, 101.6, 77.0, dz0 - .3) + bx(29.4, 32.2, 79.0, 101.6, 77.0, dz0 - .3) + bx(15.2, 32.2, 84.0, 85.7, 76.9, dz0 - .3) + bx(15.0, 17.2, 79.0, 101.6, 77.0, 81.6) + bx(30.8, 32.4, 79.0, 101.6, 77.0, 81.6)
    put(m, 'chest', add=[(ev(two(rails) - ch.solid), 'dark')]); put(m, 'chest', cut=ev(two(way_)))
    for sd, f in (('A', lambda a: a), ('B', mir)):
        Z = [(ev(q), c) for q, c in layers(deck)]; m.add('deck_' + sd, 'chest', [(f(q), F.hd.mh_c(c)) for q, c in Z], 'sliding deck'); put(m, 'deck_' + sd, P=[(f(q), c) for q, c in Z])
    place = clean(cr)[0]; dent = two(M.sphere(.73, 20).translate([17.24, -1.7, 0])); to = np.array(PARK); m.add('core', 'waist', [(ev((q - dent).translate(to.tolist())), C[c]) for q, c in place], 'core'); put(m, 'core', P=[(ev((q - dent).translate(to.tolist())), c) for q, c in place])
    m.PLATES = {k: (v['hinge'][0], v['hinge'][1], float(v['angle'])) for k, v in PL.items()}; m.CORE_GO = (inv(P[-1]['waist']) @ P[-1]['chest'] @ np.array([*up(0, *CORE), 1]))[:3] - to
    strokes(m); P = kin.run(m); q = P[-1]; W = ev(uni(DS.transform((inv(q['lamp_A']) @ q['wind_' + k])[:3].tolist()) if k == 'A' else mir(DS).transform((inv(q['lamp_A']) @ q['wind_B'])[:3].tolist()) for k in 'AB')); k_ = next(i for i, s in enumerate(m.strokes) if s[1].startswith('windshield:')) + 1
    nose_ = k_ - 1; nose_ = next(i for i, s in enumerate(m.strokes) if s[1].startswith('nose: the rear half')); path = [P[k_], q] + [kin.apply(m, P[nose_], m.strokes[nose_][2], t) for t in np.r_[np.linspace(.70, .86, 41), np.linspace(.88, 1, 7)]]
    rel = lambda a, b, p: (inv(p[a]) @ p[b])[:3].tolist(); cells = lambda q, xs: [M.hull(d) for x0, x1 in zip(xs, xs[1:]) for d in (q ^ bx(x0, x1, -50, 250, -50, 250)).decompose() if d.volume() > .05]; lowd = cells(DS ^ hull([on(x, a, b) for x in (12, 42) for a in (-6, 4) for b in (-9, 3)]), (12, 18, 24, 30, 42)); near = F.fat(plain(ev(uni(k.transform(rel('lamp_A', 'wind_A', p)) for p in path for k in lowd)).simplify(.03)), .25)
    for sd, f in (('A', lambda a: a), ('B', mir)):
        put(m, 'lamp_' + sd, cut=ev(f(near)))
    gate = ev(uni(k_d.transform(rel('grille', 'wind_A', kin.apply(m, P[k_], [('rot', 'wind_', on(DX, 0, DB), (0, *F.U), a, None, True)], 1.0))) for k_d in lowd for a in (0, 3, 6, 10, 16, 24, 40))); gate = F.fat(plain(gate), .25); put(m, 'grille', cut=ev(gate + mir(gate)))          # the abs' upper corners give way to the doors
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
            S.append((ph, f'windshield: the frame tips {REST:.0f} degrees forward on its hinge until it clicks, and stands upright with both doors on it: the chest. The light bar and the front of the roof go with it and stand up over the head', mv))
        elif any(q[1] == 'lbar' for q in mv):
            S.append((ph, f'chest cover: the light bar with the front of the roof turns {DOWN:.0f} degrees back until it clicks. It lies flat from the windshield to the neck and closes the gap', [('rot', 'lbar', (0, *AXB), (1, 0, 0), -DOWN, None, True)]))
            S.append((ph, 'chest decks: slide the two silver plates 13 mm forward out from under the roof: they close the wells behind the lamps', [('slide', 'deck_', (0, -13.0, 0), None, None, None, True)]))
            S.append((ph, 'chest doors: open the two halves of the windshield all the way until they click', [('rot', 'wind_', on(DX, 0, DB), (0, *F.U), WIDE, None, True)]))
            S.append((ph, 'chest plates: fold the plate out of the back of each door until it clicks: it closes the gap above the door', [('rot', 'lid_', *m.PLATES['lid'], None, True)]))
            S.append((ph, 'core: take it', [('core',)]))
            S.append((ph, f'chest doors: close them until they click, {VEE:.0f} degrees open: the chest stands in a V', [('rot', 'wind_', on(DX, 0, DB), (0, *F.U), VEE - WIDE, None, True)]))
        elif any(q[1] == 'roof' for q in mv):
            S.append((ph, 'roof: the rear strip of the hatch opens 180 degrees back on its hinge', mv))
        else:
            S.append((ph, lab, mv))
    g = m.CORE_GO; k = next(i for i, x in enumerate(S) if x[1] == 'core: take it'); S[k:k + 1] = [('Chest', 'core (optional): hold it in front of the open chest', [('slide', 'core', (0, float(g[1]) - 45.0, float(g[2])), None, None, None, False)]),
          ('Chest', 'core (optional): push it between the two side plates until it clicks: it sits right behind the doors', [('slide', 'core', (float(g[0]), 45.0, 0), None, None, None, False)])]
    m.strokes = S
