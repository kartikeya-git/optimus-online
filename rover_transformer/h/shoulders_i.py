"""The shoulders of model I after the user's picture: a tall narrow block with a flat plate and louvres under it, the wheel free beside it, a cap and two bent exhaust ends on top.
The hood's side has two layers. Its inner half is a skin that stays on the shoulder: it is the block's front. Its outer half lies a step lower and belongs to the mudguard's top: with it, it slides
17 mm in under the skin, and nothing is left in front of the wheel or above it. No hinge, no seam but the step. (Before, the rear half was a part of its own that folded over the front half.)
Runs in front_i.apply, in the place of the old side panels. Truck frame, side A; on the robot -Y is up and +Z the front."""
import numpy as np
import arms_i as AR
import model_h as mh
from leg_exact import hull, cyl, uni
from manifold3d import Manifold as M

XS, TRAVEL, TONGUE = 33.0, 17.0, 31.6       # the step in the hood's side; the slide; the outer half reaches this far in under the skin
Y0, Y1 = 1.0, 48.8                          # front and rear edge of the hood's side
TI = lambda x, y: 52.6 + .113 * (y - Y0) - .04 * (x - 15.6)          # the skin's top
TO = lambda x, y: 49.4 + .075 * (y - Y0) - .03 * (x - XS)            # the outer half's top
TU = lambda y: TO(XS, y) + .34              # the skin's underside
CAPY = (10.25, 26.0)                        # the cap and the exhaust ends, where they hide in the truck (Y)
PX, PYS, PR_ = 44.0, (13.1, 17.45), 2.9    # the exhaust ends


def sides(m):
    import front_i as F
    from front_i import ev, put, names, clean, bx, two, C, FZ, WMID, UNDER
    mir = lambda q: q.mirror([1, 0, 0]); plan = lambda e: [(-1, -5), (WMID(0) + e, -5), (WMID(2) + e, 2), (WMID(24) + e, 24), (WMID(24) + e, 70), (-1, 70)]; Z1 = FZ - .1; XC = 47.4
    top = lambda pts, f, lo: hull([(x, y, f(x, y)) for x, y in pts] + [(x, y, lo(x, y) if callable(lo) else lo) for x, y in pts])
    mid = ev(hull([(x, y, z) for x, y in plan(.3) for z in (UNDER, 90)]) - (hull([(x, y, z) for x, y in plan(3) for z in (UNDER - 1, Z1 - .02)]) - hull([(x, y, z) for x, y in plan(-2.35) for z in (40, 90)]))); room = bx(12, XC + .28, -10, 9.3, 28.4, 47.12)
    pf = m.parts['fender_A']; old = names(pf.pieces); rail = bx(13.9, 47.6, 32.35, 37.9, 47.0, 48.76); above = ev(bx(3, 60, -6, 49.6, 47.05, 70) - rail)
    # --- the shoulder's front: the skin on a wall at its inner edge
    sk = [(15.6, Y0), (XS, Y0), (XS, Y1), (15.6, Y1)]; skin = top(sk, TI, lambda x, y: TU(y)); wall = hull([(x, y, z) for x, y in ((5.6, 9.6), (8.0, 9.0), (14.25, 9.0), (14.25, 35.0), (5.6, 35.0)) for z in (46.9, UNDER)]) + hull([(x, y, z) for x, y in ((5.6, 30.0), (14.25, 30.0), (14.25, 45.0), (10.5, 44.4), (5.6, 37.0)) for z in (47.7, UNDER)])          # (the shoulder link passes under its rear end)
    web = hull([(x, y, z) for y in (9.0, 48.4) for x in (13.4, 16.5) for z in (TU(y), min(TI(x, y), 55.35))])
    S = [(wall, 'orange'), (web, 'orange'), (skin, 'orange')]; on = lambda pts, a, b: top(pts, lambda x, y: TI(x, y) + b, lambda x, y: TI(x, y) + a)
    ch_ = lambda x0, x1, y0, y1, c: [(x0 + c, y0), (x1 - c, y0), (x1, y0 + c), (x1, y1 - c), (x1 - c, y1), (x0 + c, y1), (x0, y1 - c), (x0, y0 + c)]
    S += [(on(ch_(17.6, 32.2, 2.8, 27.6, 1.8), -.5, .05), 'cut'), (hull([(x, y, TI(x, y) + b) for e, b in ((0, -1.0), (0, .35), (.7, .85)) for x, y in ch_(18.0 + e, 31.8 - e, 3.2 + e, 27.2 - e, 1.6)]), 'orange')]          # the plate, in a groove of its own; a small slot near its top
    S += [(on(ch_(21.4, 28.4, 6.0, 9.2, .5), -.6, 2), 'cut'), (on(ch_(21.3, 28.5, 5.9, 9.3, .5), -1.1, -.5), 'silver')]
    S += [(on(ch_(15.0, 34.0, 28.7, 41.1, .1), -.5, 2), 'cut'), (hull([(x, y, TI(x, y) + b) for e, b in ((0, -1.4), (0, .3), (.5, .7)) for x, y in ((15.6, 29.2 + e), (XS, 29.2 + e), (XS, 40.6 - e), (15.6, 40.6 - e))]), 'silver')]          # the bright band across it
    for x in (20.8, 28.0):                                               # with two round lamps
        z = TI(x, 34.9); S += [(cyl((x, 34.9, z - .9), (x, 34.9, z + 3), 2.75, n=40), 'cut'), (cyl((x, 34.9, z - 1.3), (x, 34.9, z - .85), 2.8, n=40), 'black'), (mh.rnd(cyl((x, 34.9, z - 1.3), (x, 34.9, z + .75), 2.3, n=40), .25), 'steelL'), (cyl((x, 34.9, z + .35), (x, 34.9, z + 2), 1.5, n=32), 'cut'), (cyl((x, 34.9, z - .1), (x, 34.9, z + .4), 1.52, n=32), 'black')]
    S += [(cyl((x, y, UNDER - 1.2), (x, y, UNDER - .35), 1.5, n=6), 'silver') for x, y in ((9.6, 17.0), (9.6, 30.0))]
    # --- the front corner with the slatted side lens: one piece with the hood's outer half
    corner = hull([(x, y, z) for x, y in ((XC + .3, 1.5), (57.3, 12.6), (57.3, 22.5), (XC + .3, 22.5)) for z in (28.95, 45.4)] + [(XC + .3, 2.2, 47.05), (56.4, 13.2, 46.6), (56.4, 22.5, 46.6), (XC + .3, 22.5, 47.05)])
    d = np.array([57.3 - XC, 12.6 - 1.1]) / np.hypot(57.3 - XC, 12.6 - 1.1); nn = np.array([d[1], -d[0]]); m.CORNER = lens = lambda u0, u1, b0, b1, z0, z1: hull([(XC + d[0] * u + nn[0] * b, 1.1 + d[1] * u + nn[1] * b, z) for u in (u0, u1) for b in (b0, b1) for z in (z0, z1)])
    K = [(corner, 'orange'), (lens(-1, 14.2, -1.6, .5, 35.2, 46.1) ^ bx(XC + .3, 60, 0, 60, 0, 60), 'silver'), (lens(1.6, 13.0, -.5, 3, 36.6, 44.8), 'cut'), (lens(1.6, 13.0, -1.4, -.5, 36.6, 44.8), 'black')] + [(lens(1.6, 13.0, -1.4, .22, 37.0 + 1.62 * i, 37.95 + 1.62 * i), 'amber') for i in range(5)]
    K += [(hull([(x, y, z) for x, y in ((XC + .3, 2.0), (50.6, 5.2), (50.6, 22.5), (XC + .3, 22.5)) for z in (46.0, 48.0)]), 'orange')]; slide = ev(hull([(x, y, z) for x, y in ((XC - TRAVEL, .8), (XC - .1, .8), (57.7, 12.3), (57.7, 22.85), (XC - TRAVEL, 22.85)) for z in (28.6, 47.4)]))          # the room it needs as it slides in
    # --- the cap: an orange box that stands on the shoulder, and beside it a bent arm with two exhaust ends
    c0, c1 = CAPY; pv = m.parts['vent_A']; body = [(q - bx(0, 60, 0, c1, 28.9, 60) - bx(30.0, 60, 0, 60, 28.3, 60), {'orange': 'dark', 'amber': 'dark'}.get(c, c)) for q, c in names(pv.pieces)]; body = [(q, c) for q, c in body if not q.is_empty()]
    box = hull([(x, y, z) for x, y, z in ((12.4, c0 + 2.4, 45.4), (14.2, c0, 43.6), (28.3, c0, 43.6), (30.0, c0 + 2.4, 45.4), (12.4, c1, 46.4), (30.0, c1, 46.4), (12.4, c0 + 2.4, 29.2), (14.2, c0, 30.6), (28.3, c0, 30.6), (30.0, c0 + 2.4, 29.2), (12.4, c1, 29.2), (30.0, c1, 29.2))])
    arm = [hull([(x, y, z) for x, y0, y1, z0, z1 in ((28.5, c0 + .9, c0 + 9.9, 33.5, 42.5), (36.5, c0 + .1, c0 + 8.6, 33.0, 42.0)) for y, z in ((y0, z0 + 1.2), (y0, z1 - 1.2), (y0 + 1.2, z0), (y0 + 1.2, z1), (y1 - 1.2, z0), (y1 - 1.2, z1), (y1, z0 + 1.2), (y1, z1 - 1.2))]),
           hull([(x, y, z) for x, y0, y1, z0, z1 in ((36.3, c0 + .1, c0 + 8.6, 33.0, 42.0), (41.5, c0, c0 + 10.0, 31.0, 39.0)) for y, z in ((y0, z0 + 1.2), (y0, z1 - 1.2), (y0 + 1.2, z0), (y0 + 1.2, z1), (y1 - 1.2, z0), (y1 - 1.2, z1), (y1, z0 + 1.2), (y1, z1 - 1.2))]),
           hull([(x, y, z) for x, y in ((40.9, c0 + 1.4), (42.2, c0), (45.8, c0), (47.2, c0 + 1.4), (47.2, 19.0), (45.9, 20.35), (42.2, 20.35), (40.9, 19.0)) for z in (30.2, 35.0)])]          # out over the wheel, then down
    pipes = [cyl((PX, y, 33.0), (PX, y, 46.5), PR_, n=40) for y in PYS]; slant = hull([(x, y, z) for y in (0, 40) for x, z in ((PX - PR_ + .6, 46.45), (PX + PR_ + .1, 41.4), (PX + PR_ + .1, 60), (PX - PR_ + .6, 60))])          # (cut aslant like tailpipes, the opening to the outside)
    V_ = [(box, 'orange'), (hull([(x, y, z) for x in (14.6, 27.8) for y, z in ((c0 + 5.4, 47), (c0 + 6.0, 47), (c0 + 6.0, 44.9), (c0 + 5.4, 44.9))]), 'cut'), *[(q, 'silver') for q in arm]] + [(q, 'silver') for q in pipes] + [(slant, 'cut')] + [(cyl((PX, y, 38.6), (PX, y, 60), 1.95, n=36), 'cut') for y in PYS] + [(cyl((PX, y, 37.6), (PX, y, 38.65), 2.0, n=36), 'black') for y in PYS]
    V_ += [(uni(cyl((PX, y, 37.0), (PX, y, 37.6), PR_ + 1, n=40) - cyl((PX, y, 36), (PX, y, 39), PR_ - .45, n=40) for y in PYS), 'cut')]
    V, log = clean(V_); m.log['vent_A'] = log; W = ev(uni(q for q, _ in V)); join = ev(hull([(x, y, z) for x in (13.4, 29.0) for y in (c1 - 1, c1 + 3) for z in (30.0, 42.0)]) - W)
    vent = [(ev(q - W - join), c) for q, c in body] + [(join, 'dark')] + [(q, c) for q, c in V]; vent = [(q, c) for q, c in vent if not q.is_empty()]; near = [box, *arm, *pipes]; way = ev(uni((q + q.translate([0, -AR.CAP_UP - .6, 0])).hull() for q in near)); way = way + way.translate([0, 0, .7]); way = ev(uni(way.translate(v) for v in ((.32, 0, 0), (-.32, 0, 0), (0, .32, 0), (0, 0, .32), (0, 0, -.32))))
    # --- put together
    V = F.layers(S + [(mid, 'cut'), (bx(-1, 16.25, -20, 6.1, 44, 70), 'cut'), (room, 'cut'), (way ^ bx(0, 60, -40, 60, 0, 47.06), 'cut')]); Y = ev(uni(q for q, _ in V)); bay = bx(XS + .4, XC + .3, 9.3, 26.4, 28.6, 47.06); clear = ev(way + slide + room + bay); old = AR.tint(old, bx(30, 55.8, 9.0, 23.2, 26.5, 30) + bx(30, XC + .3, 9.0, 26.5, 20, 30), 'dark', ('orange',)); B = [(q - above, c) for q, c in old]          # (between the block and the corner it is open: the arm of the exhaust ends stands there)
    B = [(ev(q - clear - Y), c) for q, c in B]; B = [(q, c) for q, c in B if not q.is_empty()] + list(V)
    # --- the mudguard's top with the hood's outer half on it
    pc = m.parts['crown_A']; zone = bx(34.6, 60, 48.4, 56.9, 47.2, 70); ol = [(TONGUE, Y0), (47.2, Y0), (50.6, 4.7), (50.6, 49.4), (TONGUE, 49.4)]
    half = top(ol, TO, 47.36) - bx(0, 60, 31.9, 38.3, 40, 49.1); half = half - bx(0, XS - .16, 48.5, 60, 40, 70)
    foot = hull([(x, y, z) for x in (35.0, 50.4) for y in (38.4, 49.4) for z in (45.6, 47.6)]); rear = hull([(x, 49.0, TO(x, 49.0)) for x in (35.2, 50.6)] + [(35.2, 57.2, 54.6), (43.6, 57.2, 53.2), (50.6, 57.2, 50.6)] + [(x, y, 46.6) for x in (35.2, 50.6) for y in (49.0, 57.2)])
    line = hull([(x, y, TO(x, y) + b) for x in (36.4, 36.9) for y in (4.0, 46.0) for b in (-.45, 2)])
    O, log = clean([(half, 'orange'), (foot, 'orange'), (rear, 'orange')] + K + [(line, 'cut'), (room, 'cut')]); m.log['crown_A'] = log; Y = ev(uni(q for q, _ in O)); D = [(ev(q - zone - Y), 'orange' if c == 'dark' else c) for q, c in names(pc.pieces)]; D = [(q, c) for q, c in D if not q.is_empty()] + list(O)
    for n, P in (('fender', B), ('vent', vent), ('crown', D)):
        put(m, n + '_A', P=P); put(m, n + '_B', P=[(mir(q), c) for q, c in P])
    # --- the old folding panel and its step are gone
    for n in 'AB':
        m.parts.pop('wing_' + n); m.mats.pop('wing_' + n, None)
    m.mats.pop('wing_', None); S = []
    for ph, lab, mv in m.strokes:
        mv = [q for q in mv if q[1] != 'wing_']
        if any(q[1] == 'crown_' for q in mv):
            lab = 'mudguards: the top of each slides 17 mm in on its tongue, and the outer half of the hood\'s side goes with it, in under the inner half: the wheel stands free beside the narrow shoulder'
        if any(q[1] == 'vent_' for q in mv):
            lab = 'shoulder tops: an orange cap with two bent exhaust ends slides 20 mm up out of each shoulder on its T rail'
        if mv:
            S.append((ph, lab, mv))
    m.strokes = S


# ------------------------------------------------------------------ the second exhaust of each side
XB, XF = (46.2, 114.6, 41.0), (52.4, 22.8, 42.6)          # its foot in the truck (X, Y, Z of the shield's lower end on the pin's axis), and on the robot
SHY = (101.9, 117.5)                        # the shield (Y): right in front of the other exhaust's (117.8)
PIN, DEPTH, OUT = 2.9, 7.0, 16.0            # its pin: radius, length; so far it is pulled out


def exhausts(m):
    """It stands in front of the exhaust behind the cab, as high and as wide, its pin in a socket on the side tank. On the robot the pin goes into a bracket over the wheel: the exhaust stands on the outside of the shoulder and moves with the arm.
    The two places are 100 mm apart, further than a hinge can reach: this part is pulled out and pushed in by hand, like a Technic pin. A ring of each socket clicks into a groove of the pin"""
    import front_i as F
    from front_i import put, names, ev, bx, C
    mir = lambda q: q.mirror([1, 0, 0]); cx, cy = XB[0], (SHY[0] + SHY[1]) / 2; z0 = XB[2]; x0, x1 = 41.8, 50.6; y0, y1 = SHY
    o = lambda e: [(x0 + e, y0 + e), (x1 - 2.2 - e * .4, y0 + e), (x1 - e, y0 + 2.2 + e * .4), (x1 - e, y1 - 2.2 - e * .4), (x1 - 2.2 - e * .4, y1 - e), (x0 + e, y1 - e)]; pr = lambda e, a, b: hull([(x, y, z) for x, y in o(e) for z in (a, b)]); H = []
    for k in range(17):
        z = z0 + 3.0 + k * 2.0
        for i in ((-1.5, -.5, .5, 1.5) if k % 2 else (-1, 0, 1)):
            H.append(cyl((x1 - 1.7, cy + i * 2.7, z), (x1 + .4, cy + i * 2.7, z), .82, n=10)); H.append(cyl((x0 - .4, cy + i * 2.7, z), (x0 + 1.5, cy + i * 2.7, z), .82, n=10))
        for i in ((-.5, .5) if k % 2 else (0,)):
            for a, b in ((y0 - .5, y0 + 1.6), (y1 - 1.6, y1 + .5)):
                H.append(cyl((cx - .4 + i * 2.7, a, z), (cx - .4 + i * 2.7, b, z), .82, n=10))
    d = (cx - 44.05, cy - 125.75, 0); pipe = [(q.translate(d), c) for q, c in names(m.parts['stack_A'].pieces) if q.bounding_box()[5] > 92 and q.bounding_box()[0] > 39.5]
    band = lambda z: [(pr(-1, z, z + 1.0) - pr(.5, z - 1, z + 2), 'cut')]; groove = lambda u: cyl((XB[0], XB[1], z0 - u - .45), (XB[0], XB[1], z0 - u + .45), PIN + .5, n=32) - cyl((XB[0], XB[1], z0 - u - 1), (XB[0], XB[1], z0 - u + 1), PIN - .3, n=32)
    P = [(mh.rnd(pr(0, z0, 82.0), .25), 'silver')] + band(78.4) + band(z0 + 1.0) + [(uni(H), 'cut'), (pr(1.5, z0 + 1.1, 80.8), 'black'), (cyl((cx, cy, 81.6), (cx, cy, 83.6), 4.2, n=36), 'dark'), (cyl((cx, cy, 81.6), (cx, cy, 99.0), 3.5, n=36), 'steel')] + pipe
    P += [(cyl((XB[0], XB[1], z0 - DEPTH), (XB[0], XB[1], z0 + 2), PIN, n=32, c=.4), 'steel'), (groove(DEPTH - 2.6), 'cut')]
    V = [(F.plain(ev(q)), c) for q, c in F.layers([(ev(q), c) for q, c in P])]; U = ev(uni(q for q, _ in V)); U = max(U.decompose(), key=lambda q: q.volume()); m.log['chim_'] = [round(U.volume()), [round(q.volume(), 2) for q in ev(uni(q for q, _ in V)).decompose()][:4]]
    ring_ = lambda p, n: uni(M.sphere(.42, 16).translate((np.array(p) + np.array(v) * (PIN + .25)).tolist()) for v in n)
    # --- the socket on the side tank; the bracket over the wheel
    sock = cyl((XB[0], XB[1], 13.0), (XB[0], XB[1], z0 - .3), 4.55, n=48, c=.5) - bx(0, 60, 100, 111.65, 0, 32.6);          # (flat in front, low down: the gauntlet's hinge turns there)
    hole = cyl((XB[0], XB[1], z0 - DEPTH - .35), (XB[0], XB[1], z0 + 5), PIN + .28, n=32); u = DEPTH - 2.6
    put(m, 'farm_A', cut=hole, add=[(ev(sock - hole + ring_((XB[0], XB[1], z0 - u), ((1, 0, 0), (-1, 0, 0)))) - m.parts['farm_A'].solid, 'silver')])
    b = F.mh.rnd(hull([(x, y, z) for x, z in ((XF[0] - 4.3, XF[2] - 3.2), (XF[0] - 4.3, XF[2] + 3.4), (XF[0] - 3.5, XF[2] + 4.2), (XF[0] + 3.2, XF[2] + 4.0), (XF[0] + 4.3, XF[2] + 2.6), (XF[0] + 4.3, XF[2] - 3.2), (XF[0] + 3.4, XF[2] - 4.2), (XF[0] - 3.4, XF[2] - 4.2)) for y in (XF[1] + .32, 30.85)]), .2); bore = cyl((XF[0], XF[1] - 5, XF[2]), (XF[0], XF[1] + DEPTH + .35, XF[2]), PIN + .28, n=32)
    put(m, 'fender_A', cut=bore, add=[(ev(b - bore + ring_((XF[0], XF[1] + u, XF[2]), ((1, 0, 0), (-1, 0, 0)))) - m.parts['fender_A'].solid, 'orange')])
    for n in ('farm_', 'fender_'):
        p = m.parts[n + 'A']; p.solid = F.plain(p.solid); p.pieces = [(F.plain(q), c) for q, c in p.pieces]; put(m, n + 'B', P=[(mir(q), c) for q, c in names(p.pieces)])
    for s, f in (('A', lambda q: q), ('B', mir)):
        m.add('chim_' + s, 'fender_' + s, [(f(q), C[c]) for q, c in V], 'shoulder exhaust'); put(m, 'chim_' + s, P=[(f(q), c) for q, c in V])
    exhaust_strokes(m)


def exhaust_strokes(m, back=0.0):
    """by hand: out of the tank, over to the shoulder, down into the bracket. On the way the exhaust turns half a turn about a slanting axis: what was up stays up, and its curve points backwards on the robot as it does on the truck"""
    c = 2 ** -.5; d = np.array([0, c, -c]); q0 = np.array(XB) + [0, 0, OUT]; q1 = np.array(XF) - [0, OUT - back, 0]; along = float((q1 - q0) @ d); p = (q0 + q1 - along * d) / 2; S = []
    for ph, lab, mv in m.strokes:
        if any(q[1] == 'chim_' for q in mv):
            continue
        S.append((ph, lab, mv))
        if any(q[1] == 'crown_' for q in mv):
            S += [(ph, 'shoulder exhausts: pull each one up out of its socket on the side tank', [('slide', 'chim_', (0, 0, OUT), None, None, None, True)]),
                  (ph, 'shoulder exhausts: turn it round and hold it over the bracket above the wheel, its curve to the back', [('rot', 'chim_', tuple(map(float, p)), tuple(map(float, d)), 180.0, None, True), ('slide', 'chim_', tuple(map(float, along * d)), None, None, None, True)]),
                  (ph, 'shoulder exhausts: push it down into the bracket until it clicks', [('slide', 'chim_', (0, OUT, 0), None, None, None, True)])]
    m.strokes = S


# ------------------------------------------------------------------ the pipes beside the head
SINK_, LUGZ = 9.0, (70.9, 73.5)             # a pipe slides this far down into its heat shield; its two lugs (Z in the truck) keep it in


def pipes(m):
    """the rear exhausts stand lower on the robot: the pipe is a part of its own that slides down into the shield and clicks at both ends. It can't come out: two lugs at its foot run in slots that are closed above"""
    import front_i as F
    from front_i import put, names, ev, C
    from legs_i import bx
    mir = lambda q: q.mirror([1, 0, 0]); cx, cy = 44.05, 125.75; J = names(m.parts['stack_A'].pieces); is_ = lambda q: q.bounding_box()[5] > 92 and q.bounding_box()[0] > 39.5; z0, z1 = LUGZ
    ring = lambda z: cyl((cx, cy, z - .42), (cx, cy, z + .42), 5, n=40) - cyl((cx, cy, z - 1), (cx, cy, z + 1), 3.25, n=40); foot = cyl((cx, cy, z0), (cx, cy, 92), 3.55, n=40); lugs = bx(cx - 1.4, cx + 1.4, cy - 5.35, cy + 5.35, z0, z1)
    P = [(ev(q - ring(76.0) - ring(76.0 + SINK_)), c) for q, c in [(foot, 'chrome'), (lugs, 'steel')] + [(q, c) for q, c in J if is_(q)]]; P = F.layers([(ev(q), c) for q, c in P])
    bore = cyl((cx, cy, z0 - SINK_ - .9), (cx, cy, 95), 3.95, n=48) + bx(cx - 1.75, cx + 1.75, cy - 5.7, cy + 5.7, z0 - SINK_ - .9, z1 + .35)
    knob = uni(M.sphere(.45, 16).translate([cx + a * 3.95, cy + b * 3.95, 76.0]) for a, b in ((.8, .6), (.8, -.6)))
    R = [(ev(q - bore), c) for q, c in J if not is_(q)]; R = [(q, c) for q, c in R if not q.is_empty()] + [(ev(knob), 'steel')]
    for s, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'stack_' + s, P=[(f(q), c) for q, c in R]); m.add('pipe_' + s, 'stack_' + s, [(f(q), C[c]) for q, c in P], 'exhaust pipe'); put(m, 'pipe_' + s, P=[(f(q), c) for q, c in P])
    k = next((i for i, x in enumerate(m.strokes) if x[1].startswith('core (optional)')), len(m.strokes)); m.strokes.insert(k, ('Stacks', f'exhausts: push the pipes of the two beside the head {SINK_:.0f} mm down into their heat shields until they click', [('slide', 'pipe_', (0, 0, -SINK_), None, None, None, True)]))
