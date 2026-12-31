"""The truck's front, second design: a lower cab with a raked windshield, a hood of a few large planes, no hinge knuckles in sight.
The robot stays what it was: every part that shows on it lands where it stood before; only the truck's place of the windshield, and what the fold hides, are new.
Runs on the finished shapes (after head_i), before the clicks are cut."""
import numpy as np
import model_h as mh
import leg_exact as L
import arms_i as AR
import chest_i as CH
import head_i as hd
from manifold3d import Manifold as M, Mesh64, OpType
from leg_exact import hull, cyl, uni
from legs_i import bx, clean

C = CH.C
OPEN, HX = 48.4, (56.5, 64.5)               # the windshield leans 50 degrees back from upright (38 before) and tips this far to stand on the robot as before; its hinge (Y, Z)
PIV0, PIV = (99.5, 86.0), (101.2, 84.3)     # the neck's hinge, before and now: lower, under the lower roof; the head stands as high as before, 3.4 mm further back
LID0, LID = (105.0, 86.5), (106.6, 84.6)    # the hatch's hinge
R3, verts, big, names = hd.R3, hd.verts, hd.big, hd.names


def ev(q):
    """work it out now: chains of waiting cuts are worked out again and again and fill the memory"""
    q.num_tri(); return q


grow = lambda q, r: ev(hd.grow(ev(q), r))
two = lambda q: q + q.mirror([1, 0, 0])
G = R3(HX, -OPEN) @ R3(CH.HX, CH.OPEN)       # from the old place of the closed windshield to the new one
F0 = np.array([44.0, 61.8]); U = np.array([.7650, .6440]); U = U / np.linalg.norm(U); NN = np.array([-U[1], U[0]])      # the glass seen from the side: its foot, up along it, out of it


def on(x, a, b=0.0):
    """a point of the new windshield plane: a up from its foot, b out of it"""
    y, z = F0 + U * a + NN * b; return (x, float(y), float(z))


def layers(P):
    """later pieces cut the earlier ones, a 'cut' only cuts; separate islands stay (they join the part they are added to)"""
    out, acc = [], M()
    for q, c in reversed(P):
        if c != 'cut':
            r = ev(q - acc)
            if not r.is_empty():
                out.append((r, c))
        acc = ev(acc + q)
    return out[::-1]


def put(m, n, P=None, cut=None, add=(), tint=()):
    """change part n: cut (one solid) goes from it, add (pieces) joins it"""
    p = m.parts[n]; J = names(p.pieces) if P is None else P
    if cut is not None:
        cut.num_tri()
    if cut is not None:
        J = [(ev(q - cut), c) for q, c in J]
    for z, c, only in tint:
        J = AR.tint(J, z, c, only)
    J = [(q, c) for q, c in J if not q.is_empty() and q.num_tri() > 0]
    if add:
        a = layers(list(add)); S0 = (p.solid - cut if cut is not None else p.solid) if P is None else uni(ev(q) for q, _ in J); S0.num_tri()
        V = ev(uni(ev(q) for q, _ in a)); J = [(ev(q - V), c) for q, c in J]; J = [(q, c) for q, c in J if not q.is_empty()] + list(a); S = S0 + V
    else:
        S = (p.solid - cut if cut is not None else p.solid) if P is None else uni(ev(q) for q, _ in J)
    S.num_tri(); D = S.decompose(); p.solid = big(S); lost = [d for d in D if d.volume() > .01 and abs(d.volume() - p.solid.volume()) > 1e-6]
    if lost:
        m.log.setdefault(n, []); m.log[n] = m.log[n] + [('loose', round(d.volume(), 1), np.round(d.bounding_box(), 1).tolist()) for d in lost]; J = [(q ^ p.solid, c) for q, c in J]; J = [(q, c) for q, c in J if not q.is_empty()]
    p.pieces = [(q, mh.EYE if c == 'eye' else mh.PANE if c == 'glass' else C[c]) for q, c in J]; m.mats[n] = ['black' if c == 'glass' else c for _, c in J]; m.mats.pop(n[:-1], None) if n.endswith(('_A', '_B')) else None


D14 = np.vstack([np.eye(3), -np.eye(3), np.array([(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) / 3 ** .5])


def fat(q, g):
    """a hidden solid grown by about g: copies side by side, on a slightly simplified shape"""
    q = ev(q).simplify(.03); q = M.batch_boolean([q.translate((d * g).tolist()) for d in D14], OpType.Add); q.num_tri(); return q.simplify(.01)


def plain(q):
    """the shape as a plain mesh, its history forgotten"""
    k = q.to_mesh64(); return M(Mesh64(np.asarray(k.vert_properties, np.float64)[:, :3], np.asarray(k.tri_verts, np.uint64)))


def moved(m, n, T):
    p = m.parts[n]; f = lambda q: q.transform(T[:3].tolist()); p.solid = ev(f(p.solid)); p.pieces = [(ev(f(q)), c) for q, c in p.pieces]


def swept(q, c, a0, a1, step=4.0, g=.3):
    """the room a convex solid needs as it turns about (y, z) = c, grown by g"""
    v = verts(q); v = np.concatenate([v + np.array(d) * g for d in L.SPH]) if g else v; k = max(2, int(np.ceil(abs(a1 - a0) / step)) + 1); A = [v @ R3(c, a)[:3, :3].T + R3(c, a)[:3, 3] for a in np.linspace(a0, a1, k)]
    return uni(hull(np.concatenate([p, r])) for p, r in zip(A[:-1], A[1:]))


def rod(r, c, x0, x1, n=48):
    return cyl((x0, *c), (x1, *c), r, n=n)


# ------------------------------------------------------------------ the windshield
def windshield(m):
    """the pane is the one the robot had; it closes in another place, on another hinge. -> the room it needs in the cab"""
    EY, LG, RP, RE, RL = (17.3, 22.7), ((14.0, 17.0), (23.0, 26.0)), 1.5, 2.9, 2.4
    old = two(CH.vee(hull([CH.pt(x, t, h) for x in (16.6, 23.4) for t in (-12, 12.6) for h in (-14, CH.H0 - .02)])))
    moved(m, 'pec', G); old = old.transform(G[:3].tolist()); at = lambda x, r, a: (x, HX[0] + r * np.cos(np.radians(a)), HX[1] + r * np.sin(np.radians(a)))
    vp = lambda x, t, h: (lambda v: tuple(G[:3, :3] @ v + G[:3, 3]))(np.asarray(verts(CH.vee(M.cube([.001] * 3).translate(list(CH.pt(x, t, h)))))).mean(0))
    web = hull(np.vstack([verts(rod(2.6, HX, *EY, 24)), np.array([vp(x, t, CH.H0 + .5) for x in EY for t in (-5.0, 14.5)])])); web = web + hull([vp(x, t, h) for x, h in ((9.5, CH.H0 + .4), (30.5, CH.H0 + .4), (11.0, CH.H0 - 1.1), (29.0, CH.H0 - 1.1)) for t in (-5.2, 1.6)])
    dimple = uni(M.sphere(.82, 20).translate(list(at(x + d, 2.2, 20.0 - a))) for x, d in ((EY[0], -.57), (EY[1], .57)) for a in (0.0, OPEN))
    lugs = uni(hull(np.vstack([verts(rod(RL, HX, *x, 32)), np.array([(a, y, z) for a in x for y, z in ((56.6, 60.4), (66.5, 60.4), (66.5, 64.5), (62.0, 66.0))])])) for x in LG); old = old + two(fat(uni(lugs.transform(R3(HX, -a)[:3].tolist()) for a in (0, 12, 24, 36, 44, OPEN)), .25)) + (two(bx(30, 60, 20, 70, 40, 60.3)) - M.cylinder(30, 54.1, 54.1, 180).translate([0, 85.5, 35])); old.num_tri()
    eye = two(rod(RE, HX, *EY) + web) - two(rod(RP + .3, HX, EY[0] - 1, EY[1] + 1) + dimple)
    S = m.parts['head'].solid + m.parts['neck'].solid; old = old + grow(S ^ bx(-60, 60, 50, 82, 60, 90), .36) + two(rod(RL + .3, HX, 13.7, 17.3) + rod(RL + .3, HX, 22.7, 26.3)); old.num_tri()
    foot = CH.vee(CH.slab(CH.half(), CH.H0, CH.H1, 1.2) ^ hull([CH.pt(x, t, h) for x in (4.3, 9.3) for t in (-9, -4.62) for h in (-2, 12)])).transform(G[:3].tolist())
    put(m, 'pec', cut=old, add=[(eye - m.parts['pec'].solid, 'dark'), (ev(two(foot) - m.parts['pec'].solid), 'orange')]); pec = m.parts['pec'].solid
    lugs = lugs + rod(RP, HX, LG[0][0], LG[1][1])
    lugs = lugs ^ bx(0, 60, 0, 200, 60.35, 100)
    lugs += uni(M.sphere(.7, 20).translate(list(at(x + d, 2.2, 20.0))) for x, d in ((EY[0], -.57), (EY[1], .57)))
    # the wall behind the pane's outer end runs inside the cab's side in the truck
    col = lambda a0, a1, b0, b1, e=0.0: hull([on(x, a, b) for x in (-2.3 + e, 2.3 - e) for a in (a0, a1) for b in (b0, b1)])
    put(m, 'pec', cut=ev(col(14.0, 26.4, .7, 6) + col(14.0, 15.15, -8, 6)), add=[(col(15.17, 26.38, -.1, .72, .02), 'black')]); pec = m.parts['pec'].solid
    hd = hull([on(s * x, a, b) for s in (1, -1) for x, a, b in ((39.6, 26.6, .3), (39.0, 30.62, .02), (39.6, 26.6, -3.0), (39.0, 30.62, -3.0))]); put(m, 'pec', cut=hull([on(s * x, a, b) for s in (1, -1) for x in (0, 42) for a, b in ((26.6, .3), (30.7, .02), (26.6, 8), (30.7, 8))]) + hull([on(s * x, a, b) for s in (1, -1) for x in (0, 42) for a in (30.64, 36) for b in (-4, 8)]), add=[(ev(hd - grow(S ^ bx(-60, 60, 50, 82, 60, 90), .36) - m.parts['pec'].solid), 'orange')]); pec = m.parts['pec'].solid
    fl = two(hull([on(x, a, b) for x in (38.05, 39.9) for a in (-9, 40) for b in (-3.42, -30)])); w_ = pec ^ fl; ww = two((w_ ^ bx(0, 60, 0, 200, 0, 200)).translate([-1.7, 0, 0])); put(m, 'pec', cut=fl, add=[(ww - (m.parts['pec'].solid - fl), 'orange')]); pec = m.parts['pec'].solid
    # what turns, in convex pieces
    T0 = bx(0, 60, 0, 200, 0, 200); front = hull([on(x, a, b) for x in (0, 60) for a in (-9, 40) for b in (-3.6, 9)]); W = []
    for x0, x1 in ((0, 3), (3, 14.2), (14.2, 17.25), (17.25, 22.75), (22.75, 36.2), (36.2, 38.25), (38.25, 41)):
        s = pec ^ bx(x0, x1, 0, 200, 0, 200)
        for z in (front, None):
            for lo, hi in ((-9, 8), (8, 19), (19, 26), (26, 45)):
                k = s ^ hull([on(x, a, b) for x in (0, 60) for a in (lo, hi) for b in (-30, 12)]); k = k ^ z if z is not None else k - front
                W += [M.hull(d) for d in k.decompose() if d.volume() > .05]
    room = uni(swept(q, HX, 0, OPEN + .6, 5.0) for q in W); room.num_tri()
    return room, lugs


def cab_top(m):
    room, lugs = windshield(m); moved(m, 'lbar', G); lid_and_bar(m, room, lugs)


ROOF = 86.4                                 # the flat of the roof; it falls to its edges
RSEC = [(0.0, ROOF), (26.0, ROOF), (32.0, 83.9), (32.9, 82.2)]          # half its section


def bar_shape():
    """the visor over the windshield with six flat lamps: the glass's plane runs on over it into the roof"""
    f = [(0, *on(0, 30.9)[1:]), (39.0, *on(0, 30.9)[1:]), (37.4, *on(0, 34.6)[1:]), (31.0, 72.4, 85.7), (0, 72.4, 85.9), (0, *on(0, 36.0)[1:]), (31.5, *on(0, 35.6)[1:])]
    b = [(x, 78.0, z) for x, z in RSEC]; u = [(38.4, *on(0, 30.9, -3.4)[1:]), (0, *on(0, 30.9, -3.4)[1:]), (34.0, 78.0, 81.6), (0, 78.0, 82.2), (36.6, 74, 80.0), (0, 74, 80.0)]
    P = [(mh.rnd(hull(f + b + u), .3) ^ bx(0, 60, 0, 78.0, 0, 200), 'orange')]
    for x in (6.6, 17.8, 29.0):
        w = 4.3; P.append((mh.rnd(hull([on(x + s_ * w, a, b) for s_ in (1, -1) for a, b in ((31.7, -1.2), (31.7, .75), (32.5, 1.25), (36.2, 1.25), (38.0, -.3), (38.0, -1.5))] + [(x + s_ * (w - .5), 75.6, 85.0) for s_ in (1, -1)]), .3), 'black'))
        P.append((hull([on(x + s_ * 3.4, a, b) for s_ in (1, -1) for a, b in ((33.0, .5), (33.2, 1.5), (35.6, 1.5), (35.8, .5))]), 'amber')); P.append((bx(x - .16, x + .16, 60, 80, 78, 90) ^ hull([on(x + s_, a, b) for s_ in (1, -1) for a in (32.6, 36.2) for b in (1.2, 3)]), 'cut'))
    return P


BACK, STP = 96.8, .85                        # behind this (Y) the roof stands this much higher: in the step lie the hinges of the neck and of the hatch
HW = 17.6                                   # half width of the hatch in front of it


def lid():
    """the hatch over the head: a dark roof window in an orange frame; it turns on a rod in its rear edge"""
    y0 = 78.3; P = [(hull([(x, y, z) for x in (0, 13.17) for y, z in ((y0, 82.4), (y0, ROOF), (105.6, ROOF), (107.4, 85.8), (108.3, 84.6), (107.4, 83.2), (105.6, 81.9), (98.0, 81.9))]), 'orange'), (bx(0, HW - .28, y0, BACK - .2, ROOF - .95, ROOF), 'orange')]
    P += [(hull([(x, y, z) for x in (0, 13.17) for y, z in ((BACK - .2, ROOF - .5), (BACK + .6, ROOF + STP), (105.4, ROOF + STP), (107.6, 86.0), (108.3, 84.6), (105, 84.6))]), 'orange'), (rod(1.5, LID, 12.9, 16.8), 'steel')]
    o = [(0, 81.4), (11.6, 81.4), (12.6, 82.4), (12.6, 92.4), (11.2, 94.4), (0, 94.4)]; fr = lambda e, z0, z1: hull([(max(0, x - e), y + (e if y < 90 else -e), z) for x, y in o for z in (z0, z1)])
    P += [(fr(0, ROOF - .45, 95), 'cut'), (fr(.02, ROOF - 1.2, ROOF - .45), 'black')]
    return P


def lid_and_bar(m, room, lugs):
    head, neck, ch = m.parts['head'].solid, m.parts['neck'], m.parts['chest']; both = lambda P: [(two(q), c) for q, c in P]
    # --- the neck's hinge comes down
    pin = lambda c, r, x0, x1: two(rod(r, c, x0, x1)); arm_ = two(hull(np.vstack([verts(rod(2.05, PIV, 11.35, 12.95)), np.array([(x, y, z) for x in (11.35, 12.95) for y, z in ((98.0, 78), (105.4, 78), (98.6, 81), (104.6, 81))])])) ^ bx(0, 20, 90, 120, 70, 85.25))
    put(m, 'neck', cut=two(bx(10.9, 20, 90, 110, 81.6, 95)), add=[(arm_, 'green'), (pin(PIV, 1.5, 12.9, 16.4), 'steel')])
    nk = m.parts['neck'].solid; S = head + nk; still = ev(uni(grow(S, r) for r in (.36, .32, .28, .23, .18, .12, .06))); still.num_tri()          # (in small steps: raised details are thinner than the gap, one step would leave slivers beside them)
    put(m, 'pec', cut=ev(still ^ bx(-14, 14, 50, 80, 60, 90)))
    # --- the way of the head, in slices
    w = []
    for x0, x1 in ((0, 2.9), (2.9, 6.3), (6.3, 9.2), (9.2, 11.2), (11.2, 13.0)):
        for y0, y1 in ((60, 74.5), (74.5, 83), (83, 92), (92, 97.2), (97.2, 106.2)):
            q = S ^ bx(x0, min(x1, 12.98), y0, y1 + .3, 0, 200)
            if q.volume() > .01:
                w.append(swept(M.hull(q), PIV, 0, -90, 7.5, .36))
    w += [swept(M.hull(d), PIV, 0, -90, 7.5, .3) for d in (S ^ bx(13.06, 14.8, 103.2, 120, 60, 82.0)).decompose() if d.volume() > 1.5]
    way = two(uni(w)).simplify(.02); way.num_tri()
    # --- the visor
    ax = tuple(float(v) for v in (G @ np.array([0, *m.LBAX, 1]))[1:3]); web = m.parts['lbar'].solid ^ two(bx(17.0, 22.0, 0, 75.0, 0, 78.4)); half_ = web ^ bx(0, 60, 0, 200, 0, 200)
    root = two(hull(np.vstack([verts(half_), np.array([(x, y, z) for x in (17.5, 21.5) for y, z in ((69.8, 80.5), (75.0, 82.0))])])) + hull([on(x, a, b) for x in (25.3, 36.2) for a, b in ((31.05, -2), (31.05, -9.4), (33.2, -9.0), (36.0, -5.0), (36, -2))])); hole = two(rod(1.8, ax, 16, 23)); low = root ^ bx(-60, 60, 0, 200, 0, 78.4); bore = (low - web) ^ grow(two(rod(2.6, ax, 17.5, 21.5)), .01)
    pec_ = m.parts['pec'].solid; cutb = still + grow(pec_ ^ bx(-60, 60, 55, 80, 66, 90), .3) + bore + fat((pec_ ^ two(bx(16.4, 22.6, 66, 76, 66, 76))).transform(R3(ax, 180)[:3].tolist()), .1) + (two(uni(swept(M.hull(d), ax, 0, 180, 12, .2) for d in (pec_ ^ bx(17.25, 21.75, 55, 90, 70, 90)).decompose() if d.volume() > .05)) - two(rod(2.75, ax, 17.4, 21.6))); cutb.num_tri()
    V, log = clean([(root, 'orange')] + both(bar_shape())); raised = np.linalg.inv(R3(HX, OPEN)); path = way.transform(raised[:3].tolist()); cutb = cutb + path; cutb.num_tri(); m.log['lbar'] = log
    put(m, 'lbar', P=[(ev(q - cutb), c) for q, c in V]); lb = m.parts['lbar'].solid
    m.log['notches'] = [(round(d.volume(), 2), np.round(d.bounding_box(), 1).tolist()) for d in (path ^ uni(q for q, _ in V)).decompose() if d.volume() > .05]
    # --- the hatch
    V, log = clean(both(lid())); g = still + bx(-60, 60, 60, 78.34, 60, 95) + two(bx(10.95, 13.3, 97.6, 103.4, 60, 85.65) + bx(10.95, 13.3, 97.6, 105.6, 60, 82.7)); g = ev(g); put(m, 'roof', P=[(ev(q - g), c) for q, c in V]); m.log['roof'] = log
    put(m, 'pack', cut=bx(-13.75, 13.75, 90, 145, 81.5, 100) + bx(-17.9, 17.9, 116.0, 145, 81.9, 100) + bx(-14.6, 14.6, 105, 111.0, 79.6, 90))
    # --- the cab: roof, side windows, room for everything that turns
    top = hull([(s * x, y, z) for s in (1, -1) for x, z in RSEC for y in (78.35, 112.4)] + [(s * 32.6, y, 79) for s in (1, -1) for y in (78.35, 112.4)])
    seat_ = two(bx(13, HW, 78, BACK + .02, ROOF - 1.25, 95)); over = bx(-60, 60, 74.0, 130, 60, 120) - hull([(s * x, y, z) for s in (1, -1) for x, z in RSEC + [(34.4, 40)] for y in (60, 140)]); over = ev((over ^ bx(-60, 60, 60, 140, 82.0, 120)) + seat_)
    behind = two(bx(18.9, 60, 100.7, 130, 82.7, 110)); bay = bx(-13.45, 13.45, 60, 130, 60, 130)
    crown = (top ^ bx(-60, 60, 78.35, 112.4, 81.2, 100)) - behind - bay; rail = two(hull([(x, y, z) for y, z in ((BACK - .2, ROOF - .5), (BACK + .6, ROOF + STP), (107.4, ROOF + STP), (110.6, 85.0)) for x in (13.45, 25.0)] + [(28.5, y, ROOF - .9) for y in (BACK, 110.6)] + [(x, y, 83.5) for x in (13.45, 28.5) for y in (BACK - .2, 110.6)])) - behind - bay
    plugs = (pin(PIV0, 2.6, 13.45, 17.6) + pin(LID0, 2.6, 13.45, 17.6) + pin(PIV, 3.75, 13.45, 14.6)) ^ bx(-60, 60, 0, 200, 0, ROOF)
    lbs = [M.hull(d) for q in (lb ^ bx(0, 60, 0, 200, 78.4, 100), low ^ bx(0, 60, 0, 200, 0, 200)) for a, b in ((0, 13), (13, 25.2), (25.2, 36.3), (36.3, 41)) for d in (q ^ bx(a, b, 0, 200, 0, 200)).decompose() if d.volume() > .05]
    turn = R3(HX, OPEN); axr = (turn @ np.array([0, *ax, 1]))[1:3]; fold = two(uni(swept(M.hull(q.transform(turn[:3].tolist())), axr, 0, -180, 9.0, .36) for q in lbs)); fold.num_tri()
    tip = two(uni(swept(q, HX, 0, OPEN + .6, 5.0) for q in lbs)); R = two(room) + tip + way + fold; R.num_tri()
    olds = two(rod(3.4, CH.HX, 13.8, 26.2) ^ bx(0, 60, 0, 59.2, 60.35, 80)) + two(bx(17.0, 23.0, 50, 61.5, 60.35, 68))
    holes = pin(PIV, 1.85, 13.0, 16.75) + pin(LID, 1.85, 13.0, 17.15)
    side = pillar(); cut = R + holes; cut.num_tri()
    put(m, 'chest', cut=over + olds + two(bx(33.05, 60, 40, 73.45, 60.32, 82)), add=[(ev(crown - seat_), 'orange'), (rail, 'orange'), (plugs, 'orange')] + both(side))
    put(m, 'chest', cut=cut, add=[(two(lugs), 'dark')], tint=[(grow(way, .8), 'dark', ('orange',))])
    m.AXL = ax


def pillar():
    """the side of the cab in front of the door: its front edge follows the glass, a three-cornered window in it"""
    out = lambda z: 41.0 - (z - 60) * .11; Y = lambda z, d=0.0: float(on(0, (z - F0[1]) / U[1])[1]) + 5.2 + d
    P = [(mh.rnd(hull([(x, y, z) for z in (60.4, 79.6) for y in (Y(z), 73.4) for x in (32.4, out(z))]), .3) ^ bx(0, 60, 0, 200, 60.4, 100), 'orange')]
    w = lambda e, x0, x1: hull([(x, y, z) for x in (x0, x1) for y, z in ((Y(63.0) + 5.6 + e * 2, 63.0 + e), (71.4 - e, 63.0 + e), (71.4 - e, 77.0 - e * 2.2), (70.4 - e, 77.0 - e * 2.2))])
    P += [(w(0, 39.0, 60) - hull([(x, y, z) for z in (50, 90) for y in (0, 100) for x in (0, out(z) - .7)]), 'cut'), (w(.02, 36, 60) ^ hull([(x, y, z) for z in (50, 90) for y in (0, 100) for x in (out(z) - 2.0, out(z) - .7)]), 'black')]
    return P


# ------------------------------------------------------------------ the nose: the hood's middle and the grille
# No hinge shows on the hood. The two halves of the middle fold flat on each other, and one axis for that would have to stand out of the surface. So there are two, both hidden: a small link lies flush in the
# surface on either side of the middle, with one axis under the rear half and one under the front half. It turns 90 degrees up, then the front half turns 90 degrees on it: together exactly the half turn about FOLD.
# The side panels turn on eyes under the middle, the grille on one under the hood's front lip. Where panels meet one reaches under the other, so a seam shows the body's colour and no gap.
# FOLD, GRL and SLOPE belong together: with them the grille stands on the robot exactly where it stood before.
FOLD = (26.5, 58.55)                        # the hood's middle folds here (Y, Z); it falls to the front by SLOPE, and rises to the windshield by as much: folded, the halves lie flat on each other
GRL = (6.3, 55.1)                           # the grille's hinge
SLOPE = .05
UNDER = 54.0                                # under the hood's middle the side panels end at this height, but for a ledge along its edges
SINK, ARM = .5, 2.1                         # the surface lies this far below FOLD (folded, the halves stay twice that apart: room for their edges to turn); the link's axes lie ARM before, behind and below FOLD
LX, LP, LC, LE = (3.6, 5.85), .8, .25, 1.6  # the link: from X to X, its pins, their clearance, how far it reaches past its axes
BR, PR, GR, GP = 1.4, .7, 1.5, .7            # radius of eyes and pins: side panels, grille
WMID = lambda y: float(np.interp(y, [2, 24], [15.9, 17.75]))
GK = (9.6, 13.0)                            # the hood's eyes on the grille's hinge (X)
STEP = (72, 128, 176, 236, 304, 360)        # corners of a hinge's edge: flat bevels, all inside the circle it turns in (angle 180: forward, 90: up)
KNUCK = (90, 60, 30, 0, 330, 300, 270, 240, 210, 180, 150, 120)
CS = 9.0                                    # the fender's second eye wears, from here on along the axis, an inlay that closes its opening in the edge of the hood's middle
INL = lambda g=0.0: [(17.95 - g, 50), (17.95 - g, 56.0), (18.75 - g * .6, FZ + BR + g), (23.3 + g * .6, FZ + BR + g), (24.2 + g, 55.9), (24.2 + g, 50)]          # its outline from the side (Y, Z)
LIP, TNG = .7, .95                          # a panel's lip over the seam is this thick; the tongue under it ends this far below the surface
un = lambda u, n: (FOLD[0] + (u - SLOPE * n) / (1 + SLOPE ** 2) ** .5, FOLD[1] + (n + SLOPE * u) / (1 + SLOPE ** 2) ** .5)          # along the hood and square to it, from FOLD -> (Y, Z)
AR_, AF_ = un(ARM, -ARM), un(-ARM, -ARM)     # the link's axis under the rear half, under the front half


def barrel(c, r, spans):
    return uni([rod(r, c, a, b) for a, b in spans if b - a > .05])


def edge(c, r, a, b, corners=STEP):
    """a hinge's edge from x = a to b: flat bevels instead of a tube"""
    return hull([(x, c[0] + r * np.cos(np.radians(t)), c[1] + r * np.sin(np.radians(t))) for x in (a, b) for t in corners])


def deck(poly, bot, x0, x1, e=.9):
    """a panel from x0 to x1 (a number or a function of y); its top's (y, z) points; its outer edge bevelled by e"""
    w = x1 if callable(x1) else (lambda y: x1); return hull([(x, y, z) for y, z in poly for x in (x0, w(y) - e)] + [(w(y), y, z - e * .8) for y, z in poly] + [(x, y, bot) for y, z in poly for x in (x0, w(y))])


def turnings(q, c, a0, a1, n, g=.0):
    """a (hidden) solid's room as it turns: copies side by side"""
    r = uni(q.transform(R3(c, a)[:3].tolist()) for a in np.linspace(a0, a1, n)).simplify(.03); r.num_tri(); return fat(r, g) if g else r


def nose(m):
    both = lambda P: [(two(q), c) for q, c in P]; f, g = FOLD, GRL; N = mh.NOSE; arc = rod(13.75, N, -30, 30, 180); top = lambda y: f[1] - SINK + SLOPE * (y - f[0]); pr = lambda x0, x1, P: hull([(x, *un(u, n)) for x in (x0, x1) for u, n in P])
    band = lambda y0, y1: hull([(x, y, z) for y in (y0, y1) for x in (WMID(y) - 2.7, 30) for z in (50, FZ + .2)])          # over the side panels' ledges it is thinner
    # --- rear half: flat; it ends in an arc about the nose's hinge, close under the windshield
    keep = bx(-2.35, 2.35, 54.0, 80, 55.0, 68.2) + bx(-8.9, 8.9, 53.6, 80, 58, 68.2); post_ = two(hull([on(x, a, b) for x in (0, 1.95) for a, b in ((.5, 1.7), (2.3, 1.7), (2.3, -2.4), (1.0, -3.0))]))
    P = [(q ^ keep, c) for q, c in names(m.parts['spine'].pieces)]; P = [(q, c) for q, c in P if not q.is_empty()]; ring = rod(1.9, N, -5, 5)
    P += [((post_ + hull([(x, y, z) for x in (-1.95, 1.95) for y, z in ((42.0, 55.0), (42.0, 58.0), (49.0, 59.2), (54.6, 64.6), (57, 66.2), (59.2, 65), (59.4, 62), (54, 55.0))])) - ring, 'black')]; pc = two(hull([on(x, a, b) for x in (0, 2.2) for a, b in ((.3, 3), (2.5, 3), (2.5, -.9), (.3, -.9))])); P = AR.tint(P, bx(-2.42, 2.42, 40, 80, 50, 80), 'black', ('orange', 'dark')); P = AR.tint(P, pc, 'orange', ('black',)); P = [(q, c) for q, c in P if not q.is_empty()]
    plate = deck([(f[0] + .13, top(f[0])), (44.6, top(44.6))], 55.0, 0, WMID) - arc - rod(14.2, N, -3.4, 3.4, 180)
    slot = lambda s: pr(LX[0] - LC, LX[1] + LC, [(s * u, n) for u in (-1.5, ARM + LE + .2) for n in (-7, 3)]); turn = lambda c: rod(2.42, c, LX[0] - LC, LX[1] + LC); bore = lambda c: rod(LP + LC, c, 0, 7.25)          # room for the link; its way under the surface; its pins
    tongue = pr(7.6, 14.0, [(-.8, -SINK - TNG), (1.5, -SINK - TNG), (-.8, -3.35), (1.5, -3.35)])
    V, log = clean(both([(plate + tongue, 'orange'), (band(f[0] - 1, 50), 'cut'), (slot(1), 'cut'), (turn(AR_), 'cut'), (bore(AR_), 'cut')])); m.log['spine'] = log; W = uni(q for q, _ in V); W.num_tri(); put(m, 'spine', P=[(q - W, c) for q, c in P] + list(V))
    # --- the links
    link = pr(*LX, [(s * u, n) for s in (1, -1) for u, n in ((ARM + LE, -SINK), (ARM + LE, -2.9), (ARM + .9, -3.6))]) + rod(LP, AR_, 2.72, 7.0) + rod(LP, AF_, 2.72, 7.0); link = ev(link)
    for suf, f_ in (('A', lambda q: q), ('B', lambda q: q.mirror([1, 0, 0]))):
        m.add('hlink_' + suf, 'spine', [(f_(link), C['orange'])], 'hood link'); put(m, 'hlink_' + suf, P=[(f_(link), 'orange')])
    m.parts['hood'].parent = 'hlink_A'
    # --- front half: flat; its rear lip lies over the rear half's tongue, its front lip over the grille's hinge
    y0 = g[0] - 1.75; plate = deck([(f[0] - .13, top(f[0])), (y0, top(y0))], 54.3, 0, WMID, .9)
    under_lip = barrel(g, GR + .3, ((-1, GK[0] - .15), (GK[1] + .15, 14.95))) + hull([(x, y, z) for x in (-1, 14.95) for y, z in ((g[0] - 4, 50), (g[0] - 4, g[1] + .1), (g[0] - GR - .3, g[1] + .1), (g[0], g[1] - 1.0), (g[0] + 1.2, 54.0), (g[0] + 1.2, 50))])
    eyes = hull([(x, y, z) for x in GK for y, z in ((g[0] + 3.0, 54.3), (g[0] + 3.0, 57), (g[0], g[1] + 1.9), (g[0] + 1.0, 54.3))]) + rod(GR, g, *GK)
    body = [(plate, 'orange'), (band(0, f[0] + 2), 'cut'), (rod(2.72, AR_, -1, 30), 'cut'), (rod(3.35, AR_, 7.3, 14.3) ^ pr(7, 15, [(-9, -9), (9, -9), (-9, -SINK - LIP), (9, -SINK - LIP)]), 'cut'), (slot(-1), 'cut'), (turn(AF_), 'cut'), (bore(AF_), 'cut'), (under_lip, 'cut'), (eyes, 'orange'), (rod(GP + .27, g, GK[0] - 1, GK[1] + 1), 'cut')]
    # room for the eyes that the side panels carry in under it: they leave it aslant to their axis
    pk = lambda x, t0: [(x, yax(x) + t, z) for t, z in ((t0, 50), (1.85, 50), (1.85, FZ + .4), (t0, FZ + .7), (1.0, FZ + BR + .28), (t0 + .8, FZ + BR + .28))]; body += [(hull(pk(IK[0] * AXD[0] + 5.6, -1.8) + pk(14.6, -3.75)), 'cut'), (hull([(x, y, z) for x in (14.1, 30) for y, z in INL(.25)]), 'cut')]
    V, log = clean(both(body)); m.log['hood'] = log; put(m, 'hood', P=list(V)); hd_ = m.parts['hood'].solid
    # --- the grille: the frame and slats as they were; over them the nose
    old = bx(-60, 60, -20, 60, 52.35, 80) + bx(-60, 60, 1.7, 60, 47.6, 80) + two(bx(16.05, 60, 1.0, 60, 46.8, 80)); G_ = [(q - old, c) for q, c in names(m.parts['grille'].pieces)]; G_ = [(q, c) for q, c in G_ if not q.is_empty()]
    w = lambda y: float(np.interp(y, [-3, 1.5, 4], [11.4, 14.9, 16.05])); yc = y0 - .3; prof = [(-2.4, 51.6), (1.1, 54.2), (1.5, 55.0), (yc, top(yc))]
    cap = hull([(x, y, z) for y, z in prof for x in (0, w(y) - 1.0)] + [(w(y), y, z - .9) for y, z in prof] + [(x, y, z) for y, z in ((-2.4, 51.0), (1.6, 51.0), (yc, 54.0)) for x in (0, w(y))])
    spans = ((0, GK[0] - .3), (GK[1] + .3, 14.6)); arm = uni(hull([(x, y, z) for x in sp for y, z in ((yc - 1.0, 53.6), (yc - 1.0, g[1] - .2), (g[0] - .9, g[1] - .1), (g[0] - .2, g[1] - 1.3), (g[0] - 1.2, 53.6))]) for sp in spans)
    kn = barrel(g, GR + .3, ((GK[0] - .3, GK[1] + .3),)) + hull([(x, y, z) for x in (GK[0] - .3, GK[1] + .3) for y, z in ((yc + .02, 50), (yc + .02, 60), (g[0] + 6, 60), (g[0] + 6, 50))])
    ends = barrel(g, GR, spans); under = turnings(hd_ ^ bx(-60, 60, g[0] - 3.0, 30, 0, 90), g, 0, -90, 13, .2) - two(ends); under.num_tri(); V, log = clean(both([(cap, 'orange'), (arm + ends, 'dark'), (kn, 'cut'), (barrel(g, GP, ((GK[0] - 1.2, GK[1] + 1.2),)), 'steel')]))
    W = uni(q for q, _ in V); W.num_tri(); m.log['grille'] = log; put(m, 'grille', P=[(ev(ev(q - W) - under), c) for q, c in G_] + [(ev(q - under), c) for q, c in V])


def fits(m, poses):
    """hidden walls that the finished nose leans against on the robot are cut to its shape"""
    inv = np.linalg.inv; rel = lambda a, b, q: (inv(q[a]) @ q[b])[:3].tolist(); k = next(i for i, s in enumerate(m.strokes) if s[1].startswith('nose: the rear half'))
    import kin
    Q = [kin.apply(m, poses[k], m.strokes[k][2], t) for t in np.linspace(.8, 1, 15)]
    # the hood's rear half has a recess under it for the stiffening rib of the torso's wall; only what still meets is cut from the wall
    g = uni((m.parts['cab'].solid ^ bx(-15, 15, 44, 125, 20, 62)).transform(rel('spine', 'cab', q)) ^ bx(-15, 15, 24, 46, 54, FOLD[1] - 1.75) for q in Q); g.num_tri(); put(m, 'spine', cut=ev((fat(g, .32) ^ bx(-16, 16, FOLD[0] + 2.2, 46, 50, FOLD[1] - 1.6)) + bx(-2.6, 2.6, FOLD[0] - 1, FOLD[0] + 16, 50, FOLD[1] - 1.6)))
    put(m, 'cab', add=[(ev(bx(-2.25, 2.25, 103, 107.1, 32.0, 50.0) + hull([(x, y, z) for x in (-2.25, 2.25) for y, z in ((104, 31), (112, 31), (107.1, 36), (104, 36))]) - m.parts['cab'].solid), 'dark')])
    for a, L_ in (('cab', ('spine', 'hood')), ('grille', ('spine',)), ('waist', ('spine', 'hood'))):
        g = uni(m.parts[b].solid.transform(rel(a, b, q)) for b in L_ for q in Q); g.num_tri(); g = fat(g, .24 if a == 'cab' else .34); put(m, a, cut=g)
    # the neck's plug in the windshield's post turns through the cab
    q = poses[-1]; nose_ = (m.parts['hood'].solid ^ bx(-2.8, 2.8, 0, 18, 0, 90)).transform(rel('spine', 'hood', q)); put(m, 'spine', cut=ev(uni(swept(M.hull(d), FOLD, 0, 75, 5, .3) for d in nose_.decompose()) ^ bx(-2.6, 2.6, 43.9, 60, 58.0, 90)))
    sp = m.parts['spine'].solid ^ bx(-2.6, 2.6, 40, 70, 58.6, 90); W = []
    for y0, y1 in ((40, 47), (47, 51), (51, 55), (55, 62)):
        W += [swept(M.hull(d), mh.NOSE, -90, 90, 9.0, .3) for d in (sp ^ bx(-5, 5, y0, y1, 0, 100)).decompose() if d.volume() > .02]
    put(m, 'chest', cut=ev(ev(uni(W)) - rod(2.75, mh.NOSE, -20, 20)))


# ------------------------------------------------------------------ the sides: hood panels, front edge over the headlights
# The two panels of a side fold on an axis in their surface. Its eyes all stand under the hood's middle.
AX0, AXD, AXN, FZ = AR.F0, AR.FD, AR.FN, AR.FZ
IK = (0.5, 2.8, 3.1, 8.4, 8.7, 12.4)       # along the axis: the fender's first eye, the panel's, the fender's second: all under the hood's middle
WP, WB = ((1.4, 4), (7.5, 10.8)), ((1.1, 2.9), (8.6, 11.1))        # the panel's pins, their bores in the fender's eyes
yax = lambda x: float(AX0[1] + (x - AX0[0]) * AXD[1] / AXD[0])


def arod(r, s0, s1, n=40):
    return cyl(AR.at(s0, 0, FZ), AR.at(s1, 0, FZ), r, n=n)


def aedge(r, s0, s1, corners=STEP):
    return hull([AR.at(s, r * np.cos(np.radians(t)), FZ + r * np.sin(np.radians(t))) for s in (s0, s1) for t in corners])


# the truck gets wider in front: what lies outside x = 43 is drawn out, the wheel moves out as it is
WIDE = 6.0
STANCE = lambda x: np.where(x > 43.0, 43.0 + (x - 43.0) * (1 + WIDE / 8.2), x)


def stretch(m, n, f):
    p = m.parts[n]; s = 1 if n.endswith('A') else -1; g = lambda q: q.warp_batch(lambda v: np.c_[s * f(s * v[:, 0]), v[:, 1:]]); p.solid = g(p.solid); p.solid.num_tri(); p.pieces = [(g(q), c) for q, c in p.pieces]


def wider(m):
    for suf in 'AB':
        s = 1 if suf == 'A' else -1; f = lambda q: q if s > 0 else q.mirror([1, 0, 0])
        w = m.parts['fwh_' + suf]; T = np.eye(4); T[0, 3] = s * WIDE; moved(m, 'fwh_' + suf, T); fe = m.parts['fender_' + suf]; zone = f(cyl((31.35, *mh.SHT), (60, *mh.SHT), 13.0, n=64)); axle = fe.solid ^ zone; axle = axle.translate([s * WIDE, 0, 0]); col = [(q ^ zone).translate([s * WIDE, 0, 0]) for q, c in fe.pieces]; cc = [c for q, c in names(fe.pieces)]
        P = [(q - zone, c) for q, c in names(fe.pieces)]; P = [(q, c) for q, c in P if not q.is_empty()]; fe.solid = fe.solid - zone; fe.solid.num_tri(); fe.pieces = [(q, C[c]) for q, c in P]; stretch(m, 'fender_' + suf, STANCE); stretch(m, 'crown_' + suf, STANCE)
        fe = m.parts['fender_' + suf]; P = names(fe.pieces) + [(q, c) for q, c in zip(col, cc) if not q.is_empty()]; hub = f(rod(9.5, mh.SHT, 30.6, 31.35 + WIDE - .9, 64) + rod(5.0, mh.SHT, 31, 31.4 + WIDE, 48)); W = uni(q for q, _ in P); put(m, 'fender_' + suf, P=P + [(hub - W, 'dark')])


def sides(m):
    """the hood's side: two large planes that meet in a hairline"""
    mir = lambda q: q.mirror([1, 0, 0]); front = AR.slab(-40, 90, -60, -.13, 0, 90); rear = AR.slab(-40, 90, .13, 80, 0, 90); plan = lambda e: [(-1, -5), (WMID(0) + e, -5), (WMID(2) + e, 2), (WMID(24) + e, 24), (WMID(24) + e, 70), (-1, 70)]
    s0, s1 = (18.0 - 6) / AXD[0], (50.45 - 6) / AXD[0]; T = lambda s, t, z: AR.at(s, t, z); XO = 50.6; Z1 = FZ - .1; XC, XB = 47.4, 15.6          # (the headlights' corner; the ledge under the hood's middle starts here)
    mid = ev(hull([(x, y, z) for x, y in plan(.3) for z in (UNDER, 90)]) - (hull([(x, y, z) for x, y in plan(3) for z in (UNDER - 1, Z1 - .02)]) - hull([(x, y, z) for x, y in plan(-2.35) for z in (40, 90)]))); room = bx(12, XC + .28, -10, 9.3, 28.4, 47.12)
    seat = lambda c: uni(arod(BR + c, *IK[i:i + 2]) for i in (0, 2, 4))
    # --- fender: everything above z = 47.1 in front of the fold is new; a tongue along the fold carries the panel's lip
    old = front ^ bx(3, 47.3, -5, 31, 47.1, 70) + hull([(x, y, z) for x in (3, 60) for y, z in ((-5, 47.1), (22, 47.1), (22, 70), (-5, 70))]); old = ev(old + room)
    slope = hull([(XB, 1.0, 52.6), (30, 1.0, 51.4), (XC, 1.0, 50.0), (XO, 4.7, 49.8), (XO, yax(XO) - .13, Z1), (XB, yax(XB) - .13, Z1), (XB, 8, 53.8)] + [(x, y, 47.15) for x, y in ((XB, 1.4), (XC - .2, 1.4), (XO, 5.1), (XO, yax(XO) - .13), (XB, yax(XB) - .13))])
    tongue = hull([T(s, t, z) for s in (12.9, s1 - .2) for t, z in ((-.6, 47.3), (1.2, 47.3), (1.2, Z1 - TNG), (-.6, Z1 - TNG))])
    low = hull([(x, y, z) for x, y in ((5.6, 9.6), (5.6, yax(5.6) - .3), (16.6, yax(16.6) - .3), (16.6, 9.0), (8.0, 9.0)) for z in (47.0, UNDER)])
    fe = lambda a, b: arod(BR, a, b) + hull([T(s, t, z) for s in (a, b) for t, z in ((-3.4, 47.2), (.5, 47.2), (.5, FZ - BR - .3), (-3.4, FZ - BR - 1.0))]) + hull([T(s, t, z) for s in (a, b) for t, z in ((-1.4, FZ - BR - .5), (.6, FZ - BR - .5), (.7, FZ - 1.2), (-.95, FZ - 1.2))])
    fr = lambda a, b: arod(BR + .3, a - .3, b + .3) + AR.slab(a - .3, b + .3, -4.7, .8, 46.9, FZ - .8)
    # the fender's second eye wears a cover that closes the pocket it stands in, flush with the hood's middle
    out_ = deck([(FOLD[0] + 4, FOLD[1] - SINK + SLOPE * 4), (4.0, FOLD[1] - SINK + SLOPE * (4.0 - FOLD[0]))], 50, 0, WMID, .9); wall = lambda q: ev(q ^ out_)
    cover = wall(hull([(x, y, z) for x in (12, 22) for y, z in INL() if z > 55] + [(x, y, z) for x in (12, 22) for y, z in ((17.95, 53.6), (21.3, 53.6), (24.2, 54.6))]) ^ AR.slab(CS, 20, -20, 20, 40, 80)); cover_room = AR.slab(CS - .25, 14.5, -5.2, 5.0, FZ - 2.0, 70)
    # the front corner: the slatted side lens and its frame; the seam to the headlight runs down the corner's edge
    corner = hull([(x, y, z) for x, y in ((XC + .3, 1.5), (57.3, 12.6), (57.3, 22.5), (XC + .3, 22.5)) for z in (28.95, 45.4)] + [(XC + .3, 2.2, 47.2), (56.4, 13.2, 46.6), (56.4, 22.5, 46.6), (XC + .3, 22.5, 47.2)])
    d = np.array([57.3 - XC, 12.6 - 1.1]) / np.hypot(57.3 - XC, 12.6 - 1.1); nn = np.array([d[1], -d[0]]); m.CORNER = lens = lambda u0, u1, b0, b1, z0, z1: hull([(XC + d[0] * u + nn[0] * b, 1.1 + d[1] * u + nn[1] * b, z) for u in (u0, u1) for b in (b0, b1) for z in (z0, z1)])
    F = [(slope, 'orange'), (tongue, 'orange'), (low, 'orange'), (seat(.3), 'cut'), (corner, 'orange'), (lens(-1, 14.2, -1.6, .5, 35.2, 46.1) ^ bx(XC + .3, 60, 0, 60, 0, 60), 'silver'), (lens(1.6, 13.0, -.5, 3, 36.6, 44.8), 'cut'), (lens(1.6, 13.0, -1.4, -.5, 36.6, 44.8), 'black')]
    F += [(lens(1.6, 13.0, -1.4, .22, 37.0 + 1.62 * i, 37.95 + 1.62 * i), 'amber') for i in range(5)] + [(fe(*IK[:2]) + wall(fe(*IK[4:])) + cover, 'orange'), (uni(arod(PR + .27, a, b) for a, b in WB), 'cut')]
    # --- panel: its underside (the robot's shoulder) stays, its top is new
    sb = (XB - 6) / AXD[0]; lid_ = hull([T(sb, .13, Z1), T(s1, .13, Z1), (XB, 48.8, 58.0), (30.0, 48.8, 57.8), (46.0, 48.5, 56.4), (50.45, 48.4, 55.4)] + [(x, y, 53.9) for x, y in ((XB, 48.8), (43.0, 48.5))] + [T(sb, .13, 50.4), T(s1, .13, 50.4), (XB, 45.2, 50.4), (43.0, 45.2, 50.4), (50.45, 48.4, 50.4)])
    flange = hull([(x, y, z) for x, y in ((47.3, yax(47.3) + 1.2), (50.45, yax(50.45) + 1.2), (50.45, 48.4), (43.0, 48.4), (43.0, 46.4)) for z in (47.9, 53.0)])
    lowp = hull([(x, y, z) for x, y in ((5.6, yax(5.6) + .3), (5.6, 37), (10.5, 44.4), (18.2, 45.2), (18.2, yax(18.2) + .3)) for z in (49.5, UNDER)])
    lip = hull([T(s, t, z) for s in (12.6, s1 + 2) for t, z in ((-1, 40), (1.5, 40), (1.5, Z1 - LIP), (-1, Z1 - LIP))])
    we = lambda a, b: arod(BR, a, b) + hull([T(s, t, z) for s in (a, b) for t, z in ((.3, FZ - 1.2), (1.2, FZ - .8), (2.6, 53.5), (2.6, 50.0), (.3, 50.0))])
    W = [(lid_, 'orange'), (flange - bx(40, 48.4, 31.0, 38.4, 46, 49.1), 'orange'), (lowp, 'orange'), (lip, 'cut'), (we(*IK[2:4]), 'orange'), (fr(*IK[:2]) + fr(*IK[4:]) + (cover_room ^ bx(0, WMID(24) + .3, 0, 60, 0, 90)), 'cut'), (uni(arod(PR, a, b) for a, b in WP), 'steel')]
    # (over the eyes the panels end lower: the hood's middle lies there; the eyes themselves reach up into it)
    eyes_ = ev(uni([arod(PR + .02, WP[0][0], WP[1][1]), wall(seat(.02)), fe(*IK[:2]), wall(fe(*IK[4:])), we(*IK[2:4]), cover])); mid = ev(mid - eyes_)
    pw = m.parts['wing_A']; pf = m.parts['fender_A']; upw = ev(rear ^ (bx(3, 60, 10, 60, 50.4, 70) + bx(42.9, 60, 44, 60, 47.0, 70) + bx(47.2, 60, 10, 60, 47.0, 70))); hingew = ev(AR.slab(-10, 46, -9, 5.4, 47.05, 70)); old = ev(old + lens(-3, 16, -1.7, 12, 28.4, 47.2))
    A = [(q - upw - hingew, c) for q, c in names(pw.pieces)]; V, log = clean(W + [(mid, 'cut')]); Y = ev(uni(q for q, _ in V)); m.log['wing_A'] = log; A = [(q - Y - lip, c) for q, c in A]; fillw = ev((AR.slab(s0 - 14, s1, .2, 5.4, 48.9, 50.6) ^ bx(5.6, 47.2, 0, 60, 0, 90)) - Y - fr(*IK[:2]) - fr(*IK[4:]) - lip); A = [(q, c) for q, c in A if not q.is_empty()] + [(fillw, 'orange')] + list(V)
    gr = bx(-1, 16.25, -20, 6.1, 44, 70); B = [(q - old - hingew, c) for q, c in names(pf.pieces)]; V, log = clean(F + [(mid, 'cut'), (gr, 'cut'), (room, 'cut')]); Y = ev(uni(q for q, _ in V)); m.log['fender_A'] = log; fillf = ev((AR.slab(-10, s1 + .3, -9, -.13, 45.7, 47.4) ^ bx(5.6, 47.4, 9.6, 60, 0, 90)) - Y); B = [(q - Y - fillf, c) for q, c in B]; B = [(q, c) for q, c in B if not q.is_empty()] + [(fillf, 'orange')] + list(V)
    for n, P in (('wing', A), ('fender', B)):
        put(m, n + '_A', P=P); put(m, n + '_B', P=[(mir(q), c) for q, c in P])


def corners(m):
    """behind the hood's side the mudguard fills the corner up to the cab"""
    q = mh.rnd(hull([(35.2, 49.1, 57.0), (45.6, 49.1, 55.7), (50.6, 49.1, 53.9), (35.2, 57.2, 55.9), (43.6, 57.2, 54.2), (50.6, 57.2, 50.6)] + [(x, y, 46.6) for x in (35.2, 50.6) for y in (49.1, 57.2)]), .2)
    zone = bx(34.6, 60, 48.4, 56.9, 47.2, 70)
    for suf in 'AB':
        f = (lambda q: q) if suf == 'A' else (lambda q: q.mirror([1, 0, 0])); n = 'crown_' + suf; J = [(ev(a - f(zone)), 'orange' if c == 'dark' else c) for a, c in names(m.parts[n].pieces)]; W = f(q); put(m, n, P=[(ev(a - W), c) for a, c in J if not a.is_empty()] + [(W, 'orange')])


# ------------------------------------------------------------------ headlights
def lamps(m):
    """two square lenses in a bright frame; the frame and a third, slatted lens run round the corner onto the fender"""
    P = [(q ^ bx(12, 45.8, 3.6, 30, 0, 90), c) for q, c in names(m.parts['lamp_A'].pieces)]; P = [(q, c) for q, c in P if not q.is_empty()]; lens = m.CORNER; pl = [(16.15, 1.4), (47.35, 1.4), (47.4, 1.8), (47.4, 6.2), (45.2, 8.9), (16.15, 8.9)]
    V = lambda q: verts(q); path = [(a, 0, 0) for a in np.arange(0, 91, 7.5)] + [(90, 0, CH.LIFT), (90, CH.FWD, CH.LIFT), (90, CH.FWD - CH.BACK, CH.LIFT)]; path2 = [(90, 0, 0), (90, CH.FWD, CH.LIFT)]
    slot_ = uni(hull(np.vstack([V(p0), V(p1)])) for w in (path, path2) for a, b in zip(w[:-1], w[1:]) for p0, p1 in zip(CH.arm(.3, *a), CH.arm(.3, *b))); slot_.num_tri(); dots = uni(M.sphere(.62, 16).translate([CH.FX + d, CH.FY, CH.FZ - h - CH.PH - .3]) for d, h in ((0, 0), (CH.FWD, CH.LIFT), (CH.FWD - CH.BACK, CH.LIFT)))
    ft = lambda y0, y1, z0, z1, xs=(16.15, 47.35): hull([(x, y, z) for x in xs for y in (y0, y1) for z in (z0, z1)]); shell_ = hull([(x, y, z) for x, y in pl for z in (28.85, 46.95)]) ^ (bx(0, 60, -5, 3.7, 0, 90) + bx(43.6, 60, -5, 9, 0, 90))
    Q = [(shell_, 'orange'), (ft(.6, 2.0, 35.2, 46.1, (18.2, 47.38)), 'silver')]
    for a, b in ((19.6, 32.0), (33.2, 45.6)):
        Q += [(ft(-2, 1.25, 36.8, 44.6, (a, b)), 'cut'), (ft(1.2, 2.2, 36.8, 44.6, (a, b)) + hull([(x, y, z) for x in (a + .35, b - .35) for y, z in ((1.4, 37.1), (1.4, 44.3), (.75, 38.6), (.75, 42.8))]), 'amber')]
    Q += [(uni(hull([(x, y, z + a) for x in (18.2, 45.4) for y, a in ((1.0, -.35), (1.0, .35), (1.75, 0))]) for z in (31.0, 33.0)), 'cut'), (slot_, 'cut'), (dots, 'cut'), (hull([(x, y, z) for y in (3.0, 12) for x, z in ((44.6, 47.1), (48, 47.1), (48, 45.7))]), 'cut')]          # (its upper outer edge passes the windshield's foot)
    W, log = clean(P + Q); m.log['lamp_A'] = log
    for suf in 'AB':
        put(m, 'lamp_' + suf, P=[(q if suf == 'A' else q.mirror([1, 0, 0]), c) for q, c in W])
    v0 = verts(m.parts['lamp_A'].solid); v0 = v0[v0[:, 0] > 36]; at_ = lambda a: (lambda T: v0 @ T[:, :3].T + T[:, 3])(AR.about((CH.FX, CH.FY, 0), (0, 0, 1), a)); tip = uni(hull(np.vstack([at_(a), at_(a + 6)])) for a in range(0, 90, 6))
    tip = ev(M.batch_boolean([tip.translate((np.array(d) * .33).tolist()) for d in ((0, 0, 0), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, 0, 1), (0, 0, -1))], OpType.Add).translate([-(mh.SH_OUT + mh.SH_TEL), 0, 0]))
    for n in ('fender_', 'vent_'):
        for suf in 'AB':
            put(m, n + suf, cut=tip if suf == 'A' else tip.mirror([1, 0, 0]))


# ------------------------------------------------------------------ the bumper
def bumper(m):
    """each half: a body-coloured panel, a bright corner guard with two tubes round the corner, half of the tow bar. The halves part under a clevis that belongs to one of them"""
    H = lambda pts, r=0.0: mh.rnd(hull(pts), r) if r else hull(pts); mir = lambda q: q.mirror([1, 0, 0])
    back = [(q ^ bx(0, 47.3, 5.6, 40, 0, 60), c) for q, c in names(m.parts['bump_A'].pieces)]; back = [(q, c) for q, c in back if not q.is_empty()]
    P = [(H([(17.2, 1.4, 11.5), (17.2, 1.4, 27.2), (44.0, 1.4, 11.5), (44.0, 1.4, 27.6), (19.5, -.2, 13.2), (19.5, -.2, 25.0), (42.0, -.2, 13.2), (42.0, -.2, 25.4), (17.2, 6.4, 9.2), (17.2, 6.4, 28.0), (46.5, 6.4, 9.2), (46.5, 6.4, 28.3)], .3), 'orange')]
    P += [(H([(22.6, -.9, 12.4), (22.6, -.9, 22.6), (24.4, -.9, 24.6), (37.6, -.9, 24.6), (39.4, -.9, 22.6), (39.4, -.9, 12.4), (21.6, 1.5, 10.6), (40.4, 1.5, 10.6), (21.6, 1.5, 23.4), (24.0, 1.5, 25.9), (38.0, 1.5, 25.9), (40.4, 1.5, 23.4)], .3), 'orange')]
    # corner: the wing's end under the fender, the guard on it
    P += [(H([(43.0, 1.4, 10.0), (43.0, 1.4, 28.0), (47.6, 1.8, 10.0), (47.6, 1.8, 28.0), (56.6, 12.4, 10.0), (56.6, 12.4, 28.0), (56.4, 16.6, 10.0), (56.4, 16.6, 28.0), (43.0, 16.6, 10.0), (43.0, 16.6, 28.0)], .3), 'orange')]
    P += [(H([(44.4, -.4, 10.0), (44.4, -.4, 27.4), (49.4, .9, 10.0), (49.4, .9, 27.4), (44.4, 5, 10.0), (44.4, 5, 27.4), (50.6, 6.8, 10.0), (50.6, 6.8, 27.4)], .35), 'silver')]
    for z in (14.3, 23.0):
        P += [(uni([cyl((48.4, 3.4, z), (54.8, 9.6, z), 3.0, n=32), M.sphere(3.0, 32).translate([54.8, 9.6, z]), cyl((54.8, 9.6, z), (55.0, 16.2, z), 3.0, n=32)]), 'silver')]
    P += [(uni(cyl((46.8, 1.6, z), (46.6, -.35, z), .95, n=20) for z in (12.4, 25.0)), 'steel')]
    # middle: a bright chin that carries the grille's frame on, a dark intake under it, the tow bar
    P += [(H([(0, -3.4, 16.9), (0, -4.0, 18.6), (0, -3.2, 20.7), (12.6, -3.0, 16.9), (14.2, -3.4, 18.6), (15.6, -2.6, 20.7), (17.6, 5.6, 20.7), (17.6, 5.6, 16.4), (0, 5.6, 16.4), (0, 5.6, 20.7)], .25) ^ bx(.1, 60, -20, 60, 0, 90), 'silver'), (uni(hull([(x + a, y, z) for a in (-.17, .17) for y, z in ((-6, 16), (-6, 21), (-2.9, 21), (-3.05, 18.6), (-2.6, 16))]) for x in (0, 4.0, 8.0, 12.0)), 'cut')]
    P += [(bx(.12, 18.0, 1.2, 5.7, 9.2, 16.6), 'black')] + [(H([(x + a, .3, z) for a in (-.45, .45) for z in (9.6, 16.8)] + [(x + a, 1.6, z) for a in (-.6, .6) for z in (9.4, 16.8)]), 'dark') for x in (4.2, 7.4, 10.6, 13.8)]
    # the clevis in the middle: two plates with a slot between them, and the halves part in the slot
    P += [(H([(.14, y, z) for y, z in ((-4.9, 9.2), (-5.7, 10.4), (-5.7, 13.0), (-4.6, 14.8), (1.4, 14.8), (1.4, 9.0))] + [(2.7, y, z) for y, z in ((-4.6, 9.3), (-5.3, 10.5), (-5.3, 12.9), (-4.4, 14.5), (1.4, 14.5), (1.4, 9.2))], .1), 'steelL'), (hull([(x, y, z) for x in (-1, .75) for y in (-9, -3.2) for z in (8, 20)]) ^ bx(-1, .75, -9, -3.2, 8, 15.2), 'cut'), (cyl((1.4, -4.3, 12.6), (3.1, -4.3, 12.6), 1.0, n=6), 'steel')]
    P += [(H([(14.8, -3.0, 16.6), (18.2, -2.4, 16.6), (16.4, -5.6, 9.2), (19.8, -5.0, 9.2), (14.8, 2.0, 16.6), (18.2, 2.0, 16.6), (16.4, .8, 9.0), (19.8, .8, 9.0), (16.4, -5.4, 12.0), (19.8, -4.8, 12.0)], .35), 'silver'), (cyl((.12, -3.9, 10.9), (17.0, -3.9, 10.9), 1.55, n=36), 'silver'), (cyl((18.4, -5.9, 10.9), (18.4, -4.0, 10.9), 1.0, n=6), 'steel')]
    low = [(q ^ bx(-5, 60, -8, 40, 8.9, 28.5), c) if c != 'cut' else (q, c) for q, c in P]
    # nothing of it reaches further from the hinge than the old one did, in front of the wheel nothing stands behind y = 17
    c = (8.4, 14.8); fe = m.parts['fender_A'].solid ^ bx(-1, 60, 3, 28, 4, 30); fe = ev(fe).simplify(.04); W = [d for x0 in range(0, 60, 6) for y0 in (3, 9, 15, 21) for d in (fe ^ bx(x0, x0 + 6.02, y0, y0 + 6.02, 0, 40)).decompose() if d.volume() > .02]
    way = ev(uni(swept(M.hull(d) if M.hull(d).volume() < 1.6 * d.volume() else d, c, 0, -180, 12, .28) for d in W)); low = [(q, k) if k == 'cut' else (ev(q - way), k) for q, k in low]
    V, log = clean([(q, c) for q, c in low if not q.is_empty()]); X = uni(q for q, _ in V); X.num_tri(); m.log['bump_A'] = log; A = [(q - X, c) for q, c in back]; A = [(q, c) for q, c in A if not q.is_empty()] + list(V)
    for n in 'AB':
        put(m, 'bump_' + n, P=[(q if n == 'A' else mir(q), c) for q, c in A])


# ------------------------------------------------------------------ what shows round the foot of the windshield
def cowl(m, poses):
    """the lower cab reaches up under the windshield's foot: a dark louvred cowl, cut free of all that passes over it"""
    pr = [(44.8, 53.6), (44.8, 57.0), (48.6, 58.5), (57.0, 58.5), (57.0, 53.6)]; b = hull([(s * x, y, z) for s in (1, -1) for x, k in ((0, 0), (30, .5), (40.6, 2.5)) for y, z in [(y + (k if y < 50 else 0), z - (.6 if x > 35 and z > 55 else 0)) for y, z in pr]]); inv = np.linalg.inv; import kin
    near = {}; Q = [poses[0]]
    for i, s in enumerate(m.strokes):
        if 24 <= i < 40:
            continue
        far = max([abs(x[4]) / 1.6 if x[0] == 'rot' else np.linalg.norm(x[2]) / 1.2 for x in s[2]] + [3]); Q += [kin.apply(m, poses[i], s[2], t) for t in np.linspace(0, 1, int(min(far, 112)) + 1)[1:]]
    cb = np.array(b.bounding_box()); G_ = []
    for n, p in m.parts.items():
        if n == 'cab' or n[:4] in ('rwh1', 'rwh2', 'thig', 'rbod', 'calf', 'heel', 'toe_', 'claw', 'tail'):
            continue
        s0 = p.solid.simplify(.05); bb = np.array(s0.bounding_box()); cc = np.array([(x, y, z) for x in bb[[0, 3]] for y in bb[[1, 4]] for z in bb[[2, 5]]]); seen = set(); mine = []; s0 = plain(s0)
        for q in Q:
            T = inv(q['cab']) @ q[n]; k = np.round(T[:3], 2).tobytes()
            if k in seen:
                continue
            seen.add(k); v = cc @ T[:3, :3].T + T[:3, 3]
            if (v.min(0) < cb[3:]).all() and (v.max(0) > cb[:3]).all():
                w = s0.transform(T[:3].tolist()) ^ b
                if w.volume() > .001:
                    mine.append(w.simplify(.06))
        if mine:
            G_.append(plain(uni(mine).simplify(.08)))
    g = plain(uni(G_).simplify(.08)) if G_ else M(); g = ev(M.batch_boolean([g.translate((d * .36).tolist()) for d in D14[:6]] + [g], OpType.Add)).simplify(.05); best = None
    for x1 in np.arange(41.0, 35, -.5):
        for y0 in np.arange(48.6, 53, .4):
            for z1 in np.arange(58.4, 55.5, -.3):
                v = (x1 - 33) * (56.6 - y0) * (z1 - 53.7)
                if best is None or v > best[0]:
                    t = bx(33, x1, y0, 56.6, 53.7, z1)
                    if (t ^ g).volume() + (t.mirror([1, 0, 0]) ^ g).volume() < .01:
                        best = (v, t, [round(float(a), 1) for a in (x1, y0, z1)])
    m.log['cowl end'] = best and best[2]
    if best:
        lou = two(uni(bx(34, 60, 49.6 + k * 1.9, 50.4 + k * 1.9, best[2][2] - .7, 60) for k in range(4))); put(m, 'cab', add=[(ev(two(best[1]) - lou) - m.parts['cab'].solid, 'dark')])


# ------------------------------------------------------------------ exhausts: the heat shield with clean blind holes
def shields(m):
    LONG, CUTZ_ = 14.0, 88.5                                    # the pipe is this much longer: all of it above this height moves up
    def longer(q):
        def f(v):
            v = np.array(v); v[:, 2] = np.where(v[:, 2] > CUTZ_, v[:, 2] + LONG, v[:, 2]); return v
        return q.warp_batch(f)
    p = m.parts['stack_A']; J = names(p.pieces); rail = [(q, c) for q, c in J if q.bounding_box()[3] < 41.5]; pipe = [(q, c) for q, c in J if q.bounding_box()[2] > 70 and q.bounding_box()[5] > 92]; pipe = [(ev(longer(q)), c) for q, c in pipe]; pipe.insert(1, (cyl((44.05, 125.75, 94.0), (44.05, 125.75, 95.6), 4.15, n=36) - cyl((44.05, 125.75, 90), (44.05, 125.75, 99), 3.5, n=36), 'steelL'))          # (and a band round it)
    o = lambda e: [(39.3 + max(e, 0) * .6, 117.8 + e), (48.2 - e * .4, 117.8 + e), (50.6 - e, 120.2 + e * .4), (50.6 - e, 131.2 - e * .4), (48.2 - e * .4, 133.6 - e), (39.3 + max(e, 0) * .6, 133.6 - e)]; pr = lambda e, z0, z1: hull([(x, y, z) for x, y in o(e) for z in (z0, z1)])
    cx, cy = 44.05, 125.75; H = []
    for k in range(9):
        z = 59.6 + k * 2.0; d = (0, 1) if k % 2 else (-1, 0, 1)
        for i in ((-1.5, -.5, .5, 1.5) if k % 2 else (-1, 0, 1)):
            H.append(cyl((48.9, cy + i * 2.7, z), (51, cy + i * 2.7, z), .82, n=10))
        for i in ((-.5, .5) if k % 2 else (-1, 0, 1)):
            for y0, y1 in ((117, 119.4), (132.0, 134.4)):
                H.append(cyl((43.9 + i * 2.7, y0, z), (43.9 + i * 2.7, y1, z), .82, n=10))
    P = [(mh.rnd(pr(0, 56.3, 82.0), .25), 'silver'), (pr(-1, 78.4, 79.5) - pr(.55, 78, 80), 'cut'), (uni(H), 'cut'), (pr(1.6, 57.4, 80.8), 'black'), (pr(-1, 79.5, 80.0) - pr(.3, 79, 80.2), 'cut'), (cyl((cx, cy, 81.6), (cx, cy, 83.3), 4.7, n=36), 'dark'), (cyl((cx, cy, 82.0), (cx, cy, 84.0), 4.25, n=36), 'steel')] + pipe + rail
    V = layers(P); U = ev(uni(q for q, _ in V)); old = p.solid; m.log['stack_'] = [round(old.volume()), round(U.volume()), U.num_tri(), len(U.decompose())]
    for suf in 'AB':
        f = (lambda q: q) if suf == 'A' else (lambda q: q.mirror([1, 0, 0])); put(m, 'stack_' + suf, P=[(f(q), c) for q, c in V])


def deck_hinges(m):
    """the long hinges of the deck plates: no round barrels but flat rails, level with the plates, that frame the deck's vents; the plate's own eyes run on into the plate without a seam"""
    import legs_i as I
    TOP, R, BORE = 1.45, 1.86, I.HP + .25; ax = {q[1]: q[2] for _, _, mv in m.strokes for q in mv if q[1] in ('calf1_', 'calf2_')}
    for kind, own, plates in (('calf', 'rbody_A', ('calf1_', 'calf2_')), ('heel', 'heel_A', ('hpl1_', 'hpl2_'))):
        for pl, key in zip(plates, ('calf1_', 'calf2_')):
            x0, _, z0 = ax[key]; b = m.parts[pl + 'A'].solid.bounding_box(); s = 1 if (b[0] + b[3]) / 2 > x0 else -1; c = lambda r, y0, y1: cyl((x0, y0, z0), (x0, y1, z0), r, n=64)
            pz = I.TOPY - I.HY; at = lambda pts, y0, y1: hull([(x0 + s * u, y, z0 + n) for u, n in pts for y in (y0, y1)]); rail = lambda y0, y1: c(R, y0, y1) ^ at([(-1.18, TOP), (-1.86, .02), (-1.86, -.6), (3, -.6), (3, TOP)], y0, y1)
            probe = lambda n, y: (m.parts[n].solid ^ bx(x0 - .3, x0 + .3, y, y + .02, z0 + 1.15, z0 + 1.6)).volume() > 1e-4; ys = np.arange(b[1] - 2, b[4] + 2, .05); fix, mov = [], []
            for n, out in ((own, fix), (pl + 'A', mov)):
                on_ = [y for y in ys if probe(n, y)]; k = [0] + [i + 1 for i in range(len(on_) - 1) if on_[i + 1] - on_[i] > .12] + [len(on_)]; out += [(on_[a], on_[b_ - 1]) for a, b_ in zip(k, k[1:]) if b_ - a > 20]
            flat_ = at([(-3, TOP), (1.9, TOP), (1.9, 6), (-3, 6)], b[1] - 4, b[4] + 4)
            F = uni(rail(y0, y1) for y0, y1 in fix); W = uni((rail(y0, y1) + at([(0, TOP), (1.2, TOP), (1.95, pz), (2.6, pz), (2.6, -.2), (0, -.2)], y0, y1)) - c(BORE, y0 - 1, y1 + 1) for y0, y1 in mov)
            m.log['rail ' + pl] = [tuple(np.round(v, 1).tolist()) for v in fix + mov] if not (len(fix) == len(mov) + 1) else None
            zone = c(2.6, b[1] - 4, b[4] + 4)
            for suf, f in (('A', lambda q: q), ('B', lambda q: q.mirror([1, 0, 0]))):
                for n, add in ((own[:-1], F), (pl, W)):
                    put(m, n + suf, cut=f(flat_)); put(m, n + suf, add=[(ev(f(add) - m.parts[n + suf].solid), 'green')], tint=[(f(zone), 'green', ('steel', 'steelL', 'silver', 'dark'))])


def strokes(m):
    import kin
    new = {'pec': (HX, OPEN), 'neck': (PIV, None), 'roof': (LID, None), 'lbar': (m.AXL, None), 'hood': (FOLD, None), 'grille': (GRL, None)}; S = []
    for ph, lab, mv in m.strokes:
        if any(q[1] == 'pec' for q in mv):
            lab = lab.replace(f'{CH.OPEN:.0f} degrees', f'{OPEN:.0f} degrees')
        mv = [('rot', q[1], (0.0, *map(float, new[q[1]][0])), q[3], (new[q[1]][1] or q[4]), *q[5:]) if q[1] in new and q[0] == 'rot' else q for q in mv]
        if lab.startswith('nose: the rear half'):          # the half turn of the hood's front half: first its link, then the front half on the link; this timing keeps the headlights clear of the windshield
            h = next(q for q in mv if q[1] == 'hood'); mv = [q for q in mv if q[1] != 'hood'] + [('rot', 'hlink_', (0.0, *map(float, AR_)), h[3], kin.During(h[4] / 2, .378, .86), None, True), ('rot', 'hood', (0.0, *map(float, AF_)), h[3], kin.During(h[4] / 2, .62, 1), None, False)]
        S.append((ph, lab, mv))
    m.strokes = S


def apply(m):
    m.LBAX = next(q[2][1:] for _, _, mv in m.strokes for q in mv if q[1] == 'lbar' and q[0] == 'rot'); 
    import kin, time
    for f in (cab_top, nose, wider, sides, corners, lamps, bumper, shields, deck_hinges, strokes, lambda m: fits(m, kin.run(m)), lambda m: cowl(m, kin.run(m))):
        t = time.time()
        if f.__name__ == '<lambda>':
            for p in m.parts.values():
                p.solid = plain(p.solid); p.pieces = [(plain(q), c) for q, c in p.pieces]
        f(m); m.log['time ' + f.__name__] = m.log.get('time ' + f.__name__, 0) + round(time.time() - t, 1)
