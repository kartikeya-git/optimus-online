"""Chest of model I. Model H's windows were 15 to 20 mm thick blocks that swung out whole. Here only a thin pane opens (3.4 mm, with a slim curved strip on its top that carries the roof lamps);
what was the back of the block is now fixed to the chest: solid, with curved sides and a sill under the windows. Same hinges, same angle, same step as before.
The two panes overlap at the centre post, so the V of the open windows is closed in the middle.
Coordinates: truck frame, side A. (x, t, h): across, up the glass, out of the glass; pt() turns them into truck coordinates."""
import numpy as np
import leg_exact as L
import legs_i as I
from legs_i import bx, clean, M
from leg_exact import hull, cyl, uni
import arms_i as AR

C = I.COL
OP = I.m3d.OpType
H0, H1 = 3.6, 7.0                          # back and front of the pane
OPEN = 36.0                                # the windshield tips this far forward; the glass leans 38 degrees in the truck, so it stands almost upright on the robot
VEE, FRONT = 5.0, 1.5                      # its two halves are a slight V: each turned this far about the centre post, and the post stands this far forward
HX = 57.5, 63.0                            # its hinge (Y, Z): one straight line across the cab
XC = 2.9                                   # half width of the centre post
TOPR = (26.0, 17.4)                        # radius of the chest's rounded top about the hinge, at its inner and at its outer end


def setup(mh):
    global pt, turned, axis_rod, W, mh_
    mh_ = mh; W = mh.pec_x
    pt = lambda x, t, h: (x, *mh.gl(t, h))
    turned = lambda q, a: q.transform(AR.about((0, *HX), (1, 0, 0), a))
    axis_rod = lambda r, x0, x1, n=48: cyl((x0, *HX), (x1, *HX), r, n=n)


def vee(q):
    """a piece of side A's flat half, turned into the V"""
    a = np.array(pt(0, 1, 0)) - np.array(pt(0, 0, 0)); d = np.array(pt(0, 0, 1)) - np.array(pt(0, 0, 0))
    return q.transform(AR.about(np.array(pt(0, 0, 5.3)), a, VEE)).translate((d * FRONT).tolist())


def slab(poly, h0, h1, k=0.0, kb=0.0):
    """a plate on the glass: outline (x, t), from h0 to h1, its front edge rounded by k in three steps, its back edge by kb"""
    lay = [(kb, h0), (0, h0 + kb)] if kb else [(0, h0)]
    lay += [(0, h1 - k), (k * .30, h1 - k * .45), (k, h1)] if k else [(0, h1)]
    return hull([pt(x, t, h) for d, h in lay for x, t in inset(poly, d)])


def inset(poly, d):
    if not d:
        return poly
    P = np.array(poly, float); n = len(P); out = []
    A = np.sum(P[:, 0] * np.roll(P[:, 1], -1) - P[:, 1] * np.roll(P[:, 0], -1)); s = 1 if A > 0 else -1
    for i in range(n):
        a, b, c = P[i - 1], P[i], P[(i + 1) % n]; u, v = (b - a) / np.linalg.norm(b - a), (c - b) / np.linalg.norm(c - b); nu, nv = s * np.array([-u[1], u[0]]), s * np.array([-v[1], v[0]])
        m = nu + nv; out.append(tuple(b + m * d / (1 + nu @ nv)))
    return out


def rounded(poly, r, n=5):
    """the outline with its corners rounded (r: one radius, or one per corner)"""
    P = [np.array(p, float) for p in poly]; R = r if hasattr(r, '__len__') else [r] * len(P); out = []
    for i, p in enumerate(P):
        a, b = P[i - 1] - p, P[(i + 1) % len(P)] - p; la, lb = np.linalg.norm(a), np.linalg.norm(b); k = min(R[i], la * .49, lb * .49)
        if k < .05:
            out.append(tuple(p)); continue
        for s in np.linspace(0, 1, n):
            q = (1 - s) ** 2 * (p + a / la * k) + 2 * s * (1 - s) * p + s ** 2 * (p + b / lb * k); out.append(tuple(q))
    return out


def whole(P):
    return M.batch_boolean([q for q, _ in P], OP.Add)


XR, LOW = 40.2, -5.8                       # the windshield's outer edge and its foot
GLASS = [(4.6, -2.5), (37.3, -2.5), (37.3, 18.5), (4.6, 18.5)]          # one of its two panes: a rectangle


def half(x0=-1.0):
    return rounded([(x0, LOW), (XR, LOW), (XR, 21.0), (x0, 21.0)], [0, 2.4, 2.4, 0])


def pane():
    """-> pieces of the windshield (without hinge and roof bar), side A's half; the other is its mirror image and they are one part"""
    P = [(slab(half(), H0, H1, 1.2), 'orange')]; g = rounded(GLASS, 1.8)
    turn = bx(30, 60, 20, 70, 40, 60.2) - M.cylinder(30, 54.9, 54.9, 180).translate([0, 85.5, 35])       # the outer foot is rounded: the lower cab's doors pass here as the chest turns
    P.append((slab(inset(g, -1.1), H1 - .55, H1 + 3), 'cut'))                                                 # a step round the glass
    P.append((slab(inset(g, -1.05), H0 + .8, H1 - .75), 'black')); P.append((slab(g, H1 - 1.5, H1 + 3), 'cut')); P.append((slab(inset(g, .05), H0 + .5, H1 - 1.5), 'glass'))
    d = np.array(pt(0, 0, 1)) - np.array(pt(0, 0, 0)); knob = lambda x, t, r, a, b, c, col: P.append((cyl(np.array(pt(x, t, H1)) + d * a, np.array(pt(x, t, H1)) + d * b, r, n=20, c=c), col))
    for k in range(9):                                                                                        # the band under the glass: a row of rivets, a small vent, the wiper
        knob(5.6 + k * 3.0, -4.3, .42, -.8, .28, .14, 'steel')
    P.append((slab([(32.4, -5.0), (37.6, -5.0), (37.6, -3.75), (32.4, -3.75)], H1 - .9, H1 + 2), 'cut')); P.append((slab([(32.4, -5.0), (37.6, -5.0), (37.6, -3.75), (32.4, -3.75)], H1 - 1.6, H1 - .8), 'black'))
    for k in range(3):
        P.append((slab([(33.5 + k * 1.3, -5.1), (34.05 + k * 1.3, -5.1), (34.05 + k * 1.3, -3.7), (33.5 + k * 1.3, -3.7)], H1 - 1.0, H1 - .1), 'orange'))
    a, b, c = (9.4, 1.6), (24.0, 3.0), (26.6, -4.2)
    bar = lambda p, q, w, h0, h1: (lambda n: slab([(p[0] - n[0], p[1] - n[1]), (q[0] - n[0], q[1] - n[1]), (q[0] + n[0], q[1] + n[1]), (p[0] + n[0], p[1] + n[1])], h0, h1, .15))(np.array([-(q[1] - p[1]), q[0] - p[0]]) / np.hypot(q[0] - p[0], q[1] - p[1]) * w / 2)
    P.append((bar(a, b, .9, H1 - 1.6, H1 - .1), 'black')); P.append((bar((17.0, 2.3), c, .95, H1 - .7, H1 + .45), 'black')); knob(*c, 1.2, -.4, .7, .2, 'black')
    keel = hull([pt(x, t, h) for x in (4.9, 8.7) for t, h in ((-9, -5), (-9, 30), (-4.75, 30), (-4.75, -5))])               # two small notches in its foot: the hood's hinge swings past there
    P = [(vee(q), c) for q, c in P] + [(turn, 'cut'), (vee(keel), 'cut')]
    # the centre post joins the halves: raised a little, with slits; an arch at its foot, where the nose's neck passes
    post = slab([(-XC, LOW), (XC, LOW), (XC, 21.0), (-XC, 21.0)], H0 + FRONT, H1 + FRONT + .5, .6); P.append((post, 'orange'))
    for k in range(3):
        t = 11.0 + k * 3.0; P.append((slab([(-XC + .8, t), (XC - .8, t), (XC - .8, t + 1.2), (-XC + .8, t + 1.2)], H1 + FRONT - .6, H1 + 6), 'cut'))
    P.append((slab([(-2.3, -9), (2.3, -9), (2.3, 8.1), (1.5, 8.9), (-1.5, 8.9), (-2.3, 8.1)], -2, 14), 'cut'))
    return P


def sweep(convex, a0=0.0, a1=None, step=3.0, g=.3):
    """the room a convex solid needs from angle a0 to a1, grown by g"""
    a1 = OPEN + .8 if a1 is None else a1; v = np.asarray(convex.to_mesh().vert_properties)[:, :3]; v = np.concatenate([v + d * g for d in L.SPH]); k = max(2, int(np.ceil((a1 - a0) / step)) + 1); A = np.linspace(a0, a1, k)
    Q = []
    for a in A:
        T = AR.about((0, *HX), (1, 0, 0), a); Q.append(v @ T[:, :3].T + T[:, 3])
    return uni(hull(np.concatenate([p, q])) for p, q in zip(Q[:-1], Q[1:]))


TOUCHED = ['chest', 'pec', 'grille', 'lamp_A', 'lamp_B', 'fender_A', 'fender_B', 'cab', 'waist', 'slink_A', 'slink_B', 'pack', 'roof', 'sarm_A', 'sarm_B', 'spine', 'hood']


def apply(m):
    abs_(m); flanks(m); back(m)
    old = AR.named(m.parts['pec_A'].pieces); U = whole(old)
    old = [(q, 'glass' if c0 == mh_.PANE else c) for (q, c), (_, c0) in zip(old, m.parts['pec_A'].pieces)]
    # --- the strip on the pane's top: the old roof edge with its lamps, hollowed from below to a shell
    zone = hull([pt(x, t, h) for x in (.2, 50) for t, h in ((21.0, 12), (21.0, -.2), (23.4, -4.2), (45, -4.2), (45, 12))])
    top_ = hull([(x, y, z) for x in (.2, 50) for y, z in ((58.0, 80.0), (80, 80.0), (80, 95), (58, 95))]); zone = zone ^ top_
    cav = hull([(x, y, z) for x, e in ((2.0, 0), (31.0, 0)) for y, z in ((67.9, 79.0), (67.4, 82.6), (69.4, 85.0), (78.0, 85.0), (78.0, 79.0))])
    strip = [(q ^ zone, c) for q, c in old if c != 'glass']; strip = [(q, c) for q, c in strip if not q.is_empty()]
    # --- the hinge: an eye each side on a pin between two lugs of the chest; all of it prints in place
    EY, LG, RP, RE, RL = (17.3, 22.7), ((14.0, 17.0), (23.0, 26.0)), 1.6, 3.0, 2.7
    web = uni(hull(np.vstack([np.asarray(axis_rod(2.2, x0, x1, 24).to_mesh().vert_properties)[:, :3], np.array([pt(x, t, H0 + .6) for x in (x0, x1) for t in (-1.6, 6.2)])])) for x0, x1 in (EY,))
    clicks = [(EY[1], a) for a in (0.0, OPEN)]; at = lambda x, r, a: (x, HX[0] + r * np.cos(np.radians(a)), HX[1] + r * np.sin(np.radians(a)))
    eye = (axis_rod(RE, *EY) + web) ^ bx(0, 60, 0, 200, 60.35, 100); hole = axis_rod(RP + .3, EY[0] - 1, EY[1] + 1)
    dimple = uni(M.sphere(.82, 20).translate(list(at(x + d, 2.35, 250.0 - a))) for x, d in ((EY[0], -.57), (EY[1], .57)) for a in (0.0, OPEN))            # the bumps on the lugs drop in here at both ends of the swing
    vp = lambda x, t, h: tuple(np.asarray(vee(M.sphere(.01, 4).translate(list(pt(x, t, h)))).bounding_box()[:3]))
    LINK = hull([vp(x, t, h) for x in (-1.0, 38.6) for t, h in ((18.9, H0), (18.9, H0 + 2.0), (20.6, H1 - .2))] + [pt(x, t, h) for x in (-1.0, 38.6) for t, h in ((22.9, H1 - .2), (24.2, H0 + 1.0), (22.6, H0))])
    wy = [pt(0, -6.6, 4.4)[1:], pt(0, 16.5, 4.4)[1:], (66.6, 77.4), (60.4, 67.4), (59.6, 61.0)]          # a side wall that closes the gap behind the panel's outer end
    wall = hull([(x, y, z) for x in (38.2, 39.7) for y, z in wy]) ^ hull([(x, y, z) for x, z in ((30, 60.7), (41.2, 60.7), (39.6, 79.2), (30, 79.2)) for y in (40, 80)])
    nose = mh_.pec_nose()[0] ^ bx(-2.35, 2.35, 0, 200, 0, 200)      # only the nose's neck passes through the windshield; the hood's rear edge gives way to it
    # the roof bar runs through, and carries the front edge of the roof: where it stops the hatch begins
    sec = uni(q for q, c in strip if c == 'orange') ^ bx(4.2, 4.6, 0, 200, 0, 200); mid = hull([(x * s_, y, z) for (x, y, z) in np.asarray(sec.to_mesh().vert_properties)[:, :3] for s_ in (1, -1)]) - cav - cav.mirror([1, 0, 0])
    tip = roof_edge(m)
    halfP = [(LINK, 'orange'), (wall, 'orange')] + strip + [(cav, 'cut'), (bx(2.0, 30.5, 73.35, 82, 78, 87.2), 'cut')]
    halfP = [(q ^ bx(0, 60, 0, 200, 0, 200) if c != 'cut' else q, c) for q, c in halfP] + [(mid ^ bx(0, 60, 0, 200, 0, 200), 'orange')] + [(eye, 'dark')] + pane() + [(hole, 'cut'), (dimple, 'cut')]
    mir = lambda q: q.mirror([1, 0, 0]); W1, log = clean([(q if c == 'cut' else q ^ bx(0, 60, 0, 200, 0, 200), c) for q, c in halfP] + [(nose, 'cut')]); m.log['pec'] = log
    # --- the room it needs as it tips
    flat = [vee(slab([(-1.0, LOW), (XR, LOW), (XR, 21.0), (-1.0, 21.0)], H0, H1)), LINK, wall, wall.translate([.9, 0, 0]), web, axis_rod(RE, *EY)] + [q for q, c in tip]
    room = uni(sweep(q) for q in flat)
    lim = hull([(x, y, z) for x in (-1, 50) for y, z in ((56, 79.2), (56, 100), (90, 100), (90, 79.2))])
    room_top = uni(sweep(hull(np.asarray(d.to_mesh().vert_properties)[:, :3])) for q, c in strip if c != 'cut' for d in q.decompose() if d.volume() > .05); room_top.num_tri()
    # --- the fixed chest: the old block's back, a curved side, a sill, a rounded top under the strip
    body = [(q, c) for q, c in old if c != 'glass']
    side = []
    prof = lambda x, e: [(x, y, z) for y, z in ((50.2 + e, 60.6), (73.3, 60.6), (73.3, 78.6), (66.4 + e, 79.2))]
    sk = hull([p for x, e in ((33.6, 0), (37.6, .4), (39.6, 1.6), (40.8, 4.0)) for p in prof(x, e)]) ^ hull([(x, y, z) for x, z in ((30, 60.6), (41.4, 60.6), (39.6, 79.2), (30, 79.2)) for y in (40, 80)])
    side.append((sk, 'orange'))
    n = np.array([1, 0, .066]); v = lambda e, x0, x1: hull([(x, y, z) for x in (x0, x1) for y, z in ((62.6 + e, 64.4 + e), (70.8 - e, 64.4 + e), (70.8 - e, 75.0 - e), (67.0 + e * .4, 75.0 - e))])
    side += [(v(0, 39.2, 60), 'cut'), (v(0, 38.4, 39.3), 'black')]
    for k in range(3):
        side.append((hull([(x, y, z + h) for y in (60, 72) for z in (66.2 + k * 3.0,) for x, h in ((39.2, 0), (39.2, 1.5), (40.2, -.5), (40.2, .5))]) ^ v(.05, 38, 60), 'orange'))
    side.append((hull([(x, y, z) for x in (39.6, 60) for y in (72.0, 72.5) for z in (60, 80)]), 'cut'))
    weld = bx(5.5, 32.0, 71.0, 73.0, 64.0, 78.0) + bx(24, 33.0, 63.0, 71.6, 62.0, 64.0) + bx(33.5, 35.2, 62, 73.3, 61.0, 77.0)
    lugs = uni(hull(np.vstack([np.asarray(axis_rod(RL, *x, 32).to_mesh().vert_properties)[:, :3], np.array([(a, y, z) for a in x for y, z in ((60.5, 60.4), (66.5, 60.4), (66.5, 63.0), (60.5, 64.0))])])) for x in LG) + axis_rod(RP, LG[0][0], LG[1][1])
    lugs = lugs ^ bx(0, 60, 0, 200, 60.35, 100)
    lugs += uni(M.sphere(.7, 20).translate(list(at(x + d, 2.35, 250.0))) for x, d in ((EY[0], -.57), (EY[1], .57)))      # the click's bumps: .13 mm into the eye's side
    was = mh_.pec_rod(5.25, -8.65, 8.65) + mh_.pec_lugs(.06)                            # model H's slanted hinge goes
    ahead = vee(slab([(-1.0, -16), (60, -16), (60, 21.6), (-1.0, 21.6)], H0 - .3, 40))       # nothing of the old blocks is left in front of the glass
    P = [(weld, 'dark')] + body + side + [(was, 'cut'), (ahead, 'cut'), (room, 'cut'), (room_top, 'cut'), (bx(-1, 60, 40, 76.05, 78.6, 100), 'cut'), (hull([pt(x, t, h) for x in (2.8, 18.6) for t, h in ((-.3, 1.2), (-9, 1.2), (-9, 14), (-.3, 14))]), 'cut'), (lugs, 'dark')]
    led = bx(17.5, 27.5, 56.8, 63.0, 53, 56.0)                   # the flanks pass under the chest's front edge
    fl = led + was + room - lugs; fl = fl + fl.mirror([1, 0, 0]); fl.num_tri()
    m.parts['chest'].pieces = [(q - fl, c) for q, c in m.parts['chest'].pieces]; S0 = m.parts['chest'].solid - fl; S0.num_tri()
    fixed, log = clean([(q if c == 'cut' else q ^ bx(.35, 60, 0, 200, 0, 200), c) for q, c in P])
    both = [(f(q) - S0, C[c]) for q, c in fixed for f in (lambda a: a, lambda a: a.mirror([1, 0, 0]))]; both = [(q, c) for q, c in both if not q.is_empty()]
    ch = m.parts['chest']; ch.pieces = ch.pieces + both; ch.solid = S0 + fixed.solid + fixed.solid.mirror([1, 0, 0]); m.log['chest'] = log
    pack(m)
    # the rear half of the hood swings past the closed panels, from the truck's place up and down to the robot's: its rear edge is cut back for them
    foot = vee(slab([(2.4, LOW), (XR, LOW), (XR, 6.0), (2.4, 6.0)], H0, H1 + .4)) ^ bx(2.4, 60, 0, 200, 0, 200); v = np.asarray(foot.to_mesh().vert_properties)[:, :3]; v = np.concatenate([v + d * .3 for d in L.SPH]); Q = []
    for a in np.arange(-90, 91, 4.5):
        T = AR.about((0, *mh_.NOSE), (1, 0, 0), a); Q.append(v @ T[:, :3].T + T[:, 3])
    past = uni(hull(np.concatenate([p, q])) for p, q in zip(Q[:-1], Q[1:])); past = past + past.mirror([1, 0, 0]); past.num_tri(); g = m.parts['spine']; big = lambda q: max(q.decompose(), key=lambda d: d.volume())
    past = past + bx(-2.6, 2.6, 48.5, 53.2, 54, 55.4); g.pieces = [(q - past, c) for q, c in g.pieces]; g.pieces = [(q, c) for q, c in g.pieces if not q.is_empty()]; g.solid = big(g.solid - past)
    neck_ = hull([pt(x, t, h) for x in (-1.85, 1.85) for t, h in ((2.4, 3.4), (2.4, 8.2), (7.4, 8.4), (8.0, 7.6), (7.0, 1.5), (3.6, 1.5))]); nk = uni(neck_.translate((np.array(d) * .3).tolist()) for d in L.SPH[::4]); g = m.parts['spine']; add = neck_ - g.solid; ring_ = cyl((-3, *mh_.NOSE), (3, *mh_.NOSE), 1.78)
    g.pieces = [(q, C['orange'] if c != C['orange'] and (q ^ bx(-2.5, 2.5, 44, 62, 58, 70)).volume() > .5 * q.volume() else c) for q, c in g.pieces] + [(add - ring_, C['orange'])]; g.solid = big((g.solid + neck_) - ring_)
    way = uni(nk.transform(AR.about((0, *mh_.NOSE), (1, 0, 0), a)) for a in np.arange(-90, 91, 5)); way.num_tri(); ch.pieces = [(q - way, c) for q, c in ch.pieces]; ch.solid = big(ch.solid - way); m.NECKWAY = way
    g = m.parts['hood']; e = uni(hull([(s * x, y, z) for x, y, z in ((14.9, 5, 50), (14.9, 9.0, 50), (14.9, 5, 55.8), (14.9, 9.0, 55.8), (20, 5, 50), (20, 9, 50), (20, 5, 56.4), (20, 9, 56.4))]) for s in (1, -1)); g.pieces = [(q - e, c) for q, c in g.pieces]; g.pieces = [(q, c) for q, c in g.pieces if not q.is_empty()]; g.solid = big(g.solid - e)
    ch.pieces = [(q, c) for q, c in ch.pieces if not q.is_empty()]; cowl = bx(-18.8, 18.8, 40, 60.5, 50, 63.2) - bx(-9.5, 9.5, 40, 61, 59, 70); ch.pieces = [r for q, c in ch.pieces for r in (((q ^ cowl, C['dark']), (q - cowl, c)) if c == C['orange'] else ((q, c),)) if not r[0].is_empty()]
    # between the opened panels the nose's hinge shows: its blocks come forward to just behind the panels, with the post's slits carried on, all in orange
    chk = uni(hull([pt(s * x, t, h) for x in (2.75, 9.6) for t, h in ((-2.6, 3.2), (8.6, 3.2), (8.6, -1.5), (-1.2, -3.0))]) for s in (1, -1)) - uni(hull([pt(s * x, t + d, h) for x in (3.6, 8.8) for d in (0, 1.2) for h in (2.2, 9)]) for s in (1, -1) for t in (-.6, 2.4, 5.4))
    chk = chk ^ bx(-20, 20, 0, 100, 60.6, 100); chk = chk - mh_.pec_nose()[0] - room - room.mirror([1, 0, 0]); chk.num_tri(); keep_ = big(ch.solid + chk); chk = chk ^ keep_
    gap_ = bx(-9.7, 9.7, 40, 66, 58.0, 79); ch.pieces = [r for q, c in ch.pieces for r in ((q ^ gap_, C['orange']), (q - gap_, c)) if not r[0].is_empty()] + [(chk, C['orange'])]; ch.solid = keep_
    # --- one part: both halves and the roof's front edge
    Q = [(f(q), c) for q, c in W1 for f in (lambda a: a, mir)] + tip; m.parts.pop('pec_A'); m.parts.pop('pec_B'); Q = [(q - m.NECKWAY, c) for q, c in Q]; Q = [(q, c) for q, c in Q if not q.is_empty()]; m.add('pec', 'chest', [(q, mh_.PANE if c == 'glass' else C[c]) for q, c in Q]); p = m.parts['pec']; S = uni(q for q, _ in Q); S.num_tri(); D = S.decompose(); p.solid = big(S)
    m.log['pec'] += [round(d.volume(), 1) for d in D if d.volume() > .001][1:] if len(D) > 1 else []; m.mats['pec'] = [('black' if c == 'glass' else c) for _, c in Q]


def roof_edge(m):
    """the front edge of the roof belongs to the windshield: cut from the hatch, tied to the roof bar in front of it. So the opened hatch is no longer than the backpack is deep"""
    y0 = 81.4; ro = m.parts['roof']; P = AR.named(ro.pieces); front = bx(-20, 20, 60, y0 - .15, 70, 100)
    T = [(q ^ front, c) for q, c in P]; T = [(bx(-13.1, 13.1, 75.7, 78.6, 80.35, 83.9), 'orange')] + [(q, c) for q, c in T if not q.is_empty()] + [(bx(-14, 14, 70, 75.7, 70, 90), 'cut'), (bx(-6.4, 6.4, 75.7, 77.4, 83.0, 85.7), 'black')]
    T.append((hull([(x, y, z) for x in (-12.6, 12.6) for y, z in ((70.6, 85.2), (70.6, 87.4), (76.0, 82.0), (76.0, 84.2), (78.0, 83.9))]), 'orange'))
    V, log = clean(T); m.log['roof edge'] = log
    rear = [(q - bx(-20, 20, 60, y0 + .15, 70, 100), c) for q, c in P]; rear = [(q, c) for q, c in rear if not q.is_empty()]; Q, log = clean(rear); m.log['roof'] = log; ro.pieces = [(q, C[c]) for q, c in Q]; ro.solid = Q.solid; m.mats['roof'] = [c for _, c in Q]
    return list(V)


# ------------------------------------------------------------------ abs: the grille's slats become four rows of paired plates
GB, GT, WB, WT = 23.6, 52.2, 13.4, 15.8     # the grille's frame: foot and top (Z), half its width there (model H: 21.4, 59.6, 15.0, 18.3)
ROWS = ((49.3, 42.6), (41.1, 34.8), (33.3, 26.5))          # its slats stand in three groups


def abs_(m):
    """the grille: straight slats in one piece from side to side, like any truck's. They stand in three groups of three; the middle slat of a group is a little prouder and a slightly wider gap parts the groups: a hint of abs"""
    p = m.parts['grille']; P = AR.named(p.pieces); w = lambda z: np.interp(z, [GB + 2.6, GB + 3.8, GT - 5.6, GT - 2.8], [WB - 3.6, WB - 2.5, WT - 2.9, WT - 5.0]) - .3; Y = mh_.G_Y; new = []; gap = .6
    was = mh_.G_TOP; top_ = mh_.grille_outline(.25); low_ = mh_.G_LOW; mh_.G_TOP, mh_.G_LOW = (WT, GT), (WB, GB); o, inn, inn0 = mh_.grille_outline(), mh_.grille_outline(3.3), mh_.grille_outline(3.0); rim = mh_.offset_in(o, 2.5); mh_.G_TOP, mh_.G_LOW = was, low_
    # the old frame's front goes, a lower one takes its place; above it the hinge end is the hood's nose: orange, set back, sloping to the hood
    front = hull([(x, y, z) for x in (-30, 30) for y, z in ((-12, 18), (1.45, 18), (1.45, 64), (-12, 64))]); P = [(q - front, c) for q, c in P]; P = [(q, c) for q, c in P if not q.is_empty()]
    P = AR.tint(P, bx(-30, 30, -10, 30, GT + .3, 70), 'orange', ('silver', 'steelL', 'steel', 'dark'))
    low = hull([(x, y, z) for x in (-30, 30) for y, z in ((2.1, GT - 2.0), (2.1, GT + 2.4), (5.4, 58.2), (30, 58.2), (30, GT - 2.0))]) - uni(hull([(s * x, y, z) for x, z in ((10.5, 60), (14.0, 55.0), (30, 55.0), (30, 60)) for y in (-10, 30)]) for s in (1, -1))
    P = [(q - uni(bx(*sorted((s * 15.0, s * 30)), 1.0, 2.6, 27.5, 47.5) for s in (1, -1)), c) for q, c in P]
    P = [(q ^ (low + bx(-40, 40, -20, 60, 0, GT + .1)), c) for q, c in P]; P = [(q, c) for q, c in P if not q.is_empty()]      # nothing of it stands in the panels' way
    lip = hull([(x, y, z) for x, z in top_ if z > 50 for y in (2.1, 4.0)]) ^ low
    frame = mh_.slab(o, Y, 1.6, 1.5) - mh_.slab(inn, Y + 1.2, 3.0) - hull([(x, Y - .1, z) for x, z in rim] + [(x, Y + 1.25, z) for x, z in inn]); room = hull([(x, y, z) for x, z in inn0 for y in (-9, 1.2)])
    for k, (z1, z0) in enumerate(ROWS):
        h = (z1 - z0 - 2 * gap) / 3
        for j, f in enumerate((.95, -.5, .75)):                # how proud each slat of the group stands: the group is a flat cushion
            b = z0 + j * (h + gap); t = b + h; a = min(w(b), w(t)); sec = lambda x, y: [(x, .9, b), (x, .9, t), (x, y + .75, b), (x, y + .75, t), (x, y, b + h * .30), (x, y, t - h * .22)]
            q = hull(sec(-a - .1, Y + f + 1.0) + sec(-a * .55, Y + f + .1) + sec(0, Y + f) + sec(a * .55, Y + f + .1) + sec(a + .1, Y + f + 1.0))      # one bar from side to side
            new.append((mh_.abs_curve(q ^ room), 'silver'))
    back_ = hull([(x, y, z) for x, z in inn0 for y in (.25, 1.6)])
    Q, log = clean([(mh_.abs_curve(back_), 'black')] + P + [(lip, 'orange'), (mh_.abs_curve(frame), 'silver')] + new); m.log['grille'] = log
    p.pieces = [(q, C[c]) for q, c in Q]; p.solid = Q.solid; m.mats['grille'] = [c for _, c in Q]


# ------------------------------------------------------------------ flanks: the headlight blocks swing back and close the sides of the waist
FX, FY, LIFT, FWD, BACK = 20.9, 6.0, 5.6, 11.0, 12.4          # pivot; once swung the block goes this far up and forward, and at the end this far back
FZ, NH, PH = 41.3, 2.0, 3.0                                    # height of the grille's arm; half heights of its neck and of the pin on its end


def arm(c=0.0, a=0.0, dx=0.0, dz=0.0):
    """the grille's arm with the pin on its end (grown by c), three convex pieces, as the block sees it when it has swung a degrees and moved dx forward and dz up"""
    t = np.linspace(0, 2 * np.pi, 33)[:-1]; pin = lambda r, h: [(FX + r * np.cos(u), FY + r * np.sin(u), FZ + z) for u in t for z in (-h, h)]
    bar = lambda xs: [(x, y, FZ + z) for x in xs for y in (2.6 - c, 4.7 + c) for z in (-NH - c, NH + c)]
    P = [hull(bar((2.5, 18.4))), hull(bar((17.6, 18.4)) + pin(1.2 + c, NH + c)), hull(pin(1.4 + c, PH + c))]
    return [q.transform(AR.about((FX, FY, 0), (0, 0, 1), -a)).translate([dx, 0, -dz]) for q in P]


def flanks(m):
    p = m.parts['lamp_A']; P = AR.named(p.pieces); amb = [(q, 'amber' if c0[0] > .95 and c0[1] > .6 else c) for (q, c), (_, c0) in zip(P, p.pieces)]
    # the block's thin inner half gets its full depth: it no longer has to fit behind the grille
    fill = hull([(x, y, z) for x, y in ((14.0, 3.6), (14.0, 7.9), (15.0, 8.7), (32.7, 8.7), (32.7, 3.6)) for z in (28.5, 46.5)])
    V = lambda q: np.asarray(q.to_mesh().vert_properties)[:, :3]
    path = [(a, 0, 0) for a in np.arange(0, 91, 7.5)] + [(90, 0, LIFT), (90, FWD, LIFT), (90, FWD - BACK, LIFT)]; path2 = [(90, 0, 0), (90, FWD, LIFT)]
    slot_ = uni(hull(np.vstack([V(p0), V(p1)])) for w in (path, path2) for s0, s1 in zip(w[:-1], w[1:]) for p0, p1 in zip(arm(.3, *s0), arm(.3, *s1)))
    slot_.num_tri()
    dots = uni(M.sphere(.62, 16).translate([FX + d, FY, FZ - h - PH - .3]) for d, h in ((0, 0), (FWD, LIFT), (FWD - BACK, LIFT)))
    Q = [(fill, 'orange')] + amb + [(slot_, 'cut'), (dots, 'cut'), (bx(12, 60, 8.95, 30, 0, 90), 'cut'), (bx(12, 60, -10, 30, 0, 28.75), 'cut')]      # flat back: it passes the hood 0.4 mm away
    # its inner end is the front of the robot's flank: bevelled, with two lines across it
    Q += [(hull([(x, y, z) for x, y in ((13.8, 1.5), (16.6, 1.5), (13.8, 4.0)) for z in (20, 60)]), 'cut')]
    Q += [(hull([(x, y, z + h) for x, y in ((13.5, 0), (14.5, 0), (14.4, 12), (13.5, 12)) for h in (-.35, .35)]), 'cut') for z in (32.0, 35.0, 44.4)]
    F_, log = clean(Q); m.log['lamp_'] = log
    for suf in 'AB':
        f = (lambda q: q) if suf == 'A' else (lambda q: q.mirror([1, 0, 0])); g = m.parts['lamp_' + suf]; g.pieces = [(f(q), C[c]) for q, c in F_]; g.solid = f(F_.solid); m.mats['lamp_' + suf] = [c for _, c in F_]
    # room for its corners: a notch in the shoulder behind the headlight (the shoulder has slid out by then), and one in the chest's lower edge
    v0 = V(F_.solid); tipv = v0[v0[:, 0] > 38]; at_ = lambda a: (lambda T: tipv @ T[:, :3].T + T[:, 3])(AR.about((FX, FY, 0), (0, 0, 1), a))
    tip = uni(hull(np.vstack([at_(a), at_(a + 5)])) for a in range(0, 90, 5))
    tip = uni(tip.translate((np.array(d) * .35).tolist()) for d in ((0, 0, 0), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, 0, 1), (0, 0, -1))).translate([-(mh_.SH_OUT + mh_.SH_TEL), 0, 0]); tip.num_tri()
    for suf in 'AB':
        t_ = tip if suf == 'A' else tip.mirror([1, 0, 0]); g = m.parts['fender_' + suf]; g.pieces = [(q - t_, c) for q, c in g.pieces]; g.solid = g.solid - t_
    # the grille loses the old slides and gets the two arms
    g = m.parts['grille']; keep_ = [(q, c) for (q, _), c in zip(g.pieces, m.mats['grille']) if not (q.bounding_box()[3] > 18.5 or q.bounding_box()[0] < -18.5)]
    a = uni(arm()) + M.sphere(.5, 16).translate([FX, FY, FZ - PH + .05])
    S, log = clean(keep_ + [(a, 'steelL'), (a.mirror([1, 0, 0]), 'steelL')]); m.log['grille'] += log
    g.pieces = [(q, C[c]) for q, c in S]; g.solid = S.solid; m.mats['grille'] = [c for _, c in S]


# ------------------------------------------------------------------ lower back, belt, shoulder shafts: what shows behind and beside the abs
def back(m):
    """only colours and shapes inside the old outlines: the truck hides all of it"""
    p = m.parts['cab']; P = AR.named(p.pieces); front = bx(-40, 40, 40, 54.0, 30, 48.0)
    P = AR.tint(P, front ^ bx(-40, 40, 40, 54, 44.8, 48.0), 'steelL', ('dark',)); P = AR.tint(P, front ^ bx(-40, 40, 40, 54, 35.3, 40.1), 'steelL', ('dark',))
    P = [(q, c) for q, c in P if not q.is_empty()]
    P = [(q, 'silver' if c == 'steelL' and abs(sum(np.array(q.bounding_box())[[0, 3]])) < .2 and q.bounding_box()[3] < 8.5 else c) for q, c in P]          # the vertebrae
    U = whole(P); new = []
    for s in (1, -1):                                          # a brass ram each side of the spine
        a, b = np.array([s * 19.4, 47.4, 47.2]), np.array([s * 12.6, 48.6, 34.6]); d = (b - a) / np.linalg.norm(b - a)
        new.append((hull([(a + d * t + np.array([dx, dy, 0])) for t in (-1.6, 14.6) for dx in (-2.3, 2.3) for dy in (-6, 1.6)]), 'cut'))
        new += [(q ^ hull([(x, y, z) for x in (-22, 22) for y, z in ((46.0, 32.4), (46.0, 46.9), (49.45, 46.9), (49.45, 32.4))]), c) for q, c in I.take(L.ram, tuple(a), tuple(b), 1.75, ('silver', 'bronze', 'bronze'), (0, -1, 0))]
        new += [(bx(*sorted((s * 17.2, s * 21.0)), 46.2, 52, 47.0, 49.0) ^ (U + bx(-22, 22, 46.2, 50, 47, 48.4)), 'steel'), (bx(*sorted((s * 10.8, s * 14.6)), 47.2, 52, 33.0, 35.0), 'steel')]
    Q, log = clean(P + new); m.log['cab'] = log; p.pieces = [(q, C[c]) for q, c in Q]; p.solid = Q.solid; m.mats['cab'] = [c for _, c in Q]
    # belt: green armour over the hips, below the abs and the flanks
    p = m.parts['waist']; W_ = AR.named(p.pieces); zone = bx(-36, 36, 102.0, 127.0, 43.4, 58.0)
    p.pieces = [(q, C[c]) for q, c in AR.tint(W_, zone, 'green', ('dark',)) if not q.is_empty()]
    # shoulder shafts: bright steel with dark rings (colour only: the shaft keeps its full thickness)
    for suf in 'AB':
        p = m.parts['slink_' + suf]; y, z = mh_.SHP; r = lambda x0, x1: (cyl((x0, y, z), (x1, y, z), 6.0, n=72)).transform([[1 if suf == 'A' else -1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]])
        P = AR.tint(AR.named(p.pieces), r(4.0, 21.1), 'steelL', ('dark',))
        for x in (7.0, 10.6, 14.2, 17.8):
            P = AR.tint(P, r(x, x + 1.0), 'dark', ('steelL',))
        p.pieces = [(q, C[c]) for q, c in P if not q.is_empty()]


# ------------------------------------------------------------------ backpack: what stands behind the cab slides into the room the head has left
IN = 9.8                                    # so far in


def pack(m):
    """the vents, the block between them and the posts with the exhausts are one part of their own now: 'pack'. Its block runs on two tongues a side in the cab's rear wall"""
    ch = m.parts['chest']; far = bx(-60, 60, 113.0, 170, 40, 110); names = AR.named(ch.pieces)
    neck_ = bx(-13.55, 13.55, 105.8, 124, 67.2, 80.4)
    tong = lambda c, y0, y1, x1: uni(bx(*sorted((s * 12.5, s * (x1 + c))), y0, y1, z - c, z + 2.8 + c) for s in (1, -1) for z in (69.2, 75.0))
    stay = bx(-60, 60, 100, 123.0, 40, 110) - bx(-13.56, 13.56, 100, 124, 67.2, 110) + bx(-60, 60, 100, 123.6, 40, 61)          # all that would hit the wall goes: arms, tanks
    lip = bx(-20, 20, 128, 140, 84.4, 100)
    P = [(q ^ far, c) for q, c in names]; P = [(neck_, 'black')] + [(q, c) for q, c in P if not q.is_empty()] + [(stay, 'cut'), (lip, 'cut'), (uni(bx(*sorted((s * 13.56, s * 14.5)), 100, 123.7, 40, 110) for s in (1, -1)), 'cut'), (tong(0, 105.8, 123.9, 15.0), 'black'), (tong(0, 105.8, 107.2, 15.65), 'black')]
    dimp = uni(M.sphere(.62, 16).translate([s * 15.1, 111.0 + d, z + 1.4]) for s in (1, -1) for z in (69.2, 75.0) for d in (0, IN)); P.append((dimp, 'cut'))
    P.append((bx(-60, 60, 100, 113.02, 81.0, 110), 'cut'))
    Q, log = clean(P); m.log['pack'] = log
    m.add('pack', 'chest', [(q, C[c]) for q, c in Q]); p = m.parts['pack']; p.solid = Q.solid; m.mats['pack'] = [c for _, c in Q]
    for s in 'AB':
        m.parts['sarm_' + s].parent = 'pack'
    # the cab: the way in, the grooves with a stop at their mouth, and a step in the roof's ends for the exhausts
    cut = bx(-13.85, 13.85, 105.8 - IN - .35, 114, 66.9, 80.75) + bx(-13.85, 13.85, 105.4, 114, 66.9, 81.15) + tong(.3, 105.8 - IN - .3, 114, 15.05) + tong(.3, 105.8 - IN - .3, 109.4, 15.7)
    cut = cut + uni(bx(*sorted((s * 18.9, s * 60)), 100.7, 130, 82.7, 110) for s in (1, -1))
    cut = cut + M.cylinder(3.0, 9.0, 9.0, 90).translate([0, 85.5, 66.6]); cut.num_tri()          # (a film between the head's bay and the turntable's button)
    pad = uni(bx(*sorted((s * 15.0, s * 17.6)), 94.0, 105.0, 67.5, 80.0) for s in (1, -1)) ^ hull([(x, y, z) for x in (-31, 31) for y in (77, 106) for z in (62, 82)])
    bump = uni(M.sphere(.55, 16).translate([s * 15.42, 111.0, z + 1.4]) for s in (1, -1) for z in (69.2, 75.0))
    far = bx(-60, 60, 112.58, 170, 40, 110)                     # (the thin plates on the wall go)
    N = [((q - far) - cut, c) for q, c in ch.pieces]; ch.pieces = [(q, c) for q, c in N if not q.is_empty()] + [(bump, C['dark'])]
    S = ch.solid - far; S.num_tri(); S = S + pad; S.num_tri(); S = S - cut; S.num_tri(); S = S + bump; S.num_tri()
    D = S.decompose(); big = max(D, key=lambda d: d.volume()); m.log['chest'] = m.log.get('chest', []) + [(round(d.volume(), 1), [round(v, 1) for v in d.bounding_box()]) for d in D if d is not big and d.volume() > .001]
    ch.solid = big; m.mats.pop('chest', None); r = big - uni(q for q, _ in ch.pieces)          # (what was only added to the shape gets a colour too)
    if r.volume() > .5:
        ch.pieces.append((r, C['dark']))


def strokes(S):
    out = []
    for ph, lab, mv in S:
        if lab.startswith('windshield:'):
            out.append((ph, f'windshield: it tips {OPEN:.0f} degrees forward on its hinge until it clicks, and stands upright: the chest. The roof bar with the lamps and the roof\'s front edge go with it; the chest behind it stays closed', [('rot', 'pec', (0, *HX), (1, 0, 0), OPEN, None, False)]))
        elif lab.startswith('headlights:'):
            out.append((ph, 'flanks: each headlight block swings 90 degrees back on its pivot beside the grille', [('rot', 'lamp_', (FX, FY, 0), (0, 0, 1), 90.0, None, True)]))
            out.append((ph, f'flanks: push each one {FWD:.0f} mm forward and {LIFT:.0f} mm up, clear of the windshield\'s foot', [('slide', 'lamp_', (0, -FWD, LIFT), None, None, None, True)]))
        elif lab.startswith('nose: the rear half'):
            out.append((ph, lab, mv)); out.append((ph, f'flanks: push each one {BACK:.0f} mm back into the bay beside the waist until it clicks. They are the sides of the waist', [('slide', 'lamp_', (0, BACK, 0), None, None, None, True)]))
        else:
            out.append((ph, lab, mv))
    out.append((out[-1][0], f'backpack: push it {IN:.1f} mm in until it clicks. The vents, the block between them and both exhausts slide into the room the head has left, and the back is flat', [('slide', 'pack', (0, -IN, 0), None, None, None, False)]))
    return out
