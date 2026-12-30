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
OPEN = 32.0                                # the panes swing this far (model H's went 43.7: too far forward, with a deep gap behind them)
XC = 2.9                                   # half width of the centre post
TOPR = (26.0, 17.4)                        # radius of the chest's rounded top about the hinge, at its inner and at its outer end


def setup(mh):
    global pt, turned, axis_rod, W, PEC_C, PEC_N, ANG, mh_
    mh_ = mh; PEC_C, PEC_N, ANG = np.array(mh.PEC_C), np.array(mh.PEC_N), mh.PEC_ANG; W = mh.pec_x
    pt = lambda x, t, h: (x, *mh.gl(t, h))
    turned = lambda q, a: q.transform(AR.about(PEC_C, PEC_N, a))
    axis_rod = lambda r, s0, s1, n=48: mh.pec_rod(r, s0, s1, n)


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


XR, LOW = 40.0, -6.6                       # the panel's outer edge and its foot


def pane_outline(x0):
    """a rectangle with small round corners"""
    return rounded([(x0, LOW), (XR, LOW), (XR, 21.0), (x0, 21.0)], [1.0, 2.4, 2.4, .6])


GLASS = [(5.9, -2.5), (37.1, -2.5), (37.1, 18.5), (5.9, 18.5)]          # the glass: a rectangle


def panel(x0, k=1.2):
    turn = bx(30, 60, 20, 70, 40, 60.2) - M.cylinder(30, 54.9, 54.9, 180).translate([0, 85.5, 35])       # rounds the outer foot: the lower cab's doors pass here as the chest turns
    return slab(pane_outline(x0), H0, H1, k) - turn


def pane(side):
    """-> pieces of the moving pane (without hinge and top strip). side 'B' carries the centre post, side 'A' the flange that lies under it"""
    P = []
    if side == 'B':
        P.append((panel(.45), 'orange')); P.append((slab(rounded([(-XC + .25, LOW), (3, LOW), (3, 21.0), (-XC + .25, 21.0)], [.8, 0, 0, .8]), 5.35, H1, .5), 'orange'))
        P.append((slab([(-6, -9), (XC + .1, -9), (XC + .1, 30), (-6, 30)], 0, 5.3), 'cut'))                      # room for the other pane's flange
        P.append((slab(rounded([(-XC + .25, LOW), (5, LOW), (5, 21.0), (-XC + .25, 21.0)], [.8, 0, 0, .8]), 5.35, H1, .5), 'orange'))
        P.append((slab([(XC, -5), (XC + .35, -5), (XC + .35, 24), (XC, 24)], H1 - .6, H1 + 1), 'cut'))          # the post's other seam
    else:
        P.append((panel(XC + .1), 'orange')); P.append((slab(rounded([(-XC + .3, LOW), (6, LOW), (6, 20.8), (-XC + .3, 20.8)], [.8, 0, 0, .8]), H0, 5.0), 'orange'))
    g = rounded(GLASS, 1.8)
    P.append((slab(inset(g, -1.1), H1 - .55, H1 + 3), 'cut'))                                                 # a step round the glass
    P.append((slab(inset(g, -1.05), H0 + .8, H1 - .75), 'black')); P.append((slab(g, H1 - 1.5, H1 + 3), 'cut')); P.append((slab(inset(g, .05), H0 + .5, H1 - 1.5), 'glass'))
    # slits in the centre post, bolts along the foot, wiper
    P.append((slab([(-2.98, -9), (2.98, -9), (2.98, 7.9), (1.9, 8.9), (-1.9, 8.9), (-2.98, 7.9)], 0, 12), 'cut'))             # an arch at the post's foot: the nose's neck passes here
    for k in range(3):
        t = 11.0 + k * 3.0
        P.append((slab([(-XC + .8, t), (XC - .8, t), (XC - .8, t + 1.2), (-XC + .8, t + 1.2)], 4.3 if side == 'A' else 6.2, 9), 'cut'))
    d = np.array(pt(0, 0, 1)) - np.array(pt(0, 0, 0)); knob = lambda x, t, r, a, b, c, col: P.append((cyl(np.array(pt(x, t, H1)) + d * a, np.array(pt(x, t, H1)) + d * b, r, n=20, c=c), col))
    for k in range(9):                                                                                        # the band under the glass: a row of rivets, a small vent, the wiper
        knob(6.2 + k * 2.95, -5.15, .5, -.8, .28, .14, 'steel')
    P.append((slab([(32.4, -5.95), (37.6, -5.95), (37.6, -4.35), (32.4, -4.35)], H1 - .9, H1 + 2), 'cut')); P.append((slab([(32.4, -5.95), (37.6, -5.95), (37.6, -4.35), (32.4, -4.35)], H1 - 1.6, H1 - .8), 'black'))
    for k in range(3):
        P.append((slab([(33.5 + k * 1.3, -6), (34.05 + k * 1.3, -6), (34.05 + k * 1.3, -4.3), (33.5 + k * 1.3, -4.3)], H1 - 1.0, H1 - .1), 'orange'))
    a, b, c = (10.4, 1.6), (24.6, 3.0), (27.0, -4.9)
    bar = lambda p, q, w, h0, h1: (lambda n: slab([(p[0] - n[0], p[1] - n[1]), (q[0] - n[0], q[1] - n[1]), (q[0] + n[0], q[1] + n[1]), (p[0] + n[0], p[1] + n[1])], h0, h1, .15))(np.array([-(q[1] - p[1]), q[0] - p[0]]) / np.hypot(q[0] - p[0], q[1] - p[1]) * w / 2)
    P.append((bar(a, b, .9, H1 - 1.6, H1 - .1), 'black')); P.append((bar((17.8, 2.3), c, .95, H1 - .7, H1 + .45), 'black')); knob(*c, 1.2, -.4, .7, .2, 'black')
    return P


def sweep(convex, a0=0.0, a1=None, step=3.0, g=.32):
    """the room a convex solid needs from angle a0 to a1, grown by g"""
    a1 = OPEN + 1.0 if a1 is None else a1; v = np.asarray(convex.to_mesh().vert_properties)[:, :3]; v = np.concatenate([v + d * g for d in L.SPH]); k = max(2, int(np.ceil((a1 - a0) / step)) + 1); A = np.linspace(a0, a1, k)
    Q = []
    for a in A:
        T = AR.about(PEC_C, PEC_N, a); Q.append(v @ T[:, :3].T + T[:, 3])
    return uni(hull(np.concatenate([p, q])) for p, q in zip(Q[:-1], Q[1:]))


TOUCHED = ['chest', 'pec_A', 'pec_B', 'grille', 'lamp_A', 'lamp_B', 'fender_A', 'fender_B', 'cab', 'waist', 'slink_A', 'slink_B', 'pack', 'visor', 'roof', 'sarm_A', 'sarm_B', 'spine', 'hood']


def apply(m):
    abs_(m); flanks(m); back(m)
    old = AR.named(m.parts['pec_A'].pieces); U = whole(old)
    old = [(q, 'glass' if c0 == mh_.PANE else c) for (q, c), (_, c0) in zip(old, m.parts['pec_A'].pieces)]
    # --- the strip on the pane's top: the old roof edge with its lamps, hollowed from below to a shell
    zone = hull([pt(x, t, h) for x in (.2, 50) for t, h in ((21.0, 12), (21.0, -.2), (23.4, -4.2), (45, -4.2), (45, 12))])
    top_ = hull([(x, y, z) for x in (.2, 50) for y, z in ((58.0, 80.0), (80, 80.0), (80, 95), (58, 95))]); zone = zone ^ top_
    cav = hull([(x, y, z) for x, e in ((2.0, 0), (31.0, 0)) for y, z in ((67.9, 79.0), (67.4, 82.6), (69.4, 85.0), (78.0, 85.0), (78.0, 79.0))])
    strip = [(q ^ zone, c) for q, c in old if c != 'glass']; strip = [(q, c) for q, c in strip if not q.is_empty()]
    # --- hinge: the old block's eyes, stop and clicks round the pin
    eye = [(q ^ axis_rod(4.9, -8.3, 8.3), 'dark') for q, c in old]
    n1 = np.radians(OPEN); nib = mh_.pec_lugs(0.0) - mh_.pec_lugs(0.0, False); nibg = mh_.pec_lugs(0.28) - mh_.pec_lugs(0.28, False)
    stop = uni(turned(nib, -a) for a in np.arange(OPEN + 6, 62, 4)) - turned(nibg, -OPEN) - turned(nibg, -OPEN + 4) - turned(nibg, -OPEN + 8) - uni(turned(mh_.pec_lugs(0.3, False), -a) for a in np.linspace(0, OPEN, 9)); stop.num_tri()
    click = M.sphere(0.72, 20).translate(list(mh_.pec_at(mh_.PEC_LUG[1][1] + 0.12, 2.7, mh_.PEC_NIB - n1)))
    hub = whole(eye)
    web = uni(hull(np.concatenate([np.asarray((axis_rod(2.5, s0, s1, 20)).to_mesh().vert_properties)[:, :3], np.array([pt(PEC_C[0] + s * .859 + dx, 2.95 + s * .486 + dt, H0 + .5) for s in (s0, s1) for dx in (-.4, .4) for dt in (-1.5, 3.4)])])) for s0, s1 in ((-3.3, -1.85), (1.85, 3.3), (-8.2, -6.95), (6.95, 8.2)))
    web = web - axis_rod(mh_.PEC_EYE - .35, -9, 9) - mh_.pec_swept(mh_.pec_lugs(0.3), 0.0, -1.0, 3.0)
    LINK = hull([pt(x, t, h) for x in (1.0, 38.6) for t, h in ((18.9, H0), (18.9, H0 + 2.0), (20.6, H1 - .2), (22.9, H1 - .2), (24.2, H0 + 1.0), (22.6, H0))])
    # a side wall that closes the gap behind the pane's outer end
    wy = [pt(0, -6.6, 4.4)[1:], pt(0, 16.5, 4.4)[1:], (66.6, 77.4), (60.4, 67.4), (59.6, 61.0)]
    wall = hull([(x, y, z) for x in (38.5, 40.0) for y, z in wy]) ^ hull([(x, y, z) for x, z in ((30, 60.7), (41.2, 60.7), (39.6, 79.2), (30, 79.2)) for y in (40, 80)])
    nose = mh_.pec_nose()[0] ^ bx(-3.05, 3.05, 0, 200, 0, 200)      # only the nose's neck passes through the panels; the hood's rear edge gives way to them
    mov = {}
    for s in 'AB':
        P = pane(s)
        link = LINK if s == 'B' else LINK ^ bx(5, 60, 0, 200, 0, 200)      # pane and strip are one piece
        mov[s] = [(web, 'dark'), (stop ^ axis_rod(4.9, -1.7, 1.7), 'dark')] + eye + [(click, 'cut')] + [(link, 'orange'), (wall, 'orange')] + strip + [(cav, 'cut'), (bx(2.0, 30.5, 73.35, 82, 78, 87.2), 'cut')] + P + [(nose, 'cut'), (bx(12.4, 15.7, 55, 60.5, 50, 57.2), 'cut')]
    # --- what they need as they open
    room = sweep(slab([(.45, LOW), (XR, LOW), (XR, 21.0), (.45, 21.0)], H0, H1)) + axis_rod(5.25, -8.65, 8.65) + sweep(LINK) + sweep(wall) + sweep(wall.translate([.9, 0, 0]))
    lim = hull([(x, y, z) for x in (-1, 50) for y, z in ((56, 79.2), (56, 100), (90, 100), (90, 79.2))])
    st = whole(strip) - cav
    room_top = uni(turned(uni(st.translate((np.array(d) * .32).tolist()) for d in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))), a) for a in np.linspace(0, OPEN + .5, 23)); room_top.num_tri()
    # the same path once more in one smooth sweep, outside the rounded top: no steps are left on what can be seen
    cone = hull([tuple(mh_.pec_at(u, r, t)) for r, u in ((TOPR[0], -21.0), (TOPR[1], 14.0)) for t in np.linspace(0, 2 * np.pi, 97)[:-1]])
    room_top += uni(sweep(hull(np.asarray(d.to_mesh().vert_properties)[:, :3])) for q, c in strip if c != 'cut' for d in q.decompose() if d.volume() > .05) - cone; room_top.num_tri()
    webg = uni(web.translate((np.array(d) * .3).tolist()) for d in ((0, 0, 0), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))); webr = uni(turned(webg, a) for a in np.linspace(-1, OPEN + 1, 14)); webr.num_tri()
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
    fill = hull([(x, y, z) for x, e in ((2.4, 0), (30.6, 0)) for y, z in ((67.0, 78.0), (68.4, 81.4), (70.2, 84.2), (76.0, 84.4), (76.0, 78.0))]) - bx(-1, 13.8, 74.0, 90, 60, 100)
    ring = lambda r, u: [tuple(mh_.pec_at(u, r, t)) for t in np.linspace(0, 2 * np.pi, 97)[:-1]]
    fill = fill ^ hull(ring(TOPR[0], -21.0) + ring(TOPR[1], 14.0))
    weld = bx(5.5, 32.0, 71.0, 73.0, 64.0, 78.0) + bx(24, 33.0, 63.0, 71.6, 62.0, 64.0) + bx(33.5, 35.2, 62, 73.3, 61.0, 77.0)
    P = [(weld, 'dark')] + body + side + [(fill, 'orange'), (room, 'cut'), (room_top, 'cut'), (webr, 'cut'), (mh_.pec_lugs(.02), 'cut'), (bx(-1, 60, 40, 76.05, 78.6, 100), 'cut'), (hull([pt(x, t, h) for x in (2.8, 11.4) for t, h in ((-.5, -1), (1.8, -1), (1.8, 14), (-.5, 14))]), 'cut'), (hull([pt(x, t, h) for x in (2.8, 18.6) for t, h in ((-.3, 1.2), (-9, 1.2), (-9, 14), (-.3, 14))]), 'cut')]
    led = bx(17.5, 27.5, 56.8, 63.0, 53, 56.0)                   # the flanks pass under the chest's front edge
    fl = sweep(slab([(-XC + .1, -.1), (XC + 1, -.1), (XC + 1, 21.2), (-XC + .1, 21.2)], H0, H1)); fl = fl + led; fl = fl + fl.mirror([1, 0, 0]); fl.num_tri()
    m.parts['chest'].pieces = [(q - fl, c) for q, c in m.parts['chest'].pieces]; S0 = m.parts['chest'].solid - fl; S0.num_tri()
    fixed, log = clean([(q if c == 'cut' else q ^ bx(.35, 60, 0, 200, 0, 200), c) for q, c in P])
    both = [(f(q) - S0, C[c]) for q, c in fixed for f in (lambda a: a, lambda a: a.mirror([1, 0, 0]))]; both = [(q, c) for q, c in both if not q.is_empty()]
    ch = m.parts['chest']; ch.pieces = ch.pieces + both; ch.solid = S0 + fixed.solid + fixed.solid.mirror([1, 0, 0]); m.log['chest'] = log
    pack(m); visor(m)
    # the rear half of the hood swings past the closed panels, from the truck's place up and down to the robot's: its rear edge is cut back for them
    foot = slab([(3.0, LOW), (XR, LOW), (XR, 6.0), (3.0, 6.0)], H0, H1); v = np.asarray(foot.to_mesh().vert_properties)[:, :3]; v = np.concatenate([v + d * .3 for d in L.SPH]); Q = []
    for a in np.arange(-90, 91, 4.5):
        T = AR.about((0, *mh_.NOSE), (1, 0, 0), a); Q.append(v @ T[:, :3].T + T[:, 3])
    past = uni(hull(np.concatenate([p, q])) for p, q in zip(Q[:-1], Q[1:])); past = past + past.mirror([1, 0, 0]); past.num_tri(); g = m.parts['spine']; big = lambda q: max(q.decompose(), key=lambda d: d.volume())
    g.pieces = [(q - past, c) for q, c in g.pieces]; g.pieces = [(q, c) for q, c in g.pieces if not q.is_empty()]; g.solid = big(g.solid - past)
    g = m.parts['hood']; e = uni(hull([(s * x, y, z) for x, y, z in ((14.9, 5, 50), (14.9, 9.0, 50), (14.9, 5, 55.8), (14.9, 9.0, 55.8), (20, 5, 50), (20, 9, 50), (20, 5, 56.4), (20, 9, 56.4))]) for s in (1, -1)); g.pieces = [(q - e, c) for q, c in g.pieces]; g.pieces = [(q, c) for q, c in g.pieces if not q.is_empty()]; g.solid = big(g.solid - e)
    ch.pieces = [(q, c) for q, c in ch.pieces if not q.is_empty()]; cowl = bx(-18.8, 18.8, 40, 60.5, 50, 63.2) - bx(-9.5, 9.5, 40, 61, 59, 70); ch.pieces = [r for q, c in ch.pieces for r in (((q ^ cowl, C['dark']), (q - cowl, c)) if c == C['orange'] else ((q, c),)) if not r[0].is_empty()]
    # between the opened panels the nose's hinge shows: its blocks come forward to just behind the panels, with the post's slits carried on, all in orange
    chk = uni(hull([pt(s * x, t, h) for x in (2.75, 9.6) for t, h in ((-2.6, 3.2), (8.6, 3.2), (8.6, -1.5), (-1.2, -3.0))]) for s in (1, -1)) - uni(hull([pt(s * x, t + d, h) for x in (3.6, 8.8) for d in (0, 1.2) for h in (2.2, 9)]) for s in (1, -1) for t in (-.6, 2.4, 5.4))
    chk = chk ^ bx(-20, 20, 0, 100, 60.6, 100); chk = chk - mh_.pec_nose()[0] - webr - webr.mirror([1, 0, 0]) - uni(q for s_ in (1, -1) for q in [(axis_rod(5.3, -9, 9) if s_ > 0 else axis_rod(5.3, -9, 9).mirror([1, 0, 0]))]); chk.num_tri(); keep_ = big(ch.solid + chk); chk = chk ^ keep_
    gap_ = bx(-9.7, 9.7, 40, 66, 58.0, 79); ch.pieces = [r for q, c in ch.pieces for r in ((q ^ gap_, C['orange']), (q - gap_, c)) if not r[0].is_empty()] + [(chk, C['orange'])]; ch.solid = keep_
    for s in 'AB':
        Q, log = clean(mov[s]); m.log['pec_' + s] = log; f = (lambda a: a) if s == 'A' else (lambda a: a.mirror([1, 0, 0])); p = m.parts['pec_' + s]
        p.pieces = [(f(q), mh_.PANE if c == 'glass' else C[c]) for q, c in Q]; p.solid = f(Q.solid)
        m.mats['pec_' + s] = [('black' if c == 'glass' else c) for _, c in Q]


# ------------------------------------------------------------------ abs: the grille's slats become four rows of paired plates
GT = 54.4                                   # top of the grille's frame (model H: 59.6)
ROWS = ((50.9, 43.5), (41.8, 34.8), (33.1, 25.4))


def abs_(m):
    """the grille: same frame and same hinges; thin straight slats across it, like any truck's. They come in three groups of three: the middle slat of a group stands a little prouder, a
    slightly wider gap parts the groups, and every slat dips at the centre. So it stays a grille, with a hint of abs on the robot"""
    p = m.parts['grille']; P = AR.named(p.pieces); w = lambda z: np.interp(z, [24.7, 25.9, 47.9, GT - 3.4], [10.9, 12.1, 13.9, 11.3]) - .35; Y = mh_.G_Y; new = []; gap = .6
    was = mh_.G_TOP; top_ = mh_.grille_outline(.25); mh_.G_TOP = (17.85, GT); o, inn, inn0 = mh_.grille_outline(), mh_.grille_outline(3.3), mh_.grille_outline(3.0); rim = mh_.offset_in(o, 2.5); mh_.G_TOP = was
    # the old frame's front goes, a lower one takes its place; above it the hinge end is the hood's nose: orange, set back, sloping to the hood
    front = hull([(x, y, z) for x in (-30, 30) for y, z in ((-12, 18), (1.45, 18), (1.45, 64), (-12, 64))]); P = [(q - front, c) for q, c in P]; P = [(q, c) for q, c in P if not q.is_empty()]
    P = AR.tint(P, bx(-30, 30, -10, 30, GT + .3, 70), 'orange', ('silver', 'steelL', 'steel', 'dark'))
    low = hull([(x, y, z) for x in (-30, 30) for y, z in ((-1.45, GT - 2.0), (-1.45, GT + 1.3), (2.6, 58.2), (30, 58.2), (30, GT - 2.0))]) - uni(hull([(s * x, y, z) for x, z in ((10.5, 60), (14.0, 55.0), (30, 55.0), (30, 60)) for y in (-10, 30)]) for s in (1, -1))
    P = [(q ^ (low + bx(-40, 40, -20, 60, 0, GT + .1)), c) for q, c in P]; P = [(q, c) for q, c in P if not q.is_empty()]      # nothing of it stands in the panels' way
    lip = hull([(x, y, z) for x, z in top_ if z > 50 for y in (-1.45, 1.6)]) ^ low
    frame = mh_.slab(o, Y, 1.6, 1.5) - mh_.slab(inn, Y + 1.2, 3.0) - hull([(x, Y - .1, z) for x, z in rim] + [(x, Y + 1.25, z) for x, z in inn]); room = hull([(x, y, z) for x, z in inn0 for y in (-9, 1.2)])
    for k, (z1, z0) in enumerate(ROWS):
        h = (z1 - z0 - 2 * gap) / 3; lean = .9 - .2 * k         # the slats of a group fall a little towards the centre
        for j, f in enumerate((.95, -.5, .75)):                # how proud each slat of the group stands: the group is a flat cushion
            b = z0 + j * (h + gap); t = b + h
            for s in (1, -1):
                def sec(x, y, dz):
                    return [(s * x, .9, b + dz), (s * x, .9, t + dz), (s * x, y + .75, b + dz), (s * x, y + .75, t + dz), (s * x, y, b + h * .30 + dz), (s * x, y, t - h * .22 + dz)]
                a = min(w(b), w(t)); q = hull(sec(.45, Y + f + 1.5, -lean * .5) + sec(1.7, Y + f + .15, -lean * .4) + sec(a * .6, Y + f, 0) + sec(a + .1, Y + f + 1.1, lean * .25))
                new.append((mh_.abs_curve(q ^ room), 'silver'))
    back_ = hull([(x, y, z) for x, z in inn0 for y in (.25, 1.6)])
    lin = hull([(x, y, z) for x in (-1.3, 1.3) for y in (Y + 2.9, .6) for z in (25.0, GT - 3.4)])
    Q, log = clean([(mh_.abs_curve(back_), 'black'), (mh_.abs_curve(lin), 'black')] + P + [(lip, 'orange'), (mh_.abs_curve(frame), 'silver')] + new); m.log['grille'] = log
    p.pieces = [(q, C[c]) for q, c in Q]; p.solid = Q.solid; m.mats['grille'] = [c for _, c in Q]


# ------------------------------------------------------------------ flanks: the headlight blocks swing back and close the sides of the waist
FX, FY, LIFT, FWD, BACK = 20.9, 6.0, 5.6, 11.0, 12.4          # pivot; once swung the block goes this far up and forward, and at the end this far back
FZ, NH, PH = 40.8, 2.0, 3.0                                    # height of the grille's arm; half heights of its neck and of the pin on its end


def arm(c=0.0, a=0.0, dx=0.0, dz=0.0):
    """the grille's arm with the pin on its end (grown by c), three convex pieces, as the block sees it when it has swung a degrees and moved dx forward and dz up"""
    t = np.linspace(0, 2 * np.pi, 33)[:-1]; pin = lambda r, h: [(FX + r * np.cos(u), FY + r * np.sin(u), FZ + z) for u in t for z in (-h, h)]
    bar = lambda xs: [(x, y, FZ + z) for x in xs for y in (2.6 - c, 4.7 + c) for z in (-NH - c, NH + c)]
    P = [hull(bar((2.5, 18.4))), hull(bar((17.6, 18.4)) + pin(1.2 + c, NH + c)), hull(pin(1.4 + c, PH + c))]
    return [q.transform(AR.about((FX, FY, 0), (0, 0, 1), -a)).translate([dx, 0, -dz]) for q in P]


def flanks(m):
    p = m.parts['lamp_A']; P = AR.named(p.pieces); amb = [(q, 'amber' if c0[0] > .95 and c0[1] > .6 else c) for (q, c), (_, c0) in zip(P, p.pieces)]
    # the block's thin inner half gets its full depth: it no longer has to fit behind the grille
    fill = hull([(x, y, z) for x, y in ((15.5, 3.6), (15.5, 7.9), (16.4, 8.7), (32.7, 8.7), (32.7, 3.6)) for z in (28.5, 46.5)])
    V = lambda q: np.asarray(q.to_mesh().vert_properties)[:, :3]
    path = [(a, 0, 0) for a in np.arange(0, 91, 7.5)] + [(90, 0, LIFT), (90, FWD, LIFT), (90, FWD - BACK, LIFT)]; path2 = [(90, 0, 0), (90, FWD, LIFT)]
    slot_ = uni(hull(np.vstack([V(p0), V(p1)])) for w in (path, path2) for s0, s1 in zip(w[:-1], w[1:]) for p0, p1 in zip(arm(.3, *s0), arm(.3, *s1)))
    slot_.num_tri()
    dots = uni(M.sphere(.62, 16).translate([FX + d, FY, FZ - h - PH - .3]) for d, h in ((0, 0), (FWD, LIFT), (FWD - BACK, LIFT)))
    Q = [(fill, 'orange')] + amb + [(slot_, 'cut'), (dots, 'cut'), (bx(14, 60, 8.95, 30, 0, 90), 'cut')]      # flat back: it passes the hood 0.4 mm away
    # its inner end is the front of the robot's flank: bevelled, with two lines across it
    Q += [(hull([(x, y, z) for x, y in ((15.2, 1.5), (18.0, 1.5), (15.2, 4.0)) for z in (20, 60)]), 'cut')]
    Q += [(hull([(x, y, z + h) for x, y in ((15.0, 0), (16.0, 0), (15.9, 12), (15.0, 12)) for h in (-.35, .35)]), 'cut') for z in (32.0, 35.0, 44.4)]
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
VIS, VTURN = (84.8, 83.5), 170.0            # the roof visor's hinge (Y, Z), and how far it folds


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
    ch.solid = big; m.mats.pop('chest', None)


def visor(m):
    """the front edge of the roof hatch, on a small hinge at its inner side: opened back over the cab, the hatch is as long as the backpack is deep"""
    y0, z0 = VIS; ro = m.parts['roof']; P = AR.named(ro.pieces); tn = lambda q, a: q.transform(AR.about((0, y0, z0), (1, 0, 0), a))
    rod = lambda r, a, b: uni(cyl((s * a, y0, z0), (s * b, y0, z0), r, n=32) for s in (1, -1))
    knee = lambda a, b, y, z: uni(hull([(s * x, y0 + 2.0 * np.cos(t), z0 + 2.0 * np.sin(t)) for x in (a, b) for t in np.linspace(0, 2 * np.pi, 25)[:-1]] + [(s * x, y + dy, z + dz) for x in (a, b) for dy, dz in ((0, -.7), (0, .7))]) for s in (1, -1))
    front = bx(-20, 20, 60, y0 - .15, 70, 100)
    ear = knee(8.5, 10.8, 81.0, 82.6); T = [(q ^ front, c) for q, c in P]; T = [(q, c) for q, c in T if not q.is_empty()]
    T = [(bx(-13.1, 13.1, 75.7, 78.6, 80.35, 83.9), 'orange')] + T + [(bx(-14, 14, 70, 75.7, 70, 90), 'cut'), (bx(-6.4, 6.4, 75.7, 77.4, 83.0, 85.7), 'black')]
    T += [(rod(2.35, 10.8, 14), 'cut'), (uni(bx(*sorted((s * 10.8, s * 14)), 82.9, 85, 83.5, 90) for s in (1, -1)), 'cut'), (ear, 'dark'), (rod(1.1, 10.7, 12.9), 'dark')]
    V, log = clean(T); m.log['visor'] = log
    m.add('visor', 'roof', [(q, C[c]) for q, c in V]); v = m.parts['visor']; v.solid = V.solid; m.mats['visor'] = [c for _, c in V]
    g = uni(v.solid.translate(list(d)) for d in ((0, 0, 0), (0, .28, 0), (0, -.28, 0), (0, 0, .28), (0, 0, -.28), (.25, 0, 0), (-.25, 0, 0))); g.num_tri()
    sw = uni(tn(g, a) for a in np.append(np.arange(0, VTURN + 1, 4), (VTURN - 1, VTURN, VTURN + 1.5))); sw.num_tri()
    rear = [(q - bx(-20, 20, 60, y0 + .15, 70, 100), c) for q, c in P]; rear = [(q, c) for q, c in rear if not q.is_empty()]
    Q, log = clean(rear + [(knee(11.1, 13.2, 88.6, 85.6), 'dark'), (rod(1.38, 10, 14), 'cut'), (sw - rod(2.02, 11.1, 14), 'cut'), (bx(-13.05, 13.05, 94.0, 95.65, 82, 86.3), 'cut')]); m.log['roof'] = log
    ro.pieces = [(q, C[c]) for q, c in Q]; ro.solid = Q.solid; m.mats['roof'] = [c for _, c in Q]


def strokes(S):
    """the pane with the centre post opens first, then the one whose flange lies under the post"""
    out = []
    for ph, lab, mv in S:
        if lab.startswith('windshield:'):
            k, p, ax, a = mv[0][0], np.array(mv[0][2], float), np.array(mv[0][3], float), OPEN
            out.append((ph, f'windows: the pane with the centre post swings {a:.0f} degrees out on its slanted hinge; only the thin pane and the strip with the roof lamps move, the chest behind them stays', [(k, 'pec_B', tuple(p * [-1, 1, 1]), tuple(ax * [1, -1, -1]), a, None, False)]))
            out.append((ph, 'windows: the other pane follows. The two stand upright in a V and overlap in the middle', [(k, 'pec_A', tuple(p), tuple(ax), a, None, False)]))
        elif lab.startswith('headlights:'):
            out.append((ph, 'flanks: each headlight block swings 90 degrees back on its pivot beside the grille', [('rot', 'lamp_', (FX, FY, 0), (0, 0, 1), 90.0, None, True)]))
            out.append((ph, f'flanks: push each one {FWD:.0f} mm forward and {LIFT:.0f} mm up, clear of the windshield\'s foot', [('slide', 'lamp_', (0, -FWD, LIFT), None, None, None, True)]))
        elif lab.startswith('nose: the rear half'):
            out.append((ph, lab, mv)); out.append((ph, f'flanks: push each one {BACK:.0f} mm back into the bay beside the waist until it clicks. They are the sides of the waist', [('slide', 'lamp_', (0, BACK, 0), None, None, None, True)]))
        elif lab.startswith('roof: the middle'):
            out.append((ph, lab, mv)); out.append((ph, f'visor: the front edge of the roof folds {VTURN:.0f} degrees back onto it', [('rot', 'visor', (0, *VIS), (1, 0, 0), VTURN, None, False)]))
        else:
            out.append((ph, lab, mv))
    out.append((out[-1][0], f'backpack: push it {IN:.1f} mm in until it clicks. The vents, the block between them and both exhausts slide into the room the head has left, and the back is flat', [('slide', 'pack', (0, -IN, 0), None, None, None, False)]))
    return out
