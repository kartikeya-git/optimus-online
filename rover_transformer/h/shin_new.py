"""Stage 1 of a from-scratch resculpt of the lower legs: a new shin, a new folding mudguard and a new folding calf flap for the
toy robot truck.

Nothing of the old shin or mudguard hulls is used. From model_h come only the keep-outs (the thigh's hollow, the knee piece's
slot, the foot's tongue and its room, detents, the pod's pegs and boss, the hinge knuckles) and the anchors. The new form is
lofted from cross-sections. model_h.py is not changed; swap() puts the new parts in at run time:

    import model_h, shin_new; shin_new.swap(); m = model_h.build()

Coordinates are side A's truck coordinates: x out from the truck's middle, y knee (141) -> ankle (230), z: 0 the road (the
robot's front), 57 the truck bed (the robot's back)."""
import numpy as np
import manifold3d as m3d
import model_h as H
import kin

M = m3d.Manifold
SC, DX = H.SC, H.DX
ORANGE = (0.82, 0.30, 0.07)
XC = 15.0                                   # the leg's centre line (knee piece, tongue and ankle are on it)


def hull(pts):
    return M.hull_points(np.asarray(pts, float).tolist())


def union(L):
    L = list(L)
    return M.batch_boolean(L, m3d.OpType.Add) if L else M()


def box(x0, x1, y0, y1, z0, z1):
    return M.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def loft(sections):
    """[(y, [(x, z), ...]), ...]: the hull of each pair of neighbouring cross-sections."""
    return union([hull([(x, y, z) for y, s in (a, b) for x, z in s]) for a, b in zip(sections, sections[1:])])


def table(y, T, k):
    return float(np.interp(y, [r[0] for r in T], [r[k] for r in T]))


# ----------------------------------------------------------------------------------------------------- the shin
CORE = (   # y, front z, back z, front-corner chamfer
    (141.4, 13.2, 53.0, 0.8), (146.0, 13.2, 54.0, 0.9), (152.0, 13.2, 55.0, 1.0), (158.0, 12.6, 55.8, 1.6), (166.0, 10.6, 57.0, 3.4),
    (180.0, 8.2, 57.0, 5.8), (194.0, 6.6, 57.0, 6.5), (204.0, 4.6, 55.6, 6.0), (214.0, 3.2, 54.2, 5.0), (222.0, 2.6, 53.6, 4.0), (229.7, 6.0, 52.4, 4.0))
XI, XO = 0.3, 30.1 + DX                     # the core's inner face (the other leg is at x 0) and outer face (the wheel pod is at 35.8)
FLARE = 38.6                                # the ankle flares out under the pod (z below 17.2; the tyres start at 39.1)


def core_section(y):
    zf, zb, c = (table(y, CORE, k) for k in (1, 2, 3))
    k = np.clip((zb - 53.0) / 4.0, 0.12, 1.0)
    xo = XO if y < 226.0 else XO - (y - 226.0) * 0.9
    return [(XI + c, zf), (xo - c, zf), (xo, zf + c), (xo, zb - 4.2 * k), (xo - 5.0, zb - 2.0 * k), (20.5, zb), (9.5, zb),
            (5.0, zb - 1.6 * k), (XI, zb - 3.6 * k), (XI, zf + c)]


def core():
    return loft([(r[0], core_section(r[0])) for r in CORE])


SPINE = (  # y, half width, front z
    (163.0, 5.4, 4.6), (178.0, 4.8, 2.8), (196.0, 6.2, 1.8), (210.0, 7.4, 1.8), (214.0, 10.0, 1.8), (226.0, 9.6, 1.8), (229.6, 8.0, 4.2))


def spine():
    """The raised spine down the front: flat topped, waisted under the collar, ending in a broad square ankle block."""
    out = []
    for a, b in zip(SPINE, SPINE[1:]):
        pts = []
        for y, w, z in (a, b):
            zc = table(y, CORE, 1) + 1.4 if y > 176.6 else 7.7
            zc = max(zc, z + 1.6)
            pts += [(XC + s * (u if s > 0 else min(u, 4.2)), y, v) for s in (1, -1) for u, v in ((w, zc), (w, min(z + 2.0, zc)), (w * 0.68, z))]
        out.append(hull(pts))
    return union(out)


def neck():
    """The narrow knee: a waisted plate over the knee piece's slot, on two cheeks."""
    def sec(y, w, z):
        return (y, [(XC - w, 7.7), (XC - w, z + 1.5), (XC - w * 0.55, z), (XC + w * 0.55, z), (XC + w, z + 1.5), (XC + w, 7.7)])
    front = loft([sec(143.0, 7.2, 6.0), sec(150.0, 6.0, 4.8), sec(158.0, 7.6, 4.8), sec(168.0, 11.0, 5.6)])
    cheeks = union([hull([(XC + s * u, y, z) for u, y, z in ((8.4, 146.0, 8.4), (10.2, 146.0, 9.6), (8.4, 146.0, 13.6), (10.2, 146.0, 13.6), (5.8, 148.0, 5.6), (5.8, 164.0, 5.6),
                                                              (8.4, 168.0, 5.8), (12.4, 164.0, 8.6), (12.4, 168.0, 13.6), (8.4, 168.0, 13.6), (8.4, 148.0, 6.0))]) for s in (1, -1)])
    return front + cheeks


def plate(y0, a0, b0, z0, y1, a1, b1, z1, back0, back1, bev=1.1):
    """A chiselled shingle on the front: from the edge y0 (x a0..b0, face z0) to the edge y1 (x a1..b1, face z1); bevelled round."""
    pts = []
    for y, a, b, z, zk, s in ((y0, a0, b0, z0, back0, 1), (y1, a1, b1, z1, back1, -1)):
        pts += [(a, y, z + bev), (b, y, z + bev), (a + bev, y + s * bev, z), (b - bev, y + s * bev, z), (a, y, zk), (b, y, zk)]
    return hull(pts)


def front_armour():
    """Three lapping tiers on the outer front, each proud at its lower (ankle) edge. (The inner front is the folding calf flap.)"""
    green, dark_green = [], []
    # outer side: each tier two facets that meet in a diagonal crease; the outer one rakes back
    green.append(plate(160.0, 21.0, 29.0, 9.6, 188.0, 22.0, 32.0, 2.6, 14.0, 11.0))
    dark_green.append(hull([(x, y, z) for x, y, z in ((28.6, 161.0, 9.8), (33.4, 165.0, 13.2), (31.6, 187.0, 2.8), (37.2, 190.0, 9.0), (28.6, 165.0, 14.0), (33.4, 165.0, 14.0), (31.6, 187.0, 13.0), (37.2, 184.0, 12.0))]))
    green.append(plate(184.0, 22.0, 30.0, 7.8, 210.0, 24.0, 33.0, 1.8, 11.0, 9.0))
    dark_green.append(hull([(x, y, z) for x, y, z in ((29.6, 185.0, 8.0), (35.0, 189.0, 11.6), (32.6, 209.0, 2.0), (FLARE, 213.0, 8.0), (29.6, 189.0, 13.0), (35.0, 189.0, 13.0), (32.6, 209.0, 11.0), (FLARE, 208.0, 12.0))]))
    green.append(plate(206.0, 23.0, 31.0, 5.8, 229.0, 24.0, 33.0, 1.8, 10.0, 13.0))
    dark_green.append(hull([(x, y, z) for x, y, z in ((30.6, 207.0, 6.0), (36.0, 210.0, 9.6), (32.6, 228.6, 2.2), (FLARE, 224.0, 7.0), (33.0, 229.7, 6.0), (30.6, 210.0, 14.0), (36.0, 210.0, 14.0), (32.6, 228.6, 13.0), (FLARE, 224.0, 16.8), (FLARE, 214.0, 16.8), (33.0, 214.0, 16.8))]))
    return union(green), union(dark_green)


def collar():
    """The silver yoke under the knee: a broad, blunt V, a thick shoulder each side of the spine."""
    out = []
    for s in (1, -1):
        out.append(hull([(XC + s * u, y, z) for u, y, z in ((2.0, 173.0, 3.6), (2.0, 187.0, 2.8), (2.0, 173.0, 9.0), (2.0, 187.0, 9.0),
                                                              (9.0, 165.0, 4.6), (14.0, 163.0, 8.2), (16.4, 168.0, 9.4), (14.6, 176.0, 6.2), (7.0, 188.0, 4.6),
                                                              (9.0, 164.0, 12.6), (14.0, 162.0, 13.4), (16.4, 168.0, 12.6), (14.6, 178.0, 10.0), (7.0, 188.0, 9.0))]))
    return union(out)


def rods():
    """Integral pistons beside the knee and amber canisters in the grooves either side of the spine."""
    def rod(x, y0, y1, z, r):
        return M.cylinder(y1 - y0, r, r, 24).rotate([-90.0, 0.0, 0.0]).translate([x, y0, z])
    brass, chrome, amber, band = [], [], [], []
    for x in (XC - 11.0, XC + 11.4):
        chrome.append(rod(x, 143.0, 158.0, 11.6, 1.2)); brass.append(rod(x, 152.0, 168.0, 10.6, 1.8))
    for x, z, y0 in ((XC + 9.8, 4.8, 186.0), (XC - 9.4, 10.3, 188.0)):
        amber.append(rod(x, y0, y0 + 14.0, z, 2.6))
        band += [rod(x, y0 + d, y0 + d + 1.6, z, 2.95) for d in (-0.8, 6.4, 13.0)]
    return union(brass), union(chrome), union(amber), union(band)


def orange_plates():
    """The orange calf-front shells that swell out from the spine above the ankle."""
    out = []
    for s in (1,):                                                           # (the inner one is painted on the flap)
        out.append(hull([(XC + s * u, y, z) for u, y, z in ((5.0, 195.0, 4.6), (8.0, 196.0, 3.4), (8.0, 196.0, 9.0),
                                                              (7.0, 223.0, 3.0), (14.6, 210.0, 1.9), (15.4, 217.0, 3.4), (11.0, 224.0, 3.6), (15.4, 207.0, 6.4), (15.4, 217.0, 8.0), (9.0, 224.0, 9.0), (6.0, 210.0, 9.0))]))
    return union(out)


def back_tiers():
    """The back of the calf (the truck bed) as three lapping chevron shells a side: each starts sunk under the one before and rises to its end."""
    out = []
    for y0, y1, d in ((157.0, 177.0, 3.2), (177.6, 198.0, 3.8), (198.6, 221.0, 3.0)):
        for xa, xb in ((9.2, -2.0), (20.8, 40.0)):                                   # (inner, outer): the step runs back towards the edge
            top0, top1 = table(y0, CORE, 2), table(y1, CORE, 2)
            out.append(hull([(x, y + lean, z) for x, lean in ((xa, 7.0), (xb, -4.0)) for y, z in ((y0, min(top0 - d, 70.0)), (y1, top1 - 0.05), (y0, 70.0), (y1, 70.0))]))
    return union(out)


def slit_cover():
    """A chamfered cheek round the shin's upper outer corner: in the truck it closes the slit behind the rear tank."""
    x0, x1 = 28.6 + DX, 31.6 + DX
    q = hull([(x, y, z) for x, y, z in ((x0, 137.4, 14.0), (x0, 137.4, 47.0), (x1 - 1.0, 137.4, 16.0), (x1 - 1.0, 137.4, 45.0), (x1, 139.4, 13.0), (x1, 139.4, 48.0), (x1, 146.0, 17.0), (x1, 146.0, 44.0), (x0, 147.0, 11.6), (x0, 147.0, 50.0))])
    return q - box(20.0, 45.4, 130.0, 140.6, 30.1, 46.8)


def louvres():
    """Cuts and their dark floors: the vents down the front spine and down the back."""
    cuts, floors = [], []
    for y in np.arange(183.0, 209.0, 3.5):
        w = table(y, SPINE, 1) * 0.62; z = table(y, SPINE, 2)
        cuts.append(box(XC - min(w, 2.9), XC + w, y, y + 1.7, -2.0, z + 1.5)); floors.append(box(XC - min(w, 2.9), XC + w, y, y + 1.7, z + 1.5, z + 1.9))
    for y in np.arange(167.0, 199.0, 3.7):
        cuts.append(box(10.6, 19.4, y, y + 1.9, 55.2, 60.0)); floors.append(box(10.6, 19.4, y, y + 1.9, 54.8, 55.2))
    return union(cuts), union(floors)


def back_channels():
    """Tapered channels in the back facets (the truck bed / the back of the calf)."""
    out = []
    for q in (((22.2, 162.0), (27.6, 176.0), (30.2, 204.0), (27.0, 208.0), (23.4, 186.0)), ((7.8, 162.0), (6.6, 186.0), (2.6, 204.0), (4.8, 178.0)),
              ((22.4, 209.0), (29.0, 213.0), (27.0, 223.0))):
        out.append(hull([(x, y, z) for x, y in q for z in (54.2, 70.0)]))
    out.append(box(-2.0, 40.0, 209.5, 210.7, 52.6, 70.0))
    return union(out)


def inner_grooves():
    """Slanting seams in the inner face (towards the other leg)."""
    out = []
    for y in (163.0, 190.0, 214.0):
        out.append(hull([(x, y + d + k, z) for x in (-2.0, 0.55) for k, z in ((0.0, 10.0), (14.0, 33.0)) for d in (0.0, 1.2)]))
    return union(out)


def keep_outs():
    """Everything the shin must leave empty, taken from model_h's own constants (the same cuts as rear_body and widen_shin)."""
    st = lambda q: H.stretch_x(q, 25.9, DX)
    x0, x1, y0, y1, z0, z1 = H.ANKLE_TONGUE
    cz = hull([(x, y, z) for x in (-5.0, 60.0) for y, z in H.heel_wedge(0.0)])
    knee = hull([(x, y, z) for x in (-5.0, 60.0) for y, z in ((144.6, 57.1), (140.0, 52.9), (140.0, 60.0), (144.6, 60.0))])
    c = H.cyl((15.0, *H.HIP), 'x', H.HIP_R + H.PIN_C, 32.0, 96) + box(5.6, 18.4, H.RB_Y0 - 1.0, 147.4, 13.0, 20.4)
    c += box(x0 - SC, x1 + SC, y0 - SC, 260.0, z0 - SC, z1 + SC) + union([M.sphere(0.95, 20).translate([15.0, y, z1 + SC]) for y in (y0 + 4.0, y0 + 4.0 + H.ANKLE_SLIDE)])
    c += H.knee_slot(SC) + union([M.sphere(0.8, 20).translate([15.0, H.KN_Y[1] - 3.0 - d, 13.2 + SC]) for d in (0.0, H.KN_UP)])
    ts = H.THIGH_SLEEVE
    c += box(1.8, ts[0] + 0.1, ts[2], 194.0, ts[4], 40.0) + box(*ts) + box(*H.SLEEVE_EXT)
    c += union([M.sphere(0.95, 20).translate([H.KB_BUMP_X, y, ts[5]]) for y in (H.KB_BUMP_Y, H.KB_BUMP_Y - H.THIGH_SLIDE)])
    c += H.peg_holes()
    c += hull([(x, y, z) for x in (7.4, 22.6) for y, z in H.ANKLE_ROOM[:3] + [(260.0, 13.4), (260.0, 18.6)]])
    c += hull([(x, y, z) for x in (7.4, 22.6) for y, z in [(219.9, 13.5)] + H.ANKLE_ROOM[3:5] + [(260.0, 13.5)]])
    c += union([H.cyl((0.3 + H.MAG_D / 2 - 0.5, y, z), 'x', H.MAG_R, H.MAG_D + 1.0, 48) for y, z in MAGS])
    w = st(c)
    w += cz + knee
    tw = H.TH_W
    bed = H.along_y([(x + DX - 1.25 if x < 60.0 else 70.0, z) for x, z in H.GUARD_BED], 120.0, 262.0)     # (the thigh's hollow stops short of the mudguard's bed, as before)
    w += box(tw[0] - SC, tw[1] + SC, H.RB_Y0 - 1.0, 194.0, 14.65, 51.8) - bed
    w += box(tw[0] - SC, tw[1] + SC, 100.0, H.DECK_TOP, 34.0, 70.0) + box(3.7, 26.7, 192.0, 222.3, 38.5, H.TH_Z[1] + SC)
    w += box(H.TH_X[0] - SC, tw[1] + SC, 190.0, 211.3, 23.7, 51.8) - bed
    w += union([box(a, b, 192.0, 212.3, 23.7, 41.3) for a, b in ((3.4, 6.1), (23.9, 26.6))])
    w += union([M.sphere(0.95, 20).translate([H.KB_BUMP_X, y, ts[5]]) for y in (H.KB_BUMP_Y, H.KB_BUMP_Y - H.THIGH_SLIDE)])
    w += st(H.pod_socket() ^ box(0.0, 30.2, 150.0, 240.0, 10.0, 70.0))
    return w


MAGS = [(204.6, 46.6), (199.0, 26.4)]


# ----------------------------------------------------------------------------------------------------- the mudguard
# It is absorbed into the leg: folded on the robot, the lower edge of its skirt (in the truck) is the flare of the calf.
# Its width on the robot comes from how low that skirt reaches: shallow at the tail (= knee), deep at the front (= ankle).
SHELL = (  # y, shoulder (X, Z), lower edge (X, Z)     (X before the DX shift)
    (150.6, (46.0, 47.4), (47.0, 43.6)), (168.0, (46.6, 48.0), (47.4, 43.6)), (184.0, (46.2, 47.8), (47.2, 43.6)), (198.0, (45.4, 47.8), (46.6, 44.2)), (212.0, (44.2, 48.4), (45.0, 46.2)),
    (228.0, (42.8, 49.4), (43.6, 47.8)), (249.8, (41.4, 50.8), (42.0, 49.8)))
SKIRT = (  # three lapping tiers: each (y, outer X, lower Z), proud at its ankle end; the lip stays outside the tyres (X 47.2) and inside the truck's width (50.6)
    ((157.0, 49.0, 40.0), (163.0, 50.5, 29.0), (174.0, 50.6, 26.4), (182.0, 50.0, 28.0), (189.0, 48.7, 36.0)),
    ((180.0, 48.6, 37.0), (184.0, 50.2, 33.0), (193.0, 49.6, 38.0), (204.0, 48.6, 43.0)),
    ((197.0, 48.6, 43.0), (201.0, 49.4, 41.6), (214.0, 48.5, 43.2)))


def guard_solids():
    """The new mudguard before its hinge: [(solid, colour), ...] in truck coords before the DX shift."""
    x, z = H.GD_AX
    top = [(31.0, 55.2), (40.5, 52.0), (39.6, 49.8), (31.0, 52.9)]
    slope = loft([(y, [(40.5, 52.0), s, (s[0] - 2.1, s[1] - 1.0), (39.6, 49.8)]) for y, s, e in SHELL])
    edge = loft([(y, [s, e, (e[0] - 2.2, e[1]), (s[0] - 2.1, s[1] - 1.0)]) for y, s, e in SHELL])
    flat = loft([(y, top) for y in (150.6, 249.8)])
    tiers = [loft([(y, [(45.2, 46.8), (47.2, 47.4), (xo, 44.6), (47.2, 43.4), (45.2, 44.6)]) for y, xo, zl in T])               # the root, on the shell above the tyre
             + loft([(y, [(47.2, 44.6), (xo, 44.6), (xo, zl + 1.6), (xo - 0.7, zl), (47.2, zl)]) for y, xo, zl in T]) for T in SKIRT]     # the lip, outside it
    # raised facets on the slope (the truck's mudguard top; on the robot they face the shin) and stepped plates on the underside (seen from the leg's outer side)
    at = H.guard_face(1)
    crease = union([H.ringed(q, [(0, -0.5), (0, 0.15), (0.7, 0.75)], at) for q in
                    ([(1.0, 156.0), (6.2, 164.0), (6.2, 188.0), (2.6, 180.0)], [(0.8, 186.0), (6.0, 194.0), (6.0, 216.0), (2.4, 210.0)], [(1.0, 216.0), (5.8, 222.0), (4.8, 240.0), (1.6, 234.0)])])
    zi = lambda u: 52.9 - (u - 31.0) * 3.1 / 8.6
    under = union([hull([(u, y, zi(u) + k) for u, y in q for k in (0.5, -d)]) for q, d in (
        (((32.0, 154.0), (39.0, 158.0), (39.4, 196.0), (32.0, 186.0)), 0.9), (((34.0, 184.0), (39.6, 192.0), (39.6, 224.0), (35.0, 214.0)), 1.6),
        (((32.0, 212.0), (38.0, 220.0), (38.6, 246.0), (32.0, 242.0)), 1.0))])
    under -= union([box(30.0, 40.6, ym - 8.8, ym + 8.8, 40.0, 51.2) for ym in H.GD_AT]) + H.cyl((35.4, *H.POD_AT), 'x', 7.2, 12.4, 64)
    kn = union([H.cyl((x, ym, z), 'y', H.GD_KN, 7.2, 48) + (box(x - 2.0, x + 2.5, ym - 3.6, ym + 3.6, z, 54.0) ^ H.along_y([(31.0, z), (31.0, 55.0), (36.0, 53.3), (36.0, z)], 100.0, 300.0)) for ym in H.GD_AT])
    lamp = box(34.0, 60.0, 236.0, 247.0, 44.0, 60.0)
    rim = union([loft([(y, [(xo - 2.4, zl - 0.2), (xo + 2.0, zl - 0.2), (xo + 2.0, zl + 1.9), (xo - 2.4, zl + 1.9)]) for y, xo, zl in T]) for T in SKIRT])
    can = M.cylinder(13.0, 1.7, 1.7, 24).rotate([-90.0, 0.0, 0.0]).translate([47.2, 186.0, 43.8])
    seam = union([hull([(u, y + d + k, w) for u in (44.0, 60.0) for k, w in ((0.0, 44.0), (7.0, 50.0)) for d in (0.0, 0.9)]) for y in (176.0, 208.0, 228.0)])
    shell = flat + slope + edge
    skirt = union(tiers)
    return [(can, H.AMB), (rim ^ skirt, H.GREY_D), (crease - shell, H.GREEN), (lamp ^ shell, H.YEL), (shell ^ seam, H.GREEN_D),
            (flat, H.GREEN), (slope, H.GREEN_D), (edge, H.GREEN), (tiers[0], H.GREEN), (tiers[1], H.GREEN_D), (tiers[2], H.GREEN), (under, H.GREEN_D), (kn, H.GREEN)]


def paint(body, order, last):
    """Colour a solid: order = [(region, colour), ...], first come first served; what none claims gets `last`. The solid is only
    ever split, never re-joined from pieces (unions of touching pieces cost gigabytes)."""
    rest, out = body, []
    for q, c in order:
        r = rest ^ q; rest = rest - q; rest.num_tri()
        if r.num_tri(): out.append((r, c))
    if rest.num_tri(): out.append((rest, last))
    return out


_cache = {}


def guard():
    """Side A mudguard (truck coords before the DX shift, as model_h's guard())."""
    if 'guard' in _cache: return _cache['guard']
    x, z = H.GD_AX
    room = union([H.cyl((x, ym + s * 5.95, z), 'y', H.GD_KN + SC, 4.7, 48) for ym in H.GD_AT for s in (1, -1)])
    room += H.rot_about(H.cyl((35.0, *H.POD_AT), 'x', 6.35, 12.0, 64), (x, 0.0, z), 'y', -H.GD_TURN)
    bore = union([H.cyl((x, ym, z), 'y', H.GD_PIN + 0.35, 17.0, 40) for ym in H.GD_AT]) + union(
        [M.sphere(0.7, 16).translate([x + 1.8 * np.cos(np.radians(a)), ym + s * 3.6, z + 1.8 * np.sin(np.radians(a))]) for ym in H.GD_AT for s in (1, -1) for a in (-60.0, -60.0 + H.GD_TURN)])
    # the pod's plate and pivot housing (truck), and the pod's knuckles and brackets
    pod_ = H.cyl((35.4, *H.POD_AT), 'x', 6.5, 10.8, 64)
    cut = H.guard_ends() + room + bore + pod_
    G = guard_solids()
    whole = union([q for q, _ in G]) - cut
    main = max(whole.decompose(), key=lambda d: d.volume())                      # crumbs left by the cuts are dropped
    _cache['guard_body'] = main
    _cache['guard'] = paint(main, G[:-1], G[-1][1])
    return _cache['guard']


def folded(q):
    """A solid of the mudguard (model coords, truck) where it lies on the robot, in the shin's frame: folded on its hinge, turned with the pod."""
    y, z = H.POD_AT
    q = H.rot_about(q, (H.GD_AX[0] + DX, 0.0, H.GD_AX[1]), 'y', H.GD_TURN)
    return H.rot_about(q, (0.0, y, z), 'x', 180.0)


def guard_bed():
    """What the shin gives up to the folded mudguard and to its swing: swept from the guard itself, about 0.35 mm clear."""
    body = union([q for q, _ in guard()]).translate([DX, 0.0, 0.0])
    near = body ^ box(20.0, 46.0, 100.0, 300.0, 0.0, 70.0)                       # only the part by the hinge can reach the shin
    near = union([near.translate([a, b, c]) for a, b, c in ((0.0, 0.0, 0.0), (0.35, 0.0, 0.0), (-0.35, 0.0, 0.0), (0.0, 0.35, 0.0), (0.0, -0.35, 0.0), (0.0, 0.0, 0.35), (0.0, 0.0, -0.35),
                                              (0.27, 0.0, 0.27), (0.27, 0.0, -0.27), (-0.27, 0.0, 0.27), (-0.27, 0.0, -0.27))])
    y, z = H.POD_AT
    out = []
    for a in np.linspace(0.0, H.GD_TURN, 14):
        q = H.rot_about(near, (H.GD_AX[0] + DX, 0.0, H.GD_AX[1]), 'y', float(a))
        out.append(H.rot_about(q, (0.0, y, z), 'x', 180.0) ^ box(24.0, XO + 4.0, 130.0, 260.0, -5.0, 70.0))
    return union(out)


# ----------------------------------------------------------------------------------------------------- the folding calf flap
# The user's idea (split the leg and fold it on itself) as far as it fits: the thigh's hollow takes the shin from x 1.8 to 34 and
# z 14.65 to 51.8, so the shin itself cannot be halved. What can fold is a flap nested in the truck's underside (the leg's front):
# in the truck it lies flat in a bed beside the spine; on the robot it turns 180 degrees on two hinges and is the curved inner calf.
CALF_X, CALF_Z, CALF_R = 2.9, 4.4, 2.6                  # hinge axis (along Y): x, z; knuckle radius
CALF_W = ((178.0, 6.4), (186.0, 8.4), (196.0, 9.9), (208.0, 10.2), (221.0, 10.2), (228.4, 8.4))      # (y, the flap's free edge: x in the truck)
CALF_HY = (196.0, 216.0)                                # the middles of the two hinges


def calf_bed():
    """Cut from the shin: the flap's bed (truck) and its room on the inner side (robot)."""
    sec = lambda x: [(-12.0, -8.0), (x + 0.45, -8.0), (x + 0.45, 7.3), (-12.0, 7.3)]
    T = ((CALF_W[0][0] - 0.4, CALF_W[0][1]),) + CALF_W[1:-1] + ((CALF_W[-1][0] + 2.4, CALF_W[-1][1]),)
    return loft([(y, sec(x)) for y, x in T])


def calf_clicks(ym, angles):
    return union([M.sphere(r, 16).translate([CALF_X + 1.8 * np.cos(np.radians(a)), ym + t * d, CALF_Z - 1.8 * np.sin(np.radians(a))]) for r, a, d, t in angles])


def calf_knuckles():
    """The shin's half of the two hinges: a knuckle either side of the flap's barrel, on a web to the shin, and the pin."""
    out = []
    for ym in CALF_HY:
        for t in (1, -1):
            a, b = sorted((ym + t * 3.6, ym + t * 6.6))
            out.append(M.cylinder(b - a, CALF_R, CALF_R, 48).rotate([-90.0, 0.0, 0.0]).translate([CALF_X, a, CALF_Z]))
            out.append(box(XI, CALF_X + CALF_R, a, b, CALF_Z, 10.0))
            out.append(M.sphere(0.5, 16).translate([CALF_X + 1.8, ym + t * 3.55, CALF_Z]))
        out.append(M.cylinder(13.2, H.GD_PIN, H.GD_PIN, 40).rotate([-90.0, 0.0, 0.0]).translate([CALF_X, ym - 6.6, CALF_Z]))
    return union(out)


def calf():
    """Side A inner calf flap, truck pose. Its face towards the bed (z 7) is what shows on the robot's front."""
    if 'calf' in _cache: return _cache['calf']
    def sec(x):
        return [(CALF_X, 1.8), (x - 1.0, 1.8), (x, 3.2), (x, 5.4), (x - 1.4, 7.0), (CALF_X + 1.6, 7.0), (CALF_X, 6.2)]
    q = loft([(y, sec(x)) for y, x in CALF_W])
    bar = lambda ym, a, b, r: M.cylinder(b - a, r, r, 48).rotate([-90.0, 0.0, 0.0]).translate([CALF_X, a, CALF_Z])
    for ym in CALF_HY:
        for t in (1, -1):
            a, b = sorted((ym + t * 3.3, ym + t * 6.9))
            q -= box(-6.0, CALF_X + CALF_R + 0.3, a, b, -5.0, 20.0)                      # notched round the shin's knuckles
        q += bar(ym, ym - 3.3, ym + 3.3, CALF_R)
        q -= bar(ym, ym - 3.4, ym + 3.4, H.GD_PIN + 0.35)
        q -= union([M.sphere(0.7, 16).translate([CALF_X + 1.8 * c, ym + t * 3.55, CALF_Z]) for t in (1, -1) for c in (1.0, -1.0)])
    # sculpt on the robot's front face: two slanting steps and a long seam
    for y0 in (190.0, 209.0):
        q -= hull([(x, y + d, z) for x, y in ((4.0, y0 + 7.0), (13.0, y0 - 2.0)) for d in (0.0, 1.3) for z in (6.1, 9.0)])
    q -= box(7.7, 8.5, 180.0, 226.0, 6.4, 9.0)
    orange = hull([(x, y, z) for x, y in ((4.2, 199.0), (13.0, 204.0), (13.0, 220.0), (7.0, 224.0), (4.2, 214.0)) for z in (4.6, 9.0)])
    edge = box(0.0, 20.0, 170.0, 240.0, 0.0, 20.0) - loft([(y, [(-9.0, -5.0), (x - 1.5, -5.0), (x - 1.5, 12.0), (-9.0, 12.0)]) for y, x in CALF_W])
    q = max(q.decompose(), key=lambda d: d.volume())
    _cache['calf_body'] = q
    _cache['calf'] = paint(q, ((edge, H.SILVER), (orange, ORANGE), (box(-9.0, 30.0, 170.0, 190.0, -5.0, 20.0), H.GREEN)), H.GREEN_D)
    return _cache['calf']


def calf_at(q, deg):
    """A solid of side A's flap turned deg about its hinge (0 truck, 180 robot), in the shin's frame."""
    return H.rot_about(q, (CALF_X, 0.0, CALF_Z), 'y', deg)


# ----------------------------------------------------------------------------------------------------- assembly
def shin_all():
    """The new shin (still with the strip of deck that rides on the hip yoke): [(solid, colour), ...]."""
    if 'shin' in _cache: return _cache['shin']
    base = core()
    green, green_d = front_armour()
    sp, col = spine(), collar()
    brass, chrome, amber, band = rods()
    orange = orange_plates()
    nk = neck()
    body = union([base, green, green_d, sp, col, nk, brass, chrome, amber, band, orange, slit_cover() - keep_outs()])
    body = body - back_channels() - back_tiers() - inner_grooves()
    lc, lf = louvres()
    body = (body - lc - keep_outs() - guard_bed()) ^ box(XI, 60.0, 137.4, 260.0, H.FRONT_MIN, H.DECK)      # inside the truck: clear of the other leg, the road and the bed line
    boss = union([H.stretch_x(q, 25.9, DX) for q, _ in H.pod_boss()])
    body = body - calf_bed() + boss + (calf_knuckles())
    main = max(body.decompose(), key=lambda d: d.volume())
    _cache['crumbs'] = [round(d.volume(), 2) for d in body.decompose() if d.volume() > 1e-3 and d.volume() < main.volume()]
    body = main
    knee_zone = box(4.0, 26.6, 100.0, 164.0, 7.7, 34.0)
    deck_spine = hull([(x, y, z) for x, y in ((10.6, 156.0), (19.4, 156.0), (8.6, 186.0), (21.4, 186.0), (10.0, 207.0), (20.0, 207.0)) for z in (54.6, 60.0)]) + hull([(x, y, z) for x, y in ((10.0, 210.7), (20.0, 210.7), (13.0, 226.0), (17.0, 226.0)) for z in (52.0, 60.0)])
    corners = hull([(x, y, z) for x, y in ((27.0, 137.0), (40.0, 137.0), (40.0, 172.0)) for z in (-5.0, 34.0)]) + hull([(x, y, z) for x, y in ((-2.0, 137.0), (8.0, 137.0), (-2.0, 164.0)) for z in (-5.0, 34.0)])
    order = [(calf_knuckles(), H.GREY_D), (boss, H.SILVER), (lf, H.DARK), (amber, H.AMB), (band, H.GREY_D), (orange, ORANGE), (brass, H.BRASS), (chrome, H.CHROME),
             (col, H.SILVER), (sp, H.GREY_L), (deck_spine - box(-2.0, 45.0, 100.0, 300.0, 0.0, 45.0), H.GREY_L),
             (nk, H.GREEN), (corners, H.DARK), (green, H.GREEN), (green_d, H.GREEN_D), (knee_zone, H.GREY_D), (box(-2.0, 11.2, 177.0, 229.0, 6.8, 8.4), H.DARK)]
    _cache['body'] = body
    stripes = union([box(-2.0, 9.4, 179.6, 200.0, 45.0, 70.0), box(20.6, 45.0, 158.0, 179.0, 45.0, 70.0), box(20.6, 45.0, 200.6, 224.0, 45.0, 70.0)])
    P = paint(body, order + [(stripes, H.GREEN)], H.GREEN_D)
    mags = [(H.cyl((0.4 + H.MAG_D / 2, y, z), 'x', 3.0, H.MAG_D - 0.2, 48), H.GREEN) for y, z in MAGS]      # pressed in after printing
    _cache['shin'] = P + mags
    return _cache['shin']


def shin():
    """What rides as rbody_A, and the strip of deck in front of DECK_TOP that rides on the hip yoke (as widen_shin returns)."""
    P = shin_all()
    cap_box = box(H.TH_W[0], H.TH_W[1], 120.0, H.DECK_TOP - SC, 50.4, 70.0)
    tw = H.TH_W
    cut = box(tw[0] - SC, tw[1] + SC, 100.0, H.DECK_TOP, 34.0, 70.0)
    # the cap is the deck strip as it would be without the thigh-pocket cut above z 50.4
    src = (core() - back_channels() - union([box(9.0, 24.0, y, y + 1.6, 52.6, 70.0) for y in (144.6, 148.0, 151.4)])) ^ cap_box
    src = src - box(-5.0, 45.0, 100.0, 300.0, 0.0, 51.8)
    cap = [(src, H.GREEN_D)]
    return H.keep([(q - cut, c) for q, c in P]), H.keep(cap)


def swap():
    """Put the new shin, mudguard and calf flaps into model_h (call before model_h.build()). The flaps are two new parts, calf_A and
    calf_B, with one new fold stroke at the end (after the legs have moved apart)."""
    if getattr(H, '_shin_new', False): return H
    legs, strokes = H.add_legs, H.add_strokes

    def add_legs(m):
        legs(m); m.side('calf_', 'rbody_', calf(), 'leg')

    def add_strokes(m):
        strokes(m)
        m.stroke('Legs', 'calf flaps: turn each one 180 degrees out from under the shin, to the inside of the leg, where it clicks',
                 kin.rot_move('calf_', (CALF_X, 0.0, CALF_Z), (0, 1, 0), 180.0))

    H.rear_body = lambda: (None, H.pod())
    H.widen_shin = lambda _: shin()
    H.guard = guard
    H.add_legs, H.add_strokes, H._shin_new = add_legs, add_strokes, True
    return H
