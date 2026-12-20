"""Model H: Rover Mk II rebuilt from scratch. Step 1 is the truck, modelled from the Rover Mk II truck sheet
("truck mode, all views"); the robot comes later, by breaking pieces off it one joint at a time.

Frame (truck mode, mm): X lateral (+X = side A, mirrored for side B), Y = 0 at the front bumper and +Y towards the
rear, Z = 0 on the road. Scale: the sheet's side view measured to L = 240 mm, so the robot (robot sheet, ~235 mm) fits.

Parts are grouped by what they are on the truck; each becomes a robot part as the joints are added.

    python model_h.py        prints the part list and the truck size
"""
import sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / 'f'), str(HERE.parent / 'd')]
import numpy as np
from geom import (M, box, cyl, rod, about, xform, hull, bev, arch, px, py, pz, union, cut, offset_in,
                  CHROME, SILVER, GREY_L, GREY, GREY_D, DARK, BLACK, TYRE, LAMP_R)
from sculpt import loft
import kin

# ------------------------------------------------------------------ Rover Mk II paint (truck sheet)
ORANGE = (0.925, 0.447, 0.176)
ORANGE_D = (0.66, 0.29, 0.11)
GREEN = (0.13, 0.29, 0.235)
GREEN_D = (0.07, 0.17, 0.14)
YEL = (0.98, 0.76, 0.14)
AMB = (1.0, 0.70, 0.26)
GLASS_K = (0.05, 0.06, 0.075)
RIM = (0.30, 0.32, 0.34)

# ------------------------------------------------------------------ key dimensions (from the sheet's side view)
L = 240.0
WR, WW = 19.5, 14.0                     # wheel radius, tyre width
WX = 46.0 - WW / 2                      # wheel centre X (side A): tyre X 32..46
AXLES = (56.0, 172.0, 215.0)            # front axle, rear tandem
ARCH_R = 22.0
HOOD_Y0, HOOD_Y1 = 4.0, 55.0
CAB_Y1 = 112.0                          # cab back
ROOF_Z = 74.5
RB_Y0, RB_Y1 = 140.0, 234.0             # rear body

# ------------------------------------------------------------------ small helpers
def strip_on(p0, p1, z0, z1, t0, t1, proud=0.5, depth=0.8):
    """Lamp strip on a vertical face along the face line p0 -> p1 (XY): top edge at z0 (p0) and z1 (p1), heights t0 and
    t1; it stands `proud` mm out of the face (outward = to the right of p0 -> p1 seen from above, i.e. -Y for a front
    face drawn towards +X) and sinks `depth` mm into it."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = (p1 - p0) / np.linalg.norm(p1 - p0); nrm = np.array([d[1], -d[0]])
    pts = []
    for p, zt, t in ((p0, z0, t0), (p1, z1, t1)):
        for q in (p + nrm * proud, p - nrm * depth):
            pts += [(q[0], q[1], zt), (q[0], q[1], zt - t)]
    return hull(pts)

def bolts(axis, a0, pts, s=1, r=0.45, h=0.7):
    """Hex bolt heads on a face normal to `axis` at a0, standing out towards s * axis; pts = [(u, v)] in the other two
    axes (x-y-z order)."""
    out = []
    i = 'xyz'.index(axis)
    for u, v in pts:
        c = [u, v]; c.insert(i, a0 + s * (h / 2 - 0.2))
        out.append(cyl(tuple(c), axis, r, h, 6))
    return union(out)

def slope_plate(y0, y1, lo, hi, t=0.7, c=0.6, k=0.6):
    """Raised armour plate on a sloped face running along Y: the face line lo -> hi in (X, Z), outward to the right
    of lo -> hi; the plate stands t proud, its long edges chamfered by c and its ends by k."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    e = (hi - lo) / np.linalg.norm(hi - lo); n = np.array([e[1], -e[0]])
    poly = [lo - n * 0.4, hi - n * 0.4, hi + n * t - e * c, lo + n * t + e * c]
    return py(y0, y1, [tuple(p) for p in poly], k=k)

def rover_wheel(c, r=WR, w=WW, n=14):
    """Off-road toy wheel (truck sheet 'wheel & fender'), axle along X: rounded tyre with big staggered tread blocks that
    run down onto both shoulders, a centre groove, a deep gunmetal dish with eight spoke windows, a pale lip, a silver
    hub with a dark cap and six lug nuts on the outer (+X) face."""
    cx, cy, cz = c
    o, i_ = cx + w / 2, cx - w / 2
    tyre = M.batch_hull([cyl(c, 'x', r, w - 4.6, 72), cyl(c, 'x', r - 2.8, w, 72)])
    grooves = []
    for j in range(n):
        for half in (1, -1):
            a = 360.0 * (j + (0.5 if half < 0 else 0.0)) / n
            lat = bev(-0.8, w / 2 + 1.0, -1.25, 1.25, r - 2.7, r + 1.0, k=0.25)      # across the tread, past the centre
            sho = bev(w / 2 - 1.7, w / 2 + 1.0, -1.25, 1.25, r - 6.2, r + 1.0, k=0.25)  # down the shoulder
            for g in (lat, sho):
                g = kin.mx(g) if half < 0 else g
                grooves.append(xform(g, about((0, 0, 0), (1, 0, 0), a)).translate([cx, cy, cz]))
    ring = cyl(c, 'x', r + 1.0, 1.1, 72) - cyl(c, 'x', r - 1.5, 1.4, 72)                # centre groove
    rr = r * 0.63                                                                        # rim radius
    dish = cyl((o, cy, cz), 'x', rr, 6.0, 48) + cyl((i_, cy, cz), 'x', rr, 6.0, 48)
    tyre = tyre - union(grooves) - ring - dish
    rim = cyl((cx, cy, cz), 'x', rr, w - 3.2, 48)                                        # face 1.6 deep on both sides
    wins = []
    for j in range(8):                                                                   # spoke windows
        t = 2 * np.pi * (j + 0.5) / 8
        poly = [(cy + R * np.cos(t + s * da), cz + R * np.sin(t + s * da))
                for R, da in ((r * 0.28, np.radians(10.0)), (r * 0.53, np.radians(14.5))) for s in (-1, 1)]
        wins.append(px(o - 4.0, o - 1.0, poly, k=0.2))
    rim = rim - union(wins)
    out = [(tyre, TYRE), (rim, RIM)]
    out.append((cyl((o - 3.7, cy, cz), 'x', r * 0.54, 0.6, 40), BLACK))                  # dark behind the windows
    out.append((cyl((o - 1.5, cy, cz), 'x', rr + 0.2, 1.0, 48) - cyl((o - 1.5, cy, cz), 'x', r * 0.57, 2.0, 48), GREY_L))   # lip
    out.append((cyl((o - 1.0, cy, cz), 'x', r * 0.25, 1.2, 28), SILVER))                 # hub
    out.append((cyl((o - 0.2, cy, cz), 'x', r * 0.13, 0.8, 20), GREY_D))                 # cap
    out.append((union([cyl((o - 0.3, cy + np.cos(a) * r * 0.185, cz + np.sin(a) * r * 0.185), 'x', 0.55, 0.8, 6)
                       for a in np.linspace(0, 2 * np.pi, 7)[:-1]]), GREY_D))            # lug nuts
    return out

# ================================================================== front: bumper, grille, lamps, hood, fenders
def bumper_centre():
    """Centre bumper: bolted silver posts either side of the grille foot, black lower bay with a silver tow frame."""
    P = []
    for s in (1, -1):
        x0, x1 = sorted((s * 13.0, s * 20.5))
        P.append((bev(x0, x1, -1.2, 9.0, 9.0, 27.0, k=1.2), SILVER))
        P.append((bev(x0 + 1.4, x1 - 1.4, -1.5, -0.7, 15.0, 21.0, k=0.3), GREY_L))           # raised face plate
        P.append((bolts('y', -1.2, [(s * 14.9, 24.6), (s * 18.6, 24.6), (s * 14.9, 11.4), (s * 18.6, 11.4)], s=-1), GREY_D))
    P.append((bev(-13.0, 13.0, 2.4, 9.0, 8.6, 22.0, k=0.8), BLACK))                          # lower bay
    P.append((cut(bev(-7.0, 7.0, 0.8, 4.0, 10.0, 17.4, k=0.7), box(-5.0, 5.0, 0.0, 2.8, 12.0, 15.4)), SILVER))   # tow frame
    P.append((box(-5.0, 5.0, 2.6, 3.0, 12.0, 15.4), GREY_D))
    P += [(bev(x - 2.2, x + 2.2, 2.0, 3.0, 18.4, 20.6, k=0.3), DARK) for x in (-9.5, 9.5)]    # recesses either side
    P.append((bev(-17.0, 17.0, 3.0, 9.0, 7.0, 10.0, k=0.6), BLACK))                          # skid plate
    return P

def bumper_end():
    """Side A: chunky silver bumper end wrapping the front corner: fog lamp over two vent slats in a deep black
    recess, square opening on the side, bolted top."""
    P = []
    poly = [(20.6, 0.0), (38.0, 0.0), (44.0, 7.0), (44.0, 24.0), (40.0, 24.0), (20.6, 10.0)]
    body = pz(10.0, 26.0, poly, k=1.4)
    P.append((cut(body, box(23.5, 37.0, -1.0, 2.8, 12.4, 21.6), box(42.5, 45.0, 11.0, 19.5, 13.0, 22.0)), SILVER))
    P.append((box(23.5, 37.0, 2.6, 3.2, 12.4, 21.6), BLACK))
    P.append((bev(25.0, 35.5, 1.5, 2.8, 17.4, 20.4, k=0.4), AMB))                           # fog lamp
    P += [(bev(25.0, 35.5, 1.9, 2.8, z, z + 0.9, k=0.2), GREY_D) for z in (13.6, 15.3)]     # vent slats
    P.append((box(42.9, 43.4, 11.0, 19.5, 13.0, 22.0), BLACK))                               # side opening
    P.append((bolts('y', 0.0, [(22.0, 24.2), (36.0, 24.2), (22.0, 11.6), (36.0, 11.6)], s=-1), GREY_D))
    P.append((bolts('z', 26.0, [(28.0, 4.0), (34.0, 4.0)]), GREY_D))
    return P

def grille():
    """Chrome grille: thick frame with a bevelled inner edge and clipped top corners, five heavy bars, badge."""
    P = []
    outer = [(-14.0, 21.5), (14.0, 21.5), (17.2, 47.6), (13.6, 52.0), (-13.6, 52.0), (-17.2, 47.6)]
    hole = [(-10.6, 25.0), (10.6, 25.0), (13.0, 46.4), (10.4, 48.6), (-10.4, 48.6), (-13.0, 46.4)]
    big = offset_in(hole, -1.4)
    cutter = hull([(u, -1.2, v) for u, v in big] + [(u, 1.0, v) for u, v in hole] + [(u, 5.0, v) for u, v in hole])
    P.append((cut(py(-0.4, 6.0, outer, k=1.2), cutter), CHROME))
    P.append((py(3.6, 7.0, hole), BLACK))
    for z in np.linspace(27.2, 44.0, 5):
        w = 10.6 + (z + 1.05 - 25.0) * 2.4 / 21.4 - 0.1
        P.append((bev(-w, w, 1.0, 4.0, z, z + 2.1, k=0.55), CHROME))
        P.append((bev(-w + 0.6, w - 0.6, 0.7, 1.2, z + 0.9, z + 1.2, k=0.1), GREY))          # shadow line on each bar
    P.append((bev(-2.4, 2.4, -0.9, 0.2, 49.0, 51.0, k=0.35), GREY_L))                        # badge
    P.append((bev(-1.2, 1.2, -1.1, -0.6, 49.5, 50.5, k=0.2), GREY_D))
    return P

LAMP_FACE = [(17.0, 2.0), (32.0, 4.0), (44.0, 14.0)]                                       # front face of the lamp housing (XY)

def lamp_housing():
    """Side A: black headlight housing between the grille and the fender. Upper lamp: a wedge strip rising outwards in
    a dark bezel, a pale running lamp under it; lower lamp in an orange fascia. Both wrap round the corner."""
    P = []
    poly = LAMP_FACE + [(44.0, 24.0), (17.0, 24.0)]
    P.append((pz(26.0, 47.0, poly, k=1.0), BLACK))
    a, b, c = [np.array(p) for p in LAMP_FACE]
    a1 = a + (b - a) * 0.10; c1 = c - (c - b) * 0.06
    P.append((strip_on(a1, b, 43.4, 46.2, 4.4, 5.0, proud=0.7, depth=0.5), GREY_D))         # upper bezel
    P.append((strip_on(b, c1, 46.2, 46.6, 5.0, 4.4, proud=0.7, depth=0.5), GREY_D))
    P.append((strip_on(a1 + (b - a1) * 0.05, b, 42.8, 45.6, 2.8, 3.4, proud=1.2, depth=0.3), AMB))
    P.append((strip_on(b, c1 - (c1 - b) * 0.06, 45.6, 46.0, 3.4, 2.8, proud=1.2, depth=0.3), AMB))
    P.append((strip_on(a1 + (b - a1) * 0.22, b - (b - a1) * 0.12, 39.0, 40.4, 1.2, 1.2, proud=0.9), GREY_L))   # running lamp
    P.append((strip_on(a1 + (b - a1) * 0.10, b - (b - a1) * 0.30, 36.6, 36.6, 2.2, 2.2, proud=0.6), GREY_D))   # vent between
    P.append((strip_on(a1, b, 34.6, 36.2, 6.4, 6.4, proud=0.9, depth=0.5), ORANGE))          # lower fascia
    P.append((strip_on(b, c1, 36.2, 37.2, 6.4, 5.8, proud=0.9, depth=0.5), ORANGE))
    P.append((strip_on(a1 + (b - a1) * 0.06, b, 33.2, 34.8, 2.8, 2.8, proud=1.4, depth=0.3), AMB))
    P.append((strip_on(b, c1 - (c1 - b) * 0.08, 34.8, 35.8, 2.8, 2.6, proud=1.4, depth=0.3), AMB))
    return P

def hood_top(x, y):
    """Top of the hood: centre crown at x 0..22, falling to the edge at |x| 34; rising towards the windshield."""
    x = abs(x)
    zc = 56.5 + (y - 10.0) * 3.0 / 45.0
    return zc if x <= 22 else zc - (x - 22.0) * 3.5 / 12.0

def hood():
    """Hood: orange nose with raised shoulders over the headlights either side of a black power bulge with a scoop;
    creases and side vents."""
    P = []
    secs = []
    for y in (HOOD_Y0, 10.0, HOOD_Y1):
        if y == HOOD_Y0:
            secs.append((y, [(-30.0, 47.0), (30.0, 47.0), (30.0, 51.0), (14.0, 53.0), (-14.0, 53.0), (-30.0, 51.0)]))
        else:
            secs.append((y, [(-34.0, 47.0), (34.0, 47.0), (34.0, hood_top(34, y)), (22.0, hood_top(22, y)),
                             (-22.0, hood_top(22, y)), (-34.0, hood_top(34, y))]))
    P.append((loft('y', secs), ORANGE))
    bl = []                                                                                  # black power bulge
    for y, w, dz in ((10.0, 9.0, 1.4), (30.0, 10.5, 1.8), (54.5, 11.5, 0.7)):
        for x in (-w, w):
            bl += [(x, y, hood_top(0, y) + dz), (x, y, hood_top(0, y) - 1.0)]
        bl += [(x, y, hood_top(0, y) + dz - 0.9) for x in (-w - 1.2, w + 1.2)]
    P.append((hull(bl), BLACK))
    sc = [(x, y, z) for x in (-6.5, 6.5) for y, z in ((10.2, hood_top(0, 10) + 1.0), (10.2, hood_top(0, 10) + 3.0),
                                                       (22.0, hood_top(0, 22) + 1.6), (22.0, hood_top(0, 22) + 1.0))]
    P.append((hull(sc), BLACK))                                                              # scoop
    P.append((bev(-5.0, 5.0, 9.8, 10.6, hood_top(0, 10) + 1.4, hood_top(0, 10) + 2.7, k=0.2), GREY_D))
    for s in (1, -1):
        sh = []                                                                              # raised shoulder
        for y, dz in ((4.5, None), (14.0, 1.9), (52.0, 0.5)):
            for x, dd in ((12.8, -0.8), (14.6, 0.0), (21.6, 0.0), (23.4, -0.8)):
                if dz is None:
                    sh += [(s * x, y, 53.0 + 1.8 + dd), (s * x, y, 51.6)]
                else:
                    sh += [(s * x, y, hood_top(x, y) + dz + dd), (s * x, y, hood_top(x, y) - 1.0)]
        P.append((hull(sh), ORANGE))
        cr = []                                                                              # crease line
        for y in (12.0, 54.0):
            for x in (23.6, 24.6):
                cr += [(s * x, y, hood_top(x, y) + 0.35), (s * x, y, hood_top(x, y) - 1.0)]
        P.append((hull(cr), ORANGE_D))
        for y0 in (30.0, 35.0, 40.0):                                                        # side vents
            v = []
            for y in (y0, y0 + 2.6):
                for x in (26.0, 31.0):
                    v += [(s * x, y, hood_top(x, y) + 0.3), (s * x, y, hood_top(x, y) - 1.0)]
            P.append((hull(v), BLACK))
    return P

def fender():
    """Side A: orange front fender over the front wheel, from the lamp housing to behind the wheel, with the brow over
    the lamps, a thick faceted arch flare, bolts and a rear vent."""
    P = []
    wy = AXLES[0]
    prof = [(24.0, 9.0), (24.0, 50.5), (40.0, 51.0), (82.0, 50.0), (89.0, 44.0), (89.0, 9.0)]
    body = px(34.0, 46.5, prof, k=1.4) ^ py(0.0, 100.0, [(34.0, 0.0), (46.5, 0.0), (46.5, 43.5), (42.0, 51.6), (34.0, 51.6)])   # chamfered outer top edge
    body = cut(body, cyl((40.0, wy, WR), 'x', ARCH_R, 20.0, 64))
    P.append((body, ORANGE))
    P.append((px(34.0, 46.5, [(3.0, 47.0), (3.0, 48.6), (5.0, 49.9), (24.5, 51.0), (24.5, 47.0)], k=0.8) ^
              py(0.0, 30.0, [(34.0, 40.0), (46.5, 40.0), (46.5, 46.0), (42.0, 51.6), (34.0, 51.6)]), ORANGE))   # brow over the lamps
    P.append((px(44.0, 46.5, [(14.0, 26.0), (14.0, 47.0), (24.5, 47.0), (24.5, 26.0)], k=0.6), ORANGE))  # corner face
    P.append((arch('x', 44.5, 48.0, wy, WR, ARCH_R - 0.4, ARCH_R + 3.4, deg0=6, deg1=174, n=5, k=0.9), ORANGE))   # faceted flare
    P.append((arch('x', 34.5, 44.5, wy, WR, ARCH_R - 1.2, ARCH_R + 0.05, deg0=0, deg1=180, n=16, k=0.3), BLACK))   # liner
    P.append((px(46.3, 46.9, [(70.0, 41.0), (84.0, 40.5), (84.0, 42.0), (70.0, 42.5)], k=0.2), ORANGE_D))   # crease
    P.append((px(46.2, 46.9, [(83.0, 12.0), (83.0, 36.0), (86.0, 36.0), (86.0, 12.0)], k=0.2), BLACK))    # rear vent
    P.append((bolts('x', 46.5, [(27.5, 40.0), (27.5, 30.0), (86.5, 39.0), (86.5, 10.6), (76.0, 43.0)]), GREY_D))
    return P

def front_wheel():
    return rover_wheel((WX, AXLES[0], WR))

# ================================================================== cab (windshield, roof, doors, mirrors)
WS0, WS1 = (55.0, 59.8), (71.0, ROOF_Z)            # windshield base / top (Y, Z)

def cab():
    P = []
    lower = bev(-34.0, 34.0, 55.0, CAB_Y1, 33.0, 50.5, k=1.6)                                # cowl and door bottoms
    upper = hull([(x, y, z) for x in (-30.0, 30.0) for y, z in ((55.0, 50.0), (55.0, 59.8), (71.0, ROOF_Z),
                                                                   (CAB_Y1, ROOF_Z), (CAB_Y1, 50.0))])
    P.append((union([lower, upper]), ORANGE))
    P.append((bev(-30.5, 30.5, 69.0, CAB_Y1 + 0.5, ROOF_Z - 0.5, 78.0, k=2.0), ORANGE))     # roof cap
    d = np.array(WS1) - np.array(WS0); d = d / np.linalg.norm(d); n = np.array([-d[1], d[0]])
    q0, q1 = np.array(WS0) + d * 1.2, np.array(WS1) - d * 1.2
    ws = [tuple(q0 + n * 0.5), tuple(q1 + n * 0.5), tuple(q1 - n * 0.6), tuple(q0 - n * 0.6)]
    P.append((px(-26.0, 26.0, ws), GLASS_K))                                                 # windshield
    P.append((px(-0.8, 0.8, [tuple(q0 + n * 0.9), tuple(q1 + n * 0.9), tuple(q1), tuple(q0)]), BLACK))   # centre post
    a0, a1 = np.array(WS0) - d * 0.3, np.array(WS1) + d * 0.2
    P.append((px(-26.0, 26.0, [tuple(a0 + n * 1.2), tuple(a0 + d * 2.0 + n * 1.2), tuple(a0 + d * 2.0 - n * 0.4),
                               tuple(a0 - n * 0.4)]), BLACK))                                # cowl strip
    for x0 in (-20.0, 4.0):                                                                  # wipers
        P.append((rod((x0, *(q0 + d * 1.6 + n * 0.9)), (x0 + 14.0, *(q0 + d * 6.0 + n * 0.9)), 0.35, 6), GREY_D))
    for s in (1, -1):
        x0, x1 = sorted((s * 25.6, s * 30.4))
        P.append((px(x0, x1, [tuple(a0 + n * 1.0), tuple(a1 + n * 1.0), tuple(a1 - n * 0.4), tuple(a0 - n * 0.4)]), BLACK))   # A-pillar
        x0, x1 = sorted((s * 29.6, s * 30.6))
        P.append((px(x0, x1, [(73.0, 58.0), (79.0, 72.5), (105.0, 72.5), (105.0, 58.0)]), GLASS_K))   # side window
        P.append((px(*sorted((s * 30.2, s * 30.8)), [(72.0, 56.8), (72.0, 58.2), (105.6, 58.2), (105.6, 56.8)]), BLACK))   # sill
        P.append((px(*sorted((s * 33.6, s * 34.5)), [(74.0, 33.5), (74.0, 50.0), (75.0, 50.0), (75.0, 33.5)]), ORANGE_D))
        P.append((px(*sorted((s * 33.6, s * 34.5)), [(106.0, 33.5), (106.0, 50.0), (107.0, 50.0), (107.0, 33.5)]), ORANGE_D))
        P.append((px(*sorted((s * 29.8, s * 30.5)), [(106.0, 50.5), (106.0, 73.0), (107.0, 73.0), (107.0, 50.5)]), ORANGE_D))
        P.append((bev(*sorted((s * 33.8, s * 34.9)), 100.6, 104.8, 35.6, 46.6, k=0.4), BLACK))  # vertical door vent
        P += [(bev(*sorted((s * 34.4, s * 35.1)), 101.4, 104.0, z, z + 0.7, k=0.15), GREY_D) for z in (37.4, 39.6, 41.8, 44.0)]
        P.append((bev(*sorted((s * 33.8, s * 35.0)), 92.0, 96.5, 45.4, 47.0, k=0.3), BLACK))  # door handle
        P.append((px(*sorted((s * 30.0, s * 30.9)), [(107.6, 50.8), (107.6, 73.4), (111.6, 73.4), (111.6, 50.8)], k=0.3), ORANGE))   # B-pillar trim
        P.append((px(*sorted((s * 34.0, s * 34.9)), [(107.6, 33.6), (107.6, 50.0), (111.6, 50.0), (111.6, 33.6)], k=0.3), ORANGE))
        P.append((bev(*sorted((s * 34.6, s * 35.3)), 108.6, 110.8, 40.0, 43.0, k=0.2), BLACK))
        P.append((rod((s * 29.5, 68.0, 63.0), (s * 36.0, 71.5, 63.0), 0.9, 10), BLACK))        # mirror arm
        P.append((bev(*sorted((s * 35.0, s * 39.0)), 70.0, 74.0, 56.0, 69.0, k=0.8), BLACK))   # mirror
        P.append((bev(*sorted((s * 35.6, s * 38.4)), 69.6, 70.4, 57.0, 68.0, k=0.3), GREY_D))
        P.append((bev(*sorted((s * 31.0, s * 33.6)), 85.0, 106.0, 35.6, 41.0, k=0.6), SILVER)) # side trim plate
        P.append((bev(*sorted((s * 33.4, s * 33.9)), 87.0, 104.0, 37.4, 39.2, k=0.2), BLACK))
        P.append((bolts('x', s * 33.6, [(86.6, 40.0), (104.4, 40.0)], s=s, r=0.4, h=0.6), GREY_D))
    P.append((bev(-29.0, 29.0, CAB_Y1 - 2.0, CAB_Y1 + 0.6, 51.0, ROOF_Z - 1.0, k=0.8), BLACK))   # cab back
    # roof: light bar of four big lamps in their own housings (and small end markers), black fairing, orange top panel
    P.append((bev(-24.0, 24.0, 64.5, 72.0, 77.0, 81.6, k=1.2), BLACK))
    for x in (-18.6, -6.2, 6.2, 18.6):
        P.append((bev(x - 5.5, x + 5.5, 62.6, 70.0, 76.6, 82.6, k=1.0), BLACK))
        P.append((bev(x - 4.3, x + 4.3, 62.0, 63.4, 77.6, 81.6, k=0.5), AMB))
    for s in (1, -1):
        P.append((bev(*sorted((s * 24.0, s * 25.6)), 64.8, 68.4, 77.6, 80.4, k=0.4), AMB))
    fair = hull([(x, y, z) for x in (-25.0, 25.0) for y, z in ((76.0, 77.5), (CAB_Y1, 77.5))] +
                [(x, y, 87.0) for x in (-22.0, 22.0) for y in (100.0, CAB_Y1)] + [(x, 86.0, 84.0) for x in (-23.0, 23.0)])
    P.append((fair, BLACK))
    P.append((hull([(x, y, z) for x in (-19.0, 19.0) for y, z in ((93.0, 86.4), (CAB_Y1, 86.4), (CAB_Y1, 88.6), (96.0, 88.6))]), ORANGE))
    P += [(bev(x - 4.0, x + 4.0, 82.0, 88.0, 82.6, 85.4, k=0.8), DARK) for x in (-13.0, 13.0)]   # roof pods
    P += [(bev(x - 3.2, x + 3.2, 81.6, 82.4, 83.2, 84.8, k=0.2), GREY_D) for x in (-13.0, 13.0)]
    return P

def step_box():
    """Side A: orange step box under the cab door behind the front wheel, black recess (truck sheet side view)."""
    P = [(cut(bev(34.0, 44.0, 89.5, 108.0, 11.0, 33.0, k=1.4), box(43.0, 45.0, 93.0, 104.5, 14.0, 24.0)), ORANGE)]
    P.append((box(43.0, 43.6, 93.0, 104.5, 14.0, 24.0), BLACK))
    P.append((bev(43.2, 44.3, 95.0, 102.5, 26.0, 29.0, k=0.3), ORANGE_D))
    P.append((bolts('x', 44.0, [(91.2, 31.0), (106.3, 31.0), (91.2, 12.8), (106.3, 12.8)]), GREY_D))
    return P

# ================================================================== behind the cab: chassis, stack boxes, stacks
def chassis():
    P = [(bev(-30.0, 30.0, CAB_Y1, RB_Y0 + 1.0, 14.0, 60.0, k=2.0), DARK)]
    P += [(bev(-24.0, 24.0, y, y + 2.0, 58.0, 61.2, k=0.5), GREY_D) for y in (116.0, 124.0, 132.0)]   # deck ribs
    P.append((bev(-12.0, 12.0, 114.0, 125.0, 59.0, 62.0, k=1.0), GREY))                       # centre box
    P += [(bev(x - 1.0, x + 1.0, 115.5, 123.5, 61.6, 62.6, k=0.3), GREY_D) for x in (-7.0, -3.5, 0.0, 3.5, 7.0)]
    P.append((cyl((0.0, 132.5, 61.0), 'z', 7.6, 2.4, 40), GREY))                               # round deck hatch (sheet top view)
    P.append((cyl((0.0, 132.5, 62.3), 'z', 5.6, 0.8, 40), GREY_D))
    P += [(bev(-1.2, 1.2, 132.5 + dy - 0.6, 132.5 + dy + 0.6, 61.8, 62.9, k=0.2), GREY_L) for dy in (-3.0, 0.0, 3.0)]
    return P

def stack_boxes():
    """Side A: two silver boxes at the stack feet, each with a recessed panel holding a raised L bracket, bolted."""
    P = []
    for y0, y1 in ((113.5, 123.5), (125.5, 137.5)):
        P.append((bev(30.2, 41.0, y0, y1, 41.0, 56.0, k=1.0), SILVER))
        P.append((bev(40.5, 41.3, y0 + 1.8, y1 - 1.8, 43.0, 54.0, k=0.3), DARK))               # recessed panel
        P.append((bev(40.9, 41.7, y0 + 2.8, y0 + 4.4, 44.2, 52.6, k=0.25), SILVER))             # L bracket
        P.append((bev(40.9, 41.7, y0 + 2.8, y1 - 2.8, 44.2, 45.8, k=0.25), SILVER))
        P.append((bev(40.9, 41.5, y1 - 4.6, y1 - 3.2, 48.0, 52.6, k=0.2), GREY_L))
        P.append((bolts('x', 41.0, [(y0 + 1.0, 55.0), (y1 - 1.0, 55.0), (y0 + 1.0, 42.0), (y1 - 1.0, 42.0)], r=0.35, h=0.6), GREY_D))
    return P

def stacks():
    """Side A: chrome stacks: base sleeve and clamp, ringed heat shield, wide collar at roof height, bent tops."""
    P = []
    X = 35.6
    for y in (118.5, 131.5):
        P.append((cyl((X, y, 74.0), 'z', 2.6, 36.0, 24), CHROME))
        P.append((cyl((X, y, 60.0), 'z', 3.4, 7.0, 24), SILVER))                              # base sleeve
        P.append((cyl((X, y, 64.0), 'z', 3.6, 1.2, 24), CHROME))                              # clamp ring
        P += [(cyl((X, y, z), 'z', 3.0, 0.7, 24), GREY_L) for z in (66.6, 68.6, 70.6)]       # heat shield rings
        P.append((cyl((X, y, 78.0), 'z', 3.7, 4.6, 24), SILVER))                              # collar
        P.append((cyl((X, y, 78.0), 'z', 3.85, 0.8, 24), GREY_D))
        P.append((cyl((X, y, 83.0), 'z', 3.0, 0.8, 24), GREY_L))
        P.append((rod((X, y, 91.5), (X, y + 2.6, 95.6), 2.6, 20), CHROME))                    # bend
        P.append((rod((X, y + 2.4, 95.4), (X, y + 6.4, 97.0), 2.6, 20), CHROME))              # bent top, open to the rear
        P.append((cyl((X, y + 6.9, 97.2), 'y', 1.9, 0.6, 18), BLACK))
    return P

def thigh_panel():
    """Side A: the low side panel behind the step box: angled silver block, dark-green panel with yellow slashes."""
    P = []
    P.append((hull([(x, y, z) for x in (34.0, 44.0) for y, z in ((108.4, 13.0), (108.4, 31.0), (114.0, 32.0), (119.0, 32.0),
                                                                    (119.0, 12.0), (112.0, 11.5))]), SILVER))
    P.append((hull([(x, y, z) for x in (44.0, 44.6) for y, z in ((110.0, 20.0), (110.0, 30.0), (114.6, 30.6), (117.8, 30.6),
                                                                    (117.8, 20.0))]), GREY_L))   # raised face on the block
    P.append((bev(30.0, 44.0, 119.4, 151.0, 11.0, 31.0, k=1.2), GREEN))
    P.append((bev(43.4, 44.5, 120.4, 150.0, 11.6, 15.0, k=0.3), GREEN_D))                    # lower step
    for y in (128.0, 133.5):                                                                  # yellow //
        P.append((hull([(x, yy, z) for x in (43.6, 44.5) for yy, z in ((y, 15.0), (y + 3.0, 15.0), (y + 8.5, 29.0), (y + 5.5, 29.0))]), YEL))
    P.append((bev(43.6, 44.4, 119.8, 150.4, 31.0, 32.0, k=0.2), GREY_L))
    P.append((bolts('x', 44.0, [(121.2, 29.2), (149.2, 29.2), (121.2, 17.0), (149.2, 17.0)], r=0.4, h=0.6), GREY_D))
    P.append((bev(30.0, 34.0, 119.4, 141.0, 31.0, 40.0, k=0.8), DARK))                       # up to the stack boxes
    P.append((bev(0.3, 30.0, CAB_Y1 + 0.5, 151.0, 11.0, 14.0, k=0.8), GREY_D))               # under the chassis
    return P

# ================================================================== rear body (legs), rear wheels, tail (feet)
RB_SLOPE = ((46.5, 52.0), (42.5, 61.0))             # the rear body's upper chamfer face (X, Z)

def rear_body():
    """Side A half of the green armoured rear body (the two halves meet on the centreline): layered faceted plates,
    faceted arch flares, a dark bracket between the wheels, a vent, yellow markings, the raised black top rack."""
    P = []
    full = [(0.3, 36.0), (44.0, 36.0), (46.5, 39.0), (46.5, 52.0), (42.5, 61.0), (0.3, 61.0)]
    front = [(0.3, 38.0), (43.0, 38.0), (45.0, 41.0), (45.0, 51.0), (41.5, 56.0), (0.3, 56.0)]
    body = loft('y', [(RB_Y0, front), (RB_Y0 + 6.0, full), (RB_Y1 - 2.0, full), (RB_Y1, [(x - (1.0 if x > 1 else 0), z) for x, z in full])])
    for wy in AXLES[1:]:
        body = cut(body, cyl((40.0, wy, WR), 'x', ARCH_R, 20.0, 64))
    seams = [box(45.8, 47.0, 192.5, 193.3, 38.0, 53.0)] + [hull([(x, y, z) for x in (41.0, 47.0) for y in (147.0, 230.0) for z in (52.3, 53.1)])]
    P.append((cut(body, *seams), GREEN))
    P.append((bev(0.3, 30.0, RB_Y0 + 1.0, RB_Y1, 14.0, 36.2, k=1.2), DARK))                   # lower frame inside the wheels
    for wy in AXLES[1:]:
        P.append((arch('x', 31.0, 46.0, wy, WR, ARCH_R - 1.2, ARCH_R + 0.05, deg0=0, deg1=180, n=16, k=0.3), BLACK))
        P.append((arch('x', 45.5, 48.0, wy, WR, ARCH_R - 0.4, ARCH_R + 2.6, deg0=8, deg1=172, n=5, k=0.6), GREEN_D))
    # layered side armour: plates on the upright band, plates on the upper slope
    P.append((px(46.0, 47.2, [(146.5, 39.5), (152.0, 39.5), (158.5, 45.0), (158.5, 51.2), (146.5, 51.2)], k=0.5), GREEN))
    P.append((px(46.0, 47.2, [(160.0, 45.8), (191.5, 45.8), (191.5, 51.2), (160.0, 51.2)], k=0.5), GREEN))
    P.append((px(46.0, 47.2, [(194.5, 45.8), (231.0, 45.8), (231.0, 51.2), (194.5, 51.2)], k=0.5), GREEN))
    (lo, hi) = [np.array(RB_SLOPE[0]) + (np.array(RB_SLOPE[1]) - np.array(RB_SLOPE[0])) * f for f in (0.08, 0.92)]
    P += [(slope_plate(y0, y1, lo, hi), GREEN) for y0, y1 in ((146.5, 175.5), (177.0, 204.5), (206.0, 221.0))]
    P.append((bev(47.0, 47.7, 148.4, 156.4, 46.6, 49.8, k=0.3), BLACK))                       # vent on the front plate
    P += [(bev(47.4, 48.0, 149.2, 155.6, z, z + 0.6, k=0.15), GREY_D) for z in (47.3, 48.6)]
    P.append((px(45.8, 47.4, [(185.0, 45.2), (201.0, 45.2), (197.4, 38.6), (189.6, 38.6)], k=0.4), BLACK))   # bracket between the wheels
    P.append((px(47.2, 47.9, [(190.4, 44.4), (196.6, 44.4), (195.4, 40.4), (191.6, 40.4)], k=0.2), GREY_D))
    P.append((hull([(x, y, z) for x in (40.0, 46.2) for y, z in ((141.0, 37.0), (150.8, 37.0), (150.8, 33.2), (144.0, 32.8))]), GREEN))   # lower front plate
    P.append((hull([(x, y, z) for x in (47.0, 47.7) for y, z in ((176.0, 46.4), (186.0, 46.4), (186.0, 49.4), (176.0, 51.0))]), YEL))   # yellow Z stripe
    P.append((hull([(x, y, z) for x in (47.0, 47.7) for y, z in ((161.0, 49.4), (176.0, 49.4), (176.0, 51.0), (161.0, 51.0))]), YEL))
    P.append((bolts('x', 47.2, [(148.0, 41.5), (148.0, 50.0), (157.0, 50.0), (162.0, 47.0), (190.0, 50.0), (190.0, 47.0),
                                (196.5, 47.0), (196.5, 50.0), (229.5, 50.0), (229.5, 47.0)], r=0.4, h=0.6), GREY_D))
    P.append((hull([(x, y, z) for x in (3.0, 36.0) for y, z in ((147.0, 60.5), (152.0, 67.0), (217.0, 67.0), (221.0, 60.5))]), BLACK))   # raised top rack
    P += [(bev(5.0, 34.0, y, y + 1.6, 66.6, 68.2, k=0.3), GREY_D) for y in (158.0, 172.0, 186.0, 200.0)]
    P.append((bev(8.0, 30.0, 162.0, 210.0, 66.8, 67.6, k=0.3), DARK))
    P.append((bev(3.0, 20.0, 206.0, 218.0, 66.0, 70.6, k=0.8), BLACK))                        # rack box at the rear
    P.append((bev(4.6, 18.4, 217.4, 218.6, 67.2, 69.6, k=0.3), GREY_D))
    P.append((bev(22.0, 34.0, 150.0, 158.0, 66.0, 69.4, k=0.7), DARK))                        # rack box at the front
    P.append((bev(23.0, 33.0, 149.4, 150.4, 66.8, 68.6, k=0.2), GREY_L))
    P += [(bev(36.5, 43.0, y0, y0 + 15.0, 60.2, 62.6, k=0.6), GREY_L) for y0 in (150.0, 197.0)]   # light grey plates
    P.append((hull([(x, y, z) for x in (33.0, 46.5) for y, z in ((221.0, 61.0), (221.0, 64.5), (231.0, 64.5), (RB_Y1, 61.5), (RB_Y1, 54.0),
                                                                    (231.0, 52.0))] + [(46.5, 222.0, 52.0)]), YEL))   # yellow corner cap
    P.append((bev(36.0, 41.0, 223.0, 228.0, 64.2, 65.0, k=0.25), AMB))                        # small lamp on the cap
    P.append((hull([(x, y, z) for x in (40.0, 46.6) for y, z in ((RB_Y0 + 5.0, 59.0), (RB_Y0 + 14.0, 61.4), (RB_Y0 + 14.0, 63.0), (RB_Y0 + 6.0, 61.4))]), YEL))
    return P

def rear_wheel(k):
    return rover_wheel((WX, AXLES[k], WR))

def tail():
    """Side A half of the rear face: green panel; black centre recess with the three-bar yellow light and a vent above
    it; green blocks; the upper lamp block in a yellow C-bracket; red tail lamp standing out in a black bezel; black
    bumper with a D-ring shackle and the centre hitch plate."""
    P = []
    y0, y1 = RB_Y1, RB_Y1 + 5.0
    P.append((bev(0.3, 44.0, y0, y1, 24.0, 61.0, k=1.0), GREEN))
    P.append((bev(0.3, 15.0, y1 - 0.4, y1 + 0.9, 35.5, 52.5, k=0.6), BLACK))                  # centre recess
    P += [(bev(0.3, 12.4, y1 + 0.7, y1 + 1.5, z, z + 2.6, k=0.35), YEL) for z in (38.4, 42.8, 47.2)]   # light bar
    P.append((bev(0.3, 13.0, y1 - 0.4, y1 + 0.6, 53.6, 60.0, k=0.5), BLACK))                  # upper vent
    P += [(bev(0.3, 12.0, y1 + 0.3, y1 + 0.9, z, z + 0.8, k=0.2), GREY_D) for z in (54.6, 56.3, 58.0)]
    P.append((bev(15.0, 24.0, y1 - 0.5, y1 + 1.8, 34.5, 60.0, k=1.0), GREEN))                 # green block
    P.append((bolts('y', y1 + 1.8, [(17.0, 36.6), (22.0, 36.6), (17.0, 58.0), (22.0, 58.0)], r=0.4, h=0.6), GREY_D))
    P.append((bev(24.0, 37.0, y1 - 0.5, y1 + 1.2, 37.0, 55.5, k=0.9), GREEN))                 # lamp block
    P.append((bev(27.0, 34.0, y1 + 0.9, y1 + 1.6, 43.0, 53.6, k=0.5), BLACK))
    P.append((bev(28.0, 33.0, y1 + 1.3, y1 + 2.0, 49.2, 52.6, k=0.3), AMB))
    P.append((bev(28.0, 33.0, y1 + 1.3, y1 + 1.9, 44.2, 47.8, k=0.3), ORANGE_D))              # second lens
    P.append((cut(bev(37.0, 44.8, y1 - 0.6, y1 + 1.4, 37.0, 57.0, k=0.7), box(39.4, 42.4, y1 + 0.6, y1 + 2.0, 41.0, 53.0)), YEL))   # C-bracket
    P.append((box(39.4, 42.4, y1 + 0.5, y1 + 0.8, 41.0, 53.0), BLACK))
    bezel = [(19.6, 32.0), (22.8, 28.0), (38.4, 28.0), (41.6, 32.0), (38.4, 36.0), (22.8, 36.0)]
    lamp = [(22.2, 32.0), (24.2, 29.6), (37.0, 29.6), (39.2, 32.0), (37.0, 34.4), (24.2, 34.4)]
    P.append((py(y1 - 0.5, y1 + 2.4, bezel, k=0.6), BLACK))                                   # tail lamp bezel
    P.append((py(y1 + 2.0, y1 + 2.9, lamp, k=0.3), LAMP_R))
    P.append((bev(0.3, 19.6, y1 - 0.5, y1 + 0.8, 24.0, 34.6, k=0.5), BLACK))                  # lower frame
    P.append((bev(0.3, 38.0, y0 + 1.0, y1 + 3.0, 12.0, 24.0, k=1.5), BLACK))                  # bumper
    P.append((bev(0.3, 6.5, y1 + 2.8, y1 + 3.8, 16.0, 21.0, k=0.4), SILVER))                  # hitch plate
    P.append((bev(0.3, 4.0, y1 + 3.6, y1 + 4.1, 17.4, 19.4, k=0.2), BLACK))
    P.append((bev(13.4, 19.6, y1 + 2.6, y1 + 4.6, 17.0, 21.6, k=0.5), SILVER))                # shackle bracket
    P.append((arch('y', y1 + 3.0, y1 + 4.4, 16.5, 17.6, 1.6, 3.0, deg0=180, deg1=360, n=10, k=0.3), SILVER))   # D-ring
    P.append((cyl((16.5, y1 + 3.7, 20.0), 'x', 0.8, 7.4, 10), GREY_D))                       # pin
    P.append((bev(34.0, 44.0, y0, y1 + 0.4, 57.0, 61.0, k=0.8), YEL))                         # yellow top corner
    P.append((bev(37.0, 41.0, y1 + 0.2, y1 + 0.9, 58.0, 60.2, k=0.3), AMB))
    return P

# ================================================================== assembly
GROUPS = dict(          # truck part -> what it is on the sheet (the robot part each becomes is decided as joints are added)
    chassis='frame and deck behind the cab, under the stacks', cab='cab: windshield, roof with light bar and fairing, doors, mirrors',
    hood='hood: black power bulge and scoop between raised orange shoulders', grille='chrome grille, five bars, badge',
    bumper='bumper centre: bolted silver posts, tow frame, skid plate',
    bend_='silver bumper end with the fog lamp', lamp_='black headlight housing: wedge upper lamp, lower lamp in an orange fascia',
    fender_='orange front fender with the faceted arch flare', fwh_='front wheel', step_='orange step box under the door',
    sbox_='silver stack boxes', stack_='chrome stacks with bent tops', tpan_='low side panel behind the step (silver block, green panel, yellow slashes)',
    rbody_='green armoured rear body half', rwh1_='first rear wheel', rwh2_='second rear wheel', tail_='rear face half with the lamps and bumper')

def build():
    m = kin.Model('H: Rover Mk II truck (step 1)')
    m.add('chassis', None, chassis(), 'frame')
    m.add('cab', 'chassis', cab(), 'cab')
    m.add('hood', 'cab', hood(), 'hood')
    m.add('grille', 'cab', grille(), 'grille')
    m.add('bumper', 'cab', bumper_centre(), 'bumper')
    m.side('bend_', 'cab', bumper_end(), 'bumper')
    m.side('lamp_', 'cab', lamp_housing(), 'lamp')
    m.side('fender_', 'cab', fender(), 'fender')
    m.side('fwh_', 'fender_', front_wheel(), 'wheel')
    m.side('step_', 'cab', step_box(), 'step')
    m.side('sbox_', 'chassis', stack_boxes(), 'stack')
    m.side('stack_', 'sbox_', stacks(), 'stack')
    m.side('tpan_', 'chassis', thigh_panel(), 'side')
    m.side('rbody_', 'chassis', rear_body(), 'rear')
    m.side('rwh1_', 'rbody_', rear_wheel(1), 'wheel')
    m.side('rwh2_', 'rbody_', rear_wheel(2), 'wheel')
    m.side('tail_', 'rbody_', tail(), 'rear')
    # step 1 is the truck alone: one placeholder step so the viewer has something to show (nothing moves yet)
    m.stroke('Truck', 'step 1: the truck, built from the Rover Mk II truck sheet (no joints yet)', kin.slide_move('chassis', (0, 0, 0.001)))
    return m

if __name__ == '__main__':
    m = build()
    P = kin.run(m)[0] if m.strokes else {n: np.eye(4) for n in m.parts}
    lo = np.min([np.array(p.solid.bounding_box()[:3]) for p in m.parts.values()], 0)
    hi = np.max([np.array(p.solid.bounding_box()[3:]) for p in m.parts.values()], 0)
    print(len(m.parts), 'parts; truck L x W x H', np.round(hi - lo, 1), 'lo', np.round(lo, 1), 'hi', np.round(hi, 1))
    for n, p in m.parts.items():
        nv = sum(s.num_vert() for s, _ in p.pieces)
        if nv > 30000: print('  heavy part', n, nv)
