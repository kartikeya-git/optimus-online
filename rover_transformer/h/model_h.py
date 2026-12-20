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
from geom import (M, box, cyl, rod, about, xform, hull, bev, arch, px, py, pz, union, cut, ribs, wheel, prism, rprism,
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

# ================================================================== front: bumper, grille, lamps, hood, fenders
def bumper_centre():
    P = []
    P.append((bev(-18.0, 18.0, 1.5, 10.0, 13.0, 24.0, k=1.2), SILVER))
    P.append((bev(-17.0, 17.0, 2.4, 9.0, 9.0, 13.2, k=0.6), BLACK))                       # black lower valance
    P += [(bev(x - 4.0, x + 4.0, 1.0, 2.0, 16.4, 20.4, k=0.4), GREY_D) for x in (-10.0, 10.0)]   # recessed plates
    for s in (1, -1):                                                                       # tow shackles
        P.append((arch('x', s * 8.0 - 1.2, s * 8.0 + 1.2, 2.2, 11.6, 1.5, 3.1, deg0=180, deg1=360, n=10, k=0.3), SILVER))
        P.append((cyl((s * 8.0, 2.2, 11.6), 'x', 0.9, 5.4, 10), GREY_D))
    return P

def bumper_end():
    """Side A: chunky silver bumper end wrapping the front corner, with the amber fog lamp in a black recess."""
    P = []
    poly = [(18.0, 0.0), (38.0, 0.0), (44.0, 7.0), (44.0, 24.0), (40.0, 24.0), (18.0, 10.0)]
    P.append((cut(pz(10.0, 26.0, poly, k=1.4), box(25.0, 37.5, -1.0, 1.6, 12.6, 19.6)), SILVER))
    P.append((box(25.0, 37.5, 1.4, 2.2, 12.6, 19.6), BLACK))
    P.append((bev(26.2, 36.3, 0.6, 1.8, 13.6, 18.6, k=0.4), AMB))                          # fog lamp
    P.append((box(43.4, 44.6, 11.0, 20.0, 13.6, 21.6), BLACK))                              # side recess
    P.append((bev(43.0, 44.2, 12.0, 15.0, 14.6, 20.6, k=0.3), AMB))
    P.append((bev(20.0, 37.0, -0.3, 0.6, 22.6, 24.0, k=0.3), GREY_D))                      # top seam
    return P

def grille():
    P = []
    outer = [(-14.0, 22.0), (14.0, 22.0), (17.0, 48.0), (13.5, 52.5), (-13.5, 52.5), (-17.0, 48.0)]
    hole = [(-11.2, 25.0), (11.2, 25.0), (13.8, 47.0), (11.0, 50.0), (-11.0, 50.0), (-13.8, 47.0)]
    P.append((cut(py(0.5, 6.0, outer, k=0.8), py(-1.0, 4.0, hole)), CHROME))
    P.append((py(4.0, 7.0, hole), BLACK))
    for z in np.arange(26.6, 47.0, 3.4):                                                     # six bars
        w = 11.2 + (z + 0.9 - 25.0) * 2.6 / 22.0
        P.append((bev(-w, w, 1.4, 4.2, z, z + 1.8, k=0.5), CHROME))
    P.append((bev(-0.9, 0.9, 1.1, 4.4, 25.0, 50.0, k=0.3), CHROME))                         # centre post
    P.append((bev(-4.0, 4.0, 0.1, 0.8, 48.6, 51.4, k=0.3), GREY_D))                         # badge plate
    return P

LAMP_FACE = [(17.0, 2.0), (32.0, 4.0), (44.0, 14.0)]                                       # front face of the lamp housing (XY)

def lamp_housing():
    """Side A: black headlight housing between the grille and the fender, the two slanted amber lamp strips wrapping
    round the corner (truck sheet front and side views)."""
    P = []
    poly = LAMP_FACE + [(44.0, 24.0), (17.0, 24.0)]
    P.append((pz(26.0, 47.0, poly, k=1.0), BLACK))
    a, b, c = [np.array(p) for p in LAMP_FACE]
    for z_top, t in ((45.4, 2.8), (34.4, 2.3)):                                             # upper and lower strips
        P.append((strip_on(a + (b - a) * 0.08, b, z_top, z_top - 2.0, t, t), AMB))
        P.append((strip_on(b, c - (c - b) * 0.05, z_top - 2.0, z_top - 3.6, t, t * 0.85), AMB))
    P.append((strip_on(a + (b - a) * 0.08, b, 41.0, 40.0, 0.8, 0.8, proud=0.3), DARK))      # inner reflector line
    return P

def hood_top(x, y):
    """Top of the hood: centre crown at x 0..22, falling to the edge at |x| 34; rising towards the windshield."""
    x = abs(x)
    zc = 56.5 + (y - 10.0) * 3.0 / 45.0
    return zc if x <= 22 else zc - (x - 22.0) * 3.5 / 12.0

def hood():
    P = []
    secs = []
    for y in (HOOD_Y0, 10.0, HOOD_Y1):
        if y == HOOD_Y0:
            secs.append((y, [(-30.0, 47.0), (30.0, 47.0), (30.0, 51.0), (14.0, 53.0), (-14.0, 53.0), (-30.0, 51.0)]))
        else:
            secs.append((y, [(-34.0, 47.0), (34.0, 47.0), (34.0, hood_top(34, y)), (22.0, hood_top(22, y)),
                             (-22.0, hood_top(22, y)), (-34.0, hood_top(34, y))]))
    P.append((loft('y', secs), ORANGE))
    st = []                                                                                  # black centre stripe
    for y, w in ((10.5, 10.0), (54.5, 12.0)):
        for x in (-w, w):
            st += [(x, y, hood_top(0, y) + 0.5), (x, y, hood_top(0, y) - 1.0)]
    P.append((hull(st), BLACK))
    for s in (1, -1):
        cr = []                                                                              # crease line
        for y in (12.0, 54.0):
            for x in (21.4, 22.6):
                cr += [(s * x, y, hood_top(22, y) + 0.35), (s * x, y, hood_top(22, y) - 1.0)]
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
    the lamps and a flared arch."""
    P = []
    wy = AXLES[0]
    prof = [(24.0, 9.0), (24.0, 50.5), (40.0, 51.0), (82.0, 50.0), (89.0, 44.0), (89.0, 9.0)]
    body = px(34.0, 46.5, prof, k=1.4) ^ py(0.0, 100.0, [(34.0, 0.0), (46.5, 0.0), (46.5, 43.5), (42.0, 51.6), (34.0, 51.6)])   # chamfered outer top edge
    body = cut(body, cyl((40.0, wy, WR), 'x', ARCH_R, 20.0, 64))
    P.append((body, ORANGE))
    P.append((px(34.0, 46.5, [(4.0, 47.0), (4.0, 49.8), (24.5, 50.8), (24.5, 47.0)], k=0.8) ^
              py(0.0, 30.0, [(34.0, 40.0), (46.5, 40.0), (46.5, 46.0), (42.0, 51.6), (34.0, 51.6)]), ORANGE))   # brow over the lamps
    P.append((px(44.0, 46.5, [(14.0, 26.0), (14.0, 47.0), (24.5, 47.0), (24.5, 26.0)], k=0.6), ORANGE))  # corner face
    fl = arch('x', 44.5, 47.5, wy, WR, ARCH_R - 0.2, ARCH_R + 3.0, deg0=8, deg1=172, n=16, k=0.8)
    P.append((fl, ORANGE))                                                                   # flare
    P.append((arch('x', 34.5, 44.5, wy, WR, ARCH_R - 1.2, ARCH_R + 0.05, deg0=0, deg1=180, n=16, k=0.3), BLACK))   # liner
    P.append((px(46.3, 46.9, [(66.0, 41.0), (84.0, 40.5), (84.0, 42.0), (66.0, 42.5)], k=0.2), ORANGE_D))   # crease
    P.append((px(46.2, 46.9, [(83.0, 12.0), (83.0, 38.0), (86.0, 38.0), (86.0, 12.0)], k=0.2), BLACK))    # rear vent
    return P

def front_wheel():
    return wheel((WX, AXLES[0], WR), WR, WW, hub=RIM)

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
    P.append((px(-1.0, 1.0, [tuple(q0 + n * 0.9), tuple(q1 + n * 0.9), tuple(q1), tuple(q0)]), ORANGE))   # centre post
    for s in (1, -1):
        x0, x1 = sorted((s * 29.6, s * 30.6))
        P.append((px(x0, x1, [(73.0, 58.0), (79.0, 72.5), (105.0, 72.5), (105.0, 58.0)]), GLASS_K))   # side window
        P.append((px(*sorted((s * 33.6, s * 34.5)), [(74.0, 33.5), (74.0, 50.0), (75.0, 50.0), (75.0, 33.5)]), ORANGE_D))
        P.append((px(*sorted((s * 33.6, s * 34.5)), [(106.0, 33.5), (106.0, 50.0), (107.0, 50.0), (107.0, 33.5)]), ORANGE_D))
        P.append((px(*sorted((s * 29.8, s * 30.5)), [(106.0, 50.5), (106.0, 73.0), (107.0, 73.0), (107.0, 50.5)]), ORANGE_D))
        P.append((bev(*sorted((s * 33.8, s * 35.2)), 98.0, 103.0, 45.0, 47.0, k=0.3), BLACK))     # door handle
        P.append((rod((s * 29.5, 68.0, 63.0), (s * 36.0, 71.5, 63.0), 0.9, 10), BLACK))        # mirror arm
        P.append((bev(*sorted((s * 35.0, s * 39.0)), 70.0, 74.0, 56.0, 69.0, k=0.8), BLACK))   # mirror
        P.append((bev(*sorted((s * 31.0, s * 33.6)), 85.0, 106.0, 35.6, 41.0, k=0.6), SILVER)) # side trim plate
        P.append((bev(*sorted((s * 33.4, s * 33.9)), 87.0, 104.0, 37.4, 39.2, k=0.2), BLACK))
    P.append((bev(-29.0, 29.0, CAB_Y1 - 2.0, CAB_Y1 + 0.6, 51.0, ROOF_Z - 1.0, k=0.8), BLACK))   # cab back
    # roof: light bar at the front edge, black fairing rising to the back with an orange top panel
    P.append((bev(-24.0, 24.0, 63.5, 72.0, 77.0, 82.0, k=1.2), BLACK))
    for x in (-19.0, -9.5, 0.0, 9.5, 19.0):
        P.append((bev(x - 3.6, x + 3.6, 63.0, 64.6, 77.8, 81.2, k=0.4), AMB))
    fair = hull([(x, y, z) for x in (-25.0, 25.0) for y, z in ((76.0, 77.5), (CAB_Y1, 77.5))] +
                [(x, y, 87.0) for x in (-22.0, 22.0) for y in (100.0, CAB_Y1)] + [(x, 86.0, 84.0) for x in (-23.0, 23.0)])
    P.append((fair, BLACK))
    P.append((hull([(x, y, z) for x in (-19.0, 19.0) for y, z in ((93.0, 86.4), (CAB_Y1, 86.4), (CAB_Y1, 88.6), (96.0, 88.6))]), ORANGE))
    return P

def step_box():
    """Side A: orange step box under the cab door behind the front wheel, black recess (truck sheet side view)."""
    P = [(cut(bev(34.0, 44.0, 89.5, 108.0, 11.0, 33.0, k=1.4), box(43.0, 45.0, 93.0, 104.5, 14.0, 24.0)), ORANGE)]
    P.append((box(43.0, 43.6, 93.0, 104.5, 14.0, 24.0), BLACK))
    P.append((bev(43.2, 44.3, 95.0, 102.5, 26.0, 29.0, k=0.3), ORANGE_D))
    return P

# ================================================================== behind the cab: chassis, stack boxes, stacks
def chassis():
    P = [(bev(-30.0, 30.0, CAB_Y1, RB_Y0 + 1.0, 14.0, 60.0, k=2.0), DARK)]
    P += [(bev(-24.0, 24.0, y, y + 2.0, 58.0, 61.2, k=0.5), GREY_D) for y in (116.0, 124.0, 132.0)]   # deck ribs
    P.append((bev(-12.0, 12.0, 114.0, 125.0, 59.0, 62.0, k=1.0), GREY))                       # centre box
    P.append((cyl((0.0, 132.5, 61.0), 'z', 7.6, 2.4, 40), GREY))                               # round deck hatch (sheet top view)
    P.append((cyl((0.0, 132.5, 62.3), 'z', 5.6, 0.8, 40), GREY_D))
    P += [(bev(-1.2, 1.2, 132.5 + dy - 0.6, 132.5 + dy + 0.6, 61.8, 62.9, k=0.2), GREY_L) for dy in (-3.0, 0.0, 3.0)]
    return P

STK = ((118.5,), (131.5,))

def stack_boxes():
    P = []
    for y0, y1 in ((113.5, 123.5), (125.5, 137.5)):
        P.append((bev(30.2, 41.0, y0, y1, 41.0, 56.0, k=1.0), SILVER))
        P.append((bev(40.6, 41.4, y0 + 2.5, y1 - 2.5, 44.0, 53.0, k=0.3), BLACK))               # slot
        P.append((bev(40.8, 41.6, (y0 + y1) / 2 - 0.6, (y0 + y1) / 2 + 0.6, 45.0, 52.0, k=0.2), SILVER))
    return P

def stacks():
    P = []
    X = 35.6
    for y in (118.5, 131.5):
        P.append((cyl((X, y, 74.0), 'z', 2.6, 36.0, 24), CHROME))
        P.append((cyl((X, y, 60.0), 'z', 3.4, 7.0, 24), SILVER))                              # base sleeve
        P.append((cyl((X, y, 64.0), 'z', 3.6, 1.2, 24), CHROME))                              # clamp ring
        P.append((rod((X, y, 91.5), (X, y + 2.6, 95.6), 2.6, 20), CHROME))                    # bend
        P.append((rod((X, y + 2.4, 95.4), (X, y + 6.4, 97.0), 2.6, 20), CHROME))              # bent top, open to the rear
        P.append((cyl((X, y + 6.9, 97.2), 'y', 1.9, 0.6, 18), BLACK))
    return P

def thigh_panel():
    """Side A: the low side panel behind the step box: angled silver block, dark-green panel with yellow slashes."""
    P = []
    P.append((hull([(x, y, z) for x in (34.0, 44.0) for y, z in ((108.4, 13.0), (108.4, 31.0), (114.0, 32.0), (119.0, 32.0),
                                                                    (119.0, 12.0), (112.0, 11.5))]), SILVER))
    P.append((bev(30.0, 44.0, 119.4, 151.0, 11.0, 31.0, k=1.2), GREEN))
    for y in (128.0, 133.5):                                                                  # yellow //
        P.append((hull([(x, yy, z) for x in (43.6, 44.5) for yy, z in ((y, 13.0), (y + 3.0, 13.0), (y + 9.0, 29.0), (y + 6.0, 29.0))]), YEL))
    P.append((bev(43.6, 44.4, 119.8, 150.4, 31.0, 32.0, k=0.2), GREY_L))
    P.append((bev(30.0, 34.0, 119.4, 141.0, 31.0, 40.0, k=0.8), DARK))                       # up to the stack boxes
    P.append((bev(0.3, 30.0, CAB_Y1 + 0.5, 151.0, 11.0, 14.0, k=0.8), GREY_D))               # under the chassis
    return P

# ================================================================== rear body (legs), rear wheels, tail (feet)
def rear_body():
    """Side A half of the green armoured rear body (the two halves meet on the centreline)."""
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
        P.append((arch('x', 45.5, 47.8, wy, WR, ARCH_R - 0.2, ARCH_R + 2.4, deg0=10, deg1=170, n=16, k=0.6), GREEN_D))
    P.append((hull([(x, y, z) for x in (46.2, 47.0) for y, z in ((176.0, 46.0), (186.0, 46.0), (186.0, 49.4), (176.0, 51.6))]), YEL))   # yellow Z stripe
    P.append((hull([(x, y, z) for x in (46.2, 47.0) for y, z in ((160.0, 49.4), (176.0, 49.4), (176.0, 51.6), (160.0, 51.6))]), YEL))
    P.append((hull([(x, y, z) for x in (3.0, 36.0) for y, z in ((147.0, 60.5), (152.0, 67.0), (217.0, 67.0), (221.0, 60.5))]), BLACK))   # raised top rack
    P += [(bev(5.0, 34.0, y, y + 1.6, 66.6, 68.2, k=0.3), GREY_D) for y in (158.0, 172.0, 186.0, 200.0)]
    P.append((bev(8.0, 30.0, 162.0, 210.0, 66.8, 67.6, k=0.3), DARK))
    P += [(bev(36.5, 43.0, y0, y0 + 15.0, 60.2, 62.6, k=0.6), GREY_L) for y0 in (150.0, 197.0)]   # light grey plates
    P.append((hull([(x, y, z) for x in (33.0, 46.5) for y, z in ((221.0, 61.0), (221.0, 64.5), (231.0, 64.5), (RB_Y1, 61.5), (RB_Y1, 54.0),
                                                                    (231.0, 52.0))] + [(46.5, 222.0, 52.0)]), YEL))   # yellow corner cap
    P.append((hull([(x, y, z) for x in (40.0, 46.6) for y, z in ((RB_Y0 + 5.0, 59.0), (RB_Y0 + 14.0, 61.4), (RB_Y0 + 14.0, 63.0), (RB_Y0 + 6.0, 61.4))]), YEL))
    return P

def rear_wheel(k):
    return wheel((WX, AXLES[k], WR), WR, WW, hub=RIM)

def tail():
    """Side A half of the rear face: green panel, black centre recess with the yellow light bar, upper corner lamp,
    red tail lamp, black bumper with a shackle."""
    P = []
    y0, y1 = RB_Y1, RB_Y1 + 5.0
    P.append((bev(0.3, 44.0, y0, y1, 24.0, 61.0, k=1.0), GREEN))
    P.append((bev(0.3, 17.0, y1 - 0.4, y1 + 0.8, 30.0, 56.0, k=0.6), BLACK))
    P += [(bev(1.8, 13.0, y1 + 0.6, y1 + 1.3, z, z + 2.2, k=0.3), YEL) for z in (38.0, 41.6, 45.2, 48.8)]   # light bar
    P.append((bev(26.0, 38.0, y1 - 0.3, y1 + 1.6, 48.0, 57.0, k=0.8), YEL))                   # upper corner lamp housing
    P.append((bev(29.0, 35.0, y1 + 1.4, y1 + 2.0, 50.0, 55.0, k=0.3), AMB))
    P.append((bev(20.0, 39.0, y1 - 0.3, y1 + 1.2, 28.0, 34.0, k=0.6), BLACK))
    P.append((hull([(x, y, z) for y in (y1 + 1.0, y1 + 1.7) for x, z in ((21.0, 29.0), (38.0, 29.0), (38.0, 32.0), (24.0, 33.0))]), LAMP_R))
    P.append((bev(0.3, 38.0, y0 + 1.0, y1 + 3.0, 12.0, 24.0, k=1.5), BLACK))                  # bumper
    P.append((arch('x', 7.8, 10.2, y1 + 3.0, 15.5, 1.5, 3.1, deg0=-90, deg1=90, n=10, k=0.3), SILVER))   # shackle
    P.append((bev(34.0, 44.0, y0, y1 + 0.4, 52.0, 61.0, k=0.8), YEL))                          # yellow top corner
    return P

# ================================================================== assembly
GROUPS = dict(          # truck part -> what it is on the sheet (the robot part each becomes is decided as joints are added)
    chassis='frame and deck behind the cab, under the stacks', cab='cab: windshield, roof with light bar and fairing, doors, mirrors',
    hood='hood with the black centre stripe', grille='chrome grille', bumper='silver bumper centre with the shackles',
    bend_='silver bumper end with the fog lamp', lamp_='black headlight housing with the two amber strips',
    fender_='orange front fender over the wheel', fwh_='front wheel', step_='orange step box under the door',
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
