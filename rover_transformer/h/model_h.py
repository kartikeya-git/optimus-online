"""Model H: Rover Mk II rebuilt from scratch. Step 1 is the truck, modelled from the Rover Mk II truck sheet
("truck mode, all views"); the robot comes later, by breaking pieces off it one joint at a time.

Frame (truck mode, mm): X lateral (+X = side A, mirrored for side B), Y = 0 at the front bumper and +Y towards the
rear, Z = 0 on the road. Scale: the sheet's side view measured to L = 240 mm, so the robot (robot sheet, ~235 mm) fits.

Surfacing: big panels are curved (crowned hood, roof, fender rolls, bowed windshield), every convex piece has its
edges filleted (shape_h.rnd), panel lines are real grooves cut into the panels, recesses are real pockets.

    python model_h.py        prints the part list and the truck size
"""
import sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'f'), str(HERE.parent / 'd')]
import numpy as np
from geom import (M, box, cyl, rod, hull, bev, arch, px, py, pz, union, cut, offset_in,
                  CHROME, SILVER, GREY_L, GREY, GREY_D, DARK, BLACK, LAMP_R)
from sculpt import loft
from shape_h import rnd, rbox, rhull, soft, slot, grooves, revolve_x, rounded_poly_x, rover_wheel
import kin

# ------------------------------------------------------------------ Rover Mk II paint (truck sheet)
ORANGE = (0.925, 0.447, 0.176)
ORANGE_D = (0.66, 0.29, 0.11)
GREEN = (0.13, 0.29, 0.235)
GREEN_D = (0.07, 0.17, 0.14)
YEL = (0.98, 0.76, 0.14)
AMB = (1.0, 0.70, 0.26)
GLASS_K = (0.05, 0.06, 0.075)

# ------------------------------------------------------------------ key dimensions (from the sheet's side view)
L = 240.0
WR, WW = 19.5, 14.0                     # wheel radius, tyre width
WX = 46.0 - WW / 2                      # wheel centre X (side A): tyre X 32..46
AXLES = (56.0, 172.0, 215.0)            # front axle, rear tandem
ARCH_R = 22.0
CAB_Y1 = 112.0                          # cab back
ROOF_Z = 74.5
RB_Y0, RB_Y1 = 140.0, 234.0             # rear body
XA = (1.0, 0.0, 0.0)                    # outward normal of a side-A face

# ------------------------------------------------------------------ small helpers
def strip_on(p0, p1, z0, z1, t0, t1, proud=0.5, depth=0.8):
    """Lamp strip on a vertical face along the face line p0 -> p1 (XY): top edge at z0 (p0) and z1 (p1), heights t0 and
    t1; it stands `proud` mm out of the face (outward = to the right of p0 -> p1 seen from above) and sinks `depth`."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = (p1 - p0) / np.linalg.norm(p1 - p0); nrm = np.array([d[1], -d[0]])
    pts = []
    for p, zt, t in ((p0, z0, t0), (p1, z1, t1)):
        for q in (p + nrm * proud, p - nrm * depth):
            pts += [(q[0], q[1], zt), (q[0], q[1], zt - t)]
    return hull(pts)

def bolts(axis, a0, pts, s=1, r=0.45, h=0.7):
    """Domed hex bolt heads on a face normal to `axis` at a0, standing out towards s * axis; pts = [(u, v)]."""
    out = []
    i = 'xyz'.index(axis)
    for u, v in pts:
        c = [u, v]; c.insert(i, a0 + s * (h / 2 - 0.2))
        out.append(cyl(tuple(c), axis, r, h, 6))
        c2 = [u, v]; c2.insert(i, a0 + s * (h - 0.2))
        out.append(M.sphere(r * 0.62, 10).translate(c2))
    return union(out)

def slope_plate(y0, y1, lo, hi, t=0.7, c=0.6, k=0.6):
    """Raised armour plate on a sloped face running along Y: the face line lo -> hi in (X, Z), outward to the right."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    e = (hi - lo) / np.linalg.norm(hi - lo); n = np.array([e[1], -e[0]])
    poly = [lo - n * 0.4, hi - n * 0.4, hi + n * t - e * c, lo + n * t + e * c]
    return py(y0, y1, [tuple(p) for p in poly], k=k)

def flare(x0, x1, cy, cz, r0, r1, deg0, deg1, n, rr=0.6, k=0.9):
    """Faceted wheel-arch flare round the axle (axis X): n straight filleted facets from deg0 to deg1 (0 = forward,
    -Y... measured from +Y towards +Z), outer face at x1 chamfered by k. Facets overlap so the joints are crisp creases."""
    segs = []
    ts = np.radians(np.linspace(deg0, deg1, n + 1))
    ov = np.radians(2.5)
    for t0, t1 in zip(ts[:-1], ts[1:]):
        t0, t1 = t0 - (ov if t0 > ts[0] else 0), t1 + (ov if t1 < ts[-1] else 0)
        pts = []
        for x, ro, ri in ((x0, r1, r0), (x1 - k, r1, r0), (x1, r1 - k, r0 + k)):
            for t in (t0, t1):
                pts += [(x, cy + ro * np.cos(t), cz + ro * np.sin(t)), (x, cy + ri * np.cos(t), cz + ri * np.sin(t))]
        segs.append(rnd(hull(pts), rr))
    return union(segs)

# ================================================================== front: bumper, grille, lamps, hood, fenders
def bumper_centre():
    """Centre bumper: bolted silver posts either side of the grille foot, black lower bay with a silver tow frame."""
    P = []
    for s in (1, -1):
        x0, x1 = sorted((s * 13.0, s * 20.5))
        post = rnd(bev(x0, x1, -1.2, 9.0, 9.0, 27.0, k=1.2), 0.8)
        post = grooves(post, [slot((s * 13.0, -1.2, 22.0), (s * 20.5, -1.2, 22.0), (0, -1, 0), 0.45, 0.5),
                              slot((s * 13.0, -1.2, 13.4), (s * 20.5, -1.2, 13.4), (0, -1, 0), 0.45, 0.5)])
        P.append((post, SILVER))
        P.append((rbox(x0 + 1.5, x1 - 1.5, -1.6, -0.6, 15.0, 20.6, 0.4), GREY_L))              # raised face plate
        P.append((bolts('y', -1.2, [(s * 14.9, 24.6), (s * 18.6, 24.6), (s * 14.9, 11.2), (s * 18.6, 11.2)], s=-1), GREY_D))
    P.append((rbox(-13.0, 13.0, 2.4, 9.0, 8.6, 22.0, 0.8), BLACK))                             # lower bay
    frame = cut(rnd(bev(-7.0, 7.0, 0.8, 4.0, 10.0, 17.4, k=0.7), 0.6), rbox(-5.0, 5.0, -0.5, 2.8, 12.0, 15.4, 0.6))
    P.append((frame, SILVER))                                                                    # tow frame
    P.append((box(-5.0, 5.0, 2.6, 3.0, 12.0, 15.4), GREY_D))
    P.append((rod((-4.0, 2.4, 13.7), (4.0, 2.4, 13.7), 0.7, 12), SILVER))                       # tow pin
    P += [(rbox(x - 2.2, x + 2.2, 2.0, 3.0, 18.4, 20.6, 0.35), DARK) for x in (-9.5, 9.5)]    # recesses either side
    P.append((rbox(-17.0, 17.0, 3.0, 9.0, 7.0, 10.0, 0.7), BLACK))                             # skid plate
    P += [(rbox(x - 0.5, x + 0.5, 2.6, 3.4, 7.6, 9.4, 0.2), GREY_D) for x in (-12.0, -6.0, 0.0, 6.0, 12.0)]
    return P

def bumper_end():
    """Side A: chunky silver bumper end wrapping the front corner: fog lamp over vent slats in a deep black pocket,
    a round-cornered opening on the side, panel line and bolts."""
    P = []
    poly = [(20.6, 0.0), (38.0, 0.0), (44.0, 7.0), (44.0, 24.0), (40.0, 24.0), (20.6, 10.0)]
    body = rnd(pz(10.0, 26.0, poly, k=1.4), 1.0)
    body = cut(body, rbox(23.5, 37.0, -2.0, 2.8, 12.4, 21.6, 0.9), rbox(42.5, 46.0, 11.0, 19.5, 13.0, 22.0, 0.9))
    body = grooves(body, [slot((20.6, -0.2, 23.0), (38.2, -0.2, 23.0), (0, -1, 0), 0.4, 0.45),
                          slot((38.6, 0.5, 23.0), (44.0, 7.0, 23.0), (0.76, -0.65, 0), 0.4, 0.45),
                          slot((44.0, 7.4, 23.0), (44.0, 23.6, 23.0), XA, 0.4, 0.45)])
    P.append((body, SILVER))
    P.append((box(23.5, 37.0, 2.6, 3.2, 12.4, 21.6), BLACK))
    P.append((rhull([(x, y, z) for x in (25.0, 35.5) for y in (1.2, 2.8) for z in (17.4, 20.4)] +
                    [(x, 0.9, z) for x in (25.8, 34.7) for z in (18.0, 19.8)], 0.5), AMB))     # fog lamp, domed lens
    P += [(rbox(25.0, 35.5, 1.9, 2.8, z, z + 0.9, 0.2), GREY_D) for z in (13.4, 14.9)]
    P.append((box(42.9, 43.4, 11.0, 19.5, 13.0, 22.0), BLACK))
    P += [(rbox(42.6, 43.6, 12.0, 18.5, z, z + 0.8, 0.2), GREY_D) for z in (15.0, 17.2, 19.4)]
    P.append((bolts('y', 0.0, [(22.0, 24.6), (36.0, 24.6), (22.0, 11.4), (36.0, 11.4)], s=-1), GREY_D))
    P.append((bolts('z', 26.0, [(28.0, 4.0), (34.0, 4.0), (40.0, 14.0)]), GREY_D))
    return P

def grille():
    """Chrome grille: thick filleted frame with a bevelled inner edge and clipped top corners, five round-edged bars."""
    P = []
    outer = [(-14.0, 21.5), (14.0, 21.5), (17.2, 47.6), (13.6, 52.0), (-13.6, 52.0), (-17.2, 47.6)]
    hole = [(-10.6, 25.0), (10.6, 25.0), (13.0, 46.4), (10.4, 48.6), (-10.4, 48.6), (-13.0, 46.4)]
    big = offset_in(hole, -1.4)
    cutter = hull([(u, -1.2, v) for u, v in big] + [(u, 1.0, v) for u, v in hole] + [(u, 5.0, v) for u, v in hole])
    P.append((cut(rnd(py(-0.4, 6.0, outer, k=1.2), 0.9), cutter), CHROME))
    P.append((py(3.6, 7.0, hole), BLACK))
    for z in np.linspace(27.2, 44.0, 5):
        w = 10.6 + (z + 1.05 - 25.0) * 2.4 / 21.4 - 0.1
        P.append((rhull([(x, y, zz) for x in (-w, w) for y, zz in ((1.6, z), (1.0, z + 0.5), (1.0, z + 1.6), (1.6, z + 2.1),
                                                                     (4.0, z), (4.0, z + 2.1))], 0.5), CHROME))
        P.append((rbox(-w + 0.4, w - 0.4, 2.6, 4.4, z - 0.9, z + 0.1, 0.2), GREY_D))            # shadow under each bar
    P.append((rhull([(x, y, z) for x in (-2.6, 2.6) for y in (-0.9, 0.2) for z in (49.0, 51.0)] +
                    [(x, -1.3, z) for x in (-1.6, 1.6) for z in (49.5, 50.5)], 0.4), GREY_L))   # badge
    return P

LAMP_FACE = [(17.0, 2.0), (32.0, 4.0), (44.0, 14.0)]                                       # front face of the lamp housing (XY)

def lamp_housing():
    """Side A: black headlight housing between the grille and the fender. Upper lamp: a wedge strip rising outwards in
    a dark bezel, a pale running lamp under it; lower lamp in an orange fascia; both wrap round the corner."""
    P = []
    poly = LAMP_FACE + [(44.0, 24.0), (17.0, 24.0)]
    P.append((rnd(pz(26.0, 47.0, poly, k=1.0), 0.8), BLACK))
    a, b, c = [np.array(p) for p in LAMP_FACE]
    a1 = a + (b - a) * 0.10; c1 = c - (c - b) * 0.06
    P.append((strip_on(a1, b, 43.4, 46.2, 4.4, 5.0, proud=0.7, depth=0.5), GREY_D))         # upper bezel
    P.append((strip_on(b, c1, 46.2, 46.6, 5.0, 4.4, proud=0.7, depth=0.5), GREY_D))
    P.append((strip_on(a1 + (b - a1) * 0.05, b, 42.8, 45.6, 2.8, 3.4, proud=1.2, depth=0.3), AMB))
    P.append((strip_on(b, c1 - (c1 - b) * 0.06, 45.6, 46.0, 3.4, 2.8, proud=1.2, depth=0.3), AMB))
    P.append((strip_on(a1 + (b - a1) * 0.22, b - (b - a1) * 0.12, 39.0, 40.4, 1.2, 1.2, proud=0.9), GREY_L))   # running lamp
    for f0 in (0.14, 0.30, 0.46):                                                            # vent slats between the lamps
        P.append((strip_on(a1 + (b - a1) * f0, a1 + (b - a1) * (f0 + 0.12), 37.4, 37.4, 1.0, 1.0, proud=0.6), GREY_D))
    P.append((strip_on(a1, b, 34.6, 36.2, 6.4, 6.4, proud=0.9, depth=0.5), ORANGE))          # lower fascia
    P.append((strip_on(b, c1, 36.2, 37.2, 6.4, 5.8, proud=0.9, depth=0.5), ORANGE))
    P.append((strip_on(a1 + (b - a1) * 0.06, b, 33.2, 34.8, 2.8, 2.8, proud=1.4, depth=0.3), AMB))
    P.append((strip_on(b, c1 - (c1 - b) * 0.08, 34.8, 35.8, 2.8, 2.6, proud=1.4, depth=0.3), AMB))
    return P

# ------------------------------------------------------------------ the hood surface
def hood_crest(y):
    """Centreline height of the hood: the nose rolls down to the grille, then a gentle rise to the windshield."""
    if y <= 14.0:
        t = (y - 4.0) / 10.0
        return 52.6 + 4.0 * (1 - (1 - t) ** 2)
    return 56.6 + (y - 14.0) * 2.6 / 41.0

def hood_half(y):
    return 30.0 + 4.0 * min(1.0, max(0.0, (y - 4.0) / 8.0)) ** 0.5

def hood_drop(u):
    """How far the crowned hood falls below its crest at |x| = u (on a 34 mm half width)."""
    u = abs(u)
    if u <= 24.0:
        return 0.9 * (u / 24.0) ** 2
    t = (u - 24.0) / 10.0
    return 0.9 + 1.8 * t + 0.8 * t * t

def hood_z(x, y):
    return hood_crest(y) - hood_drop(x * 34.0 / hood_half(y))

HX = (0.0, 6.0, 12.0, 18.0, 22.0, 25.0, 28.0, 31.0, 33.0, 34.0)

def hood():
    """Hood: crowned orange nose rolling down to the grille; raised curved shoulders over the headlights either side of
    a black power bulge with a real scoop; crease grooves and three real vent slots each side."""
    P = []
    pts = []
    for y in (4.0, 5.0, 6.5, 8.5, 11.0, 14.0, 22.0, 34.0, 46.0, 55.0):
        hw = hood_half(y)
        for xs in HX:
            x = xs * hw / 34.0
            for s in (1, -1):
                pts += [(s * x, y, hood_z(s * x, y)), (s * x, y, 47.0)]
    body = rnd(hull(pts), 1.0)
    cuts = []
    for s in (1, -1):
        for y0 in (30.0, 34.6, 39.2):                                                        # vent slots
            v = []
            for y in (y0, y0 + 2.4):
                for x in (26.2, 30.8):
                    v += [(s * x, y, hood_z(x, y) + 1.0), (s * x, y, hood_z(x, y) - 1.1)]
            cuts.append(rhull(v, 0.4))
        for y0, y1 in ((12.0, 22.0), (22.0, 54.0)):                                          # crease groove
            cuts.append(slot((s * 24.4, y0, hood_z(24.4, y0)), (s * 24.4, y1, hood_z(24.4, y1)), (s * 0.12, 0, 1), 0.45, 0.5))
    P.append((grooves(body, cuts), ORANGE))
    for s in (1, -1):
        for y0 in (30.0, 34.6, 39.2):
            P.append((hull([(s * x, y, hood_z(x, y) - 0.95) for x in (26.4, 30.6) for y in (y0 + 0.2, y0 + 2.2)] +
                           [(s * x, y, hood_z(x, y) - 1.4) for x in (26.4, 30.6) for y in (y0 + 0.2, y0 + 2.2)]), BLACK))
    bl = []                                                                                  # black power bulge
    for y, w, dz in ((10.0, 8.6, 1.2), (16.0, 9.6, 1.7), (30.0, 10.5, 1.9), (44.0, 11.0, 1.4), (54.5, 11.5, 0.7)):
        for xs in (0.0, 0.45, 0.8, 1.0):
            x = xs * w
            for s in (1, -1):
                bl += [(s * x, y, hood_crest(y) + dz - 0.9 * xs ** 2), (s * x, y, hood_crest(y) - 1.0)]
    P.append((rhull(bl, 0.9), BLACK))
    sc = [(x, y, z) for x in (-6.5, 6.5) for y, z in ((10.4, hood_crest(10) + 0.8), (11.4, hood_crest(10) + 3.0),
                                                       (22.0, hood_crest(22) + 2.0), (22.0, hood_crest(22) + 0.8))]
    sc += [(x, 12.0, hood_crest(10) + 3.3) for x in (-5.0, 5.0)]
    scoop = cut(rhull(sc, 0.8), rbox(-5.0, 5.0, 9.0, 15.0, hood_crest(10) + 1.4, hood_crest(10) + 2.8, 0.4))
    P.append((scoop, BLACK))
    P.append((rbox(-4.9, 4.9, 14.4, 15.2, hood_crest(10) + 1.3, hood_crest(10) + 2.9, 0.2), GREY_D))
    P += [(rbox(-4.6, 4.6, 12.0, 15.0, z, z + 0.35, 0.1), GREY) for z in (hood_crest(10) + 1.75, hood_crest(10) + 2.3)]
    for s in (1, -1):
        sh = []                                                                              # raised curved shoulder
        for y, dz in ((4.6, 2.2), (7.0, 2.3), (14.0, 1.9), (30.0, 1.3), (52.0, 0.5)):
            for xs, dd in ((12.8, -0.9), (13.8, -0.2), (15.0, 0.0), (19.0, 0.15), (21.6, 0.0), (22.8, -0.3), (23.6, -0.9)):
                zt = (54.8 if y < 5 else hood_z(xs, y) + dz) + dd
                sh += [(s * xs, y, zt), (s * xs, y, hood_z(xs, max(y, 5.0)) - 1.2)]
        P.append((rhull(sh, 0.8), ORANGE))
    return P

def fender():
    """Side A: orange front fender over the front wheel, its outer top edge a rolled curve, the brow over the lamps,
    a thick faceted arch flare with crisp creases, panel-line grooves, bolts and a rear vent."""
    P = []
    wy = AXLES[0]
    prof = [(24.0, 9.0), (24.0, 50.5), (40.0, 51.0), (82.0, 50.0), (89.0, 44.0), (89.0, 9.0)]
    roll = [(34.0, 0.0), (46.5, 0.0), (46.5, 41.0)] + [(46.5 - 6.0 * (1 - np.cos(t)), 41.0 + 10.6 * np.sin(t))
                                                      for t in np.radians((22, 45, 68, 90))] + [(34.0, 51.6)]
    body = rnd(px(34.0, 46.5, prof, k=1.4) ^ py(0.0, 100.0, roll), 1.1)
    body = cut(body, cyl((40.0, wy, WR), 'x', ARCH_R, 20.0, 96))
    body = grooves(body, [slot((46.5, 24.6, 39.6), (46.5, 31.0, 39.6), XA), slot((46.5, 79.2, 39.4), (46.5, 88.6, 39.4), XA),
                          slot((46.5, 79.4, 10.0), (46.5, 79.4, 39.4), XA), slot((40.0, 66.0, 51.4), (40.0, 82.0, 50.4), (0.3, 0, 1))])
    P.append((body, ORANGE))
    brow = px(34.0, 46.5, [(3.0, 47.0), (3.0, 48.6), (5.0, 49.9), (24.5, 51.0), (24.5, 47.0)], k=0.8) ^ py(0.0, 30.0, roll)
    P.append((rnd(brow, 0.9), ORANGE))                                                       # brow over the lamps
    P.append((rbox(44.0, 46.5, 14.0, 24.5, 26.0, 47.0, 0.7), ORANGE))                       # corner face
    P.append((rbox(45.9, 46.9, 16.0, 22.6, 41.0, 44.6, 0.35), BLACK))                       # side marker
    P.append((rbox(46.3, 47.1, 16.6, 22.0, 41.6, 44.0, 0.3), AMB))
    P.append((flare(44.5, 48.2, wy, WR, ARCH_R - 0.4, ARCH_R + 3.4, 6, 174, 5), ORANGE))    # faceted flare
    P.append((arch('x', 34.5, 44.5, wy, WR, ARCH_R - 1.2, ARCH_R + 0.05, deg0=0, deg1=180, n=24, k=0.3), BLACK))   # liner
    plate = rnd(px(46.0, 47.3, [(80.2, 11.0), (80.2, 38.6), (88.6, 38.6), (88.6, 11.0)], k=0.5), 0.5)
    P.append((cut(plate, rbox(46.5, 48.5, 83.4, 86.0, 13.0, 35.6, 0.5)), ORANGE))             # rear plate
    P.append((box(46.4, 46.7, 83.4, 86.0, 13.0, 35.6), BLACK))                               # rear vent
    P += [(rbox(46.5, 47.3, 83.5, 85.9, z, z + 0.6, 0.15), GREY_D) for z in np.arange(14.0, 35.0, 2.2)]
    P.append((bolts('x', 47.3, [(81.4, 12.4), (87.4, 12.4), (81.4, 37.2), (87.4, 37.2)], r=0.38, h=0.55), GREY_D))
    P.append((bolts('x', 46.5, [(27.5, 36.0), (27.5, 30.0), (27.5, 12.0), (76.0, 43.6)]), GREY_D))
    return P

def front_wheel():
    return rover_wheel((WX, AXLES[0], WR))

# ================================================================== cab (windshield, roof, doors, mirrors)
WS0, WS1 = (55.0, 59.8), (71.0, ROOF_Z)            # windshield base / top (Y, Z)
WSD = (np.array(WS1) - np.array(WS0)) / np.linalg.norm(np.array(WS1) - np.array(WS0))
WSN = np.array([-WSD[1], WSD[0]])                   # outward normal of the windshield (Y, Z)
CXS = (0.0, 8.0, 15.0, 21.0, 25.0, 28.0, 30.0)

def bow(x):
    """How far the windshield and cab front bow forwards at x (the glass wraps round)."""
    return 0.9 * (1 - min(1.0, abs(x) / 30.0) ** 2)

def ws_pt(x, t, h):
    """Point on the windshield at x, t mm up the glass from its base, h mm out of it: (x, y, z)."""
    q = np.array(WS0) + WSD * t + WSN * h
    return (x, q[0] - bow(x), q[1])

def cab():
    """Cab: filleted lower body, upper body with a bowed front and rounded roof shoulders, crowned roof cap, wrapped
    windshield with A-pillars, cowl and wipers, grooved door outlines with hinges, pocketed vent and handle, mirrors,
    trim, the four-lamp light bar, the black fairing with its orange top panel and roof pods."""
    P = []
    lower = rnd(bev(-34.0, 34.0, 55.0, CAB_Y1, 33.0, 50.5, k=1.6), 1.2)
    up = []
    for xs in CXS:
        for s in (1, -1):
            x = s * xs
            up += [(x, 55.0 - bow(x), 50.0), (x, 55.0 - bow(x), 59.8), (x, 71.0 - bow(x), ROOF_Z), (x, CAB_Y1, ROOF_Z), (x, CAB_Y1, 50.0)]
    upper = rnd(hull(up), 1.0)
    body = union([lower, upper])
    cuts = []
    for s in (1, -1):
        X0, X1 = s * 34.0, s * 30.0
        for y in (74.5, 106.2):                                                              # door outline grooves
            cuts += [slot((X0, y, 34.0), (X0, y, 50.6), (s, 0, 0)), slot((X1, y, 50.2), (X1, y, 73.6), (s, 0, 0)),
                     slot((X1, y, 50.5), (X0, y, 50.5), (0, 0, 1))]
        cuts += [slot((X0, 74.5, 34.6), (X0, 106.2, 34.6), (s, 0, 0)),
                 rbox(*sorted((s * 33.3, s * 35.0)), 100.4, 105.0, 35.4, 46.8, 0.5),          # vent pocket
                 rbox(*sorted((s * 33.3, s * 35.0)), 91.6, 96.8, 45.0, 47.4, 0.5),             # handle pocket
                 rbox(*sorted((s * 33.55, s * 35.0)), 77.4, 98.6, 36.6, 43.6, 1.2)]            # door inset panel
        cuts.append(slot((s * 30.4, 69.0, 74.0), (s * 30.4, CAB_Y1, 74.0), (s, 0, 0.3), 0.4, 0.4))
    P.append((grooves(body, cuts), ORANGE))
    for s in (1, -1):
        sx = lambda a, b: sorted((s * a, s * b))
        P.append((box(*sx(33.5, 33.7), 100.4, 105.0, 35.4, 46.8), BLACK))
        P += [(rbox(*sx(33.6, 34.6), 101.0, 104.4, z, z + 0.7, 0.15), GREY_D) for z in (36.8, 39.0, 41.2, 43.4, 45.4)]
        P.append((box(*sx(33.5, 33.7), 91.6, 96.8, 45.0, 47.4), BLACK))
        P.append((rod((s * 34.3, 92.4, 46.2), (s * 34.3, 96.0, 46.2), 0.45, 10), SILVER))    # handle bar
        P += [(cyl((s * 34.3, 74.5, z), 'z', 0.75, 3.2, 14), GREY_D) for z in (38.5, 46.0)]    # hinges
        P += [(cyl((s * 30.3, 74.5, z), 'z', 0.75, 3.2, 14), GREY_D) for z in (61.0, 69.0)]
    P.append((rhull([(x, y, z) for x in (-30.5 + 0.0, -26.0, -16.0, 0.0, 16.0, 26.0, 30.5)
                     for y, z in ((69.0, 74.0), (69.0, 76.2), (72.0, 78.0 - 0.9 * (x / 30.5) ** 2),
                                  (CAB_Y1 + 0.5, 78.0 - 0.9 * (x / 30.5) ** 2), (CAB_Y1 + 0.5, 74.0))], 1.4), ORANGE))   # crowned roof cap
    gl = []                                                                                  # wrapped windshield
    for x in (-26.0, -20.0, -12.0, -5.0, 0.0, 5.0, 12.0, 20.0, 26.0):
        for t in (1.2, 20.5):
            gl += [ws_pt(x, t, 0.5), ws_pt(x, t, -0.6)]
    P.append((hull(gl), GLASS_K))
    P.append((hull([ws_pt(x, t, h) for x in (-0.8, 0.8) for t in (1.2, 20.5) for h in (0.0, 0.9)]), BLACK))   # centre post
    P.append((rhull([ws_pt(x, t, h) for x in (-26.0, -14.0, 0.0, 14.0, 26.0) for t in (-0.3, 2.0) for h in (-0.4, 1.2)], 0.4), BLACK))   # cowl
    for x0 in (-20.0, 4.0):                                                                  # wipers
        P.append((rod(ws_pt(x0, 2.2, 0.9), ws_pt(x0 + 14.0, 7.0, 0.9), 0.35, 8), GREY_D))
        P.append((cyl(ws_pt(x0, 1.6, 1.0), 'x', 0.8, 1.6, 12), GREY_D))
    for s in (1, -1):
        sx = lambda a, b: sorted((s * a, s * b))
        P.append((rhull([ws_pt(s * x, t, h) for x in (25.6, 30.4) for t in (-0.3, 21.9) for h in (-0.4, 1.0)], 0.4), BLACK))   # A-pillar
        win = [(73.0, 58.0), (79.0, 72.0), (105.0, 72.0), (105.0, 58.0)]
        P.append((rnd(px(*sx(29.6, 30.4), win), 0.3), GLASS_K))                             # side window
        frame = [(71.4, 56.9), (78.2, 73.0), (106.2, 73.0), (106.2, 56.9)]
        P.append((rounded_poly_x(*sx(29.9, 30.9), frame, 1.4) - rounded_poly_x(*sx(29.0, 31.8), win, 0.9), BLACK))   # rubber surround
        P.append((rbox(*sx(34.4, 35.0), 99.6, 104.8, 48.4, 49.6, 0.25), BLACK))             # door top trim
        P.append((rbox(*sx(30.0, 30.9), 72.0, 105.6, 56.6, 58.2, 0.3), BLACK))              # sill
        P.append((rnd(px(*sx(30.0, 30.9), [(107.6, 50.8), (107.6, 73.0), (111.6, 73.0), (111.6, 50.8)], k=0.3), 0.4), ORANGE))   # B-pillar trims
        P.append((rnd(px(*sx(34.0, 34.9), [(107.6, 33.6), (107.6, 50.0), (111.6, 50.0), (111.6, 33.6)], k=0.3), 0.4), ORANGE))
        P.append((rod((s * 35.7, 109.6, 37.0), (s * 35.7, 109.6, 48.0), 0.45, 10), SILVER))  # grab handle
        P += [(rod((s * 34.8, 109.6, z), (s * 35.9, 109.6, z), 0.45, 10), SILVER) for z in (37.0, 48.0)]
        P.append((rod((s * 29.5, 68.0, 63.0), (s * 36.0, 71.5, 63.0), 0.9, 12), BLACK))      # mirror arm
        P.append((rod((s * 30.0, 69.0, 59.0), (s * 35.6, 71.6, 58.4), 0.7, 12), BLACK))
        P.append((rbox(*sx(35.0, 39.0), 70.0, 74.0, 55.0, 69.0, 1.0), BLACK))               # mirror
        P.append((rbox(*sx(35.6, 38.4), 69.5, 70.4, 56.0, 68.0, 0.3), GREY_D))
        P.append((rbox(*sx(31.0, 33.6), 85.0, 106.0, 35.6, 41.0, 0.6), SILVER))             # side trim plate
        P.append((rbox(*sx(33.3, 33.9), 87.0, 104.0, 37.4, 39.2, 0.2), BLACK))
        P.append((bolts('x', s * 33.6, [(86.6, 40.0), (104.4, 40.0), (86.6, 36.6), (104.4, 36.6)], s=s, r=0.4, h=0.6), GREY_D))
    P.append((rbox(-29.0, 29.0, CAB_Y1 - 2.0, CAB_Y1 + 0.6, 51.0, ROOF_Z - 1.0, 0.8), BLACK))   # cab back
    # roof: light bar of four big lamps in their own housings (and small end markers), black fairing, orange top panel
    P.append((rbox(-24.0, 24.0, 64.5, 72.0, 77.0, 81.6, 1.2), BLACK))
    for x in (-18.6, -6.2, 6.2, 18.6):
        P.append((rbox(x - 5.5, x + 5.5, 62.6, 70.0, 76.6, 82.6, 1.0), BLACK))
        P.append((rhull([(xx, y, z) for xx in (x - 4.3, x + 4.3) for y in (62.6, 63.6) for z in (77.6, 81.6)] +
                        [(xx, 62.0, z) for xx in (x - 3.4, x + 3.4) for z in (78.3, 80.9)], 0.5), AMB))
    for s in (1, -1):
        P.append((rbox(*sorted((s * 24.0, s * 25.6)), 64.8, 68.4, 77.6, 80.4, 0.4), AMB))
        P.append((rbox(*sorted((s * 20.0, s * 23.0)), 70.0, 74.0, 76.0, 79.0, 0.5), GREY_D))  # bar brackets
    fair = hull([(x, y, z) for x in (-25.0, 25.0) for y, z in ((76.0, 77.5), (CAB_Y1, 77.5))] +
                [(x, y, 87.0) for x in (-22.0, 22.0) for y in (100.0, CAB_Y1)] + [(x, 86.0, 84.0) for x in (-23.0, 23.0)] +
                [(x, 93.0, 86.6) for x in (-23.0, 23.0)])
    P.append((rnd(fair, 1.6), BLACK))
    for s in (1, -1):                                                                        # louvres on the fairing sides
        for t in (0.22, 0.36, 0.50, 0.64):
            q = lambda y, dt=0.0, h=0.0: (s * (25.0 - 3.0 * (t + dt) + 0.95 * h), y, 77.5 + 9.5 * (t + dt) + 0.3 * h)
            P.append((rhull([q(y, dt, h) for y in (100.5, 109.5) for dt in (0.0, 0.07) for h in (-0.3, 0.55)], 0.2), GREY))
    P.append((rhull([(x, y, z) for x in (-19.0, 19.0) for y, z in ((93.0, 86.4), (CAB_Y1, 86.4), (CAB_Y1, 88.6), (96.0, 88.6))], 0.8), ORANGE))
    P += [(rbox(x - 4.0, x + 4.0, 82.0, 88.0, 82.6, 85.6, 0.9), DARK) for x in (-13.0, 13.0)]   # roof pods
    P += [(rbox(x - 3.2, x + 3.2, 81.5, 82.4, 83.2, 85.0, 0.2), GREY_D) for x in (-13.0, 13.0)]
    return P

def step_box():
    """Side A: orange step box under the cab door behind the front wheel, with a pocketed black step and ribs."""
    body = cut(rnd(bev(34.0, 44.0, 89.5, 108.0, 11.0, 33.0, k=1.4), 1.1), rbox(42.6, 46.0, 93.0, 104.5, 14.0, 24.0, 0.8))
    body = grooves(body, [slot((44.0, 89.6, 26.2), (44.0, 107.9, 26.2), XA, 0.4, 0.45)])
    P = [(body, ORANGE), (box(42.6, 43.2, 93.0, 104.5, 14.0, 24.0), BLACK)]
    P += [(rbox(42.9, 43.8, 93.6, 103.9, z, z + 0.8, 0.2), GREY_D) for z in (16.0, 18.6, 21.2)]
    P.append((rbox(43.4, 44.3, 95.0, 102.5, 27.6, 30.4, 0.3), ORANGE_D))
    P.append((bolts('x', 44.0, [(91.2, 31.0), (106.3, 31.0), (91.2, 12.8), (106.3, 12.8)]), GREY_D))
    return P

# ================================================================== behind the cab: chassis, stack boxes, stacks
def chassis():
    P = [(rbox(-30.0, 30.0, CAB_Y1, RB_Y0 + 1.0, 14.0, 60.0, 1.6), DARK)]
    P += [(rbox(-24.0, 24.0, y, y + 2.0, 58.0, 61.2, 0.5), GREY_D) for y in (116.0, 124.0, 132.0)]   # deck ribs
    P.append((rbox(-12.0, 12.0, 114.0, 125.0, 59.0, 62.0, 0.9), GREY))                        # centre box
    P += [(rbox(x - 1.0, x + 1.0, 115.5, 123.5, 61.6, 62.6, 0.3), GREY_D) for x in (-7.0, -3.5, 0.0, 3.5, 7.0)]
    c = (0.0, 132.5)
    hatch = [(0.0, 59.6), (7.8, 59.6), (7.8, 61.6), (7.2, 62.3), (5.8, 62.4), (5.6, 62.0), (0.0, 62.0)]
    P.append((revolve_x([(r, z - 61.0) for r, z in hatch], (0, 0, 0), 48).rotate([0, -90, 0]).translate([c[0], c[1], 61.0]), GREY))
    P.append((bolts('z', 62.2, [(c[0] + 6.6 * np.cos(t), c[1] + 6.6 * np.sin(t)) for t in np.linspace(0, 2 * np.pi, 9)[:-1]], r=0.35, h=0.5), GREY_D))
    P += [(rbox(-1.2, 1.2, c[1] + dy - 0.6, c[1] + dy + 0.6, 61.8, 62.9, 0.25), GREY_L) for dy in (-3.0, 0.0, 3.0)]
    return P

STK = (118.5, 131.5)

def stack_boxes():
    """Side A: two silver boxes at the stack feet, each with a pocketed panel holding a raised L bracket, bolted."""
    P = []
    for y0, y1 in ((113.5, 123.5), (125.5, 137.5)):
        body = cut(rbox(30.2, 41.0, y0, y1, 41.0, 56.0, 0.9), rbox(40.3, 43.0, y0 + 1.8, y1 - 1.8, 43.0, 54.0, 0.6))
        P.append((body, SILVER))
        P.append((box(40.3, 40.7, y0 + 1.8, y1 - 1.8, 43.0, 54.0), DARK))
        P.append((rbox(40.5, 41.6, y0 + 2.8, y0 + 4.4, 44.2, 52.6, 0.35), SILVER))             # L bracket
        P.append((rbox(40.5, 41.6, y0 + 2.8, y1 - 2.8, 44.2, 45.8, 0.35), SILVER))
        P.append((rbox(40.5, 41.3, y1 - 4.6, y1 - 3.2, 48.0, 52.6, 0.3), GREY_L))
        P.append((bolts('x', 41.0, [(y0 + 1.0, 55.0), (y1 - 1.0, 55.0), (y0 + 1.0, 42.0), (y1 - 1.0, 42.0)], r=0.35, h=0.6), GREY_D))
    return P

def stacks():
    """Side A: chrome stacks: base sleeve and clamp, perforated heat shield on the outer side with straps, wide collar at
    roof height, smooth bend over to the rear, open tip."""
    P = []
    X = 35.6
    for y in STK:
        P.append((cyl((X, y, 73.75), 'z', 2.6, 35.5, 40), CHROME))
        P.append((revolve_x([(0, -3.5), (3.4, -3.5), (3.4, 3.1), (3.1, 3.5), (0, 3.5)], (0, 0, 0), 40).rotate([0, -90, 0]).translate([X, y, 60.0]), SILVER))
        P.append((cyl((X, y, 64.0), 'z', 3.6, 1.2, 40), CHROME))                              # clamp ring
        shield = (cyl((X, y, 70.2), 'z', 3.55, 9.6, 40) - cyl((X, y, 70.2), 'z', 2.95, 12.0, 40)) ^ box(X - 0.6, X + 5.0, y - 5.0, y + 5.0, 60.0, 80.0)
        holes = [cyl((X + 3.3, y + dy, z), 'x', 0.42, 2.0, 10) for dy in (-1.8, 0.0, 1.8) for z in (67.4, 69.2, 71.0, 72.8)]
        P.append((shield - union(holes), SILVER))
        P += [(cyl((X, y, z), 'z', 3.75, 0.8, 40), GREY_D) for z in (65.6, 74.8)]           # straps
        P.append((revolve_x([(0, -2.4), (3.6, -2.4), (3.8, -1.8), (3.8, 1.8), (3.6, 2.4), (0, 2.4)], (0, 0, 0), 40).rotate([0, -90, 0]).translate([X, y, 78.5]), SILVER))   # collar
        P.append((cyl((X, y, 78.5), 'z', 3.9, 0.7, 40), GREY_D))
        P.append((cyl((X, y, 83.5), 'z', 3.0, 0.8, 40), GREY_L))
        rb = 4.2; zc = 91.5
        pts = [(X, y + rb - rb * np.cos(t), zc + rb * np.sin(t)) for t in np.radians(np.linspace(0, 70, 8))]
        d = np.array([0.0, np.sin(np.radians(70)), np.cos(np.radians(70))])
        pts.append(tuple(np.array(pts[-1]) + d * 2.4))
        bend = [rod(a, b, 2.6, 32) for a, b in zip(pts[:-1], pts[1:])] + [M.sphere(2.6, 32).translate(p) for p in pts[1:-1]]
        tip = M.cylinder(3.0, 2.0, 2.0, 24).translate([0, 0, -1.5])
        T = np.eye(4); zax = d; xax = np.array([1.0, 0, 0]); yax = np.cross(zax, xax)
        T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = xax, yax, zax, pts[-1]
        tipc = tip.transform(T[:3, :4].tolist())
        P.append((union(bend) - tipc, CHROME))
        P.append((M.cylinder(0.4, 2.05, 2.05, 24).translate([0, 0, -1.6]).transform(T[:3, :4].tolist()), BLACK))
    return P

def thigh_panel():
    """Side A: the low side panel behind the step box: angled silver block, dark-green panel with yellow slashes."""
    P = []
    P.append((rhull([(x, y, z) for x in (34.0, 44.0) for y, z in ((108.4, 13.0), (108.4, 31.0), (114.0, 32.0), (119.0, 32.0),
                                                                     (119.0, 12.0), (112.0, 11.5))], 0.9), SILVER))
    P.append((rhull([(x, y, z) for x in (43.6, 44.6) for y, z in ((110.0, 20.0), (110.0, 30.0), (114.6, 30.6), (117.8, 30.6),
                                                                     (117.8, 20.0))], 0.3), GREY_L))   # raised face on the block
    pan = grooves(rbox(30.0, 44.0, 119.4, 151.0, 11.0, 31.0, 1.0), [slot((44.0, 119.6, 15.4), (44.0, 150.8, 15.4), XA, 0.45, 0.5),
                                                                    slot((44.0, 140.0, 15.4), (44.0, 140.0, 30.8), XA, 0.45, 0.5)])
    P.append((pan, GREEN))
    for y in (126.0, 131.5):                                                                  # yellow //
        P.append((rhull([(x, yy, z) for x in (43.7, 44.5) for yy, z in ((y, 16.4), (y + 3.0, 16.4), (y + 8.0, 29.6), (y + 5.0, 29.6))], 0.25), YEL))
    P.append((rbox(43.6, 44.4, 119.8, 150.4, 31.0, 32.0, 0.3), GREY_L))
    P.append((bolts('x', 44.0, [(121.2, 29.2), (149.2, 29.2), (121.2, 13.2), (149.2, 13.2), (142.0, 29.2)], r=0.4, h=0.6), GREY_D))
    P.append((rbox(30.0, 34.0, 119.4, 141.0, 31.0, 40.0, 0.7), DARK))                        # up to the stack boxes
    tank = [(0.0, -9.6), (3.2, -9.6), (3.9, -9.0), (4.0, -8.0), (4.0, 8.0), (3.9, 9.0), (3.2, 9.6), (0.0, 9.6)]
    P.append((revolve_x(tank, (0, 0, 0), 40).rotate([0, 0, 90]).translate([37.2, 129.8, 36.4]), GREY))   # air tank
    P += [(cyl((37.2, y, 36.4), 'y', 4.25, 1.1, 40), GREY_D) for y in (123.6, 136.0)]      # straps
    P += [(rbox(36.4, 38.0, y - 0.5, y + 0.5, 31.8, 33.4, 0.2), GREY_D) for y in (123.6, 136.0)]
    P.append((cyl((37.2, 119.6, 36.4), 'y', 1.0, 1.2, 16), SILVER))                          # end valve
    P.append((rbox(0.3, 30.0, CAB_Y1 + 0.5, 151.0, 11.0, 14.0, 0.7), GREY_D))                # under the chassis
    return P

# ================================================================== rear body (legs), rear wheels, tail (feet)
RB_SLOPE = ((46.5, 52.0), (42.5, 61.0))             # the rear body's upper chamfer face (X, Z)

def rear_body():
    """Side A half of the green armoured rear body (the two halves meet on the centreline): filleted body with crisp
    arches, layered faceted plates with inset panels, faceted flares, a dark bracket between the wheels, a vent,
    yellow markings, the raised black top rack with tie-down loops."""
    P = []
    full = [(0.3, 36.0), (44.0, 36.0), (46.5, 39.0), (46.5, 52.0), (42.5, 61.0), (0.3, 61.0)]
    front = [(0.3, 38.0), (43.0, 38.0), (45.0, 41.0), (45.0, 51.0), (41.5, 56.0), (0.3, 56.0)]
    body = rnd(loft('y', [(RB_Y0, front), (RB_Y0 + 6.0, full), (RB_Y1 - 2.0, full), (RB_Y1, [(x - (1.0 if x > 1 else 0), z) for x, z in full])]), 1.3)
    for wy in AXLES[1:]:
        body = cut(body, cyl((40.0, wy, WR), 'x', ARCH_R, 20.0, 96))
    seams = [slot((46.5, 192.9, 38.0), (46.5, 192.9, 52.6), XA, 0.8, 0.7),
             slot((46.5, 147.0, 52.7), (46.5, 230.0, 52.7), (0.9, 0, 0.4), 0.8, 0.7)]
    P.append((grooves(body, seams), GREEN))
    P.append((rbox(0.3, 30.0, RB_Y0 + 1.0, RB_Y1, 14.0, 36.2, 1.0), DARK))                   # lower frame inside the wheels
    for wy in AXLES[1:]:
        P.append((arch('x', 31.0, 46.0, wy, WR, ARCH_R - 1.2, ARCH_R + 0.05, deg0=0, deg1=180, n=24, k=0.3), BLACK))
        P.append((flare(45.5, 48.2, wy, WR, ARCH_R - 0.4, ARCH_R + 2.6, 8, 172, 5), GREEN_D))
    # layered side armour: plates on the upright band (each with an inset panel), plates on the upper slope
    P.append((rnd(px(46.0, 47.2, [(146.5, 39.5), (152.0, 39.5), (158.5, 45.0), (158.5, 51.2), (146.5, 51.2)], k=0.5), 0.45), GREEN))
    for y0, y1 in ((160.0, 191.5), (194.5, 231.0)):
        P.append((rnd(px(46.0, 47.2, [(y0, 45.8), (y1, 45.8), (y1, 51.2), (y0, 51.2)], k=0.5), 0.45), GREEN))
        P.append((rbox(47.0, 47.6, y0 + 2.2, y0 + 12.0, 46.8, 50.2, 0.3), GREEN))
    (lo, hi) = [np.array(RB_SLOPE[0]) + (np.array(RB_SLOPE[1]) - np.array(RB_SLOPE[0])) * f for f in (0.08, 0.92)]
    P += [(rnd(slope_plate(y0, y1, lo, hi), 0.4), GREEN) for y0, y1 in ((146.5, 175.5), (177.0, 204.5), (206.0, 221.0))]
    mid = (lo + hi) / 2; e = (hi - lo) / np.linalg.norm(hi - lo); nn = np.array([e[1], -e[0]])
    for y0, y1 in ((150.0, 160.0), (182.0, 196.0)):                                          # inset panels on the slope
        P.append((rnd(slope_plate(y0, y1, mid - e * 2.2 + nn * 0.5, mid + e * 2.2 + nn * 0.5, t=0.5, c=0.3, k=0.3), 0.25), GREEN))
    P.append((rbox(47.0, 47.7, 148.4, 156.4, 46.6, 49.8, 0.3), BLACK))                       # vent on the front plate
    P += [(rbox(47.3, 48.0, 149.2, 155.6, z, z + 0.6, 0.15), GREY_D) for z in (47.3, 48.6)]
    P.append((rnd(px(45.8, 47.4, [(185.0, 45.2), (201.0, 45.2), (197.4, 38.6), (189.6, 38.6)], k=0.4), 0.4), BLACK))   # bracket between the wheels
    P.append((rnd(px(47.2, 47.9, [(190.4, 44.4), (196.6, 44.4), (195.4, 40.4), (191.6, 40.4)], k=0.2), 0.2), GREY_D))
    P.append((rhull([(x, y, z) for x in (40.0, 46.2) for y, z in ((141.0, 37.0), (150.8, 37.0), (150.8, 33.2), (144.0, 32.8))], 0.6), GREEN))   # lower front plate
    P.append((rhull([(x, y, z) for x in (47.5, 48.1) for y, z in ((176.0, 46.4), (186.0, 46.4), (186.0, 49.4), (176.0, 51.0))], 0.2), YEL))   # yellow Z stripe
    P.append((rhull([(x, y, z) for x in (47.5, 48.1) for y, z in ((161.0, 49.4), (176.0, 49.4), (176.0, 51.0), (161.0, 51.0))], 0.2), YEL))
    P.append((bolts('x', 47.2, [(148.0, 41.5), (148.0, 50.0), (157.0, 50.0), (162.0, 47.0), (190.0, 50.0), (190.0, 47.0),
                                (196.5, 47.0), (196.5, 50.0), (229.5, 50.0), (229.5, 47.0)], r=0.4, h=0.6), GREY_D))
    P.append((rhull([(x, y, z) for x in (3.0, 36.0) for y, z in ((147.0, 60.5), (152.0, 67.0), (217.0, 67.0), (221.0, 60.5))], 1.2), BLACK))   # raised top rack
    P += [(rbox(5.0, 34.0, y, y + 1.6, 66.6, 68.2, 0.4), GREY_D) for y in (158.0, 172.0, 186.0, 200.0)]
    P.append((rbox(8.0, 30.0, 162.0, 210.0, 66.8, 67.6, 0.3), DARK))
    P.append((rbox(3.0, 20.0, 206.0, 218.0, 66.0, 70.6, 0.8), BLACK))                        # rack box at the rear
    P.append((rbox(4.6, 18.4, 217.4, 218.6, 67.2, 69.6, 0.3), GREY_D))
    P.append((rbox(22.0, 34.0, 150.0, 158.0, 66.0, 69.4, 0.7), DARK))                        # rack box at the front
    P.append((rbox(23.0, 33.0, 149.4, 150.4, 66.8, 68.6, 0.25), GREY_L))
    for y in (166.0, 194.0):                                                                  # tie-down loops
        P.append((arch('y', y - 0.6, y + 0.6, 36.4, 64.0, 1.0, 1.8, deg0=-90, deg1=90, n=8, k=0.2), SILVER))
    P += [(rbox(36.5, 43.0, y0, y0 + 15.0, 60.2, 62.6, 0.6), GREY_L) for y0 in (150.0, 197.0)]   # light grey plates
    P.append((rhull([(x, y, z) for x in (33.0, 46.5) for y, z in ((221.0, 61.0), (221.0, 64.5), (231.0, 64.5), (RB_Y1, 61.5), (RB_Y1, 54.0),
                                                                     (231.0, 52.0))] + [(46.5, 222.0, 52.0)], 0.8), YEL))   # yellow corner cap
    P.append((rbox(36.0, 41.0, 223.0, 228.0, 64.0, 65.0, 0.3), AMB))                         # small lamp on the cap
    P.append((rhull([(x, y, z) for x in (40.0, 46.6) for y, z in ((RB_Y0 + 5.0, 59.0), (RB_Y0 + 14.0, 61.4), (RB_Y0 + 14.0, 63.0), (RB_Y0 + 6.0, 61.4))], 0.4), YEL))
    return P

def rear_wheel(k):
    return rover_wheel((WX, AXLES[k], WR))

def tail():
    """Side A half of the rear face: green panel; black centre recess with the three-bar yellow light and a vent above
    it; green blocks; the upper lamp block in a yellow C-bracket; red tail lamp standing out in a black bezel; black
    bumper with a D-ring shackle and the centre hitch plate."""
    P = []
    y0, y1 = RB_Y1, RB_Y1 + 5.0
    P.append((grooves(rbox(0.3, 44.0, y0, y1, 24.0, 61.0, 0.9), [slot((15.0, y1, 61.0), (15.0, y1, 33.0), (0, 1, 0), 0.5, 0.5),
                                                                  slot((0.3, y1, 33.8), (44.0, y1, 33.8), (0, 1, 0), 0.5, 0.5)]), GREEN))
    P.append((cut(rbox(0.3, 15.0, y1 - 0.4, y1 + 1.0, 35.5, 52.5, 0.6), box(0.0, 13.4, y1 + 0.4, y1 + 2.0, 37.0, 51.0)), BLACK))   # centre recess
    for z in (38.4, 42.8, 47.2):                                                              # light bar
        P.append((rhull([(x, y, zz) for x in (0.3, 12.4) for y in (y1, y1 + 0.9) for zz in (z, z + 2.6)] +
                        [(x, y1 + 1.3, zz) for x in (0.3, 11.8) for zz in (z + 0.5, z + 2.1)], 0.3), YEL))
    P.append((rbox(0.3, 13.0, y1 - 0.4, y1 + 0.6, 53.6, 60.0, 0.4), BLACK))                  # upper vent
    P += [(rbox(0.3, 12.0, y1 + 0.2, y1 + 0.9, z, z + 0.8, 0.2), GREY_D) for z in (54.6, 56.3, 58.0)]
    P.append((rbox(15.0, 24.0, y1 - 0.5, y1 + 1.8, 34.5, 60.0, 0.9), GREEN))                 # green block
    P.append((bolts('y', y1 + 1.8, [(17.0, 36.6), (22.0, 36.6), (17.0, 58.0), (22.0, 58.0)], r=0.4, h=0.6), GREY_D))
    P.append((rbox(24.0, 37.0, y1 - 0.5, y1 + 1.2, 37.0, 55.5, 0.8), GREEN))                 # lamp block
    P.append((rbox(27.0, 34.0, y1 + 0.9, y1 + 1.6, 43.0, 53.6, 0.4), BLACK))
    P.append((rhull([(x, y, z) for x in (28.0, 33.0) for y in (y1 + 1.3, y1 + 1.8) for z in (49.2, 52.6)] +
                    [(x, y1 + 2.2, z) for x in (28.8, 32.2) for z in (49.8, 52.0)], 0.3), AMB))
    P.append((rbox(28.0, 33.0, y1 + 1.3, y1 + 1.9, 44.2, 47.8, 0.3), ORANGE_D))             # second lens
    P.append((cut(rbox(37.0, 44.8, y1 - 0.6, y1 + 1.4, 37.0, 57.0, 0.6), rbox(39.4, 42.4, y1 + 0.6, y1 + 3.0, 41.0, 53.0, 0.6)), YEL))   # C-bracket
    P.append((box(39.4, 42.4, y1 + 0.5, y1 + 0.8, 41.0, 53.0), BLACK))
    bezel = [(19.6, 32.0), (22.8, 28.0), (38.4, 28.0), (41.6, 32.0), (38.4, 36.0), (22.8, 36.0)]
    lamp = [(22.2, 32.0), (24.2, 29.6), (37.0, 29.6), (39.2, 32.0), (37.0, 34.4), (24.2, 34.4)]
    P.append((rnd(py(y1 - 0.5, y1 + 2.4, bezel, k=0.6), 0.5), BLACK))                       # tail lamp bezel
    P.append((rnd(hull([(x, y, z) for x, z in lamp for y in (y1 + 2.0, y1 + 2.6)] +
                       [(x * 0.9 + 3.0, y1 + 3.0, (z - 32.0) * 0.6 + 32.0) for x, z in lamp]), 0.3), LAMP_R))
    P.append((rbox(0.3, 19.6, y1 - 0.5, y1 + 0.8, 24.0, 34.6, 0.4), BLACK))                  # lower frame
    P.append((rbox(0.3, 38.0, y0 + 1.0, y1 + 3.0, 12.0, 24.0, 1.3), BLACK))                  # bumper
    P += [(rbox(x0, x0 + 8.0, y1 + 2.6, y1 + 3.5, 12.8, 15.4, 0.3), DARK) for x0 in (2.0, 22.0)]   # step plates
    P.append((bolts('y', y1 + 3.0, [(9.0, 22.4), (24.0, 22.4), (34.0, 22.4), (34.0, 14.0)], r=0.42, h=0.6), GREY_D))
    P.append((rbox(0.3, 6.5, y1 + 2.8, y1 + 3.8, 16.0, 21.0, 0.4), SILVER))                 # hitch plate
    P.append((rbox(0.3, 4.0, y1 + 3.6, y1 + 4.1, 17.4, 19.4, 0.2), BLACK))
    P.append((rbox(13.4, 19.6, y1 + 2.6, y1 + 4.6, 17.0, 21.6, 0.5), SILVER))                # shackle bracket
    P.append((arch('y', y1 + 3.0, y1 + 4.4, 16.5, 17.6, 1.6, 3.0, deg0=180, deg1=360, n=12, k=0.3), SILVER))   # D-ring
    P.append((cyl((16.5, y1 + 3.7, 20.0), 'x', 0.8, 7.4, 12), GREY_D))                       # pin
    P.append((rbox(34.0, 44.0, y0, y1 + 0.4, 57.0, 61.0, 0.7), YEL))                         # yellow top corner
    P.append((rbox(37.0, 41.0, y1 + 0.2, y1 + 0.9, 58.0, 60.2, 0.3), AMB))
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
    m.add('chassis', None, soft(chassis()), 'frame')
    m.add('cab', 'chassis', soft(cab()), 'cab')
    m.add('hood', 'cab', soft(hood()), 'hood')
    m.add('grille', 'cab', soft(grille()), 'grille')
    m.add('bumper', 'cab', soft(bumper_centre()), 'bumper')
    m.side('bend_', 'cab', soft(bumper_end()), 'bumper')
    m.side('lamp_', 'cab', soft(lamp_housing(), 0.5), 'lamp')
    m.side('fender_', 'cab', soft(fender()), 'fender')
    m.side('fwh_', 'fender_', front_wheel(), 'wheel')
    m.side('step_', 'cab', soft(step_box()), 'step')
    m.side('sbox_', 'chassis', soft(stack_boxes()), 'stack')
    m.side('stack_', 'sbox_', stacks(), 'stack')
    m.side('tpan_', 'chassis', soft(thigh_panel()), 'side')
    m.side('rbody_', 'chassis', soft(rear_body()), 'rear')
    m.side('rwh1_', 'rbody_', rear_wheel(1), 'wheel')
    m.side('rwh2_', 'rbody_', rear_wheel(2), 'wheel')
    m.side('tail_', 'rbody_', soft(tail()), 'rear')
    # step 1 is the truck alone: one placeholder step so the viewer has something to show (nothing moves yet)
    m.stroke('Truck', 'step 1: the truck, built from the Rover Mk II truck sheet (no joints yet)', kin.slide_move('chassis', (0, 0, 0.001)))
    return m

if __name__ == '__main__':
    import time
    t = time.time()
    m = build()
    lo = np.min([np.array(p.solid.bounding_box()[:3]) for p in m.parts.values()], 0)
    hi = np.max([np.array(p.solid.bounding_box()[3:]) for p in m.parts.values()], 0)
    print(len(m.parts), 'parts; truck L x W x H', np.round(hi - lo, 1), 'lo', np.round(lo, 1), 'hi', np.round(hi, 1), f'{time.time() - t:.1f} s')
    for n, p in m.parts.items():
        nv = sum(s.num_vert() for s, _ in p.pieces)
        if nv > 25000: print('  heavy part', n, nv)
