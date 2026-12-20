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
from geom import (M, box, hull, bev, arch, px, py, pz, union, cut, offset_in,
                  CHROME, SILVER, GREY_L, GREY, GREY_D, DARK, BLACK, LAMP_R)
from sculpt import loft
from shape_h import rnd, rbox, rhull, soft, slot, grooves, revolve_x, rounded_poly_x, rover_wheel, cyl, rod
import kin

# ------------------------------------------------------------------ Rover Mk II paint (truck sheet)
ORANGE = (0.925, 0.447, 0.176)
ORANGE_D = (0.66, 0.29, 0.11)
GREEN = (0.13, 0.29, 0.235)
GREEN_D = (0.07, 0.17, 0.14)
YEL = (0.98, 0.76, 0.14)
AMB = (1.0, 0.70, 0.26)
GLASS_K = (0.05, 0.06, 0.075)
LAMP_W = (1.0, 0.93, 0.52)              # the white-hot core of a lit lamp (the shader makes it glow)
LAMP_RW = (1.0, 0.45, 0.36)             # the bright core of a red tail lamp

# ------------------------------------------------------------------ key dimensions (from the sheet's side view)
L = 240.0
WR, WW = 21.0, 14.0                     # wheel radius, tyre width
WX = 46.0 - WW / 2                      # wheel centre X (side A): tyre X 32..46
AXLES = (56.0, 172.0, 215.0)            # front axle, rear tandem
ARCH_R = 23.4
CAB_Y1 = 112.0                          # cab back
ROOF_Z = 74.5
RB_Y0, RB_Y1 = 141.4, 234.0             # rear body (starts 0.4 mm behind the waist: the hip clearance)
HIP = (141.0, 14.0)                     # hip pin axis (Y, Z), along X, at the waist's rear-bottom edge
HIP_R, PIN_R, PIN_C = 4.5, 2.0, 0.4    # hip knuckle radius, pin radius, print-in-place clearance
THIGH_SLIDE, SPREAD = 30.0, 6.0         # how far each shin slides down its thigh, how far each leg spreads
ANKLE_SLIDE, TOE_SLIDE = 8.0, 8.0       # how far each foot slides out of its shin, how far each toe slides forward
TS_Y1 = 164.0                           # the front of the rear body (y < TS_Y1) is the thigh shell, fixed to the hip
CORE = (1.9, 28.1, 147.4, TS_Y1 + 1.0, 17.0, 36.0)   # the shin's core: sits in the thigh shell's hollow bottom in truck mode
KNEE_PIN = (150.0, 12.3)                # knee cap hinge (Y, Z), along X, on the shin front's (new) top edge
HIP_DET = 3.4                           # hip detents: bumps on the knuckle's end faces at this radius from the pin
MAG_R, MAG_D = 3.1, 2.2                 # magnet pockets for 6 x 2 mm disc magnets (press-fit after printing)
HEEL_Z, HEEL_SLIDE = 52.9, 6.0          # the top of the rear face (above HEEL_Z) is the heel; it slides back this far
HEEL_TONGUE = (27.0, 35.0, RB_Y1 + 0.9, RB_Y1 + 3.5, 38.0, 53.5)
FOOT_CUT = 222.0                        # the shin's inner block below this (between the wheels) rides down with the foot
FOOT_Y0 = RB_Y1 - 0.2                   # the rear face starts here (on the foot block; the shin's outer edge is clipped clear)
ANKLE_TONGUE = (6.0, 24.0, 196.0, FOOT_CUT + 0.5, 18.0, 32.0)   # the foot's tongue in the shin frame (box)
TOE_TONGUE = (3.5, 13.5, FOOT_Y0 + 1.3, FOOT_Y0 + 3.6, 22.5, 40.0)   # the toe's tongue in the foot's panel (box)
SC = 0.3                                # sliding clearance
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
    """Faceted wheel-arch flare round the axle (axis X): n straight filleted facets from deg0 to deg1 (measured from +Y
    towards +Z), outer face at x1 chamfered by k. Each facet is filleted long, then mitred on the radial plane it shares
    with its neighbour, so the facets meet in crisp creases with no knuckles."""
    segs = []
    ts = np.radians(np.linspace(deg0, deg1, n + 1))
    ov = np.radians(4.0)
    for i, (t0, t1) in enumerate(zip(ts[:-1], ts[1:])):
        e0, e1 = t0 - (ov if i > 0 else 0), t1 + (ov if i < n - 1 else 0)
        pts = []
        for x, ro, ri in ((x0, r1, r0), (x1 - k, r1, r0), (x1, r1 - k, r0 + k)):
            for t in (e0, e1):
                pts += [(x, cy + ro * np.cos(t), cz + ro * np.sin(t)), (x, cy + ri * np.cos(t), cz + ri * np.sin(t))]
        seg = rnd(hull(pts), rr)
        if n > 1:
            a0, a1 = (t0 if i > 0 else e0 - 0.3), (t1 if i < n - 1 else e1 + 0.3)
            R = r1 * 3
            wedge = hull([(x, cy + rad * np.cos(t), cz + rad * np.sin(t)) for x in (x0 - 1, x1 + 1)
                          for t in (a0, a1) for rad in (0.0, R)])
            seg = seg ^ wedge
        segs.append(seg)
    return union(segs)

def band(x0, x1, path, w, c, k=0.9, rr=0.7):
    """Thick angular wheel-arch band (truck sheet): a strip w wide following the polyline path [(y, z)] on its outer
    edge, standing from x0 out to x1 (outer face chamfered by k), the inner edge offset towards the axle c = (y, z).
    Straight runs meet in mitred joints: each run is filleted long, then clipped on the joint line, so the creases
    stay crisp."""
    P = [np.asarray(p, float) for p in path]
    c = np.asarray(c, float)
    nrm = []
    for a, b in zip(P[:-1], P[1:]):
        d = (b - a) / np.linalg.norm(b - a); n = np.array([-d[1], d[0]])
        if np.dot(c - (a + b) / 2, n) < 0: n = -n
        nrm.append(n)
    Q = []                                                                                   # inner edge, mitred
    for i, p in enumerate(P):
        if i == 0: Q.append(p + nrm[0] * w); continue
        if i == len(P) - 1: Q.append(p + nrm[-1] * w); continue
        n0, n1 = nrm[i - 1], nrm[i]
        m = (n0 + n1) / np.linalg.norm(n0 + n1)
        Q.append(p + m * w / max(0.35, np.dot(m, n0)))
    segs = []
    for i in range(len(P) - 1):
        a, b, qa, qb = P[i], P[i + 1], Q[i], Q[i + 1]
        d = (b - a) / np.linalg.norm(b - a); e = 2.5
        ea = -d * e if i > 0 else 0 * d; eb = d * e if i < len(P) - 2 else 0 * d
        n = nrm[i]
        pts = []
        for x, inset in ((x0, 0.0), (x1 - k, 0.0), (x1, k)):
            for o, q, ex in ((a, qa, ea), (b, qb, eb)):
                pts += [(x, *(o + ex + n * inset)), (x, *(q + ex - n * inset))]
        seg = rnd(hull(pts), rr)
        A0, B0 = (a - (qa - a) * 1.5, qa + (qa - a) * 1.5) if i > 0 else (a - d * 3 - n * w, qa - d * 3 + n * w)
        A1, B1 = (b - (qb - b) * 1.5, qb + (qb - b) * 1.5) if i < len(P) - 2 else (b + d * 3 - n * w, qb + d * 3 + n * w)
        clip = hull([(x, *q) for x in (x0 - 1, x1 + 1) for q in (A0, A1, B1, B0)])
        segs.append(seg ^ clip)
    return union(segs)

def mud_flap(x0, x1, y, z0, z1, t=1.0):
    """Black rubber mud flap across x0..x1 hanging at y (front face) from z1 down to z0: moulded ribs, a silver clamp
    strip with bolts along its top."""
    P = [(rbox(x0, x1, y, y + t, z0, z1, 0.4), BLACK)]
    P += [(rbox(x - 0.45, x + 0.45, y + t - 0.2, y + t + 0.4, z0 + 1.0, z1 - 2.4, 0.2), GREY_D) for x in np.linspace(x0 + 2.0, x1 - 2.0, 5)]
    P.append((rbox(x0 + 0.4, x1 - 0.4, y + t - 0.2, y + t + 0.6, z1 - 2.0, z1 - 0.3, 0.3), SILVER))
    P.append((bolts('y', y + t + 0.6, [(x, z1 - 1.15) for x in np.linspace(x0 + 1.6, x1 - 1.6, 4)], r=0.3, h=0.45), GREY_D))
    return P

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
    P.append((rbox(26.8, 33.7, 0.45, 1.2, 18.35, 19.45, 0.25), LAMP_W))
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
    for (p0, p1, z0, z1, t0, t1, pr) in ((a1 + (b - a1) * 0.05, b, 42.8, 45.6, 2.8, 3.4, 1.2), (b, c1 - (c1 - b) * 0.06, 45.6, 46.0, 3.4, 2.8, 1.2),
                                         (a1 + (b - a1) * 0.06, b, 33.2, 34.8, 2.8, 2.8, 1.4), (b, c1 - (c1 - b) * 0.08, 34.8, 35.8, 2.8, 2.6, 1.4)):
        f0, f1 = (0.10, 0.02) if p1 is b else (0.02, 0.10)                                   # white-hot core in each lamp strip
        q0, q1 = p0 + (p1 - p0) * f0, p1 - (p1 - p0) * f1
        zq0, zq1 = z0 + (z1 - z0) * f0, z1 - (z1 - z0) * f1
        P.append((strip_on(q0, q1, zq0 - 0.8, zq1 - 0.8, t0 - 1.7, t1 - 1.7, proud=pr + 0.2, depth=0.2), LAMP_W))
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
    for y, w, dz in ((9.0, 11.4, 1.2), (12.0, 12.8, 1.5), (16.0, 13.4, 1.7), (30.0, 13.8, 1.9), (44.0, 14.0, 1.4), (54.5, 14.2, 0.7)):
        for xs in (0.0, 0.3, 0.55, 0.8, 0.92, 1.0):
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
        for y, dz in ((4.6, 2.2), (5.6, 2.3), (7.0, 2.3), (10.0, 2.15), (14.0, 1.9), (22.0, 1.6), (30.0, 1.3), (41.0, 0.9), (52.0, 0.5)):
            for xs, dd in ((14.6, -0.9), (15.3, -0.35), (16.2, -0.05), (17.4, 0.05), (19.6, 0.15), (21.6, 0.05), (22.8, -0.3), (23.6, -0.9)):
                zt = (54.8 if y < 5 else hood_z(xs, y) + dz) + dd
                sh += [(s * xs, y, zt), (s * xs, y, hood_z(xs, max(y, 5.0)) - 1.2)]
        shp = rhull(sh, 0.8)
        cuts = [slot((s * 19.6, y0, hood_z(19.6, y0) + d0), (s * 19.6, y1, hood_z(19.6, y1) + d1), (0, 0, 1), 0.4, 0.45)
                for y0, y1, d0, d1 in ((15.0, 26.0, 1.82, 1.52), (28.0, 50.0, 1.42, 0.72))]
        cuts += [slot((s * 16.6, y, hood_z(16.6, y) + 2.35), (s * 22.4, y, hood_z(22.4, y) + 2.35), (0, -0.25, 1), 0.45, 0.5)
                 for y in (7.6, 9.4, 11.2)]                                                 # three short vent slots on the nose
        P.append((grooves(shp, cuts), ORANGE))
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
    P.append((rnd(pz(26.0, 47.0, [(44.0, 14.0), (45.4, 14.6), (46.5, 16.4), (46.5, 24.5), (44.0, 24.5)], k=0.9), 0.7), ORANGE))   # corner face
    P.append((rbox(46.0, 46.8, 15.8, 23.4, 27.4, 39.6, 0.3), ORANGE_D))                      # inset under the marker
    P.append((bolts('x', 46.7, [(17.0, 28.4), (22.4, 28.4), (17.0, 38.6), (22.4, 38.6)], r=0.32, h=0.5), GREY_D))
    P.append((rbox(45.9, 46.9, 16.0, 22.6, 41.0, 44.6, 0.35), BLACK))                       # side marker
    P.append((rbox(46.3, 47.1, 16.6, 22.0, 41.6, 44.0, 0.3), AMB))
    FB = [(27.6, 21.0), (33.2, 41.8), (43.6, 49.0), (68.4, 49.0), (78.6, 41.8), (82.8, 30.0), (82.8, 6.0)]
    clear = cyl((40.0, wy, WR), 'x', WR + 1.2, 30.0, 128)
    P.append((band(43.8, 48.8, FB, 5.6, (wy, WR)) - clear, ORANGE))                          # thick angular arch band (sheet)
    P.append((bolts('x', 48.8, [(31.8, 27.0), (36.4, 41.8), (48.0, 46.6), (64.0, 46.6), (76.0, 41.6), (80.5, 30.0), (80.5, 12.0)],
                    r=0.42, h=0.6), GREY_D))
    P.append((rbox(46.8, 47.6, 79.2, 82.0, 6.4, 9.0, 0.3), BLACK))                           # rubber foot of the guard
    P.append((arch('x', 30.6, 44.5, wy, WR, ARCH_R - 1.2, ARCH_R + 0.05, deg0=-26, deg1=206, n=48, k=0.3), BLACK))   # liner
    P.append((rnd(px(26.0, 30.9, [(wy - 4.5, WR - 4.0), (wy + 4.5, WR - 4.0), (wy + 4.5, WR + ARCH_R - 0.4), (wy - 4.5, WR + ARCH_R - 0.4)], k=0.5), 0.5), DARK))   # axle hanger
    P += axle(wy)
    plate = rnd(px(46.0, 47.3, [(80.2, 11.0), (80.2, 38.6), (88.6, 38.6), (88.6, 11.0)], k=0.5), 0.5)
    P.append((cut(plate, rbox(46.5, 48.5, 83.4, 86.0, 13.0, 35.6, 0.5)), ORANGE))             # rear plate
    P.append((box(46.4, 46.7, 83.4, 86.0, 13.0, 35.6), BLACK))                               # rear vent
    guard = rnd(px(34.6, 44.4, [(76.0, 6.0), (82.8, 6.0), (82.8, 32.0), (76.0, 32.0)], k=0.6), 0.6)
    P.append((guard - clear, ORANGE))                                                          # mudguard behind the wheel, inside the band
    P += [(rbox(46.5, 47.3, 83.5, 85.9, z, z + 0.6, 0.15), GREY_D) for z in np.arange(14.0, 35.0, 2.2)]
    P.append((bolts('x', 47.3, [(81.4, 12.4), (87.4, 12.4), (81.4, 37.2), (87.4, 37.2)], r=0.38, h=0.55), GREY_D))
    P.append((bolts('x', 46.5, [(27.5, 36.0), (27.5, 30.0), (27.5, 12.0), (76.0, 43.6)]), GREY_D))
    return P

AXLE_R, COLLAR_R = 2.0, 3.4                 # wheel axle pin and its captive collar

def axle(wy, x0=27.0):
    """Side A axle pin for the wheel at Y = wy: from the body (x 27) through the wheel's bore to a collar captured in a
    cavity inside the hub. Printed in place with PIN_C clearance all round."""
    return [(cyl(((x0 + 41.5) / 2, wy, WR), 'x', AXLE_R, 41.5 - x0, 64), SILVER), (cyl((WX + 2.0, wy, WR), 'x', COLLAR_R, 1.0, 64), SILVER)]

def wheel_on_axle(wy):
    """The wheel at Y = wy, with the bore and collar cavity for its axle pin."""
    bore = union([cyl((34.0, wy, WR), 'x', AXLE_R + PIN_C, 16.0, 64),
                  cyl((WX + 2.0, wy, WR), 'x', COLLAR_R + PIN_C, 1.0 + 2 * PIN_C, 64)])
    return [(s - bore, c) for s, c in rover_wheel((WX, wy, WR), r=WR, w=WW)]

def front_wheel():
    return wheel_on_axle(AXLES[0])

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
    cuts = [cyl((s * 33.0, AXLES[0], WR), 'x', ARCH_R, 6.0, 96) for s in (1, -1)]           # wheel clearance under the cab sides
    cuts += [box(*sorted((s * 25.5, s * 31.4)), AXLES[0] - 5.0, AXLES[0] + 5.0, 30.0, 46.0) for s in (1, -1)]   # slot for the axle hanger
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
    for x0, x1 in ((-26.0, -9.0), (9.0, 26.0)):                                                  # raised panels on the cab back
        pan = rbox(x0, x1, CAB_Y1, CAB_Y1 + 1.5, 61.0, 71.5, 0.6)
        P.append((grooves(pan, [slot((x0, CAB_Y1 + 1.5, 66.2), (x1, CAB_Y1 + 1.5, 66.2), (0, 1, 0), 0.35, 0.35)]), GREY_D))
    P += [(rbox(-7.0, 7.0, CAB_Y1, CAB_Y1 + 1.0, z, z + 1.0, 0.3), GREY_D) for z in (62.0, 64.5, 67.0, 69.5)]
    for s in (1, -1):
        sx = lambda a, b: sorted((s * a, s * b))
        P.append((rbox(*sx(33.7, 34.6), 56.4, 107.4, 49.4, 50.3, 0.3), BLACK))                    # belt trim along the door shoulder
        P.append((rbox(*sx(33.6, 34.5), 75.6, 105.2, 33.6, 35.4, 0.35), BLACK))                   # kick panel
        P += [(rbox(*sx(34.2, 34.8), y, y + 3.0, 34.0, 35.0, 0.2), GREY_D) for y in (79.0, 88.0, 97.0)]
        P.append((rbox(*sx(29.7, 30.5), 72.0, 107.0, 73.3, 74.0, 0.25), BLACK))                    # rain gutter under the roof edge
    vis = [(s * x, y, z) for s in (1, -1) for x, y, z in ((27.4, 61.6, 75.6), (27.8, 62.4, 74.3), (30.2, 72.0, 74.3), (30.2, 72.0, 77.2),
                                                          (27.6, 61.6, 76.9))] + [(0.0, 61.4, 77.4), (0.0, 72.0, 77.6)]
    P.append((rhull(vis, 0.6), ORANGE))                                                     # orange peak visor over the windshield
    for s in (1, -1):
        P.append((rbox(*sorted((s * 25.4, s * 27.2)), 61.4, 62.3, 74.9, 76.3, 0.25), AMB))      # amber corner markers on the visor
    # roof: light bar of four big lamps in their own housings (and small end markers), black fairing, orange top panel
    P.append((rbox(-24.0, 24.0, 64.5, 72.0, 77.0, 81.6, 1.2), BLACK))
    for x in (-18.6, -6.2, 6.2, 18.6):
        P.append((rbox(x - 5.5, x + 5.5, 62.6, 70.0, 76.6, 82.6, 1.0), BLACK))
        P.append((rhull([(xx, y, z) for xx in (x - 4.3, x + 4.3) for y in (62.6, 63.6) for z in (77.6, 81.6)] +
                        [(xx, 62.0, z) for xx in (x - 3.4, x + 3.4) for z in (78.3, 80.9)], 0.5), AMB))
        P.append((rbox(x - 2.7, x + 2.7, 61.6, 62.4, 78.9, 80.3, 0.3), LAMP_W))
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
    """Frame and deck behind the cab: ribbed deck, a black octagonal frame holding the big round service hatch (truck
    sheet top view), bolted, with grab bars."""
    body = rbox(-30.0, 30.0, CAB_Y1, 141.0, 14.0, 60.0, 1.6)
    for s in (1, -1):                                                                          # room for each thigh knuckle
        body = body - cyl((s * 15.0, HIP[0], HIP[1]), 'x', HIP_R + PIN_C, 18.8, 96)
        body = body - union([M.sphere(0.95, 20).translate([s * x, y, z]) for x, y, z in
                             ((6.0, HIP[0], HIP[1] + HIP_DET), (6.0, HIP[0] + HIP_DET, HIP[1]), (24.0, HIP[0] + HIP_DET, HIP[1]))])
    P = [(body, DARK)]
    for s in (1, -1):                                                                          # hip: lugs either side of the knuckle, pin
        for x0, x1 in ((1.0, 5.6), (24.4, 29.6)):
            lug = cyl((s * (x0 + x1) / 2, HIP[0], HIP[1]), 'x', HIP_R, x1 - x0, 96)
            if x0 < 10:     # inner lug: hip-swing detents, truck and robot
                pts = [(6.0, HIP[0], HIP[1] + HIP_DET), (6.0, HIP[0] + HIP_DET, HIP[1])]
            else:           # outer lug: stance detent (robot)
                pts = [(24.0, HIP[0] + HIP_DET, HIP[1])]
            lug = lug - union([M.sphere(0.95, 20).translate([s * x, y, z]) for x, y, z in pts])
            P.append((lug, GREY_D))
        P.append((cyl((s * 15.3, HIP[0], HIP[1]), 'x', PIN_R, 28.6, 64), SILVER))
    P += [(rbox(-24.0, 24.0, y, y + 2.0, 58.0, 61.2, 0.5), GREY_D) for y in (115.0, 123.0, 131.0)]   # deck ribs
    c = (0.0, 128.4)
    octa = [(c[0] + 11.6 * np.cos(t), c[1] + 11.6 * np.sin(t)) for t in np.radians(np.arange(22.5, 360, 45))]
    P.append((rnd(pz(59.0, 62.4, octa, k=0.8), 0.6), BLACK))                                  # octagonal frame
    hatch = [(0.0, 61.8), (9.4, 61.8), (9.4, 62.9), (8.9, 63.5), (7.6, 63.6), (7.3, 63.2), (3.6, 63.2), (3.3, 63.7), (0.0, 63.8)]
    P.append((revolve_x([(r, z - 61.0) for r, z in hatch], (0, 0, 0), 96).rotate([0, -90, 0]).translate([c[0], c[1], 61.0]), GREY))
    P.append((revolve_x([(0.0, 2.75), (3.0, 2.75), (2.6, 3.1), (0.0, 3.15)], (0, 0, 0), 48).rotate([0, -90, 0]).translate([c[0], c[1], 61.0]), GREY_D))
    P.append((bolts('z', 63.5, [(c[0] + 8.2 * np.cos(t), c[1] + 8.2 * np.sin(t)) for t in np.linspace(0, 2 * np.pi, 13)[:-1]], r=0.36, h=0.5), GREY_D))
    for dx in (-4.6, 4.6):                                                                     # grab bar across the hatch
        P.append((rod((dx, c[1] - 2.4, 63.6), (dx, c[1] - 2.4, 65.0), 0.4, 20), SILVER))
    P.append((rod((-4.6, c[1] - 2.4, 65.0), (4.6, c[1] - 2.4, 65.0), 0.4, 20), SILVER))
    P += [(M.sphere(0.4, 16).translate([dx, c[1] - 2.4, 65.0]), SILVER) for dx in (-4.6, 4.6)]
    P += [(rbox(x - 2.2, x + 2.2, y - 2.2, y + 2.2, 61.8, 62.8, 0.4), GREY_D) for x in (-20.0, 20.0) for y in (118.0, 136.0)]   # tie-down pads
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

def _zrev(profile, c, n=64):
    """Solid of revolution about a vertical axis through c: profile = [(radius, z offset)]."""
    return revolve_x(profile, (0, 0, 0), n).rotate([0, -90, 0]).translate(list(c))

def stacks():
    """Side A: thick chrome stacks: ribbed base sleeve and clamp, perforated heat shield on the outer side with straps,
    a two-tier collar at roof height, a smooth bend over to the rear and an open tip with a dark bore."""
    P = []
    X, R = 35.6, 3.0
    for y in STK:
        P.append((cyl((X, y, 73.75), 'z', R, 35.5, 64), CHROME))
        rib = [(0, -3.6), (3.9, -3.6), (4.1, -3.3)]                                              # ribbed base sleeve
        for k in range(5):
            z = -2.6 + k * 1.3
            rib += [(4.1, z - 0.35), (3.75, z - 0.15), (3.75, z + 0.15), (4.1, z + 0.35)]
        rib += [(4.1, 3.3), (3.9, 3.6), (0, 3.6)]
        P.append((_zrev(rib, (X, y, 60.0)), SILVER))
        P.append((_zrev([(0, -0.7), (4.3, -0.7), (4.45, -0.4), (4.45, 0.4), (4.3, 0.7), (0, 0.7)], (X, y, 64.3)), CHROME))   # clamp ring
        P.append((cyl((X + 4.2, y, 64.3), 'x', 0.55, 1.4, 6), GREY_D))                         # clamp bolt
        shield = (cyl((X, y, 70.4), 'z', 3.95, 9.6, 64) - cyl((X, y, 70.4), 'z', 3.35, 12.0, 64)) ^ box(X - 0.6, X + 5.0, y - 5.0, y + 5.0, 60.0, 80.0)
        holes = [cyl((X + 3.6, y + dy, z), 'x', 0.42, 2.0, 12) for dy in (-2.0, 0.0, 2.0) for z in (67.6, 69.4, 71.2, 73.0)]
        P.append((shield - union(holes), SILVER))
        P += [(cyl((X, y, z), 'z', 4.15, 0.8, 64), GREY_D) for z in (65.8, 75.0)]              # straps
        P += [(cyl((X + 4.1, y + dy, z), 'x', 0.32, 0.6, 6), GREY_D) for z in (65.8, 75.0) for dy in (-1.2, 1.2)]
        P.append((_zrev([(0, -2.6), (4.0, -2.6), (4.25, -2.2), (4.25, 0.0), (3.7, 0.3), (3.7, 2.0), (3.5, 2.3), (0, 2.3)], (X, y, 78.6)), SILVER))   # two-tier collar
        P.append((cyl((X, y, 78.75), 'z', 4.3, 0.5, 64), GREY_D))
        P.append((cyl((X, y, 84.0), 'z', 3.35, 0.9, 64), GREY_L))
        rb = 4.8; zc = 91.5
        pts = [(X, y + rb - rb * np.cos(t), zc + rb * np.sin(t)) for t in np.radians(np.linspace(0, 70, 12))]
        d = np.array([0.0, np.sin(np.radians(70)), np.cos(np.radians(70))])
        pts.append(tuple(np.array(pts[-1]) + d * 2.4))
        bend = [rod(a, b, R, 64) for a, b in zip(pts[:-1], pts[1:])] + [M.sphere(R, 64).translate(p) for p in pts[1:-1]]
        tip = M.cylinder(3.0, R - 0.45, R - 0.45, 48).translate([0, 0, -1.5])
        T = np.eye(4); zax = d; xax = np.array([1.0, 0, 0]); yax = np.cross(zax, xax)
        T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = xax, yax, zax, pts[-1]
        P.append((union(bend) - tip.transform(T[:3, :4].tolist()), CHROME))
        P.append((M.cylinder(0.4, R - 0.4, R - 0.4, 48).translate([0, 0, -1.7]).transform(T[:3, :4].tolist()), BLACK))
    return P

def thigh_panel():
    """Side A: the low side panel behind the step box: angled silver block, dark-green panel with yellow slashes."""
    P = []
    P.append((rhull([(x, y, z) for x in (34.0, 44.0) for y, z in ((108.4, 13.0), (108.4, 31.0), (114.0, 32.0), (119.0, 32.0),
                                                                     (119.0, 12.0), (112.0, 11.5))], 0.9), SILVER))
    P.append((rhull([(x, y, z) for x in (43.6, 44.6) for y, z in ((110.0, 20.0), (110.0, 30.0), (114.6, 30.6), (117.8, 30.6),
                                                                     (117.8, 20.0))], 0.3), GREY_L))   # raised face on the block
    pan = grooves(rbox(30.0, 44.0, 119.4, 141.0, 11.0, 31.0, 1.0), [slot((44.0, 119.6, 15.4), (44.0, 140.8, 15.4), XA, 0.45, 0.5),
                                                                    slot((44.0, 137.0, 15.4), (44.0, 137.0, 30.8), XA, 0.45, 0.5)])
    P.append((pan, GREEN))
    for y in (126.0, 131.5):                                                                  # yellow //
        P.append((rhull([(x, yy, z) for x in (43.7, 44.5) for yy, z in ((y, 16.4), (y + 3.0, 16.4), (y + 8.0, 29.6), (y + 5.0, 29.6))], 0.25), YEL))
    P.append((rbox(43.6, 44.4, 119.8, 140.6, 31.0, 32.0, 0.3), GREY_L))
    P.append((bolts('x', 44.0, [(121.2, 29.2), (139.2, 29.2), (121.2, 13.2), (139.2, 13.2), (134.6, 29.2)], r=0.4, h=0.6), GREY_D))
    P.append((rbox(30.0, 34.0, 119.4, 141.0, 31.0, 40.0, 0.7), DARK))                        # up to the stack boxes
    tank = [(0.0, -9.6), (3.2, -9.6), (3.9, -9.0), (4.0, -8.0), (4.0, 8.0), (3.9, 9.0), (3.2, 9.6), (0.0, 9.6)]
    P.append((revolve_x(tank, (0, 0, 0), 40).rotate([0, 0, 90]).translate([37.2, 129.8, 36.4]), GREY))   # air tank
    P += [(cyl((37.2, y, 36.4), 'y', 4.25, 1.1, 40), GREY_D) for y in (123.6, 136.0)]      # straps
    P += [(rbox(36.4, 38.0, y - 0.5, y + 0.5, 31.8, 33.4, 0.2), GREY_D) for y in (123.6, 136.0)]
    P.append((cyl((37.2, 119.6, 36.4), 'y', 1.0, 1.2, 16), SILVER))                          # end valve
    P.append((rbox(0.3, 30.0, CAB_Y1 + 0.5, 135.4, 11.0, 14.0, 0.7), GREY_D))                # under the chassis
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
    frame = rbox(0.3, 30.0, RB_Y0, RB_Y1, 14.0, 36.2, 1.0)
    frame = frame - cyl((15.0, HIP[0], HIP[1]), 'x', HIP_R + PIN_C, 32.0, 96)                  # clear of the hip lugs and knuckle
    shell_frame = frame                                                                         # the thigh shell's share (solid: same part as the beam)
    frame = frame - box(5.6, 18.4, RB_Y0 - 1.0, 147.4, 13.0, 20.4)                             # slot for the thigh neck
    frame = frame - box(*THIGH_SLEEVE)                                                          # hollow the thigh slides in
    x0, x1, y0, y1, z0, z1 = ANKLE_TONGUE
    frame = frame - box(x0 - SC, x1 + SC, y0 - SC, FOOT_CUT, z0 - SC, z1 + SC)               # ankle pocket the foot's tongue slides in
    frame = frame - union([M.sphere(0.95, 20).translate([15.0, y, z1 + SC]) for y in (y0 + 4.0, y0 + 4.0 + ANKLE_SLIDE)])   # its detents
    ky, kz = KNEE_PIN
    frame = frame - cyl((15.0, ky, kz), 'x', 2.2 + 0.4, 24.4, 64)                               # channel for the knee cap's knuckle
    P.append((frame, DARK))                                                                     # lower frame inside the wheels
    i_frame = len(P) - 1
    P += [(rbox(xa, xb, ky - 2.2, ky + 2.2, kz - 2.3, 14.6, 0.5) -
           union([M.sphere(0.8, 20).translate([26.95, ky + d, kz]) for d in (1.8, -1.8)]), GREY_D)
          for xa, xb in ((0.6, 2.8), (27.2, 29.6))]                                               # knee hinge lugs (detents: down, up)
    P.append((cyl((15.1, ky, kz), 'x', 1.0, 28.6, 32), SILVER))                                  # knee pin
    for wy in AXLES[1:]:
        P += axle(wy, 28.6)
    # shin front (robot mode): the truck's underside of the lower frame, hidden in truck mode
    zs = lambda x: 13.4 - (min(abs(x - 15.0), 13.0) - 5.5) * 2.2 / 7.5 if abs(x - 15.0) > 5.5 else 11.2   # faceted shin front surface
    shin = rhull([(x, y, 14.2) for x in (2.0, 28.0) for y in (166.0, 230.0)] +
                 [(x, y, zs(x)) for x in (2.0, 9.5, 20.5, 28.0) for y in (167.6, 228.4)], 0.5)
    P.append((grooves(shin, [slot((2.0, 198.0, 13.4), (9.5, 198.0, 11.2), (0, 0, -1), 0.4, 0.4),
                             slot((20.5, 198.0, 11.2), (28.0, 198.0, 13.4), (0, 0, -1), 0.4, 0.4)]), GREEN))   # shin plate, faceted
    strip = rhull([(x, y, z) for x in (10.0, 20.0) for y, z in ((170.0, 11.6), (171.0, 10.4), (223.0, 10.4), (224.0, 11.6))], 0.3)
    lights = [(11.4, 14.6), (15.4, 18.6)]
    strip = strip - union([rbox(a, b, 173.6, 179.4, 9.8, 10.9, 0.3) for a, b in lights])
    P.append((strip, GREY_L))
    for a, b in lights:                                                                       # amber shin lights under the knee
        P.append((rbox(a + 0.25, b - 0.25, 173.85, 179.15, 10.4, 10.95, 0.2), AMB))
        P.append((rbox(a + 0.9, b - 0.9, 175.4, 177.6, 10.3, 10.6, 0.15), LAMP_W))
    for x0, x1 in ((3.4, 8.8), (21.2, 26.6)):                                                  # yellow chevrons, on the facets
        for y in (180.0, 188.0):
            pts = [(x0, y), (x1, y), (x1, y + 3.0), (x0, y + 3.0), ((x0 + x1) / 2, y + 5.0)]
            P.append((rhull([(x, yy, zs(x) + dz) for x, yy in pts for dz in (-0.7, 0.4)], 0.2), YEL))
    P.append((bolts('z', 12.85, [(4.0, 170.0), (26.0, 170.0), (4.0, 226.0), (26.0, 226.0)], s=-1, r=0.4, h=0.6), GREY_D))
    for wy in AXLES[1:]:
        P.append((arch('x', 31.0, 47.4, wy, WR, ARCH_R - 1.2, ARCH_R + 0.05, deg0=24, deg1=156, n=32, k=0.3) - box(30.0, 48.0, RB_Y1, 260.0, 0.0, 70.0), BLACK))
        RB = [(wy - 26.0, 36.2), (wy - 19.0, 47.0), (wy + 19.0, 47.0), (wy + 26.0, 36.2)]
        P.append((band(45.4, 48.4, RB, 3.6, (wy, WR)) - cyl((40.0, wy, WR), 'x', WR + 1.2, 30.0, 128), GREEN_D))
        P.append((bolts('x', 48.4, [(wy - 21.2, 40.4), (wy - 8.0, 45.2), (wy + 8.0, 45.2), (wy + 21.2, 40.4)], r=0.38, h=0.55), GREY_D))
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
    P.append((rbox(46.9, 47.8, 220.4, 226.6, 46.8, 50.0, 0.35), BLACK))                      # amber side marker in a bezel
    P.append((rbox(47.4, 48.2, 221.0, 226.0, 47.3, 49.5, 0.3), AMB))
    P.append((rbox(47.0, 47.6, 209.0, 217.0, 46.6, 50.2, 0.3), BLACK))                       # louvred vent on the rear plate
    P += [(rhull([(x, y, z) for x in (47.1, 47.9) for y in (209.6, 216.4) for z in (zz, zz + 0.55)] +
                 [(47.1, y, zz + 1.0) for y in (209.6, 216.4)], 0.15), GREY_D) for zz in (46.9, 48.0, 49.1)]
    P += [(rbox(47.3, 48.0, 149.2, 155.6, z, z + 0.6, 0.15), GREY_D) for z in (47.3, 48.6)]
    P.append((rnd(px(45.8, 47.4, [(185.0, 45.2), (201.0, 45.2), (197.4, 38.6), (189.6, 38.6)], k=0.4), 0.4), BLACK))   # bracket between the wheels
    P.append((rnd(px(47.2, 47.9, [(190.4, 44.4), (196.6, 44.4), (195.4, 40.4), (191.6, 40.4)], k=0.2), 0.2), GREY_D))
    P.append((rhull([(x, y, z) for x in (40.0, 46.2) for y, z in ((141.0, 37.0), (149.0, 37.0), (149.0, 33.2), (144.0, 32.8))], 0.6), GREEN))   # lower front plate
    P.append((rhull([(x, y, z) for x in (47.5, 48.1) for y, z in ((176.0, 46.4), (186.0, 46.4), (186.0, 49.4), (176.0, 51.0))], 0.2), YEL))   # yellow Z stripe
    P.append((rhull([(x, y, z) for x in (47.5, 48.1) for y, z in ((161.0, 49.4), (176.0, 49.4), (176.0, 51.0), (161.0, 51.0))], 0.2), YEL))
    P.append((bolts('x', 47.2, [(148.0, 41.5), (148.0, 50.0), (157.0, 50.0), (162.0, 47.0), (190.0, 50.0), (190.0, 47.0),
                                (196.5, 47.0), (196.5, 50.0), (229.5, 50.0), (229.5, 47.0)], r=0.4, h=0.6), GREY_D))
    P.append((rhull([(x, y, z) for x in (3.0, 36.0) for y, z in ((147.0, 60.5), (152.0, 67.0), (217.0, 67.0), (221.0, 60.5))], 1.2), BLACK))   # raised top rack
    P += [(rbox(5.0, 34.0, y, y + 1.6, 66.6, 68.2, 0.4), GREY_D) for y in (158.0, 172.0, 186.0, 200.0)]
    P.append((rbox(8.0, 30.0, 162.0, 210.0, 66.8, 67.6, 0.3), DARK))
    P.append((rod((34.6, 154.0, 69.2), (34.6, 214.0, 69.2), 0.55, 24), SILVER))                # rack rail on posts
    P += [(rod((34.6, y, 66.4), (34.6, y, 69.2), 0.45, 24), SILVER) for y in (156.0, 176.0, 196.0, 212.0)]
    P += [(M.sphere(0.6, 20).translate([34.6, y, 69.2]), SILVER) for y in (154.0, 214.0)]
    P.append((rbox(3.0, 20.0, 206.0, 218.0, 66.0, 70.6, 0.8), BLACK))                        # rack box at the rear
    P.append((rbox(4.6, 18.4, 217.4, 218.6, 67.2, 69.6, 0.3), GREY_D))
    P.append((rbox(22.0, 34.0, 150.0, 158.0, 66.0, 69.4, 0.7), DARK))                        # rack box at the front
    P.append((rbox(23.0, 33.0, 149.4, 150.4, 66.8, 68.6, 0.25), GREY_L))
    for y in (166.0, 194.0):                                                                  # tie-down loops
        P.append((arch('y', y - 0.6, y + 0.6, 36.4, 62.6, 1.0, 1.8, deg0=-90, deg1=90, n=8, k=0.2), SILVER))
    P += [(rbox(36.5, 43.0, y0, y0 + 15.0, 60.2, 62.6, 0.6), GREY_L) for y0 in (150.0, 197.0)]   # light grey plates
    P.append((rhull([(x, y, z) for x in (33.0, 46.5) for y, z in ((221.0, 61.0), (221.0, 64.5), (231.0, 64.5), (RB_Y1, 61.5), (RB_Y1, 54.0),
                                                                     (231.0, 52.0))] + [(46.5, 222.0, 52.0)], 0.8), YEL))   # yellow corner cap
    P.append((rbox(36.0, 41.0, 223.0, 228.0, 64.0, 65.0, 0.3), AMB))                         # small lamp on the cap
    P.append((rhull([(x, y, z) for x in (40.0, 46.6) for y, z in ((RB_Y0 + 5.0, 59.0), (RB_Y0 + 14.0, 61.4), (RB_Y0 + 14.0, 63.0), (RB_Y0 + 6.0, 61.4))], 0.4), YEL))
    # subdivide 1: the front (y < TS_Y1) becomes the thigh shell, hollow at the bottom where the shin's core sits
    front_ = box(-1.0, 60.0, RB_Y0 - 5.0, TS_Y1, -5.0, 80.0)
    cavity = box(CORE[0] - SC, CORE[1] + SC, CORE[2] - SC, CORE[3] + 1.0, CORE[4] - SC, CORE[5] + SC)
    rest_ = box(-1.0, 60.0, RB_Y0 - 5.0, TS_Y1 + SC, -5.0, 80.0)
    core = box(*CORE)
    # subdivide 2: the inner block below FOOT_CUT (between the wheels) becomes the top of the foot
    inner = box(-1.0, 31.0, FOOT_CUT, 260.0, -5.0, 80.0)
    keep = union([box(-1.0, 31.0 + SC, FOOT_CUT - SC, 260.0, -5.0, 80.0), box(-1.0, 60.0, RB_Y1 - 0.5, 260.0, -5.0, 80.0)])
    mags = [(205.0, 45.0), (205.0, 24.0), (228.0, 45.0), (228.0, 24.0)]                         # truck: the leg halves snap together
    pockets = union([cyl((0.3 + MAG_D / 2 - 0.5, y, z), 'x', MAG_R, MAG_D + 1.0, 48) for y, z in mags])
    shin, foot, shell = [], [], []
    for i, (q, c) in enumerate(P):
        q = q - pockets
        if i == i_frame: shell_frame = shell_frame - pockets
        if i == i_frame:
            t, c_t = (shell_frame ^ front_) - cavity, GREY                                      # the shell's front face (robot) is grey
        else:
            t, c_t = (q ^ front_) - cavity, c
        q = q - box(*THIGH_SLEEVE) - union([M.sphere(0.95, 20).translate([26.5, y, THIGH_SLEEVE[5]]) for y in (150.0, 180.0)])
        t = M()
        a, b = q - keep, q ^ inner
        if t.volume() > 1e-3: shell.append((t, c_t))
        if a.volume() > 1e-3: shin.append((a, c))
        if b.volume() > 1e-3: foot.append((b, c))
    for y, z in mags:                                                                         # the magnets, pressed in after printing
        (foot if y > FOOT_CUT else shin).append((cyl((0.4 + MAG_D / 2, y, z), 'x', 3.0, MAG_D - 0.2, 48), SILVER))
    return shin, foot, shell

THIGH_BLOCK = (1.9, 28.0, 146.6, 192.0, 17.0, 54.0)            # the thigh (box) that slides out of the hollow shin
THIGH_SLEEVE = (1.6, 28.3, RB_Y0 - 1.0, 192.3, 16.7, 54.3)
FLAP_SLIDE = 5.0
FRONT_SLIDE = 5.0                       # the thigh's front plate pops forward this far
FLAP_TONGUE = (12.0, 24.0, 157.0, 166.0, 31.0, 38.0)          # the thigh armour's tongue (box), housed in the thigh      # the hollow in the shin (0.3 mm clearance)

def thigh():
    """Side A grey thigh: the hip knuckle on the waist's pin, a neck, and a boxed beam that hides in the shin's sleeve in
    truck mode and is pulled out THIGH_SLIDE mm in robot mode; detent bumps on top click into the sleeve's dimples."""
    P = []
    kn = cyl((12.0, HIP[0], HIP[1]), 'x', HIP_R, 12.0, 96) - cyl((12.0, HIP[0], HIP[1]), 'x', PIN_R + PIN_C, 14.0, 64)
    P.append((kn, GREY))
    P += [(M.sphere(0.55, 16).translate([x, HIP[0], HIP[1] + HIP_DET]), GREY_D) for x in (6.0, 18.0)]   # hip and stance detent bumps
    P.append((rbox(6.6, 17.4, HIP[0] + 2.9, 147.0, 14.6, 20.0, 0.5), GREY))                     # neck, clear of the pin
    x0, x1, y0, y1, z0, z1 = THIGH_BLOCK
    blk = rbox(x0, x1, y0, y1, z0, z1, 1.0)
    zm = (z0 + z1) / 2
    blk = grooves(blk, [slot((x0, y0 + 1, zm), (x0, y1 - 1, zm), (-1, 0, 0), 0.45, 0.45),
                        slot((x1, 171.0, zm), (x1, y1 - 1, zm), (1, 0, 0), 0.45, 0.45),
                        slot((x0, 168.0, z0), (x1, 168.0, z0), (0, 0, -1), 0.45, 0.45),
                        slot((x0, 168.0, z1), (x1, 168.0, z1), (0, 0, 1), 0.45, 0.45),
                        slot((x0, 168.0, z0), (x0, 168.0, z1), (-1, 0, 0), 0.45, 0.45)])
    blk = blk - box(4.7, 22.5, 147.7, 164.3, z0 - 1.0, z0 + 5.0)                                 # recess for the front block
    blk = blk - box(9.7, 18.3, 148.7, 155.3, z0, z0 + 13.3)                                      # its tongue pocket
    blk = blk - union([M.sphere(0.95, 20).translate([18.3, 152.0, z]) for z in (z0 + 10.0, z0 + 10.0 - FRONT_SLIDE)])
    tx0, tx1, ty0, ty1, tz0, tz1 = FLAP_TONGUE
    blk = blk - box(tx0 - SC, x1 + 1.0, ty0 - SC, ty1 + SC, tz0 - SC, tz1 + SC)                   # side armour's tongue pocket
    blk = blk - box(x1 - 5.0, x1 + 1.0, 147.7, 170.3, 20.3, 51.3)                                # recess for the side armour block
    blk = blk - union([M.sphere(0.95, 20).translate([x, (ty0 + ty1) / 2, tz1 + SC]) for x in (15.0, 15.0 + FLAP_SLIDE)])
    blk = blk - rbox(6.0, 24.0, 149.0, 167.0, z1 - 1.2, z1 + 1.0, 0.4)                           # vent recess in the back (robot)
    P.append((blk, GREY_L))                                                                      # thigh
    P.append((rbox(6.4, 23.6, 149.4, 166.6, z1 - 1.3, z1 - 0.9, 0.2), DARK))                     # vent floor and slats
    P += [(rbox(7.2, 22.8, y, y + 1.3, z1 - 1.1, z1 - 0.35, 0.25), GREY_D) for y in (151.0, 155.0, 159.0, 163.0)]
    P += [(M.sphere(0.55, 16).translate([26.5, y, z1 - 0.15]), GREY_D) for y in (150.0, 180.0)]   # detent bumps
    return P

def thigh_armour():
    """Side A thigh armour: a grey plate in a recess in the thigh's outer face, on a tongue housed in the thigh. In robot
    mode it slides FLAP_SLIDE mm outwards and sits flush on the thigh's outer face, so the thigh reads wider."""
    tx0, tx1, ty0, ty1, tz0, tz1 = FLAP_TONGUE
    x1 = THIGH_BLOCK[1]
    outline = [(148.0, 23.4), (151.0, 20.6), (170.0, 20.6), (170.0, 51.0), (151.0, 51.0), (148.0, 48.2)]
    plate = rhull([(x, y, z) for x in (x1 - 4.7, x1 - 1.0) for y, z in outline] +
                  [(x1 - 0.3, y, z) for y, z in [(149.4, 24.0), (151.6, 21.8), (168.8, 21.8), (168.8, 49.8), (151.6, 49.8), (149.4, 47.6)]], 0.5)
    plate = grooves(plate, [slot((x1 - 0.3, 159.5, 20.6), (x1 - 0.3, 159.5, 51.0), XA, 0.4, 0.4),
                            slot((x1 - 0.3, 148.0, 36.0), (x1 - 0.3, 170.0, 36.0), XA, 0.4, 0.4)])
    plate = plate - rbox(x1 - 1.2, x1 + 1.0, 162.0, 167.0, 43.0, 48.0, 0.3)                      # lamp pocket
    P = [(plate, GREY), (rbox(tx0, tx1, ty0, ty1, tz0, tz1, 0.5), GREY_D),
         (M.sphere(0.55, 16).translate([15.0, (ty0 + ty1) / 2, tz1 - 0.15]), GREY_D),
         (rbox(x1 - 1.4, x1 - 0.5, 162.3, 166.7, 43.3, 47.7, 0.2), AMB)]
    return P

def thigh_front():
    """Side A thigh front plate: sits in a recess in the thigh's front (truck underside) on a tongue; in robot mode it
    slides FRONT_SLIDE mm forward and lands flush on the thigh's front."""
    z0 = THIGH_BLOCK[4]
    plate = rhull([(x, y, z) for x in (5.0, 22.2) for y, z in ((148.0, z0 + 1.0), (149.0, z0 + 0.3), (163.0, z0 + 0.3), (164.0, z0 + 1.0))] +
                  [(x, y, z0 + 4.7) for x in (5.0, 22.2) for y in (148.0, 164.0)], 0.5)
    plate = grooves(plate, [slot((13.6, 148.0, z0 + 0.3), (13.6, 164.0, z0 + 0.3), (0, 0, -1), 0.4, 0.4),
                            slot((5.0, 156.0, z0 + 0.3), (22.2, 156.0, z0 + 0.3), (0, 0, -1), 0.4, 0.4),
                            slot((5.0, 156.0, z0 + 0.3), (5.0, 156.0, z0 + 4.7), (-1, 0, 0), 0.4, 0.4),
                            slot((22.2, 156.0, z0 + 0.3), (22.2, 156.0, z0 + 4.7), (1, 0, 0), 0.4, 0.4)])
    return [(plate, GREY), (rbox(10.0, 18.0, 149.0, 155.0, z0 + 4.0, z0 + 13.0, 0.4), GREY_D),
            (M.sphere(0.55, 16).translate([17.85, 152.0, z0 + 10.0]), GREY_D)]

def knee_cap():
    """Side A knee cap: the grey pad on the shin front's top edge (truck underside), on a pin along X. In robot mode it
    flips 180 degrees up over the knee, so its hidden inner face with the two amber knee lights faces forward."""
    ky, kz = KNEE_PIN
    pad = rhull([(x, y, z) for x in (3.2, 26.8) for y, z in ((ky, 13.6), (ky + 1.2, 11.0), (ky + 12.8, 11.0), (ky + 14.4, 13.6))], 0.5)
    pad = union([pad, cyl((15.0, ky, kz), 'x', 2.2, 23.6, 64)]) - cyl((15.0, ky, kz), 'x', 1.0 + 0.35, 26.0, 32)
    pad = grooves(pad, [slot((3.2, ky + 7.0, 11.0), (26.8, ky + 7.0, 11.0), (0, 0, -1), 0.4, 0.4)])
    lights = [(5.0, 12.0), (18.0, 25.0)]
    pad = pad - union([rbox(a, b, ky + 5.4, ky + 11.6, 13.0, 14.0, 0.3) for a, b in lights])           # light pockets in the inner face
    P = [(pad, GREY_L), (M.sphere(0.4, 16).translate([26.95, ky + 1.8, kz]), GREY_D)]             # detent bump
    for a, b in lights:
        P.append((rbox(a + 0.25, b - 0.25, ky + 5.65, ky + 11.35, 13.05, 13.45, 0.2), AMB))
        P.append((rbox(a + 1.2, b - 1.2, ky + 7.4, ky + 9.6, 12.9, 13.5, 0.15), LAMP_W))
    return P

def rear_wheel(k):
    return wheel_on_axle(AXLES[k])

def tail():
    """Side A half of the rear face: green panel; black centre recess with the three-bar yellow light and a vent above
    it; green blocks; the upper lamp block in a yellow C-bracket; red tail lamp standing out in a black bezel; black
    bumper with a D-ring shackle and the centre hitch plate."""
    P = []
    y0, y1 = FOOT_Y0, RB_Y1 + 5.0
    panel = rbox(0.3, 44.0, y0, y1, 24.3, 61.0, 0.9)
    x0, x1, ya, yb, z0, z1 = TOE_TONGUE
    panel = panel - box(x0 - SC, x1 + SC, ya - SC, yb + SC, 20.0, z1 + SC)                       # pocket the toe's tongue slides in
    panel = panel - union([M.sphere(0.95, 20).translate([x1 + SC, (ya + yb) / 2, z]) for z in (z1 - 3.0, z1 - 3.0 - TOE_SLIDE)])
    x0, x1, ya, yb, z0, z1 = ANKLE_TONGUE
    tongue = rbox(x0, x1, ya, yb, z0, z1, 0.6)                                                    # ankle tongue, sliding in the shin frame
    P.append((tongue, GREY_D))
    P += [(M.sphere(0.55, 16).translate([15.0, ya + 4.0, z1 - 0.15]), GREY_D)]                           # its detent bump
    T = []                                                                                        # the toe: bumper, toe lights, shackle
    x0, x1, ya, yb, z0, z1 = TOE_TONGUE
    T.append((rbox(x0, x1, ya, yb, z0, z1, 0.5), BLACK))
    T.append((M.sphere(0.55, 16).translate([x1 - 0.15, (ya + yb) / 2, z1 - 3.0]), GREY_D))
    P.append((grooves(panel, [slot((15.0, y1, 61.0), (15.0, y1, 33.0), (0, 1, 0), 0.5, 0.5),
                                                                  slot((0.3, y1, 33.8), (44.0, y1, 33.8), (0, 1, 0), 0.5, 0.5)]), GREEN))
    P.append((cut(rbox(0.3, 15.0, y1 - 0.4, y1 + 1.0, 35.5, 52.5, 0.6), box(0.0, 13.4, y1 + 0.4, y1 + 2.0, 37.0, 51.0)), BLACK))   # centre recess
    for z in (38.4, 42.8, 47.2):                                                              # light bar
        P.append((rhull([(x, y, zz) for x in (0.3, 12.4) for y in (y1, y1 + 0.9) for zz in (z, z + 2.6)] +
                        [(x, y1 + 1.3, zz) for x in (0.3, 11.8) for zz in (z + 0.5, z + 2.1)], 0.3), YEL))
        P.append((rbox(0.3, 10.6, y1 + 1.0, y1 + 1.6, z + 0.85, z + 1.75, 0.25), LAMP_W))
    P.append((rbox(0.3, 13.0, y1 - 0.4, y1 + 0.6, 53.6, 60.0, 0.4), BLACK))                  # upper vent
    P += [(rbox(0.3, 12.0, y1 + 0.2, y1 + 0.9, z, z + 0.8, 0.2), GREY_D) for z in (54.6, 56.3, 58.0)]
    P.append((rnd(py(y1 - 0.5, y1 + 3.0, [(15.0, 34.5), (24.0, 34.5), (24.0, 60.0), (15.0, 60.0)], k=1.3), 0.8), GREEN))   # chamfered green block
    P.append((grooves(rbox(16.6, 22.4, y1 + 2.3, y1 + 2.95, 39.0, 55.6, 0.3), [slot((16.6, y1 + 3.5, 47.3), (22.4, y1 + 3.5, 47.3), (0, 1, 0), 0.35, 0.35)]), GREEN_D))
    P.append((bolts('y', y1 + 2.4, [(17.0, 36.8), (22.0, 36.8), (17.0, 57.8), (22.0, 57.8)], r=0.4, h=0.6), GREY_D))
    P.append((rnd(py(y1 - 0.5, y1 + 1.6, [(24.0, 37.0), (37.0, 37.0), (37.0, 55.5), (24.0, 55.5)], k=0.9), 0.6), GREEN))   # lamp block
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
    P.append((rbox(25.0, 36.6, y1 + 2.4, y1 + 2.98, 31.4, 32.6, 0.25), LAMP_RW))
    P.append((rbox(0.3, 19.6, y1 - 0.5, y1 + 0.8, 24.3, 34.6, 0.4), BLACK))                  # lower frame
    P, F = T, P                                                                                   # the rest is the toe
    y0 = RB_Y1
    P.append((cut(rbox(0.3, 38.0, y0 + 1.3, y1 + 3.0, 12.0, 23.9, 1.3), cyl((WX, AXLES[2], WR), 'x', WR + 1.0, 20.0, 96)), BLACK))   # bumper
    P += mud_flap(32.6, 46.2, y0 + 3.2, 3.0, 12.6)                                              # mud flap behind the last wheel
    P.append((rnd(px(38.6, 45.6, [(y0 + 3.0, 12.0), (y0 + 3.0, 24.0), (y0 + 4.6, 24.0), (y0 + 4.6, 12.0)], k=0.4), 0.4), SILVER))   # flap hanger
    P.append((bolts('y', y0 + 4.6, [(40.2, 22.6), (44.0, 22.6), (40.2, 14.6), (44.0, 14.6)], r=0.35, h=0.5), GREY_D))
    P += [(rbox(x0, x0 + 8.0, y1 + 2.4, y1 + 2.98, 12.8, 15.4, 0.25), DARK) for x0 in (2.0, 22.0)]   # step plates
    P.append((bolts('y', y1 + 2.4, [(9.0, 22.4), (24.0, 22.4), (34.0, 22.4), (34.0, 14.0)], r=0.42, h=0.6), GREY_D))
    P.append((rbox(0.3, 6.5, y1 + 2.4, y1 + 2.98, 16.0, 21.0, 0.25), SILVER))                 # hitch plate
    P.append((rbox(0.3, 4.0, y1 + 2.7, y1 + 3.0, 17.4, 19.4, 0.1), BLACK))
    yc = y0 + 4.5                                                                             # shackle under the bumper (sheet rear view)
    P.append((rnd(pz(9.4, 12.4, [(13.2, yc - 2.0), (19.8, yc - 2.0), (19.8, yc + 2.0), (13.2, yc + 2.0)], k=0.5), 0.4), SILVER))
    P += [(rbox(x - 0.9, x + 0.9, yc - 1.1, yc + 1.1, 6.0, 10.0, 0.4), SILVER) for x in (13.9, 19.1)]   # clevis ears
    ring = [(16.5 + 2.9 * np.cos(t), 6.6 + 2.9 * np.sin(t)) for t in np.radians(np.linspace(200, 340, 9))]
    ring = [(13.9, 7.4)] + ring + [(19.1, 7.4)]
    P.append((union([rod((a[0], yc, a[1]), (b[0], yc, b[1]), 0.7, 24) for a, b in zip(ring[:-1], ring[1:])] +
                     [M.sphere(0.7, 24).translate([q[0], yc, q[1]]) for q in ring[1:-1]]), SILVER))   # D-ring
    P.append((cyl((16.5, yc, 7.4), 'x', 0.7, 7.4, 24), GREY_L))                                  # pin
    P += [(cyl((16.5 + s * 3.9, yc, 7.4), 'x', 0.95, 0.6, 6), GREY_D) for s in (1, -1)]
    for y in (y0 + 2.6, y0 + 5.2):                                                             # toe lights (robot mode), bumper underside
        for xa, xb in ((2.4, 12.4), (20.6, 31.0)):
            P.append((rbox(xa, xb, y, y + 1.6, 11.5, 12.4, 0.3), AMB))
            P.append((rbox(xa + 0.8, xb - 0.8, y + 0.4, y + 1.2, 11.2, 11.7, 0.2), LAMP_W))
    F.append((rbox(34.0, 44.0, FOOT_Y0, y1 + 0.4, 57.0, 61.0, 0.7), YEL))                    # yellow top corner
    F.append((rbox(37.0, 41.0, y1 + 0.2, y1 + 0.9, 58.0, 60.2, 0.3), AMB))
    # the heel: the rear face above HEEL_Z slides back on a tongue in the panel below it
    hreg = box(-1.0, 60.0, FOOT_Y0 + 0.5, 260.0, HEEL_Z, 90.0)
    fcut = box(-1.0, 60.0, FOOT_Y0 - 0.1, 260.0, HEEL_Z - SC, 90.0)
    x0, x1, ya, yb, z0, z1 = HEEL_TONGUE
    pocket = union([box(x0 - SC, x1 + SC, ya - SC, yb + SC, z0 - SC, HEEL_Z + 1.0)] +
                   [M.sphere(0.95, 20).translate([(x0 + x1) / 2, yb + SC, z]) for z in (45.0, 45.0 + HEEL_SLIDE)])
    H = [(q ^ hreg, c) for q, c in F]
    F = [((q - fcut - pocket) if c == GREEN else (q - fcut), c) for q, c in F]
    H += [(rbox(x0, x1, ya, yb, z0, z1, 0.5), GREEN_D), (M.sphere(0.55, 16).translate([(x0 + x1) / 2, yb - 0.15, 45.0]), GREY_D)]
    keep = lambda L: [(q, c) for q, c in L if q.volume() > 1e-3]
    return keep(F), P, keep(H)

# ================================================================== assembly
GROUPS = dict(          # truck part -> what it is on the sheet (the robot part each becomes is decided as joints are added)
    chassis='frame and deck behind the cab, under the stacks', cab='cab: windshield, roof with light bar and fairing, doors, mirrors',
    hood='hood: black power bulge and scoop between raised orange shoulders', grille='chrome grille, five bars, badge',
    bumper='bumper centre: bolted silver posts, tow frame, skid plate',
    bend_='silver bumper end with the fog lamp', lamp_='black headlight housing: wedge upper lamp, lower lamp in an orange fascia',
    fender_='orange front fender with the faceted arch flare', fwh_='front wheel', step_='orange step box under the door',
    sbox_='silver stack boxes', stack_='chrome stacks with bent tops', tpan_='low side panel behind the step (silver block, green panel, yellow slashes)',
    thigh_='grey thigh on its hip pin: hidden in the hollow shin in truck mode, slides out in robot mode', rbody_='green armoured rear body half = shin (knee and shin armour on its underside)', rwh1_='first rear wheel', rwh2_='second rear wheel', tail_='rear face half with the lamps = foot (slides out of the shin on its ankle tongue)',
    heel_='top of the rear face half (upper vent, yellow corner) = heel (slides back)', toe_='rear bumper half with the shackle and toe lights = toe (slides forward)', tfront_='grey thigh front plate on a tongue', tarm_='grey thigh armour plate on a tongue inside the thigh', knee_='grey knee cap on its pin (shin front, truck underside)')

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
    shin, fblock, tshell = rear_body()
    m.side('thigh_', 'chassis', soft(thigh()) + soft(tshell), 'leg')
    m.side('rbody_', 'thigh_', soft(shin), 'rear')
    m.side('rwh1_', 'rbody_', rear_wheel(1), 'wheel')
    m.side('rwh2_', 'rbody_', rear_wheel(2), 'wheel')
    clear = cyl((WX, AXLES[2], WR), 'x', WR + 1.0, 20.0, 128)                                   # the last wheel's clearance
    foot, toe, heel = tail()
    m.side('tail_', 'rbody_', [(s - clear, c) for s, c in soft(foot)] + soft(fblock), 'rear')
    m.side('toe_', 'tail_', [(s - clear, c) for s, c in soft(toe)], 'rear')
    m.side('heel_', 'tail_', soft(heel), 'rear')
    m.side('knee_', 'rbody_', soft(knee_cap()), 'leg')
    m.side('tarm_', 'thigh_', soft(thigh_armour()), 'leg')
    m.side('tfront_', 'thigh_', soft(thigh_front()), 'leg')
    # step 2: the legs (robot sheet): hips, thighs, stance
    m.stroke('Legs', 'hips: each leg (the green rear-body half with its two wheels and the rear face) swings down 90 degrees on its hip pin',
             kin.rot_move('thigh_', (12.0, HIP[0], HIP[1]), (1, 0, 0), -90.0))
    m.stroke('Legs', f'thighs: each hollow shin slides {THIGH_SLIDE:.0f} mm down its grey thigh (detents at both ends)',
             kin.slide_move('rbody_', (0, THIGH_SLIDE, 0)))
    m.stroke('Legs', f'thigh armour: each grey thigh plate slides {FLAP_SLIDE:.0f} mm outwards on a tongue inside the thigh', kin.slide_move('tarm_', (FLAP_SLIDE, 0, 0)))
    m.stroke('Legs', f'thigh front: each thigh front plate pops {FRONT_SLIDE:.0f} mm forward on its tongue', kin.slide_move('tfront_', (0, 0, -FRONT_SLIDE)))
    m.stroke('Legs', f'stance: each leg slides {SPREAD:.0f} mm outwards along its hip pin', kin.slide_move('thigh_', (SPREAD, 0, 0)))
    m.stroke('Legs', f'ankles: each foot slides {ANKLE_SLIDE:.0f} mm out of its shin on a grey tongue (detents at both ends)',
             kin.slide_move('tail_', (0, ANKLE_SLIDE, 0)))
    m.stroke('Legs', f'toes: each toe (bumper with the toe lights) slides {TOE_SLIDE:.0f} mm forward out of the foot',
             kin.slide_move('toe_', (0, 0, -TOE_SLIDE)))
    m.stroke('Legs', f'heels: each heel (the top of the rear face) slides {HEEL_SLIDE:.0f} mm back on a tongue (detents at both ends)',
             kin.slide_move('heel_', (0, 0, HEEL_SLIDE)))
    m.stroke('Legs', 'knees: each knee cap flips 180 degrees up over the knee on its pin, showing its amber knee lights',
             kin.rot_move('knee_', (15.0, KNEE_PIN[0], KNEE_PIN[1]), (1, 0, 0), -180.0))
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
