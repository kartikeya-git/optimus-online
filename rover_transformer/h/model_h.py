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
import functools
import itertools
import numpy as np
from manifold3d import CrossSection as CS, JoinType, OpType, Mesh, triangulate
from geom import (M, box, hull, bev, arch, px, py, pz, union, cut, offset_in,
                  CHROME, SILVER, GREY_L, GREY, GREY_D, DARK, BLACK, LAMP_R)
from sculpt import loft
from shape_h import is_convex, rnd, rbox, rhull, soft, slot, grooves, revolve_x, rounded_poly_x, rover_wheel, cyl, rod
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
HIP = (135.0, 35.5)                     # hip pin axis (Y, Z), along X, in the skirt: over the middle of the thigh
HIP_R, PIN_R, PIN_C = 5.6, 2.4, 0.4    # hip knuckle radius, pin radius, print-in-place clearance
LIFT, SETTLE = 29.2, 5.2                  # the torso rises this far on its post before it turns; turned, it drops back this far and its foot sinks into the skirt
POST_Y = 114.0                           # the torso's lift-and-turn post: vertical axis at this Y, X = 0
BLOCK_TOP = 56.0                         # top of the skirt's waist block (hidden in the deck and cab floor in truck mode)
UNLOCK = 1.6                             # the last bit of the stance slide pushes the hip's lock dogs home
SKH = (101.6, 38.0)                      # front skirt hinge (Y, Z), along X, hidden behind its plate
SSH = (27.0, 36.6)                       # side skirt hinge (X, Z), along Y, on its hanger
HANG_BARS = ((105.9, 109.3, 47.0, 53.8), (120.5, 124.3, 46.0, 50.4))   # the hanger's two flat guide bars (Y, Y, Z, Z)
BSH, BFH = (138.2, 54.0), (132.6, 54.4)     # back skirt (Y, Z), along X, stowed in the deck: the hinge of its brackets on the skirt's rear edge, and of its flap on the brackets
BS_TURN, BFLARE = -270.0, 26.0             # the brackets swing up, back and down behind the hips; the flap hangs this far out (deg)
BS_X, BRK_X = (6.3, 31.0), (6.9, 11.3)     # the brackets' part: full width; the arm that carries the torso's back (X)
BED_Z = 53.3                               # floor of the bed in the waist block's top that the back skirt lies in (truck)
LATCH, LATCH_OPEN = (137.4, 47.8), 28.0    # the waist latch's pivot (Y, Z), along X; its lower end pulls this far out (deg) to open it
SIDE_OUT, FLARE, BLADE = 8.8, 12.0, 17.0 # side skirts: slide out, flare (deg), blade slide
CTIP = 11.0                              # the centre plate's green tip slides this far down
STANCE = {'twist': 15, 'abd': 15, 'ank_z': 15, 'arm': 15}   # the robot stands with its legs this far out, toes turned out, soles flat, and its arms a little forward, clear of the knees (deg, one click each): the values these joints have in the final pose
SHP = (63.7, 42.8)                         # shoulder shaft (Y, Z), along X, in the cab side: the shoulder link swings on it
SHT = (56.0, 21.0)                         # the shoulder joint (Y, Z): the front wheel's axle line; the link's tip carries the whole arm here
SH_OUT, SH_LOCK, SH_SWING = 27.2, 2.5, 148.0       # the whole side slides out, pushes back in to lock; swing of the link (deg)
SH_TEL = 12.0                              # and on along the shoulder pin: the shoulder's inner half fills the engine bay in truck mode, so it stands this much further out on the robot
SIDE_W = 4.0                               # the side panel, tank and stack boxes stand this much further out than first drawn: a wider forearm
FLARE_W = 2.0                              # and the wheel arch this much
ELB = (108.2, 29.6)                        # elbow axis (Y, Z), along X
DOOR_X, DOOR_Y = 15.6, 74.7                # the cab side that unfolds: everything outside |x| = 15.6, from the door's front edge back
DOOR_H = (111.0, 44.0)                     # its hinge on the forearm (Y, Z), along X
HOOD_W, HOOD_X, HOOD_END = 17.5, 24.4, 46.4   # the hood splits along the sides of its raised middle: this half width up to Y = 37.9, flaring to HOOD_X at its rear edge. The middle goes with the nose, the outer strips with the fenders
LAMP_AX, LAMP_TURN = (19.8, 4.6), 70.0        # each headlight unit's hinge beside the grille (X, Y), upright; on the robot it folds this far back (deg) along the side of the waist
FIST_OUT, FIST_BACK = 24.2, 4.2            # the fist slides out of the end of the door; once its outer half has folded over, it pushes back in this far to lock
FIST_AX = (29.1, 61.3)                     # the fist's fold (X, Z), along Y: its outer half (ring and little finger) lies on top of the inner half in the door
ROOF_UP, UP_X = 6.0, 1.08                  # the cab above the hood line: this much taller, and this much wider, than first drawn
SPLIT = (59.9, 60.3)                       # the cab splits here: top of the lower cab and the deck, underside of the upper cab (the chest)
CHEST_Y = 85.5                              # the upper cab, with the nose, turns about the vertical axis at this Y
RING = ((27.9, 58.0), (31.4, 56.6), (32.6, 54.1))         # a stepped joint between the two cabs: outside these radii from that axis the lower cab ends lower (radius, Z), and the upper cab and the windows' lips reach down over it
SINK = 3.0                                  # the stored head, its collar, the roof hatch and the fairing lie this much lower than first drawn
NOSE = (57.0, 63.9)                        # the nose's hinge (Y, Z), along X, in the foot of the windshield
FOLD = (29.2, 58.4)                        # the hood's middle folds here (Y, Z), along X, behind its scoops: its front half carries the grille, its rear half is the swing arm that lowers it below the windshield
GRL, GRL_FOLD = (9.2, 57.6), 90.0             # the grille's hinge (Y, Z), along X, under the cap of its chrome shell
PIPE_UP = 27.0                              # stacks: they slide this far up on their rail before they swing in behind the cab
SARM = (31.6, 130.0)                        # the pin (X, Y) of the arm that carries side A's stacks
SPREAD = 6.0                            # how far each leg spreads (stance)
ANKLE_SLIDE, TOE_SLIDE = 15.0, 10.4      # how far each foot slides out of its shin, how far each toe slides forward
# ------------------------------------------------------------------ posable leg joints (robot mode), see GUIDE.md
RATCHET_R = 6.0                         # toothed knuckles (hip, knee): radius
GROOVE_R, GROOVE_C = 0.65, 6.15         # their teeth: axial grooves of this radius, centred this far from the axis
TOOTH_R, TOOTH_C = 0.3, 6.1             # pawl tooth radius and its centre's distance from the axis (0.3 mm seated, 0.2 mm ride-over)
HIP_CLICKS = tuple(range(0, -136, -15)) # hip clicks (deg about +X): 0 truck, -90 robot, -135 = 45 deg forward
PLATE_Y = (141.6, 145.6)                # hip yoke plate over the top of the thigh
TWIST_AX = (15.0, 35.5)                 # thigh twist axis (along Y) at this X, Z
CARRIER_Y0 = 145.9                      # top of the twist carrier (0.3 below the plate)
ABD_PIV = (15.0, 165.3)                 # abduction pin (along Z) at this X, Y
ABD_R = 13.5                            # radius of the thigh's domed top (the carrier's concave bottom is 0.3 bigger)
KNEE_AX = (187.0, 48.0)                 # knee pin (along X) at this Y, Z: at the back of the thigh's bottom face
THIGH_SLIDE = 52.4                      # the shin slides down until its top is 13.4 mm under the knee pin: the knee block shows as the knee
ANK_A = (223.8, 28.0)                   # ankle pin for toe up / down (along X) at this Y, Z (foot frame)
ANK_B = (15.0, 229.2)                   # ankle pin for rolling the foot (along Z) at this X, Y
KEY_ANG = -70.0                         # knee lock key: its angle round the knee axis in the knee block (0 = +Y, towards +Z)
KEY_TRAVEL = 7.0                        # the key slides this far out (along +X) to unlock the knee
KEY_TOOTH_X = (18.4, 25.0)              # where its tooth sits in the knuckle when locked
KNEE_LOCKS = (0, 30, 60, 90)            # knee angles the key can lock at
HIP_LOCKS = (-45, 0, 45)                # hip pose angles the stance dogs lock at (robot mode, legs slid out)
HIP_TEETH = (180.0, 225.0, 270.0)       # dog teeth on the hip knuckle's outer end (angles in the hip yoke)
HIP_SOCKETS = (45.0, 90.0, 135.0, 180.0, 225.0)      # sockets in the waist's outer lug face (135 is the load-bearing one)
FACE_DET = dict(twist=8.8, abd=9.0, ank_x=8.5, ank_z=10.5)   # face detents: bump radius from each axis
TS_Y1 = 164.0                           # the front of the rear body (y < TS_Y1) is the thigh shell, fixed to the hip
CORE = (1.9, 28.1, 147.4, TS_Y1 + 1.0, 17.0, 36.0)   # the shin's core: sits in the thigh shell's hollow bottom in truck mode
HIP_DET = 3.4                           # hip detents: bumps on the knuckle's end faces at this radius from the pin
MAG_R, MAG_D = 3.1, 2.2                 # magnet pockets for 6 x 2 mm disc magnets (press-fit after printing)
HEEL_Z, HEEL_SLIDE = 52.9, 6.0          # the top of the rear face (above HEEL_Z) is the heel; it slides back this far
HEEL_TONGUE = (17.0, 25.0, RB_Y1 + 0.9, RB_Y1 + 3.5, 38.0, 53.8)
FOOT_CUT = 222.0                        # the shin's inner block below this (between the wheels) rides down with the foot
FOOT_Y0 = RB_Y1 - 0.2                   # the rear face starts here (on the foot block; the shin's outer edge is clipped clear)
ANKLE_TONGUE = (6.0, 24.0, 196.0, FOOT_CUT + 0.5, 18.0, 32.0)   # the foot's tongue in the shin frame (box)
TOE_TONGUE = (3.5, 13.5, FOOT_Y0 + 1.3, FOOT_Y0 + 3.6, 22.5, 50.0)   # the toe's tongue in the foot's panel (box)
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
BAY_X = 15.3                                               # the centre bumper: half width of the black bay between the silver posts; each half goes with its bumper end

def bumper_centre():
    """Side A half of the centre bumper: black bay with half of a silver tow frame, under the grille. It goes with the bumper end; the two halves meet in the middle of the frame."""
    P = [(rbox(-BAY_X, BAY_X + 0.6, 4.0, 6.0, 10.0, 21.2, 0.6), BLACK)]
    frame = cut(rnd(bev(-7.0, 7.0, 2.6, 5.0, 10.2, 17.4, k=0.7), 0.6), rbox(-5.0, 5.0, 1.0, 4.4, 12.0, 15.4, 0.6))
    P.append((frame, SILVER))                                                                    # tow frame
    P.append((box(-5.0, 5.0, 3.9, 4.5, 12.0, 15.4), GREY_D))
    P.append((rod((-4.0, 3.7, 13.7), (4.0, 3.7, 13.7), 0.7, 12), SILVER))                       # tow pin
    P += [(rbox(x - 2.2, x + 2.2, 3.6, 4.6, 18.0, 20.2, 0.35), DARK) for x in (-10.4, 10.4)]    # recesses either side
    return keep([(q ^ box(0.15, 30.0, -5.0, 10.0, 5.0, 30.0), c) for q, c in P])

TAB_X, TAB_Z = 16.9, (23.4, 26.0)                           # tabs on the grille's foot: they run into grooves in the skirt, and hold the torso down on it

def bumper_post():
    """Side A's bolted silver post beside the grille's foot."""
    x0, x1 = BAY_X, 20.5
    post = rnd(bev(x0, x1, -1.2, 6.0, 9.0, 27.0, k=1.2), 0.8)
    post = grooves(post, [slot((x0, -1.2, z), (x1, -1.2, z), (0, -1, 0), 0.45, 0.5) for z in (22.0, 13.4)])
    hole = box(x0 - 1.0, TAB_X + 0.4, 1.15, 7.0, TAB_Z[0] - 0.4, TAB_Z[1] + 0.4) + py(-3.0, 8.0, [(-14.8, 21.1), (14.8, 21.1), (16.9, 47.6), (-16.9, 47.6)])                     # clear of the grille's foot and its tab
    P = [(post - hole, SILVER), (rbox(x0 + 1.1, x1 - 1.1, -1.6, -0.6, 15.0, 20.6, 0.4), GREY_L)]
    P.append((bolts('y', -1.2, [(18.9, 24.6), (16.7, 11.2), (19.1, 11.2)], s=-1), GREY_D))
    return P + [(box(17.6, 23.4, 3.2, 5.6, 11.4, 25.4), BLACK)]                                      # runs into the bumper end

def bumper_end():
    """Side A: chunky silver bumper end wrapping the front corner: fog lamp over vent slats in a deep black pocket,
    a round-cornered opening on the side, panel line and bolts."""
    P = []
    poly = [(20.6, 0.0), (38.0, 0.0), (44.0, 7.0), (44.0, 24.0), (40.0, 24.0), (20.6, 10.0)]
    body = rnd(pz(10.0, 26.0, poly, k=1.4), 1.0)
    body = cut(body, rbox(23.5, 37.0, -2.0, 2.8, 12.4, 21.6, 0.9), rbox(42.5, 46.0, 17.0, 22.6, 13.0, 22.0, 0.9))
    body = grooves(body, [slot((20.6, -0.2, 23.0), (38.2, -0.2, 23.0), (0, -1, 0), 0.4, 0.45),
                          slot((38.6, 0.5, 23.0), (44.0, 7.0, 23.0), (0.76, -0.65, 0), 0.4, 0.45),
                          slot((44.0, 7.4, 23.0), (44.0, 23.6, 23.0), XA, 0.4, 0.45)])
    P.append((body, SILVER))
    P.append((box(23.5, 37.0, 2.6, 3.2, 12.4, 21.6), BLACK))
    P.append((rhull([(x, y, z) for x in (25.0, 35.5) for y in (1.2, 2.8) for z in (17.4, 20.4)] +
                    [(x, 0.9, z) for x in (25.8, 34.7) for z in (18.0, 19.8)], 0.5), AMB))     # fog lamp, domed lens
    P.append((rbox(26.8, 33.7, 0.45, 1.2, 18.35, 19.45, 0.25), LAMP_W))
    P += [(rbox(25.0, 35.5, 1.9, 2.8, z, z + 0.9, 0.2), GREY_D) for z in (13.4, 14.9)]
    P.append((box(42.9, 43.4, 17.0, 22.6, 13.0, 22.0), BLACK))
    P += [(rbox(42.6, 43.6, 17.6, 22.0, z, z + 0.8, 0.2), GREY_D) for z in (15.0, 17.2, 19.4)]
    P.append((bolts('y', 0.0, [(22.0, 24.6), (36.0, 24.6), (22.0, 11.4), (36.0, 11.4)], s=-1), GREY_D))
    P.append((bolts('z', 26.0, [(28.0, 4.0), (34.0, 4.0), (40.0, 14.0)]), GREY_D))
    return P

ABS = ((23.4, 13.4, -0.6), (30.4, 14.9, -1.0), (37.4, 16.4, -1.4), (44.4, 17.9, -1.7))      # the four broad plates: lower edge (Z), half width, front face (Y)
FLANK = [(19.2, 51.0), (24.2, 49.6), (26.2, 47.2), (26.2, 42.0), (23.2, 38.8), (19.2, 31.6), (16.9, 30.2), (16.5, 34.6), (18.0, 41.0), (18.8, 46.0)]      # the light grey flank plate beside them (X, Z)

def abs_plate(z0, w, y0, h=5.2, up=2.2, e=4.2):
    """One plate of the grille: a flat middle with a bevelled top edge; its two ends turn up and wrap back."""
    sec = lambda x, dz, dy, k: [(x, y0 + dy + 0.5, z0 + dz), (x, y0 + dy, z0 + dz + 0.6), (x, y0 + dy, z0 + dz + h * k - 1.7), (x, y0 + dy + 1.2, z0 + dz + h * k), (x, 2.4, z0 + dz + h * k), (x, 2.4, z0 + dz)]
    m = rnd(hull([(s * x, y, z) for s in (1, -1) for x, y, z in sec(w - e, 0.0, 0.0, 1.0)]), 0.22)
    end = rnd(hull(sec(w - e - 0.4, 0.0, 0.0, 1.0) + sec(w - 0.9, up * 0.86, 0.45, 0.88) + [(w, y, z) for _, y, z in sec(w, up, 1.7, 0.8)]), 0.22)
    return m + both_solid(end)

def grille():
    """The grille, the robot's abs: four broad silver plates and a short dark one over them, each with turned-up ends that wrap back round the sides, amber rivets, dark gaps; they narrow and step back towards the
    waist. They stand proud of a black core, whose cap sweeps back over the hinge on the hood. A light grey flank plate with an amber slash stands beside them on each side: in the truck they frame the grille."""
    P = []
    outer = [(-14.2, 21.5), (14.2, 21.5), (16.2, 50.6), (13.2, 56.0), (-13.2, 56.0), (-16.2, 50.6)]
    hole = [(-10.2, 24.0), (10.2, 24.0), (13.6, 49.6), (11.3, 53.2), (-11.3, 53.2), (-13.6, 49.6)]
    foot = box(-20.0, 20.0, 3.6, 10.0, 10.0, 36.0)
    cap = rhull([(s * w, y, z) for s in (1, -1) for y, z, w in ((-0.9, 54.0, 12.8), (-0.9, 55.3, 12.8), (0.6, 56.8, 12.8), (3.6, 58.8, 12.6), (5.6, 59.6, 12.4), (5.9, 53.0, 13.2), (0.4, 53.0, 13.2))], 0.4)
    roof_ = rnd(hull([(s * w, y, z) for s in (1, -1) for y, z, w in ((3.0, 58.3, 12.6), (5.6, 59.8, 12.4), (10.4, 59.9, 12.0), (11.3, 59.4, 11.8), (3.0, 57.4, 12.6), (5.0, 59.3, 12.4), (11.3, 59.25, 11.8))]), 0.1) - box(-5.0, 5.0, 10.2, 12.0, 50.0, 70.0) - box(-2.3, 2.3, 7.3, 12.0, 58.4, 70.0)
    lid = union([rbox(s * 7.4 - 2.4, s * 7.4 + 2.4, y, y + 1.0, 50.0, 70.0, 0.2) for s in (1, -1) for y in (1.3,)])                      # a slot each side in the cap (one further back would be a sealed void under the roof plate)
    plates = union([abs_plate(z, w, y) for z, w, y in ABS]); top = abs_plate(51.3, 13.6, -1.2, 2.6, 0.9, 2.6)
    gems = union([rod((s * (w - 6.0), y - 0.35, z + 2.2), (s * (w - 6.0), y + 1.0, z + 2.2), 0.62, 20) for s in (1, -1) for z, w, y in ABS]); mark = union([rbox(-0.18, 0.18, y - 0.12, y + 0.35, z + 1.5, z + 2.9, 0.05) for z, w, y in ABS])
    core = py(1.0, 5.7, outer, k=0.4) - (py(3.6, 9.0, hole)); bars = union([rbox(-w + 2.4, w - 2.4, 0.2, 1.6, z - 1.5, z - 0.5, 0.2) for z, w, y in ABS[1:]])
    lugs_ = both_solid(rbox(12.8, 17.1, 2.7, 5.4, 37.9, 46.9, 0.3)) - py(3.6, 8.0, hole)                                  # the dark joint beside the shell, behind the headlight units' hinges
    tabs = both_solid(rnd(hull([(x, y, z) for x, e_ in ((12.0, 0.0), (TAB_X, 0.5)) for y in (1.5 + e_, 3.6 - e_) for z in (TAB_Z[0] + e_, TAB_Z[1] - e_)]), 0.2))      # tabs of its foot
    pl = lambda q, y0, y1, k=0.0: py(y0, y1, q) if not k else M.hull_points(np.array([(x, y1, z) for x, z in q] + [(x, y0 + k, z) for x, z in q] + [(x, y0, z) for x, z in offset_in(q, k)]))
    F = FLANK; a, b = [F[i] for i in (0, 1, 2, 3, 4, 8, 9)], [F[i] for i in (4, 5, 6, 7, 8)]
    fl = pl(a, -1.3, 0.4, 0.6) + pl(b, -1.5, 0.4, 0.5); sl = [(18.4, 33.6), (19.2, 33.2), (22.0, 38.8), (21.6, 40.4), (20.8, 39.8)]; slash = pl(sl, -1.75, -0.6); sb = pl(offset_in(sl, -0.45), -1.6, -1.0)
    line = pl([(19.0, 45.6), (27.0, 44.4), (27.0, 44.9), (19.0, 46.1)], -2.0, -0.95)
    web = pl([(12.0, 31.0), (17.4, 31.6), (19.2, 32.4), (23.0, 39.4), (25.6, 42.4), (25.6, 46.8), (23.8, 49.2), (19.2, 50.6), (12.0, 53.6)], -0.3, 0.4) + pl([(12.0, 31.0), (16.9, 31.6), (17.4, 40.0), (17.7, 50.6), (12.0, 53.6)], -0.3, 1.3) - py(-3.0, 0.9, outer)
    P += [(both_solid(q) if i > 4 else q, c) for i, (q, c) in enumerate(stacked([(gems, AMB), (mark, BLACK), (plates, SILVER), (top, SILVER), (bars, GREY_D), (slash, AMB), (sb, BLACK), (fl - line, GREY_L), (web, BLACK)]))]
    near = both_solid(box(16.3, 30.0, 0.3, 9.0, 28.0, 35.4) + box(12.0, 16.4, 1.1, 9.0, 28.0, 35.4)); P = [(q - near if i > 4 else q, c) for i, (q, c) in enumerate(P)]; u = union([q for q, _ in P])      # their lower ends stay clear of the waist block
    P += [((core + (cap - lid) + roof_) - foot - u, BLACK), (lugs_ - u - core - cap, BLACK), (tabs, GREY_D)]
    return keep([(q - (foot if c not in (GREY_D,) else M()), c) for q, c in P])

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
    """Centreline height of the hood's crown (its outer strips lie on it): the nose rolls down to the grille, then a gentle rise to the windshield."""
    if y <= 14.0:
        t = (y - 4.0) / 10.0
        return 51.8 + 4.1 * (1 - (1 - t) ** 2)
    return 55.9 + (y - 14.0) * 1.6 / 41.0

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

HOOD_T, HOOD_B = 58.15, 55.0                               # the raised middle: top (just under the fold's plane) and underside
LIP_Y, TNG = 45.0, (15.3, 50.0)                            # the front edge of the windows' lower lips, flush with the hood; between them the raised middle runs on to the windshield as a tongue (half width, rear end)
HOOD_VENTS = (24.6, 29.0, 33.4)                            # its three real vent slots each side (Y)
HX = (0.0, 6.0, 12.0, 18.0, 22.0, 25.0, 28.0, 31.0, 33.0, 34.0)

def hood():
    """The hood's outer strips: crowned orange panels either side of the raised middle, and the cowl ramp up to the windshield. Their trim is on wing_plate()."""
    P = []
    pts = []
    for y in (4.0, 5.0, 6.5, 8.5, 11.0, 14.0, 22.0, 34.0, 46.0, 55.0):
        hw = hood_half(y)
        for xs in HX:
            x = xs * hw / 34.0
            for s in (1, -1):
                pts += [(s * x, y, hood_z(s * x, y)), (s * x, y, 47.0)]
    body = rnd(hull(pts), 1.0)
    P.append((body, ORANGE))
    P.append((rnd(hull([(s * x, y, z) for s in (1, -1) for x, d in ((20.0, 0.0), (26.0, 0.3), (34.0, 1.1), (39.2, 2.3)) for y, z in ((37.2, min(hood_z(min(x, 33.0), 37.2) - 0.2, HOOD_T - d)), (LIP_Y - 0.9, HOOD_T - d), (54.0, HOOD_T - d), (54.0, 53.0), (37.2, 52.0))]), 0.35), ORANGE))      # the cowl ramp, as wide as the windshield, up to its foot
    return P

SCOOP = ((3.4, 9.8), (15.0, 26.6), 1.75)                   # the two scoops on its front half: X, Y, height; the rear half has the matching dark mouths

def hood_mid(rear, c=0.0):
    """One half of the hood's raised middle, front or rear of the fold: an orange block with chamfered sides, a black inlay with louvres, and the
    scoops (front half) or the dark mouths behind them (rear half), into which the scoops fold on the robot."""
    T, B = HOOD_T, HOOD_B; (sx0, sx1), (sy0, sy1), h = SCOOP; fy = FOLD[0]; P = []
    if rear:
        a, b, W, X = fy + 0.25, HOOD_END, HOOD_W, HOOD_X
        body = hull([(s * w, y, z) for s in (1, -1) for y, wd in ((a, W), (37.9, W)) for w, z in ((wd, B), (wd, T - 1.7), (wd - 1.9, T))] + [(0.0, b, B), (0.0, b, T)])
        body = body + hull([(s * w, y, z) for s in (1, -1) for y, wd in ((37.9, W), (b, X)) for w, z in ((wd, B), (wd, T - 1.7), (wd - 1.9, T))])
        body = body + hull([(s * w, y, z) for s in (1, -1) for w, y, z in ((TNG[0], b - 1.5, B), (TNG[0], TNG[1], B), (TNG[0], b - 1.5, T), (TNG[0], TNG[1] - 0.4, T), (TNG[0], TNG[1], T - 0.4))])
    else:
        a, b, W = 6.5, fy - 0.25, HOOD_W
        body = hull([(s * w, y, z) for s in (1, -1) for w, y, z in ((W - 1.2, a, B - 0.6), (W - 1.2, a, T - 3.0), (W - 3.4, a + 0.6, T - 1.2), (W, a + 3.0, B - 0.4), (W, a + 3.4, T - 1.9), (W - 1.9, a + 3.8, T), (W, b, B), (W, b, T - 1.7), (W - 1.9, b, T))])
    inlay = box(-10.8, 10.8, 12.4 if not rear else a, b if not rear else 50.4, T - 1.2, T + 1.0)
    lou = union([slot((-2.6, y, T), (2.6, y, T), (0, -0.35, 1), 0.7, 0.55) for y in ((14.4, 16.6, 18.8, 21.0) if not rear else (34.0, 36.2, 38.4, 40.6, 43.4))])
    side = union([slot((s * 13.2, y0, T), (s * 13.2, y1, T), (0, 0, 1), 0.4, 0.45) for s in (1, -1) for y0, y1 in (((10.8, 25.6),) if not rear else ((32.6, 43.4),))])
    dark = both_solid(hull([(x, y, z) for x, y in ((15.6, 38.4), (30.0, 38.4), (30.0, 50.0), (15.6, 50.0)) for z in (B - 1.0, T + 1.0)])) if rear else M()                     # its two rear corners are black vents: on the robot they stand beside the top of the grille
    sink = box(-13.6, 13.6, 45.8, 60.0, T - 1.7, T + 1.0) if rear else M()
    lv = union([slot((s * x0, y0, T), (s * (x0 + 9.0), y0 + 6.0, T), (0, 0, 1), 0.8, 0.8) for s in (1, -1) for x0, y0 in ((15.0, 37.4), (15.0, 39.6), (15.0, 41.8))])
    floor_ = box(-13.6, 13.6, 45.8, 60.0, T - 3.0, T - 1.0) if rear else M()
    P += [(body - inlay - side - dark - sink - floor_, ORANGE), ((body ^ inlay) - lou - sink - floor_, BLACK)] + ([((body ^ dark) - lv, BLACK), ((body - sink) ^ floor_ - union([rbox(s * 7.4 - 5.4, s * 7.4 + 5.4, y, y + 0.9, T - 2.3, T, 0.15) for s in (1, -1) for y in (46.8, 48.4, 50.0)]), BLACK)] if rear else [])
    lowp = box(-40.0, 40.0, 0.0, 60.0, 40.0, T - 1.75); lowp = lowp + (box(-40.0, 40.0, 44.8, 60.0, 40.0, T + 1.0) - box(-13.4, 13.4, 44.0, 60.0, 40.0, T + 2.0) if rear else M()); P = keep([(q - lowp, c_) for q, c_ in P] + [(union([q for q, _ in P]) ^ lowp, DARK)])                     # dark below its bevel: on the robot these sides show beside the grille
    m = lambda y: 2 * fy - y                                                                  # where a point of the front half comes to lie on the rear half
    for s in (1, -1):
        X = sorted((s * sx0, s * sx1)); hw = (sx1 - sx0) / 2; xm = s * (sx0 + sx1) / 2
        if rear:
            v = union([hull([(xm + k * (hw + 0.35), y, z) for k in (1, -1) for y, z in ((m(sy1) - 0.45, T + 1.0), (m(sy1) - 0.45, 2 * FOLD[1] - T - h - 0.35), (m(sy0) + 0.6, T + 1.0), (m(sy0) + 0.6, T - 0.35))])])
            P = [(q - v, c_) for q, c_ in P]
            P.append((v ^ body ^ union([box(*X, y, y + 0.9, 50.0, 2 * FOLD[1] - T - h * (m(sy0) - y - 0.9) / (sy1 - sy0) - 0.5) for y in (m(sy1) + 1.6, m(sy1) + 4.0, m(sy1) + 6.4)]), GREY_D))
        else:
            sc = hull([(xm + k * w, y, z) for k in (1, -1) for w, y, z in ((hw - 0.6, sy0, T - 0.6), (hw, sy1, T - 0.6), (hw - 0.6, sy0 + 0.3, T + 0.05), (hw, sy1, T + h - 0.8), (hw - 0.8, sy1, T + h))])
            P.append((sc, ORANGE)); P.append((box(xm - hw + 0.9, xm + hw - 0.9, sy1 - 0.4, sy1 + 0.02, T, T + h - 0.7), BLACK))
    return P

def _disc(x0, x1, y, z, r, n=48):
    return cyl(((x0 + x1) / 2, y, z), 'x', r, x1 - x0, n)

def in_grille(p):
    """A grille-part point (or solid) of the truck, moved to where it is on the hood once the grille has folded down on it."""
    T = kin.about((0.0, *GRL), (1, 0, 0), GRL_FOLD)
    return p.transform(T[:3].tolist())

FOLD_R = 1.9                                               # the fold's barrel, a black bar across the hood
FOLD_A, FOLD_B = ((0.0, 3.1), (6.9, 10.1)), ((3.4, 6.6), (10.4, 13.8))     # its knuckles on the hood's front half, on its rear half (X)

def fold_barrel(xs, c=0.0):
    return both_solid(union([cyl(((a + b) / 2, *FOLD), 'x', FOLD_R + c, b - a + 2 * c, 56) + box(a - c, b + c, FOLD[0] - 1.6 - c, FOLD[0] + 1.6 + c, HOOD_B - 0.1 - 3 * c, FOLD[1]) for a, b in [(a - (0.5 if a == 0 else 0.0), b) for a, b in xs]]))

def both_solid(q):
    return q + q.mirror([1, 0, 0])

RIB_Y = 106.5                                              # the rib's rear face (the robot's front) in the truck
FOOT_Z = 27.6                                              # underside of the torso's foot (truck)

def rib_slot():
    """The groove in the underside of the hood's rear half: on the robot the torso's rib stands in it, so the chest can't turn on the torso."""
    return box(-RIB_X - SC, RIB_X + SC, FOLD[0] - 3.0, 43.4, 40.0, 56.95)

NOSE_R, KN_R, ARM_X = 2.3, 3.0, 1.8                       # the nose's hinge: radius of its lugs, of the knuckle between them (flush with the windows' frames), its half width; as narrow as that is the neck of the swing arm between the two windows

def spine():
    """The hood's rear half: the swing arm of the nose. Its knuckle turns on the hinge in front of the windshield; the front half hangs on
    the fold at its other end. Folded up it stands in front of the windshield; swung down it hangs under the chest, astride the torso's rib."""
    y, z = NOSE; X = HOOD_X
    P = hood_mid(True)
    P.append((hull([(s * x, yy, zz) for s in (1, -1) for x, yy in ((HOOD_W - 0.5, FOLD[0] + 0.6), (HOOD_W - 0.5, 37.8), (X - 0.6, HOOD_END - 0.2)) for zz in (HOOD_B, HOOD_B + 0.8)]) ^ union([q for q, _ in P]), DARK))
    w = ARM_X; kn = hull([(x, y + KN_R * np.cos(t), z + KN_R * np.sin(t)) for x in (-w, w) for t in np.linspace(0, 2 * np.pi, 49)[:-1]] + [(x, *q) for x in (-w, w) for q in ((48.0, HOOD_B), (54.6, HOOD_B), (50.2, HOOD_T))])       # a narrow neck up to the hinge, between the two windows
    kn = kn - box(-6.0, 6.0, 40.0, TNG[1] + 0.2, HOOD_T - 0.05, 80.0)                                # clear of the front half, folded on it
    stripe = box(-0.7, 0.7, 40.0, 70.0, 50.0, 70.0) - hull([(x, y + 2.4 * np.cos(t), z + 2.4 * np.sin(t)) for x in (-1.0, 1.0) for t in np.linspace(0, 2 * np.pi, 49)[:-1]] + [(x, *q) for x in (-1.0, 1.0) for q in ((40.0, HOOD_B + 0.8), (54.6, HOOD_B + 0.8), (50.2, HOOD_T - 0.8), (40.0, HOOD_T - 0.8))])      # an orange stripe on the knuckle: the seam between the windows runs on over it
    P.append((kn - stripe, BLACK)); P.append((kn ^ stripe ^ box(-1.0, 1.0, 49.9, 70.0, 50.0, 70.0), ORANGE)); P.append((kn ^ stripe - box(-1.0, 1.0, 49.9, 70.0, 50.0, 70.0), BLACK)); P.append((fold_barrel(FOLD_B), BLACK))
    cut_ = rib_slot() + fold_barrel(FOLD_A, 0.3) + cyl((0.0, y, z), 'x', 1.45 + SC, 30.0, 48) + cyl((0.0, *FOLD), 'x', 0.8 + SC, 40.0, 40)
    cut_ = cut_ + union([M.sphere(0.75, 16).translate([s * ARM_X, y + 1.75 * np.cos(np.radians(a)), z + 1.75 * np.sin(np.radians(a))]) for s in (1, -1) for a in (90.0, -180.0, 0.0)])      # clicks: truck, up, down
    return keep([(q - cut_, c) for q, c in P])

def nose_lugs():
    """The two lugs of the nose's hinge, in the foot of the windshield."""
    y, z = NOSE; P = []; zb = SPLIT[1]
    for s in (1, -1):
        x0, x1 = sorted((s * (ARM_X + 0.3), s * 7.0))
        P.append((hull([(x, y + NOSE_R * np.cos(t), z + NOSE_R * np.sin(t)) for x in (x0, x1) for t in np.linspace(0, 2 * np.pi, 49)[:-1]] + [(x, yy, zz) for x in (x0, x1) for yy, zz in ((55.2, zb), (62.0, zb), (61.4, zb + 1.6))]), BLACK))
        P.append((M.sphere(0.5, 16).translate([s * (ARM_X + 0.3), y, z + 1.75]), BLACK))
    P.append((cyl((0.0, y, z), 'x', 1.45, 13.4, 48), SILVER))
    return P

H3_F, H3_G, H3_R = (5.4, 8.2), (8.5, 11.8), 1.5            # the grille's hinge: knuckles on the hood's front half, lugs on the grille (|X|); their radius

def nose_centre():
    """The front half of the hood's middle. It keeps its attitude while the swing arm lowers it, so on the robot it hangs upright under the chest,
    folded flat against the rear half and hidden behind the grille."""
    y, z = GRL; y1 = FOLD[0] - 0.25
    P = hood_mid(False)
    P.append((box(-HOOD_W + 0.5, HOOD_W - 0.5, 10.0, y1 - 0.4, 53.0, HOOD_B + 0.8) ^ union([q for q, _ in P]), DARK))
    P.append((fold_barrel(FOLD_A), BLACK)); P.append((both_solid(cyl((6.8, *FOLD), 'x', 0.8, 13.6, 40)), SILVER))
    a, b = H3_F
    P.append((both_solid(hull([(x, y + H3_R * np.cos(t), z + H3_R * np.sin(t)) for x in (a, b) for t in np.linspace(0, 2 * np.pi, 41)[:-1]] + [(x, yy, zz) for x in (a, b) for yy, zz in ((12.4, 57.6), (12.4, 55.2), (9.4, 55.2))])), DARK))
    return P

def nose_cuts():
    """Cut from the hood's front half: the grille's lugs as they turn, the fold's other knuckles, and the clicks of the grille's hinge (truck, folded)."""
    y, z = GRL
    c = [both_solid(cyl((sum(H3_G) / 2, y, z), 'x', H3_R + 0.3, H3_G[1] - H3_G[0] + 0.6, 56)), fold_barrel(FOLD_B, 0.3)]
    c.append(both_solid(swept(grille_lug(0.3), GRL, 0.0, GRL_FOLD) ^ box(0.0, 30.0, 0.0, 30.0, 40.0, 70.0)))
    c += [M.sphere(0.6, 16).translate([s * H3_F[1], y + dy, z + dz]) for s in (1, -1) for dy, dz in ((0.0, 1.0), (-1.0, 0.0))]
    c.append(box(-14.0, 14.0, 0.0, 9.35, 50.0, 57.95) - both_solid(cyl((sum(H3_F) / 2, y, z), 'x', H3_R, H3_F[1] - H3_F[0] + 0.01, 56)))          # where the cap of the grille goes as it folds
    return union(c)

def grille_lug(c=0.0):
    """The grille's two hinge lugs (grown by c), under the cap of its shell."""
    y, z = GRL; x0, x1 = H3_G
    return both_solid(hull([(x, yy, zz) for x in (x0 - c, x1 + c) for yy, zz in ((5.0, 55.6 - c), (5.0, 59.0 + c))] + [(x, y + (H3_R + c) * np.cos(t), z + (H3_R + c) * np.sin(t)) for x in (x0 - c, x1 + c) for t in np.linspace(0, 2 * np.pi, 41)[:-1]]))

def knuckle_room():
    """Cut from the grille part: the knuckles of the hood's front half."""
    return both_solid(cyl((sum(H3_F) / 2, *GRL), 'x', H3_R + 0.3, H3_F[1] - H3_F[0] + 0.6, 56))

def swept(solid, point, a0, a1, step=6.0):
    """What a solid sweeps through turning a0..a1 deg about the X axis through (Y, Z) point."""
    return union([solid.transform(kin.about((0.0, *point), (1, 0, 0), a)[:3].tolist()) for a in np.arange(a0, a1 + 0.01, step)])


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
    body = grooves(body, [slot((46.5, 24.6, 39.6), (46.5, 31.0, 39.6), XA), slot((46.5, 84.8, 40.4), (46.5, 88.6, 40.4), XA), slot((40.0, 66.0, 51.4), (40.0, 82.0, 50.4), (0.3, 0, 1))])
    P.append((body, ORANGE))
    P.append((rnd(pz(26.0, 47.0, [(44.0, 14.0), (45.4, 14.6), (46.5, 16.4), (46.5, 24.5), (44.0, 24.5)], k=0.9), 0.7), ORANGE))   # corner face
    P.append((rbox(46.0, 46.8, 15.8, 23.4, 27.4, 37.6, 0.3), ORANGE_D))                      # inset under the marker
    P.append((bolts('x', 46.7, [(17.0, 28.4), (22.4, 28.4), (17.0, 36.6), (22.4, 36.6)], r=0.32, h=0.5), GREY_D))
    P.append((rbox(45.9, 46.9, 16.0, 22.6, 38.8, 42.4, 0.35), BLACK))                       # side marker
    P.append((rbox(46.3, 47.1, 16.6, 22.0, 39.4, 41.8, 0.3), AMB))
    FB = [(27.6, 21.0), (33.2, 41.8), (43.6, 49.0), (68.4, 49.0), (77.0, 42.6), (80.3, 33.5), (80.3, 6.0)]
    clear = cyl((40.0, wy, WR), 'x', WR + 1.2, 30.0, 128)
    P.append((band(43.8, 48.8 + FLARE_W, FB, 5.6, (wy, WR)) - clear, ORANGE))                          # thick angular arch band (sheet)
    P.append((bolts('x', 48.8 + FLARE_W, [(31.8, 27.0), (36.4, 41.8), (48.0, 46.6), (64.0, 46.6), (74.8, 41.6), (78.6, 32.0), (77.6, 9.6)],
                    r=0.42, h=0.6), GREY_D))
    P.append((rbox(46.8, 47.6, 76.6, 79.4, 6.4, 9.0, 0.3), BLACK))                           # rubber foot of the guard
    P.append((arch('x', 30.6, 44.5, wy, WR, ARCH_R - 1.2, ARCH_R + 0.05, deg0=-26, deg1=206, n=48, k=0.3), BLACK))   # liner
    P += axle(wy)
    plate = rnd(px(46.0, 47.3, [(81.6, 11.0), (81.6, 30.0), (84.8, 38.6), (88.6, 38.6), (88.6, 11.0)], k=0.5), 0.5)
    P.append((cut(plate, rbox(46.5, 48.5, 84.0, 86.6, 13.0, 34.6, 0.5)), ORANGE))             # rear plate
    P.append((box(46.4, 46.7, 84.0, 86.6, 13.0, 34.6), BLACK))                               # rear vent
    guard = rnd(px(34.6, 44.4, [(75.0, 6.0), (80.3, 6.0), (80.3, 33.0), (75.0, 33.0)], k=0.6), 0.6)
    P.append((guard - clear, ORANGE))                                                          # mudguard behind the wheel, inside the band
    P += [(rbox(46.5, 47.3, 84.1, 86.5, z, z + 0.6, 0.15), GREY_D) for z in np.arange(14.0, 34.0, 2.2)]
    P.append((bolts('x', 47.3, [(82.7, 12.4), (87.7, 12.4), (85.6, 37.0), (87.7, 37.0)], r=0.38, h=0.55), GREY_D))
    P.append((bolts('x', 46.5, [(27.5, 36.0), (27.5, 30.0), (27.5, 12.0), (76.0, 43.6)]), GREY_D))
    return P

def brow_piece():
    """Side A: the fender's brow over the lamps (it splits: its front goes with the headlight unit)."""
    roll = [(34.0, 0.0), (46.5, 0.0), (46.5, 41.0)] + [(46.5 - 6.0 * (1 - np.cos(t)), 41.0 + 10.6 * np.sin(t))
                                                      for t in np.radians((22, 45, 68, 90))] + [(34.0, 51.6)]
    brow = px(34.0, 46.5, [(3.0, 47.0), (3.0, 48.6), (5.0, 49.9), (24.5, 51.0), (24.5, 47.0)], k=0.8) ^ py(0.0, 30.0, roll) ^ pz(40.0, 60.0, [(33.0, 2.0), (45.2, 12.6), (48.0, 20.0), (48.0, 30.0), (33.0, 30.0)])      # its front corner follows the headlight's face
    return [(rnd(brow, 0.9), ORANGE)]

AXLE_R, COLLAR_R = 2.0, 3.4                 # wheel axle pin and its captive collar

RWX, RWW = 40.0, 12.6                      # the rear wheels (centre X, tyre width): a little slimmer, so the wheel pod's plate fits behind them

def axle(wy, x0=27.0, wx=WX, w=WW):
    """Side A axle pin for the wheel at Y = wy: from the body (x 27) through the wheel's bore to a collar captured in a
    cavity inside the hub. Printed in place with PIN_C clearance all round."""
    xc = wx + w / 2 - 5.0
    return [(cyl(((x0 + xc + 0.5) / 2, wy, WR), 'x', AXLE_R, xc + 0.5 - x0, 64), SILVER), (cyl((xc, wy, WR), 'x', COLLAR_R, 1.0, 64), SILVER)]

def wheel_on_axle(wy, wx=WX, w=WW):
    """The wheel at Y = wy, with the bore and collar cavity for its axle pin."""
    bore = union([cyl((34.0, wy, WR), 'x', AXLE_R + PIN_C, 16.0, 64),
                  cyl((wx + w / 2 - 5.0, wy, WR), 'x', COLLAR_R + PIN_C, 1.0 + 2 * PIN_C, 64)])
    return [(s - bore, c) for s, c in rover_wheel((wx, wy, WR), r=WR, w=w)]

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
    """Cab: filleted lower body, upper body with rounded roof shoulders, crowned roof cap, grooved door outlines with hinges,
    pocketed vent and handle, mirrors, trim, the black fairing with its orange top panel. The roof lamps are in roof_lamps(). The windshield with its frame, sun visor and cowl is a part of its own (pec)."""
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
        P += [(rod((s * 32.9, y, 46.2), (s * 34.3, y, 46.2), 0.45, 10), SILVER) for y in (92.6, 95.8)]
        P += [(cyl((s * 34.3, 74.5, z), 'z', 0.75, 3.2, 14), GREY_D) for z in (38.5, 46.0)]    # hinges
        P += [(cyl((s * 30.3, 74.5, z), 'z', 0.75, 3.2, 14), GREY_D) for z in (61.0, 69.0)]
    P.append((rhull([(x, y, z) for x in (-30.5 + 0.0, -26.0, -16.0, 0.0, 16.0, 26.0, 30.5)
                     for y, z in ((69.0, 74.0), (69.0, 76.2), (72.0, 78.0 - 0.9 * (x / 30.5) ** 2),
                                  (CAB_Y1 + 0.5, 78.0 - 0.9 * (x / 30.5) ** 2), (CAB_Y1 + 0.5, 74.0))], 1.4), ORANGE))   # crowned roof cap
    for s in (1, -1):
        sx = lambda a, b: sorted((s * a, s * b))
        win = [(73.0, 58.0), (79.0, 72.0), (105.0, 72.0), (105.0, 58.0)]
        P.append((rnd(px(*sx(29.6, 30.4), win), 0.3), GLASS_K))                             # side window
        frame = [(71.4, 56.9), (78.2, 73.0), (106.2, 73.0), (106.2, 56.9)]
        P.append((rounded_poly_x(*sx(29.9, 30.9), frame, 1.4) - rounded_poly_x(*sx(29.0, 31.8), win, 0.9), BLACK))   # rubber surround
        P.append((rbox(*sx(34.4, 35.0), 99.6, 104.8, 48.4, 49.6, 0.25), BLACK))             # door top trim
        P.append((rbox(*sx(30.0, 30.9), 72.0, 105.6, 56.6, 58.2, 0.3), BLACK))              # sill
        P.append((rnd(px(*sx(30.0, 30.9), [(107.6, 50.8), (107.6, 73.0), (111.6, 73.0), (111.6, 50.8)], k=0.3), 0.4), ORANGE))   # B-pillar trims
        P.append((rnd(px(*sx(34.0, 34.9), [(107.6, 33.6), (107.6, 50.0), (111.6, 50.0), (111.6, 33.6)], k=0.3), 0.4), ORANGE))
        P.append((rod((s * 29.0, 73.4, 63.0), (s * 34.2, 73.4, 63.0), 0.8, 12), BLACK))      # mirror arms, on the wall behind the windshield
        P.append((rod((s * 29.0, 73.4, 68.0), (s * 34.2, 73.4, 68.4), 0.8, 12), BLACK))
        P.append((rbox(*sx(32.9, 36.0), 72.5, 74.4, 61.4, 71.6, 0.7), BLACK))               # mirror
        P.append((rbox(*sx(33.4, 35.5), 72.35, 72.8, 62.2, 70.8, 0.15), GREY_D))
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
        P.append((rbox(*sx(32.8, 34.6), 56.4, 107.4, 49.0, 50.3, 0.3), BLACK))                    # belt trim along the door shoulder
        P.append((rbox(*sx(33.6, 34.5), 75.6, 105.2, 33.6, 35.4, 0.35), BLACK))                   # kick panel
        P += [(rbox(*sx(34.2, 34.8), y, y + 3.0, 34.0, 35.0, 0.2), GREY_D) for y in (79.0, 88.0, 97.0)]
        P.append((rbox(*sx(29.7, 30.5), 72.0, 107.0, 73.3, 74.0, 0.25), BLACK))                    # rain gutter under the roof edge
    return P

def fairing():
    """The black fairing on the cab's roof with its louvres, orange top panel and roof pods, as first drawn (sunk() puts it in place)."""
    P = []
    fair = hull([(x, y, z) for x in (-25.0, 25.0) for y, z in ((76.0, 77.5), (CAB_Y1, 77.5))] +
                [(x, y, 87.0) for x in (-18.9, 18.9) for y in (100.0, CAB_Y1)] + [(x, 86.0, 84.0) for x in (-21.6, 21.6)] +
                [(x, 93.0, 86.6) for x in (-20.0, 20.0)])
    P.append((rnd(fair, 1.6), BLACK))
    for s in (1, -1):                                                                        # louvres on the fairing sides
        for t in (0.22, 0.36, 0.50, 0.64):
            q = lambda y, dt=0.0, h=0.0: (s * (25.0 - 5.9 * (t + dt) + 0.9 * h), y, 77.5 + 9.5 * (t + dt) + 0.3 * h)
            P.append((rhull([q(y, dt, h) for y in (100.5, 109.5) for dt in (0.0, 0.07) for h in (-0.3, 0.55)], 0.2), GREY))
    P.append((rhull([(x, y, z) for x in (-17.6, 17.6) for y, z in ((93.0, 86.4), (CAB_Y1, 86.4), (CAB_Y1, 88.6), (96.0, 88.6))], 0.8), ORANGE))
    return P

def roof_lamps():
    """The front of the cab's roof (in its final place): an orange brow over the windshield, dark in the middle, and two dark pods with an orange frame round an amber lamp. On the robot they are the
    top of the chest: the deck behind the windows and the pods either side of the head."""
    P = []
    for s in (1, -1):
        X = lambda *v: sorted(s * q for q in v); T = lambda pts, r: rnd(hull([(s * x, y, z) for x, y, z in pts]), r)
        brow = T([(x, y, z) for x in (9.6, 33.0) for y, z in ((65.2, 83.0), (65.2, 85.0), (66.3, 85.8), (72.0, 85.8), (76.0, 84.6), (76.0, 82.0), (68.0, 82.0))] + [(34.6, y, z) for y, z in ((66.4, 83.0), (67.2, 84.6), (72.0, 84.6), (76.0, 83.4), (76.0, 81.6), (68.0, 81.6))], 0.5)
        step = T([(x, y, z) for x, a in ((15.6, 0.0), (30.6, 0.0)) for y, z in ((65.6, 84.6), (66.1, 86.6), (68.4, 86.9), (68.4, 84.6))], 0.4)
        P.append((grooves(brow, [slot((s * 13.4, 63.0, 85.8), (s * 13.4, 76.0, 85.5), (0, 0, 1), 0.4, 0.5)]), ORANGE)); P.append((step, ORANGE))
        c = 23.4; pod = T([(c + k * w, y, z) for k in (1, -1) for w, y, z in ((6.2, 66.6, 84.6), (6.2, 66.6, 88.2), (5.0, 67.0, 91.0), (4.8, 77.0, 91.0), (6.2, 78.5, 88.6), (6.2, 88.0, 86.0), (5.0, 88.0, 88.6))], 0.5)
        tr = lambda a, b, y0, y1, z0, z1: hull([(s * (c + k * w), y, z) for k in (1, -1) for w, z in ((a, z0), (b, z1)) for y in (y0, y1)])
        pit = tr(3.7, 3.1, 60.0, 68.6, 87.2, 89.6); ring = tr(4.7, 3.9, 66.0, 68.0, 86.4, 90.4)
        P.append((pod - ring - pit, GREY_D)); P.append((ring - pit, ORANGE)); P.append((tr(3.8, 3.2, 68.2, 69.4, 87.1, 89.7), BLACK)); P.append((rbox(*X(c - 2.7, c + 2.7), 67.5, 68.6, 87.9, 88.9, 0.25), AMB))
    P += both_sides([(rnd(hull([(x, y, z) for x, y, z in ((12.4, 69.4, 84.4), (17.6, 68.8, 84.4), (17.6, 71.4, 84.4), (12.4, 72.0, 84.4), (12.6, 70.2, 90.2), (14.0, 70.0, 90.4), (17.6, 69.6, 88.6), (17.6, 71.2, 88.6), (14.0, 71.9, 90.4), (12.6, 71.9, 90.2))]), 0.35), DARK)])      # dark wedges between the pods and the head: in the truck they stand in front of the hatch's side seams
    mid = rnd(hull([(s * w, y, z) for s in (1, -1) for w, y, z in ((9.4, 64.8, 83.6), (9.4, 65.2, 84.4), (9.0, 67.0, 84.8), (9.0, 72.0, 84.8), (9.4, 72.0, 82.0), (9.4, 68.0, 82.0))]), 0.4)
    P.append((mid, BLACK)); P += [(rbox(-7.4 + 0.6 * k, 7.4 - 0.6 * k, 65.6 + 2.2 * k, 66.8 + 2.2 * k, 84.0, 85.4, 0.25), GREY_D) for k in range(3)]
    return keep(P)

def cab_grow(P):
    """The cab above the hood line made ROOF_UP mm taller (its windows and windshield stretch, the roof rides up) and UP_X times
    wider: a bigger windshield, which is the robot's chest."""
    z0, z1 = WS0[1], WS1[1]
    def f(v):
        v = np.array(v); x, z = v[:, 0].copy(), v[:, 2].copy()
        up = z >= 49.95
        v[:, 0] = np.where(up & (np.abs(x) <= 31.5), x * UP_X, np.where(up & (z > 51.0), x + np.sign(x) * 1.0, x))
        v[:, 2] = np.where(z <= z0, z, np.where(z <= z1, z0 + (z - z0) * (1 + ROOF_UP / (z1 - z0)), z + ROOF_UP))
        return v
    return [(q.warp_batch(f), c) for q, c in P]

def sunk(P, up=False):
    """Solids or coloured pieces of the stored head, its collar, the roof hatch and the fairing: drawn SINK mm higher than they lie (up: back to that frame)."""
    d = (0.0, 0.0, SINK if up else -SINK)
    return P.translate(d) if isinstance(P, M) else [(q.translate(d), c) for q, c in P]

def chest_boss():
    """The round flanged boss on the lower cab that the upper cab turns on, and the two bumps that click at each end of the turn."""
    z = SPLIT[0] - 0.4
    prof = [(0.0, z), (6.5, z), (6.5, 65.6 - SINK), (9.0, 68.1 - SINK), (9.0, 69.2 - SINK), (0.0, 69.2 - SINK)]
    b = revolve_x([(r, h) for r, h in prof], (0, 0, 0), 96).rotate([0, -90, 0]).translate([0.0, CHEST_Y, 0.0])
    return [(b, GREY), (union([M.sphere(0.65, 20).translate([s * 13.0, CHEST_Y, SPLIT[0] + 0.05]) for s in (1, -1)]), GREY_D)]

def ring_step(up):
    """The stepped joint between the two cabs, a shape of revolution about the turn's axis. up False: what is cut from the lower cab's top outside the radii of RING; up True: the upper cab's skirt that
    reaches down there (in front of the doors), 0.3 mm clear all round."""
    d = 0.3 if up else 0.0; top = SPLIT[1] + (0.1 if up else 5.0)
    q = union([cyl((0.0, CHEST_Y, (z + d + top) / 2), 'z', 90.0, top - z - d, 160) - cyl((0.0, CHEST_Y, 60.0), 'z', r + 1.4 * d, 30.0, 160) for r, z in RING])
    return q ^ box(-40.0, 40.0, 50.0, 74.6, 40.0, 70.0) if up else q

def ring_ribs(c=0.0):
    """Two round ribs on the lower cab's top that run in grooves in the upper cab's floor (grown by c): no light shows through the joint."""
    return union([cyl((0.0, CHEST_Y, 60.4 + c / 2), 'z', r + 0.7 + c, 1.2 + c, 128) - cyl((0.0, CHEST_Y, 60.4), 'z', r - 0.7 - c, 5.0, 128) for r in (15.5, 20.6)])

def chest_room():
    """Cut from the upper cab: the boss's socket and the turn's clicks."""
    prof = [(0.0, 59.0), (6.85, 59.0), (6.85, 65.45 - SINK), (9.35, 67.95 - SINK), (9.35, 69.6 - SINK), (0.0, 69.6 - SINK)]
    boss = revolve_x(prof, (0, 0, 0), 96).rotate([0, -90, 0]).translate([0.0, CHEST_Y, 0.0])
    return union([boss] + [M.sphere(1.0, 20).translate([s * 13.0, CHEST_Y, SPLIT[0] + 0.15]) for s in (1, -1)])

# ---- the windshield's two halves
GL_T = np.array([WS1[0] - WS0[0], WS1[1] + ROOF_UP - WS0[1]]); GL_T = GL_T / np.linalg.norm(GL_T)      # up the glass (Y, Z), once the cab has been made taller
PEC_H, PEC_TILT, PEC_R = (55.5, 62.6), 38.0, 23.2            # each half's hinge (Y, Z), along X, at the foot of the glass; it tilts forward by the windshield's rake, so on the robot the window stands upright; nothing of it reaches further from the hinge than PEC_R
PEC_W, PEC_IN, PEC_BACK = 39.0, 32.7, 72.0                  # its outer edge, the outer face of its inner body (beside the fixed cheek), and its back (Y)
PEC_FLOOR, PEC_LOW, PANE = RING[1][1] + 0.3, RING[2][1] + 0.3, (0.028, 0.034, 0.042)      # underside of the lips in the truck; the colour of the glass: near black
PEC_NIB, NIB = np.radians(262.0), 1                              # where the stop nib points (from +Y towards +Z), down into the lip, out of sight; the lug it stands on
PEC_LUG, PEC_LR, PEC_PIN = ((8.8, 11.8), (13.9, 16.9), (19.0, 22.0)), 1.6, (15.4, 13.2)      # the chest's hinge lugs (X), their radius; their pin's middle and length

def gl(t, h):
    """A point (Y, Z) of the windshield's section: t mm up the glass, h mm out of it."""
    return (WS0[0] + GL_T[0] * t - GL_T[1] * h, WS0[1] + GL_T[1] * t + GL_T[0] * h)

def pec_turned(q, a):
    return q.transform(kin.about((0.0, *PEC_H), (1, 0, 0), a)[:3].tolist())

def pec_arc(r, a0, a1, n=9):
    return [(PEC_H[0] + r * np.cos(t), PEC_H[1] + r * np.sin(t)) for t in np.radians(np.linspace(a0, a1, n))]

def pec_nose(c=0.3):
    """The space the nose's rear half sweeps through between and under the two halves, folding up and swinging down: its narrow neck, the hood's tongue, its rear corners; and the room of the hinge's lugs."""
    y, z = NOSE; w = ARM_X + c; X0, X1 = TNG[0] + c, HOOD_X + c; B, T = HOOD_B - c, HOOD_T + c; out = []
    ring, kr = [[(y + (r + c) * np.cos(t), z + (r + c) * np.sin(t)) for t in np.linspace(0, 2 * np.pi, 33)[:-1]] for r in (NOSE_R, KN_R)]
    for q in (hull([(x, *p) for x in (-w, w) for p in kr + [(47.0, B), (54.6 + c, B), (47.0, T), (50.2 + c, T)]]), box(-X0, X0, 42.0, TNG[1] + c, B, T),
              hull([(s * x, yy, zz) for s in (1, -1) for x, yy in ((HOOD_W, 37.9), (X1, HOOD_END + c), (HOOD_W, HOOD_END + c)) for zz in (B, T)])):
        P = [q.transform(kin.about((0.0, y, z), (1, 0, 0), a)[:3].tolist()) for a in np.arange(-90.0, 91.0, 7.5)]
        out += [M.batch_hull([p, q]) for p, q in zip(P, P[1:])]
    lug = [hull([(x, *p) for x in sorted((s * (w - 0.1), s * (7.0 + c))) for p in ring] + [(x, yy, zz) for x in sorted((s * (w - 0.1), s * (7.0 + c))) for yy, zz in ((55.0, 60.0), (62.5, 60.0), (62.0, 62.4))]) for s in (1, -1)]
    return union(out), union(lug)

def nose_tip(c=0.3):
    """What the front end of the folded hood sweeps past the foot of the windows in the last part of the nose's swing (it travels on a circle without turning)."""
    W = HOOD_W; q = hull([(s * w, y, z) for s in (1, -1) for w, y, z in ((W - 1.2 + c, 6.5 - c, HOOD_B - 0.6 - c), (W - 1.2 + c, 6.5 - c, HOOD_T - 3.0 + c), (W - 3.4 + c, 7.1 - c, HOOD_T - 1.2 + c), (W + c, 9.5, HOOD_B - 0.4 - c), (W + c, 9.9, HOOD_T - 1.9 + c), (W - 1.9 + c, 10.3, HOOD_T + c))])
    (ny, nz), (fy, fz) = NOSE, FOLD; at = []; q = q.transform(kin.about((0.0, fy, fz), (1, 0, 0), -90.0)[:3].tolist())      # it stands upright by then
    for a in np.radians(np.linspace(50.0, 90.0, 9)):
        y, z = fy - ny, fz - nz; at.append(q.translate([0.0, ny + y * np.cos(a) - z * np.sin(a) - fy, nz + y * np.sin(a) + z * np.cos(a) - fz]))
    return union([M.batch_hull([p, r]) for p, r in zip(at, at[1:])])

def pec_lugs(c=0.0, nibs=True):
    """The chest's three hinge lugs each side, on the cab's floor behind the windshield's foot (grown by c). The middle one has a nib that runs in a slot in the lower lip of the
    windshield half: the slot's ends stop it upright on the robot, and as the windshield in the truck."""
    y, z = PEC_H; r = PEC_LR + c; u, v = np.array([np.cos(PEC_NIB), np.sin(PEC_NIB)]), np.array([-np.sin(PEC_NIB), np.cos(PEC_NIB)])
    nib = lambda a, b: hull([(x, *(np.array(PEC_H) + u * p + v * q)) for x in (a - c, b + c) for p, q in ((0.8, 1.2 + c), (0.8, -1.2 - c), (4.3 + c, 0.8 + c), (4.3 + c, -0.8 - c))])
    return union([hull([(x, y + r * np.cos(t), z + r * np.sin(t)) for x in (a - c, b + c) for t in np.linspace(0, 2 * np.pi, 41)[:-1]] + [(x, yy, zz) for x in (a - c, b + c) for yy, zz in ((57.0, 60.3 - c), (63.0, 60.3 - c), (63.0, 61.3 + c))]) for a, b in PEC_LUG] + [nib(*PEC_LUG[NIB]) for _ in (0,) if nibs])

PROW = 0.08                                                # each window turns back towards its outer end by this much per mm (4.6 deg): a soft prow in the middle, a classic split windshield in the truck
CUT_ = ((24.7, 46.4), (39.4, 48.2))                        # the line (X, Y) along which the hood's outer strips meet the foot of the windshield

def th(y, z):
    """The inverse of gl(): a point (Y, Z) of the truck in the windshield's own frame (t, h)."""
    a, b = y - WS0[0], z - WS0[1]
    return (GL_T[0] * a + GL_T[1] * b, -GL_T[1] * a + GL_T[0] * b)

def bent(q):
    """A solid drawn flat in the windshield's frame (X, t, h), put on the truck: turned back by PROW towards its outer end."""
    g = np.array([[1, 0, 0, 0], [0, GL_T[0], -GL_T[1], WS0[0]], [0, GL_T[1], GL_T[0], WS0[1]]], float)
    k = np.array([[1, 0, 0, 0], [0, 1, 0, 0], [-PROW, 0, 1, 0], [0, 0, 0, 1]], float)
    return M(q.transform((g @ k).tolist()).to_mesh())

def mitre(poly, d):
    """A polygon moved inward by d along every edge, corner for corner (also for a hollow outline)."""
    p = np.asarray(poly, float); a = 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]); out = []
    for i in range(len(p)):
        u, v = p[i] - p[i - 1], p[(i + 1) % len(p)] - p[i]; u, v = u / np.linalg.norm(u), v / np.linalg.norm(v); s = np.sign(a)
        n, m = s * np.array([-u[1], u[0]]), s * np.array([-v[1], v[0]]); out.append(p[i] + d * (n + m) / (1.0 + n @ m))
    return out

def plate(poly, h0, h1, k=0.0, tilt=0.0):
    """A plate with outline poly (X, t), from h0 to h1 out of the glass, its front edges bevelled by k; tilt: how much h1 grows per mm of t. Drawn flat, returned bent."""
    p = np.asarray(poly, float); a = 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]); p = p if a > 0 else p[::-1]
    n = len(p); rings = [(p, h0)] + ([(p, h1 - k), (np.array(mitre(p, k)), h1)] if k else [(p, h1)]); V = np.vstack([np.c_[q, np.full(n, h)] for q, h in rings])
    for r in range(1, len(rings)): V[r * n:(r + 1) * n, 2] += tilt * V[r * n:(r + 1) * n, 1]
    cap = np.asarray(triangulate([p])); F = [cap[:, ::-1], np.asarray(triangulate([rings[-1][0]])) + (len(rings) - 1) * n]
    for r in range(len(rings) - 1):
        i = np.arange(n); j = (i + 1) % n; A, B = r * n, (r + 1) * n; F += [np.c_[A + i, A + j, B + j], np.c_[A + i, B + j, B + i]]
    return bent(M(Mesh(V.astype(np.float32), np.vstack(F).astype(np.uint32))))

def along(pts, w, h0, h1, k=0.0, tilt=0.0, z=0.0):
    """A bar w wide along the bent line pts (X, t); z slants its two ends (mm)."""
    p = np.asarray(pts, float); d = np.diff(p, axis=0); d = d / np.linalg.norm(d, axis=1)[:, None]; nr = np.c_[-d[:, 1], d[:, 0]]; L, R = [], []
    for i in range(len(p)):
        a, b = nr[max(i - 1, 0)], nr[min(i, len(nr) - 1)]; m = (a + b) / (1.0 + a @ b) * w / 2; e = d[0] * z if i == 0 else d[-1] * z if i == len(p) - 1 else 0.0
        L.append(p[i] + m + e); R.append(p[i] - m - e)
    return plate(L + R[::-1], h0, h1, k, tilt)

def stacked(P):
    """Coloured solids, the first on top: each loses what lies under the ones before it."""
    out, u = [], M()
    for q, c in P: out.append((q - u, c)); u = u + q
    return out

PEC_TOP, PEC_SL, PEC_ST = 25.4, 0.1, 0.13                   # the top of the window block (mm up the glass); how much its outer edge leans in per mm of height, and its side per mm of depth

def pec_x(t):
    """The block's outer edge (X) at height t."""
    return PEC_W - PEC_SL * max(t, 0.0)

def pec():
    """Side A half of the windshield: one of the two big windows of the robot's chest, after the robot sheet. From the top: a light grey visor band with a grab handle and rivets, a black pane in a dark bevel
    with crossed wipers, a light grey lower frame with amber rivets, all in an orange frame with an orange side; under it a dark housing with a wide amber lamp, its outer corner cut in towards the belly.
    In the truck it is half of a classic split windshield: sun visor, pane, wipers and a cowl with a marker lamp that starts where the hood ends."""
    ex = lambda x0, x1, pts: hull([(x, y, z) for x in (x0, x1) for y, z in pts]); lo = PEC_FLOOR; flat = lambda x0, x1, pts: bent(hull([(x, t, h) for x in (x0, x1) for t, h in pts])); T1 = PEC_TOP; W = pec_x
    lim = cyl((0.0, *PEC_H), 'x', PEC_R, 90.0, 360) ^ (box(-1.0, 45.0, 40.0, PEC_BACK, lo, 100.0) + box(-1.0, 45.0, 40.0, 52.6, PEC_LOW, 60.0))
    out_ = [(0.2, -9.6), (31.5, -9.6), (36.0, -6.6), (38.6, -3.0), (PEC_W, -1.6), (PEC_W, 0.0), (W(22.8), 22.8), (W(24.6) - 0.6, 24.6), (W(T1) - 2.0, T1), (0.2, T1)]                      # its outline from the front: the top corner rounded, the bottom corner cut in
    side = bent(hull([(x, t, h) for t in (-10.0, 0.0, 26.0) for x, h in ((-1.0, 8.0), (-1.0, -24.0), (W(t) + 0.13 * PEC_ST * 4, 8.0), (W(t) - PEC_ST * 26.0, -24.0))]))
    lim = lim ^ plate(out_, -26.0, 9.0) ^ side
    core = ex(0.2, PEC_IN, [(59.8, 62.95), (PEC_BACK, 62.95), (PEC_BACK, 79.0)] + pec_arc(PEC_R, 44.0, 60.0, 6) + [gl(24.8, -1.6), gl(4.0, -1.6)]) - flat(0.0, 45.0, [(-30.0, -0.6), (40.0, -0.6), (40.0, 20.0), (-30.0, 20.0)])
    back = flat(0.2, PEC_W, [(1.6, -2.4), (T1, -2.4), (T1, 2.6), (1.6, 2.6)])                                                                                       # the orange plate all the layers stand on: it shows as the seam in the middle
    foot = flat(0.2, PEC_W, [(-2.3, 5.4), (-8.4, 4.3), (-9.6, 2.0), (-9.6, -4.0), (-4.0, -6.0), (2.4, -6.0), (2.4, 3.0)])                                            # the dark housing under the window
    fr = [(1.5, -3.0), (W(0) - 0.9, -3.0), (PEC_W, -1.6), (PEC_W, 0.0), (W(22.8), 22.8), (W(24.6) - 0.6, 24.6), (W(T1) - 2.0, T1), (1.5, T1)]
    PN = [(2.7, 2.4), (W(2.5) - 4.8, 2.4), (W(4.6) - 2.5, 4.0), (W(19.6) - 2.5, 19.6), (2.7, 19.6)]
    frame = plate(fr, 0.0, 5.0, 0.6) - plate(mitre(PN, 0.3), -1.0, 9.0); groove = plate([(0.75, -3.0), (1.55, -3.0), (1.55, T1), (0.75, T1)], 1.4, 9.0)                                                                                                                              # the orange outer frame
    rail = plate([(1.6, -2.2), (W(0) - 1.3, -2.2), (W(0) - 0.8, -0.8), (W(3) - 0.9, 4.0), (W(3) - 2.4, 4.0), (W(3) - 4.9, 2.6), (1.6, 2.6)], 1.0, 6.5, 0.55)          # the light grey lower frame, higher at its outer corner
    post = plate([(1.6, 2.0), (2.8, 2.0), (2.8, 20.0), (1.6, 20.0)], 1.0, 5.9, 0.35) + plate([(W(2) - 2.6, 2.0), (W(2) - 1.3, 2.0), (W(20) - 1.3, 20.0), (W(20) - 2.6, 20.0)], 1.0, 5.9, 0.35)
    visor = hull_plate([(1.6, 19.4), (W(19) - 1.1, 19.4), (W(24.4) - 1.7, 24.5), (1.6, 24.5)], 1.0, 6.7, 4.7, 0.55)                                                          # the visor band: its face leans back upwards
    bezel = plate(PN, 0.5, 5.9, 0.45); pane = mitre(PN, 0.8); pane = clip_corners(pane, 0.9); hole_ = plate(pane, 4.8, 9.0) + plate(mitre(pane, -0.3), 5.55, 9.0); glass = plate(mitre(pane, -0.35), 2.0, 4.8)
    xm = (3.0 + W(10) - 2.5) / 2; arm = lambda a, b, w, h: along([a, b], w, 4.6, h, 0.2)
    wipe = union([arm((xm - s * 5.2, 3.0), (xm + s * 2.2, 6.7), 0.95, 6.0) + arm((xm + s * 6.6, 7.5), (xm - s * 2.8, 6.4), 0.8, 5.75) for s in (1, -1)])                # crossed wipers, low in the middle of the pane
    riv = lambda pts, h0, h1, r=0.5: union([rod3((x, t, h0), (x, t, h1), r) for x, t in pts])
    gem = riv([(5.0, 0.1), (W(0) - 4.6, 0.3)], 6.0, 6.95, 0.62); bolt = riv([(5.0, 21.8), (W(22) - 4.6, 21.8)], 5.2, 6.3, 0.62)
    hx = W(22) - 5.4; grip = union([along([(hx - 8.4, 21.1), (hx - 0.6, 21.1)], 0.7, 5.0, 6.75, 0.15), rod3((hx - 9.2, 21.9, 5.0), (hx - 9.2, 21.9, 6.6), 1.25) - rod3((hx - 9.2, 21.9, 4.0), (hx - 9.2, 21.9, 7.6), 0.6)])
    # the lamp in its bezel, sunk in the housing
    lp = [(19.6, -3.4), (35.4, -3.4), (32.6, -6.8), (21.9, -6.8)]; bz = plate(mitre(lp, -0.85), 0.0, 6.5, 0.35, 0.18); pit = plate(lp, 3.0, 9.0); lens = plate(mitre(lp, 0.1), 1.0, 6.05, 0.35, 0.18); core_ = plate(mitre(lp, 1.25), 2.0, 6.15, 0.0, 0.18)
    edge = ex(PEC_IN + 1.85, 45.0, [(45.0, 54.0), (75.0, 54.0), (75.0, 90.0), (45.0, 90.0)]) - flat(0.0, 45.0, [(-30.0, 1.0), (40.0, 1.0), (40.0, 20.0), (-30.0, 20.0)]); low = flat(0.0, 45.0, [(-12.0, 9.0), (-2.9, 9.0), (-2.9, -26.0), (-12.0, -26.0)]) + flat(0.0, 45.0, [(-3.0, 0.3), (2.6, 0.3), (2.6, -26.0), (-3.0, -26.0)]) + flat(0.0, 45.0, [(2.5, 0.3), (8.2, -11.6), (15.0, -26.0), (2.5, -26.0)])
    win = flat(30.0, 45.0, [(6.6, -2.0), (6.6, -4.4), (17.0, -4.4), (17.0, -2.0)]); wd = win ^ side_skin(side, 0.9)                                                     # a tall dark slot window in the orange side
    P = stacked([(gem, AMB), (bolt, GREY_D), (grip, GREY_D), (wipe, GREY_D), (visor, GREY_L), (rail, GREY_L), (post, GREY_L), (glass, PANE), (bezel - hole_, BLACK), (core_, YEL), (lens, AMB), (bz - pit, ORANGE_D), (frame, ORANGE), (foot, BLACK),
                 (edge ^ low, BLACK), (edge - win, ORANGE), (win - wd, PANE), (back ^ groove, BLACK), (back, ORANGE), (core, DARK)])
    P = [(q - wd - groove, c) for q, c in P]
    arm_, lug = pec_nose(); y, z = PEC_H
    fix = union([pec_lugs(0.3, False), box(-34.9, 34.9, 57.3, 73.0, lo - 0.3, 62.92), box(-41.0, 41.0, 57.3, 73.0, PEC_LOW - 0.6, lo), grille_top(0.3), box(34.0, 41.0, 72.3, 73.6, 60.0, 72.0), lug, cheek(0.3), pec_rib(0.3), cyl((0.0, *NOSE), 'x', KN_R + 0.3, 2 * ARM_X + 0.6, 48), box(-ARM_X - 0.3, ARM_X + 0.3, NOSE[0] + NOSE[1] - HOOD_T - 0.3, 67.0, 48.0, NOSE[1])])
    room = arm_ + nose_tip() + swept_about(fix, PEC_H, 0.0, -PEC_TILT, 2.0) + swept_about(pec_lugs(0.3), PEC_H, 0.0, 3.2 - PEC_TILT, 4.0) + cyl((PEC_PIN[0] + 0.1, y, z), 'x', 1.05 + SC, PEC_PIN[1] + 1.2, 40)
    room = room + union([M.sphere(0.72, 20).translate([PEC_LUG[NIB][1] + 0.12, y + 2.7 * np.cos(t), z + 2.7 * np.sin(t)]) for t in (PEC_NIB, PEC_NIB - np.radians(PEC_TILT))])        # clicks: truck, robot
    return whole([((q ^ lim) - room, c) for q, c in keep(P)], 0.05)

def grille_top(c):
    """Where the top of the grille stands on the robot, seen from the upper cab in the truck (grown by c): the windows' housing stays clear of it."""
    return px(-13.4 - c, 13.4 + c, [(-1.4 - c, 52.0), (-1.4 - c, 55.6 + c), (0.4 - c, 57.0 + c), (3.4 - c, 59.0 + c), (5.6 - c, 60.0 + c), (11.6, 60.0 + c), (11.6, 52.0)]).translate([0.0, NOSE[0] + NOSE[1] - 2 * FOLD[1] + GRL[1] - GRL[0], NOSE[1] + 2 * FOLD[0] - NOSE[0] - GRL[0] - GRL[1]])

def rod3(a, b, r, n=20):
    """A round peg along h, drawn flat in the windshield's frame, returned bent."""
    return bent(M.cylinder(b[2] - a[2], r, r, n).translate(list(a)))

def clip_corners(poly, d):
    """A polygon with its square corners cut off by d."""
    p = np.asarray(poly, float); out = []
    for i in range(len(p)):
        u, v = p[i - 1] - p[i], p[(i + 1) % len(p)] - p[i]; u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
        out += [p[i] + u * d, p[i] + v * d] if abs(u @ v) < 0.4 else [p[i]]
    return out

def hull_plate(poly, h0, h1, h2, k):
    """A convex plate with outline poly (X, t) whose face leans: h1 at its lower edge, h2 at its upper edge; edges bevelled by k. Returned bent."""
    p = np.asarray(poly, float); a, b = p[:, 1].min(), p[:, 1].max(); f = lambda t: h1 + (h2 - h1) * (t - a) / (b - a); q = mitre(p, k)
    return bent(hull([(x, t, h0) for x, t in p] + [(x, t, f(t) - k) for x, t in p] + [(x, t, f(t)) for x, t in q]))

def side_skin(side, d):
    """The outer d mm of the block's side."""
    return side - side.translate([-d, 0.0, 0.0])

def swept_about(q, p, a0, a1, step):
    """What a solid sweeps through turning a0..a1 deg about the X axis through (Y, Z) point p."""
    n = max(1, int(round(abs(a1 - a0) / step)))
    return union([q.transform(kin.about((0.0, *p), (1, 0, 0), a)[:3].tolist()) for a in np.linspace(a0, a1, n + 1)])

def pec_room():
    """Cut from the upper cab: the space of both windshield halves, closed and tilting. The cab keeps its floor, the wall in front of the doors and the roof."""
    a = box(-41.0, 41.0, 30.0, 57.6, 50.0, 82.0); y, z = PEC_H
    s = px(-41.0, 41.0, [(57.5, 62.6), (72.35, 62.6), (72.35, 82.0), (57.5, 90.0)]) ^ cyl((0.0, y, z), 'x', PEC_R + 0.3, 80.0, 360)
    return a + s

PEC_RIB = (0.9, 21.9)                                      # a rib under the front edge of the roof that reaches into the seam between the windows (half width, inner radius about their hinge): no light through the gap over them

def pec_rib(c=0.0):
    y, z = PEC_H; w, r = PEC_RIB
    return px(-w - c, w + c, [(y, z)] + [(y + 40.0 * np.cos(t), z + 40.0 * np.sin(t)) for t in np.radians((42.0 - 2 * c, 56.0 + 2 * c))]) ^ cyl((0.0, y, z), 'x', PEC_R + 1.5, 10.0, 180) - cyl((0.0, y, z), 'x', r - c, 12.0, 180) ^ box(-5.0, 5.0, 50.0, 73.6, 60.0, 90.0)

def cheek(c=0.0):
    """Side A's fixed cheek (grown by c) on the upper cab: it fills the side of the cab's front up to the back of the window's rim. In the truck it is the front quarter panel with its vent window;
    on the robot the window's block has slid out over it, and it closes the side of the chest behind the block."""
    q = -1.4 + 1.2 * c; return px(33.0 - c, 34.25 + c, [(59.0 - c, PEC_FLOOR - c), (73.6, PEC_FLOOR - c), (73.6, gl((73.6 - WS0[0] + GL_T[1] * q) / GL_T[0], q)[1]), gl(3.4, q), (59.0 - c, 58.6 + c)])

def pec_mount():
    """The cab's half of the hinges: lugs, pins, click bumps, and side A's fixed cheek."""
    y, z = PEC_H
    P = [(pec_lugs(), BLACK), (cyl((PEC_PIN[0], y, z), 'x', 1.05, PEC_PIN[1], 40), SILVER), (M.sphere(0.65, 20).translate([PEC_LUG[NIB][1] - 0.04, y + 2.7 * np.cos(PEC_NIB), z + 2.7 * np.sin(PEC_NIB)]), DARK)]
    P.append((grooves(rnd(cheek(), 0.25), [slot((34.25, 59.2, 61.0), (34.25, 73.6, 61.0), XA, 0.4, 0.3)]), DARK))
    return P

def whole(P, least=0.02):
    """The pieces without crumbs (specks a cut leaves behind)."""
    return keep([(union([d for d in q.decompose() if d.volume() > least] or [M()]), c) for q, c in keep(P)])

def inner_dark(pieces):
    """The cab's walls where the unfolded doors were: a thin dark skin on the faces the robot shows."""
    skin = union([box(*sorted((s * (DOOR_X - 1.0), s * 33.0)), DOOR_Y - 1.3, DOOR_Y, 30.0, 79.0) for s in (1, -1)])
    return keep([(q - skin, c) for q, c in pieces] + [(q ^ skin, DARK) for q, c in pieces])

def cab_front():
    """The lower cab's front wall, under the hood in the truck and the robot's lower back: light grey vertebra plates that step down to the waist, light grey
    flank plates with an amber slit beside them, as on the robot's front, and over them an amber lamp in an orange housing under each back panel."""
    wh = lambda s: cyl((s * 40.0, *SHT), 'x', WR + 1.0, 18.6, 96)                                         # clear of the front wheel
    P = [(rhull([(s * x, y, z) for s in (1, -1) for x, z in ((32.0, 47.6), (32.0, 43.0), (24.0, 34.4)) for y in (52.6, 56.2)] + [(s * x, 51.4, z) for s in (1, -1) for x, z in ((29.0, 46.6), (22.0, 35.6))], 0.5) - wh(1) - wh(-1), DARK)]
    P += [(rhull([(s * x, y, zz) for s in (1, -1) for x, y, zz in ((w, 52.0, z), (w + 0.7, 52.0, z + 3.7), (w - 1.5, 47.8 + d, z + 0.7), (w - 1.1, 47.8 + d, z + 3.0), (w - 1.6, 48.6 + d, z + 3.9))], 0.35), GREY_L) for z, w, d in ((33.9, 4.2, 1.5), (38.3, 4.9, 1.0), (42.7, 5.7, 0.5), (47.1, 6.6, 0.0))]
    P += [(rbox(-3.4, 3.4, 50.0, 54.0, 34.2, 52.4, 0.4), GREY_D)]
    for s in (1, -1):
        for a, t, col in (([(15.6, 47.0), (25.4, 47.0), (26.4, 44.4), (15.4, 36.4), (9.2, 38.6), (9.6, 41.6)], 5.4, GREY_L), ([(8.2, 37.0), (14.0, 34.6), (13.0, 33.6), (7.0, 33.7)], 0.0, GREY_L), ([(27.4, 43.2), (26.0, 40.0), (18.4, 34.4), (16.2, 34.6), (17.0, 36.2)], 0.0, GREY)):
            c = np.mean(a, axis=0); q = [(c[0] + (x - c[0]) * 0.84, c[1] + (z - c[1]) * 0.76) for x, z in a]; h = 0.8 if col == GREY else 0.0
            b = rnd(hull([(s * x, y, z) for x, z in a for y in (53.0, 50.6 + h)] + [(s * x, 48.9 + h, z) for x, z in q]), 0.35)
            if t:                                                                                    # an amber slit along the plate
                cut = rnd(hull([(s * (c[0] - 0.4 + k * 0.80 - e * 0.45), y, c[1] + k * 0.60 + e * 0.6) for k in (-t, t) for e in (-1, 1) for y in (40.0, 50.0)]), 0.1)
                P.append((b ^ cut.translate([0.0, 1.0, 0.0]) ^ box(-40.0, 40.0, 49.7, 60.0, 30.0, 50.0) - wh(s), AMB)); b = b - cut
            P.append((b - wh(s), col))
    return P

def back_lamps():
    """On the lower cab's front wall, in the truck under the hood and the cowl: the amber lamps under the robot's back panels, each in an orange housing."""
    P = []
    for s in (1, -1):
        o = ((12.9, 53.7), (30.2, 53.7), (30.2, 51.4), (27.6, 48.2), (15.0, 48.2), (12.9, 50.4)); c = (21.6, 51.2)
        k = lambda f, g: [(c[0] + (x - c[0]) * f, c[1] + (z - c[1]) * g) for x, z in o]
        b = rnd(hull([(s * x, y, z) for x, z in o for y in (57.0, 49.0)] + [(s * x, 48.0, z) for x, z in k(0.94, 0.8)]), 0.3)
        cut = hull([(s * x, y, z) for x, z in k(0.86, 0.70) for y in (40.0, 49.6)]); lens = rnd(hull([(s * x, y, z) for x, z in k(0.80, 0.56) for y in (50.6, 48.6)] + [(s * x, 48.0, z) for x, z in k(0.76, 0.36)]), 0.2)
        P += [(b - cut, ORANGE), (hull([(s * x, y, z) for x, z in k(0.90, 0.76) for y in (49.6, 51.0)]) ^ box(-40.0, 40.0, 49.55, 60.0, 40.0, 60.0), BLACK), (lens, AMB)]
    return P

RACK, RACK_A = (9.8, 134.2), 15.9                            # the back panels' rack: where the panels' inner edge stands (X, Y), and how far each is turned forward (deg)
def back_rack():
    """The louvred rack behind the cab, between the stacks: fixed on their two brackets and on the cab's back. It turns with the upper cab and is the robot's
    back: two orange frames with light grey bezels and dark louvres, a light grey spine plate between them on a closed dark box. In front the panels
    are hollowed for the elbow drums, that slide past them with the doors."""
    P = []; dr = cyl((40.0, DRUM[0], DRUM[1]), 'x', DRUM[2] + 0.4, 50.4, 96) ^ box(0.0, 90.0, 100.0, DRUM_FLAT + 0.35, 50.0, 90.0)
    put = lambda q: q.rotate([0.0, 0.0, -RACK_A]).translate([*RACK, 0.0])
    ring = lambda pts, d, w: [(x, w, z) for x, z in pts.offset(-d, JoinType.Miter, 2.0).to_polygons()[0]]
    out = ccw([(0.0, 57.2), (0.0, 80.9), (25.4, 80.9), (25.4, 61.6), (21.6, 57.2)])
    bz = ccw([(3.0, 61.4), (3.0, 78.2), (4.4, 79.6), (21.2, 79.6), (22.6, 78.2), (22.6, 61.4), (21.2, 60.0), (4.4, 60.0)])
    frame = rnd(hull(ring(out, 0.0, -5.0) + ring(out, 0.0, -1.1) + ring(out, 1.0, 0.0)), 0.3)
    bezel = rnd(hull(ring(bz, 0.0, -2.0) + ring(bz, 0.0, 0.0) + ring(bz, 0.7, 0.6)), 0.15); hole = hull(ring(bz, 1.9, -1.7) + ring(bz, 1.5, 2.0))
    Q = [(frame - hull(ring(bz, -0.35, -0.5) + ring(bz, -0.35, 2.0)) - hole, ORANGE), (bezel - hole, GREY_L), (hull(ring(bz, 1.0, -2.6) + ring(bz, 1.0, -1.65)), BLACK)]
    Q += [(hull([(x, w, z + dz) for x in (4.6, 21.0) for w, dz in ((-1.8, 1.1), (-1.8, 1.9), (0.2, 0.0), (0.2, 0.7))]), DARK) for z in np.arange(61.9, 76.9, 2.45)]
    Q.append((bolts('y', -0.1, [(1.5, 59.0), (1.5, 79.0), (24.0, 79.0), (21.0, 58.4)], s=1, r=0.5, h=0.6), GREY))
    P += [(put(q) - dr, c) for q, c in Q]
    brow = rnd(hull([(x, y, z) for x, y in ((9.2, 126.0), (9.2, 134.6), (30.0, 134.6), (34.7, 132.4), (34.7, 126.0)) for z in (80.6, 82.2)] + [(x, y, 82.8) for x, y in ((9.9, 126.0), (9.9, 133.8), (29.7, 133.8), (34.0, 131.8), (34.0, 126.0))]), 0.25)
    P.append((brow, ORANGE))                                                                       # a ledge over the panel, that hides the stacks' bracket from behind
    P = both_sides(keep(P))
    P.append((rnd(hull([(s * x, y, z) for s in (1, -1) for x, y, z in ((13.6, 116.0, 60.6), (13.6, 116.0, 78.6), (12.2, 116.0, 80.6), (13.6, 127.6, 60.6), (13.6, 127.6, 78.6), (12.2, 127.6, 80.6), (10.4, 133.6, 60.6), (10.4, 133.6, 80.6))]) + hull([(s * x, y, z) for s in (1, -1) for x, y in ((13.6, 120.4), (13.6, 127.6), (10.4, 133.6)) for z in (57.2, 61.8)]), 0.4), DARK))       # the closed box between the cab and the rack
    P += both_sides([(rbox(13.2, 14.2, y, y + 1.6, 60.4, 77.0, 0.3), GREY_D) for y in (118.8, 121.8, 124.8)])
    sp = ccw([(-8.6, 62.0), (-8.6, 82.6), (-6.8, 85.8), (6.8, 85.8), (8.6, 82.6), (8.6, 62.0), (6.4, 57.4), (-6.4, 57.4)])
    pan = ccw([(-3.6, 64.2), (-3.6, 80.4), (3.6, 80.4), (3.6, 64.2)])
    lift = lambda pts, d, y: [(x, 134.0 + y, z) for x, _, z in ring(pts, d, 0.0)]
    dent = hull(lift(pan, 0.0, 1.8) + lift(pan, -0.7, 4.0))
    P += [(rnd(hull(lift(sp, 0.0, -2.0) + lift(sp, 0.0, 0.8) + lift(sp, 2.0, 2.6)), 0.3) - dent, GREY_L), (rnd(hull(lift(pan, 0.6, 1.0) + lift(pan, 0.6, 2.1) + lift(pan, 1.1, 2.5)), 0.2), GREY_L), (hull(lift(pan, -0.4, 1.0) + lift(pan, -0.4, 1.85)), BLACK)]
    return P

def belly_struts():
    """The lower cab's walls behind the unfolded doors, the recess beside the robot's belly: two light grey struts each side that run down and in, in a V, and the
    pocket round them."""
    bar = lambda s, a, b, w: hull([(s * (x + d), y, z) for (x, z), d in ((a, 0.0), (a, w), (b, 0.0), (b, w)) for y in (72.8, 74.42)])
    st = union([bar(s, a, b, w) for s in (1, -1) for a, b, w in (((27.6, 58.6), (17.4, 38.6), 3.0), ((22.4, 58.6), (16.0, 46.0), 1.7))])
    return st ^ box(-31.6, 31.6, 70.0, 74.42, 36.0, 58.4), box(-31.8, -15.7, 73.4, 75.0, 35.6, 58.8) + box(15.7, 31.8, 73.4, 75.0, 35.6, 58.8)

def cab_front_cut():
    """Cut from the lower cab's front wall: louvred pockets behind the hood, seen on the robot's back, and the nose's click."""
    c = [rbox(x0, x1, 54.0, 56.4, 48.6, 57.4, 0.4) for x0, x1 in ((-31.0, -13.0), (13.0, 31.0), (-9.6, 9.6))]
    return union(c + [M.sphere(0.9, 20).translate([s * 11.3, 55.0, 49.6]) for s in (1, -1)])

def cab_front_slats():
    P = back_lamps()
    P.append((rbox(-8.4, 8.4, 55.0, 57.0, 48.9, 52.7, 0.4), GREY_D))
    P.append((rbox(-24.0, 24.0, 50.6, 55.2, 52.8, 54.4, 0.4) + rbox(-14.8, 14.8, 54.4, 55.6, 53.0, 56.4, 0.3), BLACK))                          # a black tray under the seam between hood and windshield
    return P + [(box(-31.5, 31.5, 56.2, 57.5, 48.0, 58.0), BLACK)]


def cab_housing():
    """Black frame on the back of the cab (the air tanks beside it are the elbow drums), over the deck (truck sheet, rear views). On the robot it sits between
    the chest and the folded hood."""
    y0 = CAB_Y1 - 0.4; P = []
    P.append((rnd(hull([(s * x, y, z) for s in (1, -1) for x, y, z in ((14.0, y0, 60.8), (14.0, y0, 79.4 - SINK), (14.0, y0 + 5.6, 60.8), (14.0, y0 + 5.6, 73.0 - SINK), (12.0, y0, 81.0 - SINK), (12.0, y0 + 5.0, 75.6 - SINK))]), 0.7), BLACK))
    for s in (1, -1):
        sx = lambda a, b: sorted((s * a, s * b))
        P.append((rnd(hull([(s * x, y, z) for x in (11.0, 14.2) for y, z in ((y0, 60.6), (y0, 82.0 - SINK), (y0 + 3.0, 81.6 - SINK), (y0 + 7.2, 74.4 - SINK), (y0 + 7.2, 60.6))]), 0.6), DARK))       # frame ribs
        P.append((rbox(*sx(7.4, 9.6), y0, y0 + 6.8, 60.6, 76.6 - SINK, 0.5), DARK))
        P.append((bolts('y', y0 + 7.2, [(s * 12.6, 62.6), (s * 12.6, 66.4), (s * 12.6, 70.2)], s=1, r=0.45, h=0.5), GREY))
    P += [(rbox(-6.6, 6.6, y0 + 5.0, y0 + 6.3, z, z + 1.7, 0.3), GREY_D) for z in (62.0, 65.0, 68.0, 71.0)]     # radiator slats
    return P

def chest_trim():
    """Belt trim that hides the seam between the upper and lower cab."""
    P = [(rbox(*sorted((s * 31.8, s * 33.2)), 57.6, 74.4, SPLIT[1], 61.7, 0.3), BLACK) for s in (1, -1)]
    P.append((rbox(-28.6, 28.6, CAB_Y1 - 1.0, CAB_Y1 + 1.0, SPLIT[1], 61.7, 0.3), GREY_D))
    return P

RIB_X = 2.2                                   # half thickness of the rib that joins the torso's post to the cab
DECK_Y1 = 121.3                              # the deck behind the cab ends here; the rest of it is the top of the skirt's waist block, and the robot's chest hangs in front of its end


# ================================================================== arms: shoulder link, upper arm, forearm, fist, stacks
def bar_x(x0, x1, p, q, r, r2=None):
    """Flat link with round ends between the (Y, Z) points p (radius r) and q (radius r2)."""
    return hull([(x, c[0] + rr * np.cos(t), c[1] + rr * np.sin(t)) for x in (x0, x1) for c, rr in ((p, r), (q, r2 or r)) for t in np.linspace(0, 2 * np.pi, 41)[:-1]])

def keep(P):
    return [(q, c) for q, c in P if not q.is_empty()]

CLICK_R = 9.0                                 # the arm's click: a bump on the link's bar this far from the shoulder pin
WING = 340.6                                 # the lock wing's direction on the shoulder shaft (truck mode): away from the link

def shoulder_link():
    """Side A shoulder link, hidden inboard of the front wheel in truck mode: a 10 mm shaft that slides and turns in the cab
    side, a flat bar, and an eye round the shoulder pin. A wing on the shaft's inner end runs in a keyway: it lets the side
    slide out, turns in a chamber, and drops into a socket when the side is pushed back in, which locks the raised shoulder."""
    y, z = SHP
    b = union([bar_x(21.2, 27.0, SHP, SHT, 3.6), cyl((24.1, *SHT), 'x', 5.8, 5.8, 64), cyl((13.8, y, z), 'x', 5.2, 26.4, 72),
               radial_box((0.0, y, z), WING, 0.6, 3.4, 0.0, 7.6, 3.0)])
    b = b - cyl((24.0, *SHT), 'x', PIN_S + SC, 12.0, 56)
    n = (np.array(SHP) - SHT) / np.hypot(*(np.array(SHP) - SHT)); a = np.degrees(np.arctan2(n[1], n[0]))
    b = b - union([cyl((x, y, z), 'x', 6.0, 0.9, 72) - cyl((x, y, z), 'x', 4.35, 2.0, 72) for x in np.arange(9.8, 20.4, 2.1)])          # what shows of it on the robot is ribbed: rings round the shaft, rungs along both edges of the bar
    for u in np.arange(7.0, 17.6, 2.1):
        rung = box(20.0, 28.0, u, u + 0.9, -5.0, 5.0) - box(19.0, 29.0, u - 1.0, u + 2.0, -2.9, 2.9)
        b = b - rot_about(rung, (0.0, 0.0, 0.0), 'x', a).translate([0.0, *SHT])
    return [(b, DARK), (M.sphere(0.55, 16).translate([27.0, *(np.array(SHT) + n * CLICK_R)]), GREY_D)]                     # arm click

def shoulder_cut(s):
    """What the shoulder link needs cut from the cab side (side s = +-1): the shaft's bore, its keyway, the turning chamber
    with the lock socket, and the slot that hides the bar."""
    y, z = SHP
    c = union([cyl((20.0, y, z), 'x', 5.2 + SC, 40.4, 72), radial_box((0.0, y, z), WING, -0.1, 30.9, 0.0, 7.9, 3.6),
               cyl((29.2, y, z), 'x', 7.9, 3.4, 72), radial_box((0.0, y, z), WING + SH_SWING, 25.0, 28.7, 0.0, 7.9, 3.3),
               bar_x(20.9, 40.0, SHP, SHT, 3.95, 6.2)])
    return c if s > 0 else c.mirror([1, 0, 0])

LAMP_Z, LAMP_KR = (37.8, 46.8), 2.4                          # a headlight unit's height, and the radius of its hinge end

def headlight_zone(c=0.0):
    """Plan space of side A's headlight unit (grown by c): the front corner of the truck, a shell 4 to 5 mm thick, with a round end at its hinge
    beside the grille. Nothing of the shoulder may stand ahead of its back, or it could not slide out sideways."""
    x, y = LAMP_AX; z0, z1 = LAMP_Z[0] - c, LAMP_Z[1] + c
    b = [(x - (c if c > 0.32 else 0.0), y + LAMP_KR + c), (25.0, 7.0 + c), (31.0, 8.4 + c), (36.0, 10.6 + 1.6 * c), (44.1 + c, 16.4 + 1.8 * c)]
    return union([hull([(x, y, z) for x, y in (p, q, (p[0], -8.0), (q[0], -8.0)) for z in (z0, z1)]) for p, q in zip(b, b[1:])] + [cyl((x, y, (z0 + z1) / 2), 'z', LAMP_KR + c, z1 - z0, 64)])

def lamp_arm(c=0.0):
    """Side A: the tongue beside the grille that carries the headlight unit's hinge pin (grown by c); part of the grille."""
    x, y = LAMP_AX
    return cyl((x, y, 42.0), 'z', 2.1 + c, 3.2 + 2 * c, 56) + box(12.0, x, y - 1.3 - c, y + 1.3 + c, 40.4 - c, 43.6 + c)

def headlight():
    """Side A headlight unit: the upper lamp band in its black housing, wrapped round the truck's corner. It hangs on an upright pin beside the grille and
    goes with it; on the robot it folds back along the side of the belly, so nothing stands out beside the grille."""
    zone = headlight_zone(); x, y = LAMP_AX
    P = keep([(q ^ zone, c) for q, c in soft(lamp_housing(), 0.5)])
    T = lamp_arm(0.3); room = union([T.transform(kin.about((x, y, 0.0), (0, 0, 1), -a)[:3].tolist()) for a in np.arange(0.0, LAMP_TURN + 1.0, 5.0)])
    room = room + union([M.sphere(0.6, 16).translate([x + 1.55 * np.cos(t), y + 1.55 * np.sin(t), 43.95]) for t in np.radians((90.0, 90.0 - LAMP_TURN))])      # clicks: truck, robot
    return keep([(q - room, c) for q, c in P]) + [(cyl((x, y, 42.2), 'z', 0.9, 7.4, 40), SILVER)]

def grille_wings():
    """The grille part's side of the headlight units' hinges: a tongue each side with the pin's bore and its click bump."""
    x, y = LAMP_AX
    P = [(lamp_arm() - cyl((x, y, 42.0), 'z', 0.9 + SC, 12.0, 40), GREY_D), (M.sphere(0.42, 16).translate([x, y + 1.55, 43.45]), GREY_D)]
    return both_sides(P)

LAMP_CUT = 39.2                                            # the lower lamp's band goes with the bumper end up to this X; the corner beyond it stays on the shoulder

def lower_zone(c=0.0):
    """Side A: the room of the lower lamp's band in front of the shoulder (grown by c)."""
    return union([hull([(x, y + c, z) for x, y in (p, q) for z in (27.25 - c, LAMP_Z[0] - 0.3 + c)] + [(x, -8.0, z) for x in (p[0], q[0]) for z in (27.25 - c, LAMP_Z[0] - 0.3 + c)]) for p, q in zip(LOWB, LOWB[1:])])

def lower_lamps():
    """Side A: the orange band with the lower lamp under the headlight unit."""
    return keep([(q ^ lower_zone(), c) for q, c in soft(lamp_housing(), 0.5)]) + [(rbox(15.9, 19.0, 3.0, 7.4, 27.3, 37.4, 0.2), BLACK)]

def lower_back():
    """The band's hidden top, that shows on the back of the robot's shoulder: a light grey trim plate with two rivets and an amber lamp in an orange frame."""
    q = CS([[(16.4, 7.2), (16.4, 2.4), (24.0, 3.2), (32.0, 4.3), (39.0, 10.0), (39.0, 17.0), (36.0, 11.4), (31.0, 8.8), (25.0, 7.4)]]); z = LAMP_Z[0] - 0.3
    slab = lambda d, a, b: q.offset(d, JoinType.Miter, 2.0).extrude(b - a).translate([0.0, 0.0, a])
    lamp = box(17.4, 22.6, 0.0, 20.0, z - 1.0, z); grey = box(24.4, 60.0, 0.0, 20.0, z - 1.0, z)
    P = [(slab(0.0, z - 1.0, z - 0.15) - lamp - grey, ORANGE), (slab(-0.7, z - 1.0, z) ^ lamp, AMB), (slab(0.0, z - 1.0, z - 0.4) ^ lamp - slab(-0.7, z - 1.0, z), BLACK), (slab(-0.3, z - 1.2, z - 0.5) ^ grey, GREY_L)]
    return P + [(bolts('z', z - 1.05, [(26.6, 5.7), (36.2, 9.6)], r=0.8, h=0.6), GREY)]
LOWB = [(15.9, 7.4), (25.0, 7.6), (31.0, 9.0), (36.0, 11.6), (39.5, 18.0), (46.0, 24.0)]

CORE_X, UPPER_X, WALL_X = 0.9, 14.4, 15.4                   # inner faces of the shoulder (in truck mode the two sides nearly meet in the engine bay), of the upper arm, and of the solid outer half of the shoulder
PIN_S = 3.0                                                # shoulder pin radius
HUB_X = 8.9                                                # outer face of the hub at the pin's inner end: the link's eye runs along the pin between it and the wall
WPIV, WPOP, WSWING = (33.2, 31.8), 4.2, -106.0               # the shoulder blade's pivot on the shoulder (X, Y), along Z; it lifts this far, turns this far outwards (deg) and drops back
WZ = 47.2                                                  # underside of the blade

def shoulder_turn():
    """What the shoulder link needs cut from the shoulder. In truck mode it lies in a channel; pulled out along the pin, it
    turns in a slot between the hub and the wall. Turned, it is out of line with the channel, so the side can't slide back in."""
    wy, wz = SHT
    a0 = np.degrees(np.arctan2(SHP[1] - wz, SHP[0] - wy)); a1, a2 = a0 - 16.0, a0 + SH_SWING + 106.0
    n = np.array([np.cos(np.radians(a0)), np.sin(np.radians(a0))]) * CLICK_R
    return union([sector_x((0.0, wy, wz), 17.4, 28.8, a1, a2, 0.0, WALL_X, 40), sector_x((0.0, wy, wz), 0.0, 17.6, a1, a2, HUB_X, WALL_X, 40),      # the shaft and the bar, turning
                  bar_x(HUB_X, 27.4, SHT, SHP, 4.0), cyl(((HUB_X + 27.4) / 2, wy, wz), 'x', 6.2, 27.4 - HUB_X, 64), cyl((13.7, *SHP), 'x', 5.6, 27.4, 72),      # truck mode: the channel
                  cyl((27.2, wy + n[0], wz + n[1]), 'x', 0.95, 1.4, 24)] +
                 [M.sphere(0.95, 20).translate([WALL_X, wy + CLICK_R * np.cos(np.radians(t)), wz + CLICK_R * np.sin(np.radians(t))]) for t in a0 + SH_SWING + np.arange(0, 91, 15)])   # arm clicks

# ---- the shoulder blade: the hood's outer strip
def wing_turned(q, a=WSWING):
    """A solid of the blade in the truck, turned a degrees on its post."""
    return q.transform(kin.about((*WPIV, 0.0), (0, 0, 1), a)[:3].tolist())

def as_robot(pts):
    """Points (x, y) as they lie on the shoulder of the robot -> where they are on the blade in the truck. The robot's front view of side A is
    this plane: robot x = -(x + 36.7), robot z = 137.2 - y."""
    t = np.radians(-WSWING); px0, py0 = WPIV
    return [(px0 + (x - px0) * np.cos(t) - (y - py0) * np.sin(t), py0 + (x - px0) * np.sin(t) + (y - py0) * np.cos(t)) for x, y in pts]

WLIP = (49.2, 39.4, 43.4)                                   # the outer skin of the arch lip goes with it: inner X, front Y, underside; what is behind the skin is left empty over the wheel
WNOSE = 5.3                                                # its inner strip beside the hood's raised middle starts here (Y)
WSEAM = ((33.7, 46.9), (51.5, 50.6))                       # the seam between the blade and the crown of the fender, at the back end of the hood
STEP = (39.6, 51.6)                                        # inside this X and behind the line CUT_ both are only this high (Z): the windows' lapels lie over them

def seam_y(x):
    (xa, ya), (xb, yb) = WSEAM
    return ya + max(x - xa, 0.0) * (yb - ya) / (xb - xa)

def under_lapels(c=0.0):
    """The room under the windows' lapels, taken off the blade and the fender's crown (shrunk by 1.3 c)."""
    (xa, ya), (xb, yb) = CUT_; e = lambda x: ya + (x - xa) * (yb - ya) / (xb - xa) - 0.4 + 1.3 * c
    return pz(STEP[1] + c, 80.0, [(0.0, e(xa)), (xa, e(xa)), (STEP[0] - c, e(STEP[0] - c)), (STEP[0] - c, 62.0), (0.0, 62.0)])

def wing_zone(c=0.0):
    """Side A: the part of the truck's top that is the robot's shoulder blade (grown by c): the hood's outer strip beside its raised middle and the brow over
    the headlight, back to the seam at the end of the hood, down to WZ."""
    x0, x1 = HOOD_X + 0.3 - c, HOOD_W + 0.3 - c; k = HOOD_END - 0.1
    q = [((x0, -8.0), (47.4 + c, -8.0), (47.4 + c, 30.0), (x0, 30.0)), ((x1, WNOSE - c), (x0 + 6.0, WNOSE - c), (x0 + 6.0, 38.0), (x1, 38.0)), ((x1, 37.9), (x0 + 6.0, 37.9), (x0 + 6.0, k), (x0, k)),
         ((x0, 30.0), (WSEAM[0][0], 30.0), (WSEAM[0][0], WSEAM[0][1] + c), (x0, WSEAM[0][1] + c)), ((WSEAM[0][0] - 0.1, 30.0), (52.0 + c, 30.0), (52.0 + c, seam_y(52.0) + c), (WSEAM[0][0] - 0.1, WSEAM[0][1] + c))]
    return union([hull([(x, y, zz) for x, y in pts for zz in (WZ - 1.2 * c, 75.0)]) for pts in q]) + wing_lip(c) - under_lapels(c)

def wing_lip(c=0.0):
    """The piece of the arch lip on the blade (grown by c): on the robot it is the blade's raised outer tip."""
    x, y, z = WLIP; o = seam_y(52.0) + c
    return hull([(xx, yy, zz) for xx, yy in ((x - c, y - c), (52.0 + c, y - c), (52.0 + c, o), (x - c, seam_y(x) + c)) for zz in (z - 1.2 * c, WZ + 1.0)]) + \
        hull([(xx, yy, zz) for xx, yy in ((43.5 - c, 21.0 - c), (45.4 + c, 21.0 - c), (52.0 + c, 38.0 - 1.3 * c), (52.0 + c, o), (43.5 - c, seam_y(43.5) + c)) for zz in (WZ - 1.2 * c, 60.0)])

def wing_top():
    """All of side A's top panels that the blade is cut from; its inner edge is chamfered, a dark line beside the hood's raised middle."""
    side = box(HOOD_W + 0.3, 60.0, -10.0, 54.4, 30.0, 75.0) - hull([(x, y, z) for y in (0.0, 38.6) for x, z in ((HOOD_W - 1.0, 53.0), (HOOD_W - 1.0, 60.0), (HOOD_W + 4.6, 60.0))])
    return keep([(q ^ side, c) for q, c in soft(hood()) + soft(brow_piece())])

WKEY = (2.0, 7.2, 44.9)                                    # the key under the blade: half width, length from the pivot to its rear end, underside

def wing_key(c=0.0, a=0.0):
    """The bar under the blade (grown by c), turned a degrees: it drops into one of two slots in the shoulder. It points one way
    only, so the slots lie well apart and each keeps its full walls."""
    px0, py0 = WPIV; w, l, z = WKEY
    return wing_turned(box(px0 - w - c, px0 + w + c, py0 - w - c, py0 + l + c, z - c, WZ + 0.6), a)

def crown_ridge():
    """The ridge along the foot of the cab, beside the windows' lips."""
    rg = lambda y, h: [(38.6, y, 49.5), (43.6, y, 49.5), (38.6, y, h - 0.4), (40.0, y, h - 0.6), (43.2, y, 50.6 + (h - 52.0) * 0.12)]
    return union([rnd(hull(rg(y0, h0) + rg(y1, h1)), 0.3) for (y0, h0), (y1, h1) in (((44.0, 55.0), (58.4, 55.6)), ((58.0, 55.6), (70.4, 52.2)))])

def fender_flare():
    """The fender's top edge flares out in one straight line from the brow over the lamps to the arch's lip, and runs back flush with it."""
    return rnd(hull([(x, y, z) for x, y, h in ((42.0, 21.0, 50.2), (44.8, 21.0, 49.6), (50.8, 38.0, 48.9), (50.8, 66.4, 48.9), (42.0, 66.4, 50.3)) for z in (h, 46.4)]), 0.3)

def blade_facet():
    """One smooth facet from the cowl ramp down to the fender's outer edge, over the seams between the panels."""
    return rnd(hull([(31.0, 27.0, 48.0), (44.6, 27.0, 48.0), (31.0, 47.2, 48.0), (44.6, 47.2, 48.0), (32.0, 27.0, 53.1), (43.6, 25.0, 50.4), (44.6, 47.2, 50.4), (39.4, 47.2, 56.0), (33.0, 47.2, 57.0), (33.0, 38.0, 55.0)]), 0.3)

@functools.lru_cache(None)
def truck_top():
    """The truck's top panels on side A, that the blade and the fender's crown are cut from."""
    return tuple(keep(wing_top() + soft(fender()) + [(fender_flare(), ORANGE), (hull([(x, y, z) for x, y, h in ((33.0, 21.5, 50.6), (42.6, 21.5, 50.6), (44.6, 21.5, 49.4), (33.0, 28.4, 50.7), (43.4, 28.4, 50.7), (45.0, 28.4, 49.9)) for z in (46.6, h)]), ORANGE), (crown_ridge() - box(0.0, 60.0, 0.0, 46.9, 0.0, 80.0), ORANGE), (blade_facet() - box(0.0, 60.0, 46.9, 90.0, 0.0, 80.0), ORANGE)]))

WPOST = (37.0, 0.8, 1.6)                                   # the post's captive head: underside, height of its rim, height of its cone
# the blade's pattern, as it lies on the robot's shoulder (X, Y as in the truck): the panel step, the light grey band, the lamp and its bezel, the dark edge under the band
B_STEP = [(70.0, 17.0), (45.0, 20.5), (37.0, 21.6), (23.0, 26.6), (17.4, 37.0), (4.0, 41.4), (4.0, 70.0), (70.0, 70.0)]
B_BAND = [(47.4, 26.2), (49.6, 32.6), (48.4, 34.4), (27.6, 40.8), (25.0, 39.2), (25.4, 34.2)]
B_LAMP = [(22.4, 37.2), (13.4, 40.8), (11.6, 46.0), (20.6, 43.0)]
B_DARK = [(60.0, 33.6), (48.6, 36.2), (27.2, 42.8), (24.4, 45.0), (20.0, 60.0), (60.0, 60.0)]

def ccw(pts):
    """The outline pts as a 2D section, whichever way round it is drawn."""
    a = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]))
    return CS([pts if a > 0 else pts[::-1]])

def grown2(pts, d):
    """A 2D section: the outline pts, grown by d."""
    return ccw(pts).offset(d, JoinType.Miter, 2.5)

def wing_plate():
    """Side A shoulder blade: a solid plate on a post with a captive head, with a key under it. In the truck it is the hood's outer strip with its trim: a light
    grey stripe with two rivets beside the hood's raised middle, and an amber marker lamp above the headlight. Lifted, turned and dropped back in, it is the
    robot's swept shoulder: an orange blade in two layers, the light grey band under it and the lamp at its lower end, locked by the key."""
    px0, py0 = WPIV; zone = wing_zone(); P = keep([(q ^ zone, c) for q, c in truck_top()])
    body = union([q for q, _ in P])
    col = lambda pts, d=0.0: grown2(as_robot(pts), d).extrude(40.0).translate([0.0, 0.0, 40.0])                    # an upright column over an outline of the pattern
    lower = lambda q, d: q.translate([0.0, 0.0, -d]) + (q ^ box(0.0, 60.0, -20.0, 80.0, 0.0, WZ + 0.4))
    even = [hull([tuple(v) for v in (body ^ c_).to_mesh().vert_properties[:, :3]]) for c_ in (col(B_BAND, 0.7), ccw([(33.2, 22.0), (41.0, 22.0), (42.0, 38.3), (41.6, 46.9), (34.9, 46.9)]).extrude(40.0).translate([0.0, 0.0, 40.0]))]
    even += [hull([tuple(v) for v in (body ^ box(xa, xb, 44.6, 52.0, WZ, 90.0)).to_mesh().vert_properties[:, :3]]) for xa, xb in ((26.0, 38.0), (37.0, 45.0), (44.0, 60.0))]      # and its end, the robot's outer edge, is one plain face
    body = body + ((union(even) ^ zone) - under_lapels())                                                       # the band and the strip above it each lie on one even surface
    step, band_, bz, lamp, dark = col(B_STEP), col(B_BAND), col(B_LAMP, 0.9), col(B_LAMP), col(B_DARK)
    up = body - step; dn = lower(body ^ step, 0.9) ^ body                                                       # the panel step: the lower layer lies 0.9 mm deeper
    dn = dn - (col(B_BAND, 0.35) - band_)
    line = (col(B_STEP, 0.8) - step) ^ lower(body, 0.9) ^ body                                                  # and a dark line along it
    P = [(up - col(B_STEP, 0.8), ORANGE), (line, BLACK)]
    P += [(dn - band_ - bz - dark, ORANGE), (((lower(body, 1.7) ^ body) ^ (col(B_BAND, 0.35) - band_)) - dark, BLACK), ((dn ^ dark) - band_ ^ lower(body, 2.0), BLACK)]
    P += [(body ^ band_ ^ lower(body, 0.75), GREY_L), ((bz - lamp) ^ dn, BLACK), (lamp ^ lower(body, 0.25) ^ body, AMB)]
    top = lambda x, y: max((body ^ box(x - 0.2, x + 0.2, y - 0.2, y + 0.2, 0.0, 90.0)).bounding_box()[5], WZ)
    for x, y in as_robot([(45.6, 30.4), (28.4, 37.2)]):                                                       # two rivets, nearly flush
        z = top(x, y) - 0.75; P.append((cyl((x, y, z - 0.3), 'z', 1.0, 0.9, 32), BLACK)); P.append((cyl((x, y, z - 0.2), 'z', 0.7, 1.1, 32), GREY))
    z0, h, k_ = WPOST
    P.append((union([hull([(px0 + r * np.cos(t), py0 + r * np.sin(t), z) for r, z in ((4.2, z0), (4.2, z0 + h), (2.6, z0 + h + k_)) for t in np.linspace(0, 2 * np.pi, 49)[:-1]]), cyl((px0, py0, 43.0), 'z', 2.6, 11.0, 48)]), GREY))
    P.append((wing_key(), DARK))
    P += [(M.sphere(0.65, 16).translate([px0 + s * 4.0, py0, z0 + 0.5]), GREY_D) for s in (1, -1)]          # click: two opposed bumps, so the post can't slip sideways past them
    return keep(P)

def wing_socket():
    """Cut from the shoulder for the blade: its place in the truck, the two slots of its key, and the socket of its post with
    the clicks (truck; lifted; turned; dropped in)."""
    px0, py0 = WPIV; t = np.linspace(0, 2 * np.pi, 49)[:-1]; z0, h, k_ = WPOST; top = z0 + h + 0.3 + WPOP
    s = [hull([(px0 + r * np.cos(a), py0 + r * np.sin(a), z) for r, z in ((4.5, z0 - 0.3), (4.5, top), (2.9, top + k_)) for a in t]), cyl((px0, py0, 46.0), 'z', 2.9, 8.0, 48), wing_zone(0.3), wing_key(0.3), wing_key(0.3, WSWING), wing_turned(wing_lip(0.35)), box(43.2, WLIP[0] + 0.1, WLIP[1] - 0.3, 52.0, WLIP[2] - 0.4, WZ)]
    s += [M.sphere(0.85, 20).translate([px0 + 4.0 * np.cos(np.radians(a + b)), py0 + 4.0 * np.sin(np.radians(a + b)), z0 + 0.5 + h2]) for a, h2 in ((0.0, 0.0), (0.0, WPOP), (WSWING, WPOP), (WSWING, 0.0)) for b in (0.0, 180.0)]
    return union(s)

# ---- the fender's crown: it flips over and is the front of the robot's upper arm
CRH, CR_R = (35.0, 46.0), 1.0                              # its hinge (X, Z), along Y, at the foot of the cab, and the pin's radius
CR_Y = (48.4, 71.6)                                        # its barrel (Y)
CR_END = 72.0                                              # its rear end on the fender's top (Y)
CR_LIP = (43.5, 43.2)                                      # the arch lip that goes with it over the wheel: inner X, underside

def crown_zone(c=0.0):
    """Side A: the crown of the fender over the wheel, with the arch's lip (grown by c), from the end of the hood back."""
    xi = 34.3 - c; y = lambda x: seam_y(x) + 0.3 - c; (xl, zl), yl = CR_LIP, CR_END + c
    z = hull([(x, yy, zz) for x, yy in ((xi, y(xi)), (52.0 + c, y(52.0)), (52.0 + c, yl), (xi, yl)) for zz in (WZ - 1.2 * c, 75.0)])
    z = z + hull([(x, yy, zz) for x, yy in ((xl - c, y(xl)), (52.0 + c, y(52.0)), (52.0 + c, yl), (xl - c, yl)) for zz in (zl - 1.2 * c, WZ + 1.0)])
    return z - under_lapels(c)

def crown():
    """Side A: the crown of the front fender. In the truck it closes the fender over the wheel; on the robot it flips 180 degrees in on its hinge, so the
    wheel is bare, and its hidden side, a light grey faceted plate, is the front of the upper arm. It covers the shoulder link's channel."""
    x, z = CRH; y0, y1 = CR_Y; zone = crown_zone()
    P = keep([(q ^ zone, c) for q, c in truck_top()])
    edge = hull([(xx, yy, zz) for xx, zz in ((33.0, 48.8), (35.1, 48.8), (37.8, 52.0), (33.0, 52.0)) for yy in (40.0, 80.0)])                    # its inner top edge is chamfered: it turns past the tyre
    P = [(q - edge, c) for q, c in P]
    tyre = cyl((40.0, *SHT), 'x', 22.2, 40.0, 128); y = lambda xx: seam_y(xx) + 0.3
    pan = rnd(hull([(xx, yy, zz) for xx, zz, d in ((36.0, 47.6, 0.0), (36.4, 45.0, 0.4), (40.6, 43.4, 1.4), (47.0, 43.4, 1.4), (49.9, 44.6, 0.4), (49.9, 47.6, 0.0)) for yy in (y(50.6) + d, CR_END - 0.6 - d)]), 0.5)      # the hidden side: the upper arm's front, in three facets
    pan = pan ^ box(30.0, 60.0, 40.0, 80.0, 40.0, 48.4)
    P = [(q - hull([(xx, yy, zz) for xx in (30.0, 60.0) for yy, zz in ((40.0, 40.0), (40.0, 45.2), (53.0, 45.2), (56.0, 43.0), (56.0, 40.0))]), c) for q, c in P]      # its upper end passes under the blade
    skin = box(20.0, 50.5, 40.0, CR_END - 0.7, 40.0, 47.7) ^ union([q for q, _ in P]).translate([0.0, 0.0, -1.3]); P = keep([(q - skin, c) for q, c in P] + [(q ^ skin, GREY_L) for q, c in P])
    gv = [slot((36.0, yy, 42.4), (51.0, yy, 42.4), (0, 0, -1), 0.6, 3.6) for yy in (54.6, 66.2)]
    pan = pan - union(gv) - hull([(xx, yy, zz) for xx in (30.0, 60.0) for yy, zz in ((40.0, 40.0), (40.0, 45.2), (53.0, 45.2), (56.0, 43.0), (56.0, 40.0))])
    pan = pan - hull([(xx, yy, zz) for xx in (43.0, 60.0) for yy, zz in ((65.0, 49.0), (65.0, 47.4), (73.0, 44.0), (73.0, 49.0))])
    P = [(q - box(20.0, 49.6, 40.0, 80.0, 40.0, 43.6), c) for q, c in P]
    P.append((pan - tyre, GREY_L))
    P.append((rnd(hull([(xx, yy, zz) for xx, zz in ((x - 2.2, z - 1.4), (x - 1.0, z - 2.6), (x + 5.0, z - 2.6), (x + 5.0, z + 2.1), (x - 1.4, z + 2.1), (x - 2.2, z + 1.3)) for yy in (y0, y1)]), 0.25) - tyre, GREY_L))                          # its barrel, shaped as the inner facet of the plate
    bore = cyl((x, (y0 + y1) / 2, z), 'y', CR_R + SC, 40.0, 40)
    dim = union([M.sphere(0.8, 16).translate([x, y0 - 0.3, z + d]) for d in (1.9, -1.9)])
    blade = wing_zone(0.3) + wing_turned(wing_zone(0.35)).transform(kin.about((x, 0.0, z), (0, 1, 0), 180.0)[:3].tolist())       # clear of the blade, in the truck and on the robot
    blade = blade + box(33.0, 40.2, 40.0, 48.45, 40.0, 60.0)                                                  # its inner corner turns past the end of the hood
    return keep([(q - bore - dim - blade, c) for q, c in P])

def crown_room():
    """Cut from the fender and the cab's side for the crown: its place in the truck, its barrel, and the void over the wheel."""
    x, z = CRH; y0, y1 = CR_Y
    return union([crown_zone(0.3), cyl((x, (y0 + y1) / 2, z), 'y', 3.7, y1 - y0 + 0.6, 56), box(18.0, 44.0, y0 - 0.3, CR_END + 0.3, 35.4, 48.0)])

def crown_pin():
    """The crown's hinge pin, fixed in the fender at both ends, the lug that carries its front end, and the rest it lies on."""
    x, z = CRH; y0, y1 = CR_Y
    lug = box(x - 1.7, x + 3.4, 40.6, y0 - 0.3, z - 3.6, WZ - 0.3) - cyl((40.0, *SHT), 'x', 21.7, 40.0, 96)
    return [(cyl((x, (y0 + y1) / 2, z), 'y', CR_R, y1 - y0 + 4.0, 40) ^ box(0.0, 60.0, 0.0, 90.0, 0.0, WZ - 0.3), SILVER), (lug, DARK), (M.sphere(0.6, 16).translate([x, y0 - 0.3, z - 1.9]), DARK)]

# ---- the top of the shoulder: a dark cap with the vent box on it
VUP = 16.4                                                 # it slides this far up out of the shoulder (in the truck: forwards)
V_OUT = [(31.6, 10.4), (22.4, 0.6), (7.0, 1.6), (3.6, 5.6), (5.6, 17.6), (27.0, 17.6), (27.0, 11.8), (30.4, 11.8)]      # the box's outline on the robot (X, Y as in the truck; robot up is -Y)
V_IN = [(26.2, 11.4), (20.4, 5.0), (9.4, 5.6), (8.4, 7.2), (10.4, 16.6), (24.0, 16.6)]             # its opening
V_CAP = [(30.3, 10.2), (24.2, 8.6), (11.4, 12.6), (3.4, 16.4), (1.4, 21.0), (1.4, 24.4), (20.0, 24.4), (27.0, 18.0), (29.7, 13.4)]       # the cap in front of its foot
VZ = (28.4, 43.3)                                          # back and front of the box (Z)
CAP_Z, BRIDGE = 45.2, (17.6, 40.0)                         # underside of the cap; X range where cap and box are joined (elsewhere a fixed plate slides in between)
VTAIL = ((15.8, 23.0), (17.4, 21.4), (13.0, 24.0), (20.6, 26.4))       # its T rail behind it: X of the head and the neck, Y range on the robot, Z of the head

def vent():
    """Side A, drawn as on the robot: the shoulder's dark cap with a thin amber line, and on it a closed vent box: a chunky bevelled orange frame round dark
    louvres, front and back. In the truck it is sunk in the shoulder, under the hood; on the robot it slides 16 mm up on a T rail."""
    z0, z1 = VZ; H = lambda pts, a, b: ccw(pts).extrude(b - a).translate([0.0, 0.0, a]); mit = lambda pts, d: ccw(pts).offset(d, JoinType.Miter, 2.0).to_polygons()[0]
    lay = lambda pts, L: union([hull([(x, y, z) for d, z in L for x, y in mit(q, d)]) for q in pts])
    shell = lay([V_OUT[:6]], ((-1.0, z0), (0.0, z0 + 1.0), (0.0, z1 - 1.3), (-1.3, z1))) - box(27.0, 40.0, 11.8, 30.0, 0.0, 60.0)
    mouth = lay([V_IN], ((0.9, z1 + 0.05), (0.0, z1 - 1.0), (0.0, z1 - 3.8))); rear = H(V_IN, z0 - 0.1, z0 + 1.0)
    side = hull([(x, y, z) for x, y in ((3.0, 6.6), (3.0, 15.0), (4.5, 6.6), (5.3, 15.0)) for z in (32.0, 40.0)])                                       # a dark slot in its inner side
    P = [(shell - mouth - rear - side, ORANGE), (H(V_IN, z1 - 4.8, z1 - 3.6), BLACK), (H(V_IN, z0 + 0.8, z0 + 1.8), BLACK),
         (shell ^ hull([(x, y, z) for x, y in ((4.5, 6.6), (5.3, 15.0), (7.0, 6.6), (7.0, 15.0)) for z in (32.0, 40.0)]), BLACK)]
    fin = lambda y: hull([(x, yy, z) for x in (0.0, 40.0) for yy, z in ((y, z1 - 3.8), (y + 1.5, z1 - 3.8), (y + 0.9, z1 - 1.2), (y + 0.1, z1 - 1.2))])
    P += [(fin(y) ^ mouth, DARK) for y in np.arange(6.4, 17.0, 2.3)]
    P += [(rbox(8.0, 27.0, yy, yy + 1.0, z0 + 0.2, z0 + 1.2, 0.2) ^ H(V_IN, z0, z0 + 2.0), GREY_D) for yy in (6.6, 8.7, 10.8, 12.9, 15.0)]            # louvres in its back, too
    cap = lay([V_CAP], ((0.0, CAP_Z), (0.0, 45.6), (-1.1, 46.8)))
    am = hull([(x, y, z) for x, y in ((27.0, 12.4), (26.0, 11.0), (15.0, 14.6), (12.6, 17.0)) for z in (45.0, 48.0)])
    cap = grooves(cap, [slot((10.6, 14.2, 46.8), (7.6, 23.4, 46.8), (0, 0, 1), 0.7, 0.8)])
    P += [(cap - am, DARK), (cap ^ am ^ box(0.0, 60.0, 0.0, 60.0, 40.0, 46.4), AMB), (H(V_CAP, z1 - 0.3, CAP_Z + 0.1) ^ box(*BRIDGE, 0.0, 17.6, 0.0, 60.0), DARK)]
    (h0, h1), (n0, n1), (y0, y1), (zh0, zh1) = VTAIL
    P += [(box(h0, h1, y0, y1, zh0, zh1), DARK), (box(n0, n1, y0, y1, zh0, z0 + 1.4), DARK), (box(n0, n1, 17.0, y1, z0, z1), DARK)]                      # the T rail
    P.append((M.sphere(0.6, 16).translate([(h0 + h1) / 2, y1 - 2.0, zh0]), DARK))
    return keep([(q.translate([0.0, VUP, 0.0]) - shoulder_turn(), c) for q, c in P])

def vent_room(c=0.3):
    """Cut from the shoulder for its cap and vent box: their path from the truck to the robot, the T rail's groove and its two clicks."""
    z0, z1 = VZ; (h0, h1), (n0, n1), (y0, y1), (zh0, zh1) = VTAIL; path = []
    for pts, a, b in ((V_OUT[:6], z0 - c, z1 + c), ([(BRIDGE[0], 17.6), (BRIDGE[0], 10.4), (24.2, 8.6), (30.3, 10.2), (29.7, 17.6)], z1 - 0.6, CAP_Z), (V_CAP, CAP_Z - c, WZ + 0.4)):
        q = ccw(pts).offset(c, JoinType.Miter, 2.0); q = q - CS([[(27.0 + c, 11.8 + c), (60.0, 11.8 + c), (60.0, 60.0), (27.0 + c, 60.0)]]) if a < z0 else q
        sweep_ = CS.batch_boolean([q.translate((0.0, d)) for d in np.linspace(-1.0, VUP, 30)], OpType.Add)
        path.append(sweep_.extrude(b - a).translate([0.0, 0.0, a]))
    path += [box(h0 - c, h1 + c, y0 - 0.5, y1 + VUP + c, zh0 - c, zh1 + c), box(n0 - c, n1 + c, y0 - 0.5, y1 + VUP + c, zh1, z0), box(n0 - c, n1 + c, y0, y1 + VUP + c, z0 - 0.1, z1 + c)]
    return union(path) + union([M.sphere(0.85, 16).translate([(h0 + h1) / 2, y1 - 2.0 + d, zh0]) for d in (0.0, VUP)])

# ---- the shoulder block
def shoulder_armour():
    """The shoulder block, hidden under the hood in the truck. On the robot it is dark: it fills what is behind the blade and guides the shoulder's cap."""
    P = []; tilt = lambda pts, z0, z1, r: rhull([(x, y, z) for x, y in pts for z in (z0, z1)], r)
    P.append((tilt(((1.4, 13.6), (1.4, 11.2), (2.6, 10.0), (19.8, 10.0), (24.6, 13.6)), 12.6, 26.0, 0.5), DARK))              # the top
    bars = [3.6 + 4.2 * k for k in range(4)]
    P[0] = (P[0][0] - union([rbox(x - 0.2, x + 2.5, 9.0, 11.2, 14.6, 28.0, 0.2) for x in bars]), DARK)
    P += [(rbox(x, x + 2.3, 9.75, 11.6, 14.8, 26.3, 0.3), BLACK) for x in bars]
    P.append((box(1.8, 40.0, 13.2, 19.2, 12.8, 22.6), BLACK))
    P.append((px(CORE_X, 41.0, [(18.6, 12.4), (18.6, 30.0), (22.0, 46.0), (41.2, 46.0), (41.2, 12.4)], k=0.5), BLACK))
    P.append((box(1.8, 27.9, 13.2, 19.2, 12.8, 27.9), BLACK))                                                                    # round the vent's rail
    P.append((box(1.4, 24.0, 24.2, 39.4, VZ[1] + 0.3, CAP_Z - 0.3) - shoulder_turn(), BLACK))                                       # a plate behind the cap's lower edge
    lou = [hull([(x, y, z) for x in (2.2, 14.8) for y, z in ((yy, 12.0), (yy + 2.2, 12.0), (yy + 2.2, 13.0), (yy, 14.6))]) for yy in np.arange(20.6, 38.0, 3.2)]      # its back: louvres
    P = [(q - union(lou), c) if c == BLACK else (q, c) for q, c in P]
    P = [(q - vent_room(), c) for q, c in P]
    return P + [(rbox(1.4, 15.6, 18.9, 19.5, 12.2, 13.0, 0.2), GREY_D), (rbox(1.4, 15.6, 40.0, 40.6, 12.2, 13.0, 0.2), GREY_D)]

# ---- the bumper end
BUMP_H, BUMP_KN = (17.5, 10.6), (28.3, 33.7)               # its hinge (Y, Z), along X, under its rear edge; the shoulder's knuckle there

def bumper_zone(c=0.0):
    """Side A's bumper end in the truck (grown by c)."""
    return pz(10.0 - c, 26.2 + c, [(20.75 - c, -3.0), (45.0, -3.0), (45.0, 24.0 + c), (40.0, 24.0 + c), (20.75 - c, 10.0 + 1.3 * c)]) + box(-1.0, 21.0, -3.0, 6.1 + c, 9.0 - c, 27.0 + c)

def bumper_fold():
    """Side A bumper end: it folds 180 degrees under the front corner on its hinge, so on the robot it lies behind the shoulder."""
    y, z = BUMP_H; x0, x1 = BUMP_KN
    keepout = box(20.0, 50.0, y, 40.0, 0.0, 40.0) - cyl((35.0, y, z), 'x', 15.9, 40.0, 128)                    # its rear top edge is rounded to turn past the fender
    cut_ = keepout + box(10.0, 20.6, -10.0, 40.0, 0.0, 40.0) + box(x0 - 0.3, x1 + 0.3, y - 2.6, y + 2.7, 7.0, 14.4)
    P = [(q - cut_, c) for q, c in soft(bumper_end())] + soft(bumper_post()) + bumper_centre()
    P.append((pz(25.6, 26.5, [(22.4, 1.8), (37.2, 1.8), (42.4, 8.0), (42.4, 16.0), (32.0, 16.0), (22.4, 9.4)], k=0.4) - union([rbox(25.0, 38.0, yy, yy + 1.8, 25.9, 27.0, 0.2) for yy in (3.6, 7.0)]), ORANGE))      # hidden under the headlight; on the robot it is the shoulder's back
    P.append((pz(25.4, 26.0, [(23.0, 2.6), (37.0, 2.6), (41.6, 8.4), (41.6, 15.4), (32.0, 15.4), (23.0, 9.0)]), BLACK))
    for a, b in ((x0 - 4.3, x0 - 0.3), (x1 + 0.3, x1 + 4.3)):
        P.append((cyl(((a + b) / 2, y, z), 'x', 2.2, b - a, 48) + box(a, b, y - 6.0, y, z - 0.5, z + 2.1), BLACK))
    low = box(0.0, LAMP_CUT, -10.0, 40.0, 0.0, 60.0); lb = lower_back(); top = union([q for q, _ in lb]) + box(10.0, 60.0, -10.0, 40.0, LAMP_Z[0] - 1.3, 60.0)
    band_ = [((q ^ low) - (top if c not in (AMB, LAMP_W) else M()), c) for q, c in lower_lamps()]; rim = lower_zone().translate([0.0, -2.0, 0.0])
    band_ = keep([(q ^ rim if c == BLACK else q, c) for q, c in band_] + [(q - rim, ORANGE) for q, c in band_ if c == BLACK])                                 # its hidden rear side is orange
    P += band_ + [(q ^ low, c) for q, c in lb]                            # the lower lamp's band stands on it
    P.append((pz(25.6, 28.2, [(21.6, 3.6), (31.6, 5.2), (37.6, 9.8), (37.6, 13.0), (31.0, 8.4), (21.6, 7.0)]), BLACK))
    dim = union([M.sphere(0.65, 16).translate([x0, y, z + d]) for d in (1.8, -1.8)])
    P = [(q - dim, c) for q, c in P]
    P.append((cyl((31.0, y, z), 'x', 1.1, 13.4, 40), SILVER))
    P.append((box(42.4, 43.0, 17.1, 22.5, 13.1, 21.9), BLACK))                                          # fills a sealed slit
    return keep(P)

def bumper_room():
    """Cut from the shoulder and fender: the bumper end in the truck, its hinge, and the bed it lies in on the robot."""
    y, z = BUMP_H; x0, x1 = BUMP_KN
    return union([bumper_zone(0.3), lower_zone(0.36) ^ box(0.0, LAMP_CUT + 0.3, -10.0, 40.0, 0.0, 60.0), cyl((x0 - 2.0, y, z), 'x', 2.6, 5.2, 48), cyl((x1 + 2.0, y, z), 'x', 2.6, 5.2, 48), box(x0 - 4.6, x1 + 4.6, 11.0, y + 1.0, 8.0, 13.1), box(20.0, 44.4, 10.0, 36.4, 4.0, 11.7) - box(x0 - 0.1, x1 + 0.1, 0.0, 40.0, z - 3.0, 12.0)])

def shoulder():
    """Side A shoulder and upper arm in one: the front fender with the bumper end, the armour block that fills the engine bay,
    the spine past the wheel, and the upper-arm block with the step box."""
    wy, wz = SHT
    turn = shoulder_turn()
    wheel = cyl((40.0, wy, wz), 'x', ARCH_R - 0.6, 19.0, 128)
    plug = box(0.0, 34.7, 41.2, 60.0, 34.9, 46.8) + box(0.0, 34.7, 54.6, 60.0, 32.6, 60.0) + box(0.0, 24.75, 41.2, 60.0, 34.9, 60.0)      # the plug boxes on the cab's front wall
    front = headlight_zone(0.35) + lamp_arm(0.6) + box(0.0, HOOD_X + 0.3, -5.0, 60.0, WZ - 0.5, 60.0) + box(0.0, 20.85, -8.0, 9.4, 0.0, 27.0) + box(0.0, 15.85, -8.0, 6.8, 20.0, 60.0) + box(0.0, 17.5, -8.0, 6.8, 37.6, 60.0)                 # headlight unit, hood, centre bumper and grille
    room = turn + wheel + plug + front + wing_socket() + crown_room() + vent_room() + bumper_room()
    core = rnd(px(WALL_X, 36.0, [(38.8, 12.6), (38.8, 41.8), (40.8, 41.8), (41.2, 34.6), (54.4, 34.6), (54.4, 31.0), (71.0, 31.0), (71.0, 12.6)], k=1.0), 0.7)
    louvre = rbox(17.4, 28.2, 21.6, 45.4, 11.0, 13.7, 0.5)                                            # vent panel in its back face (the truck's underside)
    core = grooves(core, [slot((WALL_X, yy, 12.6), (36.0, yy, 12.6), (0, 0, -1), 0.7, 0.6) for yy in (19.6, 47.4)] + [slot((WALL_X, yy, 12.6), (30.0, yy, 12.6), (0, 0, -1), 0.6, 0.6) for yy in (57.6, 66.0)]) - louvre
    recess = box(15.0, 31.5, 41.3, 80.0, 14.2, 28.6); arm = box(15.0, 31.5, 41.3, 80.0, 28.6, 40.0)          # beside the link the core is dark, so the joint sits in shadow; its front is the top of the light grey upper arm
    top_ = box(0.0, 60.0, 0.0, 47.0, 0.0, 60.0); P = [((core - room - recess - arm) ^ top_, DARK), (core - room - recess - arm - top_, GREY_L), ((core - room) ^ recess, BLACK), ((core - room) ^ arm, GREY_L)] + [(q - room, c) for q, c in shoulder_armour()]
    boss = rnd(hull([(x, y, z) for x0, x1, y0, y1, zz in ((22.4, 41.0, 20.6, 41.0, 28.0), (22.4, 41.0, 20.6, 41.0, 46.9)) for x in (x0, x1) for y in (y0, y1) for z in (zz,)]), 0.6)
    P.append((boss - room, BLACK))                                                                       # the raised outer half of the block carries the blade's post
    P.append((rbox(17.0, 28.6, 21.2, 45.8, 13.4, 14.6, 0.3) - room, BLACK))
    P += [(hull([(x, y, z) for x in (17.2, 28.4) for y, z in ((v, 13.5), (v + 2.2, 13.5), (v + 2.2, 12.9), (v + 1.2, 12.7))]), GREY_D) for v in np.arange(22.4, 43.0, 3.3)]
    P.append((bolts('z', 12.6, [(18.0, 19.6), (28.0, 19.6), (18.0, 49.6), (28.0, 49.6)], s=-1, r=0.42, h=0.6), GREY_D))
    x0, x1 = BUMP_KN; y, z = BUMP_H
    P.append(((cyl(((x0 + x1) / 2, y, z), 'x', 2.2, x1 - x0, 48) + box(x0, x1, y - 1.9, y + 2.2, z, 14.0)) - cyl((31.0, y, z), 'x', 1.1 + SC, 30.0, 40), DARK))      # the bumper end's hinge
    P.append((M.sphere(0.45, 16).translate([x0, y, z + 1.8]), DARK))                                    # its click
    bed = front + wing_socket() + crown_room() + vent_room() + bumper_room() + plug
    # spine: past the inner side of the wheel to the upper arm
    sp = px(27.4, 30.9, [(24.0, 12.8), (62.5, 12.8), (88.0, 13.4), (88.0, 29.0), (62.5, 29.0), (52.0, 31.8), (24.0, 34.0)], k=0.5)
    P.append((sp - plug - wing_socket() - crown_room() - vent_room() - turn, DARK))
    P += upper_arm(turn, plug)
    P += [(q - bed - box(43.0, 47.2, 13.0, 17.35, 25.0, 27.3) - guard_zone(0.35), c) for q, c in soft(fender())]      # without the thin tab under the headlight's corner, and without its rear end: that is the elbow guard
    P.append((box(29.0, 36.0, 74.0, 80.2, 13.0, 28.4) - cyl((40.0, *SHT), 'x', WR + 1.2, 30.0, 128), DARK))      # joins the rear end of the arch to the spine
    P += [((q ^ box(36.0, 50.0, 17.3, 40.0, 26.6, 50.0)) - bed, c) for q, c in soft(lamp_housing(), 0.5)]           # the side of the headlight housing stays on the shoulder
    P += [(q - bed, c) for q, c in lower_lamps()]
    P += crown_pin()
    return elbow_upper(keep(P))

def octo(y, x0, x1, z0, z1, k):
    """An octagon round the arm at Y = y: corners cut by k."""
    return [(x, y, z) for x, z in ((x0 + k, z0), (x1 - k, z0), (x1, z0 + k), (x1, z1 - k), (x1 - k, z1), (x0 + k, z1), (x0, z1 - k), (x0, z0 + k))]

def upper_arm(turn, plug):
    """The upper arm: slim, light grey and faceted, it tapers to a black elbow with round joint covers. And the dark hub on the shoulder pin."""
    wy, wz = SHT; P = []
    up = rnd(hull(octo(54.8, UPPER_X, 30.4, 18.0, 31.4, 1.8) + octo(68.0, UPPER_X, 30.4, 11.4, 31.4, 2.4) + octo(75.4, UPPER_X, 30.4, 11.4, 31.4, 2.4) + octo(81.4, 17.4, 30.4, 14.4, 29.6, 2.2)), 0.5)
    up = grooves(up, [slot((19.2, 56.0, zz), (19.2, 76.0, zz), (0, 0, n), 0.6, 0.6) for zz, n in ((31.4, 1), (11.4, -1))] + [slot((14.0, 75.4, zz), (30.0, 75.4, zz), (0, 0, n), 0.6, 0.6) for zz, n in ((31.4, 1), (11.4, -1))] + [slot((UPPER_X, 75.4, 13.0), (UPPER_X, 75.4, 30.0), (-1, 0, 0), 0.6, 0.6)])
    P.append((up - turn, GREY_L))
    P.append((rbox(UPPER_X - 0.4, UPPER_X + 0.4, 62.0, 73.0, 15.6, 27.0, 0.25) - turn, GREY))
    core = rnd(hull(octo(79.0, 18.6, 30.6, 15.0, 28.6, 2.0) + octo(94.8, 18.6, 30.6, 14.4, 28.6, 2.0)), 0.4)                                                # the elbow: black, ribbed, with a round cover on each side
    core = core - union([box(10.0, 40.0, yy, yy + 1.0, a, b) for yy in (82.6, 84.8, 91.8) for a, b in ((0.0, 15.4), (28.0, 40.0))])
    P.append((core, BLACK))
    P.append((cyl((23.9, 88.0, 21.6), 'x', 6.6, 14.4, 72), DARK))
    P += [(cyl((x, 88.0, 21.6), 'x', 4.6, 1.2, 64) - cyl((x + d, 88.0, 21.6), 'x', 2.6, 1.0, 48), GREY) for x, d in ((16.6, -0.7),)]
    link = rnd(px(29.8, 34.2, [(79.0, 13.6), (79.0, 28.6), (84.0, 31.6), (103.6, 32.5), (106.6, 30.0), (106.6, 13.4), (104.4, 11.6), (84.0, 11.6)], k=0.6), 0.4)
    P.append((grooves(link, [slot((34.2, 84.0, zz), (34.2, 104.0, zz), XA, 0.5, 0.4) for zz in (15.6, 26.0)]), BLACK))
    hub = cyl(((CORE_X + HUB_X) / 2, wy, wz), 'x', 17.0, HUB_X - CORE_X, 128) ^ box(0.0, 30.0, 30.0, 80.0, 11.6, 32.2)      # round shoulder hub on the pin's inner end: smooth and dark, the shadow between chest and arm
    hub = grooves(hub, [slot((x, 41.0, zz), (x, 71.0, zz), (0, 0, n), 0.6, 0.6) for x in (3.4, 6.4) for zz, n in ((32.2, 1), (11.6, -1))])
    P.append((hub - plug - (cyl((CORE_X, wy, wz), 'x', 9.6, 1.6, 96) - cyl((CORE_X, wy, wz), 'x', 7.4, 3.0, 96)), DARK))
    P.append((cyl((CORE_X + 0.3, wy, wz), 'x', 5.0, 1.6, 64), GREY))
    return P

GUARD_R, GUARD_Y = 27.4, 80.75                             # the forearm's elbow guard: how far it reaches past the elbow's axis, and its front edge below that (truck: Y)

def guard_zone(c=0.0):
    """Side A: the part of the fender behind the wheel arch that belongs to the forearm (grown by c). Round the elbow's axis its edge is an arc, so it passes
    under the wheel when the elbow bends."""
    ey, ez = ELB
    return cyl((50.0, ey, ez), 'x', GUARD_R + c, 30.8 + 2 * c, 160) + box(34.6 - c, 65.4, GUARD_Y - c, ey, -5.0, ez)

def elbow_guard():
    """The forearm's pointed elbow guard: in the truck the panel behind the front wheel with its vent, and the step box under the door, in one piece. Its
    hidden inner side slopes, so on the robot it runs out to a point beyond the elbow."""
    ey, ez = ELB; z = guard_zone()
    P = [(q ^ z, c) for q, c in soft(fender())] + soft(step_box())
    slope = pz(-5.0, 60.0, [(33.0, 79.0), (43.6, 79.0), (43.0, 82.6), (35.2, 97.0), (33.0, 97.0)])                # hidden in the truck: its inner upper corner
    turn = sector_x((0.0, ey, ez), 0.0, 9.2, 84.0, 246.0, 34.0, 41.3, 18) + box(34.0, 41.3, ey - 6.0, ey, ez - 3.25, ez) + cyl((37.7, ey, ez), 'x', 3.3, 7.4, 48) + box(20.0, 35.4, 99.0, 150.0, 0.0, 60.0)      # the elbow turns in here
    fill = rnd(px(40.0, 44.6, [(82.0, 12.0), (82.0, 31.0), (92.0, 32.6), (109.6, 32.6), (109.6, 12.0)], k=0.8), 0.4)
    P = [(q - slope - turn, c) for q, c in P + [(fill, ORANGE)]]
    P.append(((pz(12.6, 19.6, [(34.8, 81.6), (46.0, 81.6), (46.0, 98.0), (34.8, 98.0)]) ^ (slope + box(40.0, 46.0, 81.6, 98.0, 12.6, 19.6))) - turn, BLACK))      # a dark wall closes the gap behind the slope
    return keep([(grooves(q, [slot((44.6, 83.4, 33.0), (37.4, 97.6, 33.0), (0, 0, 1), 0.7, 0.9), slot((37.4, 97.6, 33.0), (43.4, 104.0, 33.0), (0, 0, 1), 0.7, 0.9)]) if c == ORANGE else q, c) for q, c in P])

def elbow_upper(P):
    """The upper arm's half of the elbow: two knuckles with the pin's bore."""
    ey, ez = ELB
    P.append((cyl((39.4, ey, ez), 'x', 2.9, 3.0, 48) + box(37.9, 40.9, ey - 7.5, ey, ez - 2.9, ez + 2.4), DARK))     # elbow knuckles
    P.append((cyl((32.0, ey, ez), 'x', 2.9, 3.4, 48) + box(30.3, 33.7, ey - 7.0, ey, ez - 2.9, ez + 2.6), DARK))
    P.append((box(33.0, 40.9, ey - 7.7, ey - 4.3, ez - 2.9, ez + 2.6), DARK))                                  # the bridge from the arm to its outer knuckle, over the forearm's
    pin = cyl((37.0, ey, ez), 'x', 1.7 + SC, 20.0, 40)
    room = union([cyl(((x0 + x1) / 2, ey, ez), 'x', 3.4, x1 - x0, 48) for x0, x1 in ((34.0, 37.6), (41.2, 45.4))])
    dim = union([M.sphere(0.85, 20).translate([33.7, ey - 2.4 * np.sin(np.radians(t)), ez - 2.4 * np.cos(np.radians(t))]) for t in (0, -30, -60)])
    return [(q - pin - room - dim, c) for q, c in P]

DRUM_FLAT = 125.4                            # the drum's rear side is flat here: the back panels stand right behind it
DRUM, DRUM_X = (119.7, 67.45, 6.75), (15.4, 29.2)           # the elbow drum (Y, Z, radius), along X: in the truck the air tank behind the cab, on the door; on the robot it fills the gap between upper arm and forearm

def elbow_drum(P=()):
    """Side A elbow drum: a dark ribbed drum on the rear end of the door, with a grey disc cap at its end and the foot that
    joins it to the door through a notch in the cab's back wall."""
    y, z, r = DRUM; x0, x1 = DRUM_X
    prof = [(0.0, x0)]
    prof += [(r - 1.3, x0), (r - 0.5, x0 + 0.8), (r - 0.5, x0 + 1.4)]
    x = x0 + 1.4
    while x + 2.7 < x1:
        prof += [(r, x + 0.4), (r, x + 1.7), (r - 0.9, x + 1.9), (r - 0.9, x + 2.5)]; x += 2.7
    prof += [(r, x + 0.4), (r, x1 - 0.4), (r - 0.4, x1), (0.0, x1)]
    d = revolve_x([(rr, h) for rr, h in prof], (0, 0, 0), 96).translate([0.0, y, z]) ^ box(0.0, 60.0, 100.0, DRUM_FLAT, 40.0, 90.0)
    foot = rbox(20.2, 29.2, 108.4, y, 61.6, 73.2, 0.5)
    cap = cyl((x0 - 0.1, y, z), 'x', 3.6, 1.0, 64) - cyl((x0 - 0.6, y, z), 'x', 2.2, 1.0, 48)
    fill = box(33.2, 33.6, 100.6, 104.8, 40.8, 46.6) + box(33.2, 33.6, 91.8, 96.6, 45.2, 47.2)          # fills two sealed slits in the door
    return [(d, DARK), (foot, DARK), (cap, GREY), (fill, DARK)]


def arm_pins():
    """The shoulder pin, in line with the wheel's axle, held at both ends: the link's eye turns on it and runs along it."""
    y, z = SHT
    grip = [M.sphere(0.5, 16).translate([20.4, y + 2.95 * np.cos(t), z + 2.95 * np.sin(t)]) for t in np.radians((70.5, 250.5))]      # keeps the side in along the pin in truck mode
    return [(union([cyl((17.2, y, z), 'x', PIN_S, 21.6, 56)] + grip), BLACK)]

def seam(solids, zone=(14.0, 52.0, -4.0, 116.0, 4.0, 60.0), g=(0.28, 0.24, 0.24)):
    """The solids grown by g (mm in X, Y, Z) inside a box: subtract it from a part to leave a seam round its neighbours."""
    zb = box(*zone); out = []
    for q in solids:
        b = q.bounding_box()
        if any(b[k] > zone[2 * k + 1] or b[k + 3] < zone[2 * k] for k in range(3)): continue
        q = q ^ zb
        if q.is_empty(): continue
        sh = [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)]
        if is_convex(q):
            v = np.asarray(q.to_mesh().vert_properties)[:, :3]
            out.append(M.hull_points(np.concatenate([v + np.array(o) * g for o in sh if 0 not in o])))
        else:
            out += [q.translate([o[0] * g[0] * f, o[1] * g[1] * f, o[2] * g[2] * f]) for o in sh for f in (0.5, 1.0) if any(o) or f == 1.0]
    return union(out).as_original()                        # drops the record of every copy it was made from: that record slows each later cut

def door_zone(c=0.0):
    """The part of the cab side that unfolds (grown by c): the door with its window, the B-pillar and the roof edge."""
    x, y = DOOR_X - c, DOOR_Y - c
    return union([box(x, 40.0, y, 109.4 + c, 30.0, 73.6 + ROOF_UP + c), box(29.4 - c, 40.0, y, 116.0, 30.0, 74.0 + ROOF_UP + c), box(25.6 - c, 40.0, y, 116.0, 73.0 + ROOF_UP - c, 78.1 + ROOF_UP),
                  box(19.8 - c, 40.0, 108.0, 116.0, 61.2 - c, 73.6 + c)])          # the notch in the cab's back wall for the elbow drum's foot

FP_Y, FP_OUT = (76.2, 94.4), 13.0             # the forearm plate on the door's underside (Y range in the truck); it slides this far up the forearm

def forearm_plate():
    """Side A forearm plate: armour on the front of the robot's forearm, orange outside and dark green inside. In the truck it lies in the underside of the door; it slides up
    over the hollow at the elbow on two tongues."""
    y0, y1 = FP_Y; out = [(18.7, y0), (31.0, y0), (31.0, y1 - 2.4), (28.6, y1), (18.7, y1)]
    q = rnd(hull([(x, y, z) for z, e in ((35.3, 0.0), (33.9, 0.0), (33.15, 0.75)) for x, y in ((18.7 + e, y0 + e), (31.0 - e, y0 + e), (31.0 - e, y1 - 2.6 - e * 0.4), (28.4 - e * 0.4, y1 - e), (18.7 + e, y1 - e))]), 0.15) + box(17.2, 32.5, y0, y1 - 3.0, 34.4, 35.3)
    q = q + rnd(hull([(x, y, z) for x, y, z in [(18.7, 94.4, 34.2), (28.3, 94.4, 34.2), (28.3, 95.5, 35.2), (18.7, 95.5, 35.2), (18.7, 94.4, 43.4), (28.3, 94.4, 43.4), (18.7, 95.5, 43.4), (28.3, 95.5, 43.4), (18.7, 93.0, 34.2), (28.3, 93.0, 34.2), (18.7, 93.0, 35.3), (28.3, 93.0, 35.3)]]) - box(10.0, 40.0, 80.0, 94.4, 35.3, 50.0), 0.05) - union([box(20.0, 27.0, 95.1, 96.0, zz, zz + 1.0) for zz in (36.6, 38.7, 40.8)])                      # its lip closes the end of the forearm by the elbow
    q = q + (rnd(hull([(x, y, z) for x in (15.6, 16.8) for y, z in ((y0, 34.4), (y0, 43.4), (95.5, 43.4), (95.5, 34.4))] + [(16.6, y, 33.2) for y in (y0, 94.4)]), 0.1) - union([rbox(15.0, 16.1, 80.0, 92.6, zz, zz + 1.2, 0.2) for zz in (36.4, 38.8, 41.2)])) + box(16.5, 19.5, y0, 94.4, 33.6, 35.3)
    q = q + box(16.5, 18.2, y0, 88.4, 38.3, 39.5) + box(17.9, 19.0, y0, 88.4, 37.5, 40.3)                    # its inner side, on a T rail in the door
    slit = lambda e, a, b: pz(a, b, [(20.6 + e, 79.0 + e), (23.4 - e, 78.0 + e), (28.6 - e, 86.6), (28.6 - e, 91.6 - e), (26.4, 91.6 - e), (20.6 + e, 83.4)])
    P = [(q - slit(0.0, 32.0, 34.3), ORANGE), (slit(0.0, 34.2, 34.5), BLACK)]
    P += [(slit(0.35, 33.3, 34.4) ^ rot_about(box(10.0, 40.0, yy, yy + 1.1, 30.0, 40.0), (24.6, yy, 0.0), 'z', -24.0), GREY_D) for yy in (80.4, 82.6, 84.8, 87.0, 89.2)]
    P.append((pz(33.2, 34.6, [(20.4, 90.6), (24.0, 90.6), (25.0, 92.2), (20.4, 92.2)]), AMB)); P.append((M.sphere(0.5, 16).translate([24.8, 79.0, 35.05]), ORANGE))
    b = P[0][0] - pz(33.0, 34.61, [(20.4, 90.6), (24.0, 90.6), (25.0, 92.2), (20.4, 92.2)])
    top = box(10.0, 40.0, 93.0, 120.0, 30.0, 50.0); inner = pz(30.0, 50.0, [(10.0, y0 - 1.0), (19.6, y0 - 1.0), (24.6, 85.0), (29.2, 93.0), (10.0, 93.0)])          # orange outside, dark green towards the body, light grey at the elbow, as on the sheet
    return keep([(b - top - inner, ORANGE), (b ^ inner, GREEN), (b ^ top, GREY_L)] + P[1:])

def forearm_bed():
    """Cut from the door for the forearm plate: its bed, the grooves of its tongues and its two clicks."""
    y0, y1 = FP_Y
    return box(10.0, 17.15, y0 - 0.3, 120.0, 30.0, 43.7) + box(16.5, 18.5, y0 - 0.3, 120.0, 38.0, 39.8) + box(17.6, 19.3, y0 - 0.3, 120.0, 37.2, 40.6) + box(18.4, 31.3, y0 - 0.3, 120.0, 30.0, 35.6) + box(18.4, 31.3, 94.1, 97.0, 35.0, 43.8) + box(16.0, 18.6, y0 - 0.3, 120.0, 30.0, 35.6) + box(16.9, 32.8, y0 - 0.3, y1 + FP_OUT - 2.7, 34.1, 35.6) + union([M.sphere(0.75, 16).translate([24.8, 79.0 + d, 35.05]) for d in (0.0, FP_OUT)])

FIST_X = 17.5                                 # the fist's inner side; open it is 23 mm wide

def fist_room(c=0.0):
    """The fist's garage in the door, open at the door's front edge: the folded fist, the channel of its hinge, the neck and
    flange behind it, the channel of the flange's ear with its three click dimples, and the socket of the lock peg."""
    x0, x1 = FIST_X - c, 28.95 + c
    y = 106.0
    return union([box(x0, x1, 70.0, 94.5 + c, 43.4 - c, 61.4), box(x0, x1, 70.0, 107.9 + c, 61.2, 77.6 + c), cyl((FIST_AX[0], 81.9, FIST_AX[1]), 'y', 2.4 + c, 23.8, 48),
                  box(x0, x1, 90.0, 101.1 + c, 49.9 - c, 61.4), box(x0, x1, 90.0, 107.9 + c, 57.7 - c, 61.4), box(28.0, 30.9 + c, 77.7, 107.9 + c, 65.0 - c, 76.0 + c),
                  box(28.5, 32.2 + c, 70.0, 98.3 - FIST_OUT + FIST_BACK + c, 46.7 - c, 49.7 + c)] +
                 [M.sphere(1.15, 24).translate([30.55, y - d, 67.0]) for d in (0.0, FIST_OUT - FIST_BACK, FIST_OUT)])

def door_armour(cab_pieces):
    """Side A door armour: the whole cab side with its window and roof edge, 15 mm thick, hinged on the forearm. Unfolded it
    is the body side of the forearm; its hidden faces are sculpted as armour, and the fist lives in it."""
    P = keep([(q ^ door_zone() ^ box(0.0, 60.0, 0.0, 200.0, 0.0, 200.0), c) for q, c in cab_pieces])
    y, z = DOOR_H
    b = union([q for q, _ in P])
    ch = union([hull([(DOOR_X + dx, yy, zz) for yy in (70.0, 114.0) for dx, zz in ((-1.0, z0 - k), (-1.0, z0 + k * 3.4), (4.6, z0 - k))]) for z0, k in ((32.6, 1.0), (74.0 + ROOF_UP, -1.0))])     # bevelled long edges
    cuts = [slot((DOOR_X, 95.2, 30.0), (DOOR_X, 95.2, 82.0), (-1, 0, 0), 0.7, 0.7), slot((DOOR_X, 74.0, 60.0), (DOOR_X, 95.0, 60.0), (-1, 0, 0), 0.7, 0.7),
            slot((13.0, 86.0, 33.0), (35.0, 86.0, 33.0), (0, 0, -1), 0.7, 0.7), rbox(DOOR_X - 1.8, DOOR_X + 0.7, 77.6, 92.4, 62.2, 69.4, 0.3), rbox(DOOR_X - 1.8, DOOR_X + 0.7, 78.0, 92.0, 40.0, 46.0, 0.3), box(18.6, 31.1, 80.6, 87.4, 34.0, 36.6), forearm_bed()]
    garage = fist_room(SC)
    cuts = union(cuts) + ch + garage + box(34.05, 40.0, 70.0, 90.5, 30.0, 51.0) + cyl((32.0, 2 * y - ELB[0], 2 * z - ELB[1]), 'x', 3.3, 4.4, 48)      # and room for the elbow's inner knuckle once unfolded
    P = keep([(q - cuts, c) for q, c in P])
    P += [(rbox(DOOR_X + 0.3, DOOR_X + 1.2, yy, yy + 1.2, 62.8, 68.8, 0.2), GREY_D) for yy in np.arange(78.6, 92.0, 2.5)]     # vents on the body side
    P.append((rbox(DOOR_X + 0.4, DOOR_X + 1.2, 78.4, 91.6, 44.1, 45.6, 0.2), BLACK))
    P.append((box(18.5, 31.2, 80.5, 87.5, 36.5, 37.0), BLACK))                                       # in the forearm plate's bed: a black vent, seen once the plate has slid up
    P += [(rbox(18.5, 31.2, yy, yy + 0.9, 35.8, 36.8, 0.15), GREY_D) for yy in (81.2, 82.9, 84.6, 86.3)]
    P.append((union([cyl((37.0, y, z), 'x', 2.0, 13.0, 48), cyl((43.1, y, z), 'x', 2.9, 1.4, 48)]), SILVER))     # hinge pin, captive in the forearm's lug
    P.append((M.sphere(0.5, 16).translate([35.0, y, z + 3.1]), GREY_D))                              # fold click
    step = box(10.0, 30.2, 94.7, 113.0, 30.0, 45.3) + box(10.0, 30.2, 101.5, 113.0, 30.0, 57.2)              # the hollow over the waist (truck): dark, like a recess in the forearm's top
    P = keep([(q - step, c) for q, c in P] + [(q ^ step, DARK) for q, c in P])
    side = box(0.0, DOOR_X + 1.9, 60.0, 130.0, 30.0, 73.4)                                              # its inner side, hidden in the truck, is dark green
    return keep([(q - side if c == ORANGE else q, c) for q, c in P] + [(q ^ side, GREEN) for q, c in P if c == ORANGE]) + elbow_drum()

def finger(x0, x1, yb, zf):
    """One curled finger, x0..x1 wide: its knuckle at the top, the middle joint standing furthest forward (z = zf), the tip
    rolled in under the fist (bottom at y = yb)."""
    seg = lambda pts, r: rnd(hull([(x, y, z) for x in (x0, x1) for y, z in pts]), r)
    return [(seg([(92.3, zf + 3.0), (91.0, zf + 1.6), (85.2, zf + 1.1), (85.2, 53.0), (92.3, 53.0)], 0.6), GREY_D),
            (seg([(84.7, zf + 0.7), (84.0, zf), (79.0, zf), (yb + 0.8, zf + 2.6), (yb, zf + 5.0), (yb, 54.0), (84.7, 54.0)], 0.7), DARK)]

def fist():
    """Side A fist, inner half: thumb, index and middle finger, wrist, and the hinge that carries the outer half. It is stored in
    the door with the outer half folded on top; a neck and a flange with an ear keep it in, and a spring leaf in the ear clicks."""
    ax, az = FIST_AX; x0, x1 = FIST_X, 28.95
    P = finger(17.8, 23.0, 75.5, 44.2) + finger(23.5, x1, 75.0, 43.4)
    P.append((rbox(x0 + 1.0, x1, 76.6, 92.6, 47.2, 60.6, 0.7), DARK))                                   # palm
    P += [(rbox(x0, 21.0, 84.6, 91.4, 51.6, 57.8, 0.8), GREY_L), (rbox(x0, 21.0, 78.0, 84.1, 49.6, 55.6, 0.8), GREY)]                 # thumb on the body side
    P.append((rbox(x0 + 2.4, 26.0, 79.2, 90.4, 60.0, 61.1, 0.3), GREY))                                 # palm plate (robot back)
    P.append((rbox(x0 + 0.9, x1, 91.5, 94.5, 45.6, 60.6, 0.4), ORANGE)); P.append((box(x0 + 1.4, x1, 92.9, 93.7, 45.2, 46.4), AMB))      # the orange cuff at the wrist, with an amber line
    P.append((rhull([(x, y, z) for x in (18.3, 28.7) for y, z in ((92.1, 45.4), (90.6, 43.8), (86.6, 43.6), (85.3, 44.6), (85.3, 47.0), (92.1, 47.0))], 0.4), GREY_L))          # light grey plate on the back of the hand
    P.append((box(x0 + 0.4, 28.6, 92.0, 101.1, 49.9, 61.1), DARK)); P.append((box(x0, x1, 92.0, 107.9, 57.7, 61.1), DARK))        # neck
    flange = box(x0, x1, 98.7, 107.9, 57.7, 77.6) + box(28.0, 30.9, 102.1, 107.9, 65.0, 76.0)
    flange -= box(28.95, 29.8, 103.4, 109.0, 64.0, 74.5) + box(28.95, 32.0, 103.4, 103.9, 64.0, 74.5)      # the spring leaf, 1.1 thick and 9.5 long, free at its lower end
    P.append((flange, DARK)); P.append((M.sphere(0.95, 24).translate([30.55, 106.0, 67.0]) ^ box(30.0, 33.0, 104.0, 107.9, 65.0, 69.0), DARK))       # its click bump
    room = cyl((ax, 83.9, az), 'y', 2.7, 7.4, 48)                                                      # the outer half's knuckle turns in here
    P = keep([(q - room, c) for q, c in P])
    P += [(cyl((ax, y, az), 'y', 2.4, h, 48), GREY_D) for y, h in ((78.4, 3.6), (89.6, 4.0))]
    P.append((cyl((ax, 84.1, az), 'y', 1.25, 15.0, 40), SILVER))                                        # hinge pin
    return P

def fist_half():
    """Side A fist, outer half: ring and little finger, drawn beside the inner half as in the robot, then folded 180 degrees
    back on top of it, as it is stored in the door. Its peg locks into the end of the door; the cuff fills the wrist beside it."""
    ax, az = FIST_AX; x0, x1 = 29.25, 40.4
    P = finger(x0, 34.7, 75.4, 45.0) + finger(35.2, x1 - 0.1, 76.4, 46.2)
    P.append((rbox(x0, x1 - 0.8, 77.0, 92.6, 48.4, 60.6, 0.7), DARK))
    P.append((rbox(32.2, x1 - 2.4, 79.2, 90.4, 60.0, 61.1, 0.3), GREY)); P.append((rbox(37.0, x1, 79.6, 90.8, 53.4, 59.4, 0.5), GREY_L))    # palm plate and outer guard
    P.append((rhull([(x, y, z) for x in (29.7, 39.9) for y, z in ((92.1, 47.0), (90.6, 45.4), (86.6, 45.2), (85.3, 46.2), (85.3, 48.6), (92.1, 48.6))], 0.4), GREY_L))
    P.append((rbox(x0, x1 - 0.9, 91.5, 94.5, 46.6, 60.6, 0.4), ORANGE)); P.append((box(x0, x1 - 1.4, 92.9, 93.7, 46.2, 47.4), AMB))
    P.append((rbox(34.6, x1 - 0.9, 92.0, 98.3, 47.6, 60.2, 0.6), ORANGE))                                 # cuff, beside the door's end
    P.append((box(29.5, 32.2, 93.0, 98.3, 46.7, 49.7), GREY_D))                                  # lock peg
    room = cyl((ax, 78.4, az), 'y', 2.7, 4.2, 48) + cyl((ax, 89.6, az), 'y', 2.7, 4.6, 48)
    P = keep([(q - room, c) for q, c in P])
    P.append((cyl((ax, 83.9, az), 'y', 2.4, 6.8, 48), GREY_D))
    bore = cyl((ax, 84.1, az), 'y', 1.25 + SC, 15.6, 40)
    T = kin.about((ax, 0.0, az), (0, 1, 0), 180.0)[:3].tolist()
    return [((q - bore).transform(T), c) for q, c in P]


STX = 39.2 + SIDE_W                                   # stack centre X in truck mode

BOX_IN = 0.6                                               # the stack boxes stand this much further out than the tank was first drawn
SHX, SHZ, SH_R = 47.6, 31.9, 1.9                           # hinge of the forearm shell (X, Z), along Y, on the tank's top edge; radius of its barrel
SH_Y = (109.0, 113.0, 136.8, 141.0)                        # its barrel: the forearm's two knuckles at the ends, the shell's between them
SH_X, SH_IN = 46.3, (44.4, 43.5)                           # the shell's plate: inner face, and how far its orange part and its grey plates reach into the tank

def shell_zone(c=0.0):
    """Side A: the outer side of the tank and of the silver block before it, that is the forearm's shell on the robot (grown by c)."""
    return box(SH_X - c, 60.0, 108.6 - c, 141.6, 5.0, SHZ - SH_R + 0.7 + c)

def shell_pads(c=0.0):
    """The hidden side of the shell (grown by c): the orange armour, flowing from the elbow guard down to the wrist, and three closed light grey plates beside
    it. Points are (Y in the truck, distance from the hinge line)."""
    pl = lambda pts, x, e: rnd(hull([(xx, y, SHZ - d) for xx, k in ((SH_X + 0.3, 0.0), (x + e, 0.0), (x, e)) for y, d in ccw(pts).offset(c - k, JoinType.Miter, 2.0).to_polygons()[0]]), 0.2)
    xo, xg = SH_IN[0] - c, SH_IN[1] - c
    og = [pl([(109.4, 2.6), (109.4, 19.4), (124.0, 19.4), (124.0, 9.6), (116.0, 2.6)], xo, 1.0), pl([(123.6, 9.4), (123.6, 19.4), (134.2, 19.4), (134.2, 11.0)], xo, 1.0), pl([(134.9, 11.0), (134.9, 19.4), (140.6, 19.4), (140.6, 11.0)], xo - 0.5, 0.7)]
    gr = [pl(q, xg, 0.8) for q in ([(118.4, 3.4), (124.6, 8.7), (128.6, 9.4), (128.6, 3.4)], [(129.3, 3.4), (129.3, 9.5), (135.2, 10.2), (135.2, 3.4)], [(135.9, 3.4), (135.9, 10.2), (140.6, 10.2), (140.6, 3.4)])]
    return og, gr

def ring_y(y, r):
    """A shallow groove round the shell's hinge barrel, in line with the seams of the tank below it."""
    return cyl((SHX, y, SHZ), 'y', r + 1.0, 0.6, 48) - cyl((SHX, y, SHZ), 'y', r - 0.4, 2.0, 48)

def forearm_shell():
    """Side A forearm shell: in the truck the outer face of the green tank and of the silver block beside it. On the robot it flips 180 degrees over the
    silver boxes; what was inside the tank is an orange shell with light grey armour plates."""
    z = shell_zone(); x0, y, r = SHX, SH_Y, SH_R
    P = [((q.translate([SIDE_W, 0, 0]) ^ z), c) for q, c in soft(thigh_panel())]; full = union([q for q, _ in P])
    og, gr = shell_pads(); skin = full ^ box(SH_X, SH_X + 0.5, 100.0, 150.0, 0.0, 60.0)
    P = [(q - skin, c) for q, c in P] + [(skin, BLACK)] + [(grooves(q, [slot((SH_IN[0], 110.0, SHZ - 15.4), (SH_IN[0], 133.0, SHZ - 16.6), (-1, 0, 0), 0.6, 0.7)]) if i < 2 else q, ORANGE) for i, q in enumerate(og)]
    P += [(q - box(0.0, SH_IN[1] + 0.35, a + 1.6, b - 1.6, SHZ - 7.4, SHZ - 5.0), GREY_L) for q, a, b in zip(gr, (120.0, 129.3, 135.9), (128.6, 135.2, 140.6))]
    P.append((box(SH_IN[0] - 0.58, SH_IN[0], 136.2, 139.3, SHZ - 14.2, SHZ - 12.8), AMB))
    P.append((cyl((x0, (y[1] + y[2]) / 2, SHZ), 'y', r, y[2] - y[1] - 0.6, 48) + box(SH_X, 48.0, y[1] + 0.3, y[2] - 0.3, SHZ - 3.0, SHZ) - union([ring_y(yy, r) for yy in (119.4, 130.6)]), DARK))          # a plain dark rail along the tank's top edge
    knuckles = union([cyl((x0, (a + b) / 2, SHZ), 'y', r + 0.3, b - a + 0.6, 48) for a, b in ((y[0] - 1.0, y[1]), (y[2], y[3] + 1.0))] + [box(40.0, SHX, a, b, SHZ - SH_R - 0.3, 40.0) for a, b in ((y[0] - 1.0, y[1] + 0.3), (y[2] - 0.3, y[3] + 1.0))])
    bore = cyl((x0, 125.0, SHZ), 'y', 0.9 + SC, 40.0, 40); dim = union([M.sphere(0.7, 16).translate([x0, yy, SHZ + d]) for yy in (y[1] + 0.3,) for d in (1.4, -1.4)])
    return keep([(q - knuckles - bore - dim, c) for q, c in P])

def shell_room():
    """Cut from the forearm for the shell: its barrel, and its armour inside the tank."""
    og, gr = shell_pads(0.35); y = SH_Y
    return cyl((SHX, (y[1] + y[2]) / 2, SHZ), 'y', SH_R + 0.3, y[2] - y[1], 48) + union(og + gr)

def shell_bed():
    """What the shell leaves behind on the forearm: light grey plates in a dark bed, and the two outer knuckles with the hinge pin."""
    y = SH_Y; room = union(sum(shell_pads(0.35), []))
    P = [(box(40.0, SH_IN[1] - 0.6, 109.4, 140.4, 11.9, 30.0) - room, BLACK)]
    for a, b in ((110.0, 119.0), (120.2, 129.6), (130.8, 139.8)):
        q = rnd(hull([(x, yy, zz) for x, e in ((41.0, 0.0), (45.0, 0.0), (45.9, 0.9)) for yy in (a + e, b - e) for zz in (12.4 + e, 29.2 - e)]), 0.3)
        P.append((q - room, GREY_L))
    kn = union([cyl((SHX, (a + b) / 2, SHZ), 'y', SH_R, b - a, 48) + box(42.0, SHX, a, b, SHZ - SH_R, SHZ + 0.4) for a, b in ((y[0], y[1]), (y[2], y[3]))])
    return P + [(kn, DARK), (cyl((SHX, 125.0, SHZ), 'y', 0.9, 30.0, 40), SILVER), (M.sphere(0.5, 16).translate([SHX, y[1], SHZ - 1.4]), GREY_D)]

def forearm():
    """Side A forearm core: the low side panel, the air tank and the silver stack boxes in one piece on the elbow pin, with
    the plug sockets for the pipes and the lug that carries the door."""
    ey, ez = ELB; y, z = DOOR_H
    lid = shell_zone(0.3) + shell_room() + box(40.6, 60.0, 109.3, 140.5, 11.8, 30.1)
    P = [(q.translate([SIDE_W, 0, 0]) - lid, c) for q, c in soft(thigh_panel()) + [(q.translate([BOX_IN, 0, 0]), c) for q, c in soft(stack_boxes())]] + shell_bed()
    P.append((union([box(35.6, 40.4, 114.6, 137.0, 28.0, 43.0), box(35.6, 39.6, 121.0, 128.0, 42.0, 55.0), box(35.6, 45.0, 116.0, 121.0, 13.0, 30.0), box(35.6, 41.0, 109.6, 121.0, 14.0, 28.0), box(38.0, 44.1 + SIDE_W, 120.4, 140.0, 30.4, 31.7), box(35.6, 41.0, 114.6, 137.0, 41.6, 54.6)]) - lid, DARK))
    P.append((rbox(35.4, 37.0, 114.0, 137.0, 13.0, 55.0, 0.3), GREY_D))
    lug = rnd(px(35.4, 45.3, [(y - 4.6, z - 2.4), (y - 2.6, z - 4.4), (y + 4.8, z - 4.4), (y + 4.8, z + 4.4), (y - 2.6, z + 4.4), (y - 4.6, z + 2.4)], k=0.8), 0.6)
    P.append((lug, DARK)); P.append((cyl((45.2, y, z), 'x', 2.4, 1.0, 48), GREY))                    # a closed housing: it hides the door's hinge pin
    room = union([cyl(((x0 + x1) / 2, ey, ez), 'x', 3.3, x1 - x0, 48) for x0, x1 in ((28.0, 34.0), (37.6, 41.5))])
    web = sector_x((0.0, ey, ez), 0.0, 9.2, 84.0, 246.0, 34.0, 41.3, 18) + box(34.0, 41.3, ey - 6.0, ey, ez - 3.25, ez)                              # the bridge of the upper arm's outer knuckle turns in here
    hole = cyl((38.8, y, z), 'x', 2.0 + SC, 12.0, 48) + cyl((43.15, y, z), 'x', 2.9 + SC, 2.1, 48)
    dim = union([M.sphere(0.8, 20).translate([35.0, y, z + d]) for d in (3.1, -3.1)])
    inner = box(20.0, 35.4, 100.0, 150.0, 0.0, 60.0)
    P = keep([(q - room - web - inner - hole - dim , c) for q, c in P])
    kn = [cyl(((x0 + x1) / 2, ey, ez), 'x', 2.9, x1 - x0, 48) + box(max(x0, 35.4), x1, ey, ey + 6.0, ez - 2.9, ez + 0.6) for x0, x1 in ((34.3, 37.3), (41.5, 43.8))]
    P.append((union(kn), GREY_D)); P.append((M.sphere(0.55, 16).translate([34.2, ey, ez - 2.4]), GREY_D))
    P.append((cyl((36.6, ey, ez), 'x', 1.7, 14.2, 40), SILVER))                                      # elbow pin
    return P

def cab_core():
    """The cab's inner side walls, seen on the robot once the doors have unfolded: dark ribbed panels."""
    P = []
    for s in (1, -1):
        sx = lambda a, b: sorted((s * a, s * b))
        P.append((box(*sx(DOOR_X - 1.6, DOOR_X - 0.3), 75.2, 108.8, SPLIT[1], 73.2 + ROOF_UP), DARK))
    return P

def step_box():
    """Side A: orange step box under the cab door behind the front wheel, with a pocketed black step and ribs."""
    body = cut(rnd(bev(34.6, 46.4, 89.5, 108.0, 11.0, 33.0, k=1.4), 1.1), rbox(45.0, 48.4, 93.0, 104.5, 14.0, 24.0, 0.8))
    body = grooves(body, [slot((46.4, 89.6, 26.2), (46.4, 107.9, 26.2), XA, 0.4, 0.45)])
    P = [(body, ORANGE), (box(45.0, 45.6, 93.0, 104.5, 14.0, 24.0), BLACK)]
    P += [(rbox(45.3, 46.2, 93.6, 103.9, z, z + 0.8, 0.2), GREY_D) for z in (16.0, 18.6, 21.2)]
    P.append((rbox(45.8, 46.7, 95.0, 102.5, 27.6, 30.4, 0.3), ORANGE_D))
    P.append((bolts('x', 46.4, [(91.2, 31.0), (106.3, 31.0), (91.2, 12.8), (106.3, 12.8)]), GREY_D))
    return P

# ================================================================== behind the cab: chassis, stack boxes, stacks
def stance_groove():
    """Points along the stance detent's arc groove in the outer hip lug face: the knuckle's stance bump (3.4 mm from the
    pin, on its outer end) rides in it at hip angles -40..-140 deg once the leg has slid out."""
    return [(24.0, HIP[0] - HIP_DET * np.sin(np.radians(t)), HIP[1] + HIP_DET * np.cos(np.radians(t))) for t in range(-140, -39, 4)]

def mirror_box(b, s):
    x0, x1 = b[0], b[1]
    return (x0, x1, *b[2:]) if s > 0 else (-x1, -x0, *b[2:])

def hip_pawl():
    """Side A hip pawl, fused to the skirt's waist block at its root: a flat spring finger (5.2 x 1.4 mm, 11 mm free) in a
    slot in front of the hip knuckle; its tooth drops into the knuckle's grooves every 15 deg (the hip clicks)."""
    y, z = HIP
    f = box(12.4, 17.6, y - 7.75, y - 6.35, z - 1.0, 49.5)
    t = cyl((15.0, y - TOOTH_C, z), 'x', TOOTH_R, 5.2, 24)
    return [(f + t, GREY_D)]

def hip_sockets(s):
    """Sockets in the outer hip lug's inner face (and the frame round it) that take the knuckle's stance dogs when the
    leg slides out: the hip locks at -45, 0 and +45 deg (robot mode)."""
    c = (0.0, HIP[0], HIP[1])
    cut_ = union([sector_x(c, 4.55, 6.45, g - 14.5, g + 14.5, 24.0, 25.8) for g in HIP_SOCKETS])
    return cut_ if s > 0 else cut_.mirror([1, 0, 0])

def chassis():
    """The torso's foot: the lift-and-turn post, the rib behind it, and a wide web across the back of the cab that stands on two feet.
    The torso rises on the post and turns; then it drops SETTLE mm and rib and feet sink into their sockets in the skirt."""
    y = POST_Y
    q = union([cyl((0.0, y, 23.6), 'z', 3.6, 20.6, 64) - box(-5.0, 5.0, y + 0.5, y + 5.0, 17.9, 40.0), cyl((0.0, y, 14.4), 'z', 4.6, 2.2, 64),        # above its foot the post has a flat: on the robot the grille's foot closes against it
               box(-RIB_X, RIB_X, 101.6, y + 0.4, FOOT_Z, 33.7),
               box(-RIB_X, RIB_X, 101.6, RIB_Y, FOOT_Z, 49.6) - box(-10.0, 10.0, 106.1, 108.0, 33.0, 38.8), box(-RIB_X, RIB_X, 101.6, 104.8, FOOT_Z, 59.4), box(-RIB_X, RIB_X, 98.0, 102.0, 44.7, 59.4), box(-FEET_X[1], FEET_X[1], FEET_Y[0], FEET_Y[0] + 2.4, 32.3, 59.4), box(-FEET_X[1], FEET_X[1], 101.6, FEET_Y[0] + 0.5, 45.2, 59.4)] + torso_feet() + [M.sphere(0.45, 16).translate([s * RIB_X, 104.6, 29.6]) for s in (1, -1)])
    return [(q, GREY)]

FEET_X, FEET_Y = (6.2, 14.0), (102.4, 111.5)                # the torso's two feet (truck): X, Y

def torso_feet(c=0.0, up=0.0):
    """The two feet under the web; grown by c and stretched upwards: the space they need."""
    return [box(*mirror_box((FEET_X[0] - c, FEET_X[1] + c, FEET_Y[0] - c, FEET_Y[1] + c, FOOT_Z - c, 33.6 + up), s)) for s in (1, -1)]

def latch_pt(r, a):
    """A point (Y, Z) round the latch's pivot: r mm away, a degrees from straight up towards the robot's front."""
    a = np.radians(a); return (LATCH[0] - r * np.sin(a), LATCH[1] + r * np.cos(a))

def latch_arc(x0, x1, r0, r1, a0, a1, n=9):
    """A curved bar round the latch's pivot, along X."""
    A = np.linspace(a0, a1, n)
    return union([hull([(x, *latch_pt(r, a)) for x in (x0, x1) for r in (r0, r1) for a in ab]) for ab in zip(A, A[1:])])

def latch_bar():
    """The bar under the torso's floor that the waist latch's hook closes over (drawn where it stands on the robot, moved to the truck's cab)."""
    q = latch_arc(-3.7, 3.7, 5.2, 7.0, 11.0, 35.0) + box(-1.4, 1.4, 133.9, 136.2, 53.0, 57.6)
    return q.rotate([0.0, 0.0, 180.0]).translate([0.0, 2 * POST_Y, -(LIFT - SETTLE)])

def latch():
    """The waist latch: the grey plate with the yellow tongue on the skirt's back is a lever. Pressed in, its forked hook closes over the bar under
    the torso's floor. The hook is an arc round its own pivot, so pulling the torso up can't turn it open."""
    y, z = LATCH; fork = [latch_arc(*sorted((s * 1.7, s * 3.9)), 7.25, 8.9, 12.0, 42.0) for s in (1, -1)]
    hook = union(fork + [latch_arc(-3.9, 3.9, 0.6, 8.9, 40.0, 62.0), cyl((0.0, y, z), 'x', 2.6, 7.8, 64), hull([(x, b, c) for x in (-3.9, 3.9) for b, c in ((y - 0.6, z - 2.4), (y + 2.5, z - 0.4), (140.4, 43.4), (138.7, 43.4))])])
    bore = cyl((0.0, y, z), 'x', 1.4, 20.0, 40)
    hook = grooves(hook - bore, [latch_arc(-5.0, 5.0, 8.4, 9.8, a - 1.6, a + 1.6, 2) for a in (47.0, 55.0)])
    return [(hook, GREY), (rhull([(s * w, b, h) for s in (1, -1) for w, h in ((3.9, 45.0), (4.9, 43.0), (4.9, 35.0), (3.4, 29.6)) for b in (138.7, 140.5)], 0.5), GREY_L),
            (rhull([(s * w, b, h) for s in (1, -1) for w, h in ((2.4, 43.4), (2.4, 39.0), (1.9, 38.0)) for b in (139.6, 140.95)], 0.3), AMB), (bolts('y', 140.5, [(-3.6, 42.2), (3.6, 42.2)], r=0.4, h=0.35), GREY_D)]

def latch_room():
    """Cut from the skirt: the pocket the latch swings in, open at the top for the torso's bar."""
    y, z = LATCH
    return union([cyl((0.0, y, z), 'x', 9.3, 8.4, 96) ^ box(-5.0, 5.0, 120.0, y + 0.1, z - 0.3, 60.0), cyl((0.0, y, z), 'x', 2.95, 8.4, 64), box(-4.2, 4.2, y, 145.0, 44.0, 60.0), box(-4.2, 4.2, 132.8, y + 0.1, 51.0, 60.0),
                  hull([(x, b, c) for x in (-4.2, 4.2) for b, c in ((y - 1.4, z - 2.4), (y + 3.0, z), (145.0, 41.0), (138.3, 41.0))]), box(-5.3, 5.3, 138.35, 145.0, 20.0, 45.6)])

def plate_y(pts, y0, y1, e=1.0, k=0.35, s=None):
    """A convex plate facing the robot's front or back: outline pts (X, Z) from Y = y0 to its face at y1, bevelled there by e. s: how far the face is from y1 at each corner."""
    q = [tuple(p) for p in offset_in(pts, e)]; b = y1 + (e if y1 < y0 else -e); s = s or [0.0] * len(pts)
    return rhull([(x, y0, z) for x, z in pts] + [(x, b + (d if y1 < y0 else -d), z) for (x, z), d in zip(pts, s)] + [(x, y1 + (d if y1 < y0 else -d), z) for (x, z), d in zip(q, s)], k)

def back_turned(pts):
    """Points (Y, Z) of the brackets as they stand on the robot -> where they are drawn, stowed in the truck."""
    return [(BSH[0] + z - BSH[1], BSH[1] - (y - BSH[0])) for y, z in pts]

BLUGS = ((4.2, 6.0), (13.0, 15.2), (31.3, 33.6))            # the skirt's hinge lugs for the brackets (X); the brackets' barrels fill the gaps between them

def back_lug(x0, x1, c=0.0):
    """One hinge lug on the block's rear edge; it stays in the corner that the brackets leave free in the truck and on the robot."""
    y, z = BSH
    return hull([(x, y + (1.9 + c) * np.cos(t), z + (1.9 + c) * np.sin(t)) for x in (x0 - c, x1 + c) for t in np.linspace(0, 2 * np.pi, 33)] + [(x, a, b) for x in (x0 - c, x1 + c) for a, b in ((133.6 - c, 50.0 - c), (135.9 + c, 50.0 - c))])

def back_shelf():
    """Side A bracket of the back skirt (drawn stowed in the truck's deck). On the robot it hangs behind the waist block: its top arm reaches back
    under the torso's floor and carries it, its lower edge leans against the block, like a shelf bracket. The flap hangs from it."""
    (y, z), (fy, fz) = BSH, BFH; x0, x1 = BS_X; T = BLOCK_TOP
    body = px(x0, x1, [(134.5, 53.6), (134.5, T), (y, T), (y + 1.4, z + 1.4), (y + 1.4, z - 1.0), (y - 1.0, 53.6)]) + cyl(((x0 + x1) / 2, y, z), 'x', 2.1, x1 - x0, 64)
    kn = union([box(a, b, fy, 135.0, 53.6, T) + cyl(((a + b) / 2, fy, fz), 'x', 1.6, b - a, 48) for a, b in ((x0, 12.6), (26.6, x1))]) - cyl((19.0, fy, fz), 'x', 0.8 + SC, 60.0, 32)
    body = body - cyl(((12.6 + 26.6) / 2, fy, fz), 'x', 1.95, 14.0, 48)
    arm = px(*BRK_X, back_turned([(138.0, 56.6), (149.0, 56.75), (149.0, 54.0), (141.4, 50.6), (138.6, 50.4), (137.4, 52.0)]), k=0.3)
    q = body + kn + arm - cyl((19.0, y, z), 'x', 1.0 + SC, 60.0, 40)
    lug = back_lug(*BLUGS[1], SC); q = q - lug - lug.transform(np.linalg.inv(kin.about((0.0, y, z), (1, 0, 0), BS_TURN))[:3].tolist())
    q = q - M.sphere(0.6, 16).translate([31.3, 135.4, 54.9])
    top = box(0.0, 40.0, 100.0, 150.0, 55.2, 60.0)
    P = [(q - top - arm, GREEN), (q ^ arm, GREY_L), ((q ^ top) - arm, DARK)]
    return P + [(rbox(12.0, 30.4, a, b, T - 0.6, T + 0.5, 0.3) - box(12.6, 15.6, 130.0, 142.0, 50.0, 60.0), GREY_D) for a, b in ((134.9, 136.1),)]

def back_flap():
    """Side A flap of the back skirt (drawn stowed: its green face lies down in the truck's deck and looks out behind the hip on the robot)."""
    fy, fz = BFH; T = BLOCK_TOP
    out = [(6.3, 130.5), (27.9, 130.5), (27.9, 121.6), (23.0, 116.8), (14.6, 112.8), (8.4, 112.2), (6.3, 115.0)]
    pl = pz(54.2, T, out); pl = pl + union([box(12.9, 26.3, 130.0, fy, 53.7, T), cyl((19.6, fy, fz), 'x', 1.6, 13.4, 48)]) - cyl((19.0, fy, fz), 'x', 0.8 + SC, 60.0, 32)
    pl = pl - M.sphere(0.6, 16).translate([5.95, 127.4, 55.0])
    top = box(0.0, 40.0, 100.0, 140.0, 55.2, 60.0)
    P = [(pl - top, GREEN), (grooves(pl ^ top, [slot((8.0, a, T), (26.0, a, T), (0, 0, 1), 0.5, 0.45) for a in (117.6, 121.6, 125.6)]), GREY_D)]
    lay = lambda pts, h0, h1, e, c, k=0.25: P.append((rhull([(x, a, h0) for x, a in pts] + [(x, a, h1 + 0.35) for x, a in pts] + [(x, a, h1) for x, a in offset_in(pts, e)], k), c))      # layers on its outer side (down in the truck)
    lay([(7.6, 126.4), (26.6, 126.4), (26.6, 122.0), (22.2, 117.8), (14.4, 114.2), (9.0, 113.7), (7.6, 115.6)], 54.9, 53.85, 0.9, GREEN)
    lay([(9.4, 121.4), (25.0, 125.4), (25.0, 121.8), (22.6, 119.6), (9.4, 116.4)], 54.4, 53.7, 0.35, GREY_L); lay([(10.6, 120.2), (23.8, 123.6), (23.8, 122.2), (22.0, 120.6), (10.6, 117.8)], 54.4, 53.6, 0.3, AMB, 0.15)
    return P

def back_room():
    """Cut from the skirt: the bed the back skirt lies in, the slots its arms swing through, and the rear face it hangs against."""
    (y, z), (fy, fz) = BSH, BFH; Q = []
    n = np.array([np.cos(np.radians(BFLARE)), np.sin(np.radians(BFLARE))]); b = np.array([y - (fz - z), z + fy - y]); u = np.array([n[1], -n[0]]); e = b - (1.6 + 0.35) * n
    for s in (1, -1):
        X = lambda a, c: sorted((s * a, s * c))
        Q += [box(*X(6.0, 31.3), 126.9, 145.0, BED_Z, 60.0), box(*X(5.9, 28.2), 112.9, 128.0, BED_Z, 60.0), box(*X(5.9, 17.4), 111.0, 113.0, BED_Z, 60.0), cyl((s * 18.65, fy, fz), 'x', 2.0, 25.3, 48),
              cyl((s * (BRK_X[0] + BRK_X[1]) / 2, y, z), 'x', 11.45, BRK_X[1] - BRK_X[0] + 0.6, 96), cyl((s * 18.65, y, z), 'x', 2.45, 25.3, 64),
              box(*X(6.0, 31.3), 135.95, 150.0, 46.4, 60.0), box(*X(11.6, 31.3), 135.2, 137.0, 50.4, 52.4),
              px(*X(6.0, 34.0), [tuple(e + 3.0 * -u), tuple(e + 30.0 * u), tuple(e + 30.0 * u + 30.0 * n), tuple(e - 3.0 * u + 30.0 * n)])]
    return union(Q)

def waist_deck():
    """The rear of the skirt's waist block: with the back skirt lying in it, it finishes the truck's deck behind the cab."""
    T = BLOCK_TOP
    q = rnd(px(-33.6, 33.6, [(127.4, 50.6), (127.4, T), (139.4, T), (139.4, 50.6)], k=0.8), 0.5) - box(-24.0, 24.0, 126.0, 133.0, 40.0, 53.0)
    return [(q - back_room() - latch_room() - box(-31.3, 31.3, 120.0, 145.0, BED_Z - 0.15, 60.0), DARK)]

def skirt_room():
    """The hollow in the underside of the deck and cab floor that the skirt's waist block sits in (truck mode)."""
    return px(-28.7, 28.7, [(102.4, 30.0), (102.4, BLOCK_TOP + 0.3), (150.0, BLOCK_TOP + 0.3), (150.0, 30.0)]) + box(15.5, 28.7, 101.1, 102.6, 44.6, BLOCK_TOP + 0.3) + box(-28.7, -15.5, 101.1, 102.6, 44.6, BLOCK_TOP + 0.3) + box(-28.7, 28.7, 139.0, 142.0, 30.0, 41.0) + box(-31.0, 31.0, 104.0, 127.6, 30.0, 37.7) + box(-30.0, 30.0, 95.6, 103.0, 30.0, 44.4)   # open at the sides beside the side skirts (behind the arms)

def px_(x0, x1, poly, k=0.6, r=0.5):
    return rnd(px(x0, x1, poly, k=k), r)

def on_robot(q):
    """A solid of the grille part, moved to where it stands on the robot."""
    hy, hz = NOSE; fy, fz = FOLD; y, z = GRL                                                      # hinge by hinge: swing arm hanging, front half folded up against it
    gy, gz = hy + 2 * (POST_Y - CHEST_Y) + hz - fz + z - fz, hz + LIFT - SETTLE + fy - hy + fy - y
    return q.transform(kin.about((0.0, y, z), (1, 0, 0), GRL_FOLD - 90.0)[:3].tolist()).translate([0.0, gy - y, gz - z])

def grille_socket(c=0.35):
    """Cut from the skirt's front: the grille's foot slides back into it as the nose comes down, with a groove each side for the foot's tabs."""
    back = lambda q: (lambda r: hull(np.vstack([np.asarray(v.to_mesh().vert_properties)[:, :3] for v in (r, r.translate([0.0, -16.0, 0.0]))]).tolist()))(on_robot(q))
    z0, z1 = TAB_Z; w = lambda z: 14.4 + (z - 21.5) * 2.2 / 29.1 + c
    foot = hull([(s * w(z), y, z) for s in (1, -1) for z in (21.5 - c, 36.0) for y in (-1.5, 3.6 + c)])
    return back(foot) + back(box(-TAB_X - c, TAB_X + c, 1.5 - c, 3.6 + c, z0 - c, z1 + c))

HIP_FL = [(19.4, 45.8), (17.8, 48.4), (18.4, 50.4), (20.4, 55.0), (26.6, 55.0), (28.0, 53.4), (27.6, 50.6), (24.6, 48.6), (21.2, 45.4)]      # the lower flank plate on the skirt's waist block (X, Z)

def hip_flanks():
    """The lower pair of light grey flank plates with an amber slash, on the front of the waist block, where the robot's belly meets the skirt. In the truck they lie in the cab's floor."""
    f = lambda q, y0, y1, k=0.0: M.hull_points(np.array([(x, y1, z) for x, z in q] + [(x, y0 + k, z) for x, z in q] + [(x, y0, z) for x, z in (offset_in(q, k) if k else q)])); F = HIP_FL
    a, b = [F[i] for i in (0, 1, 2, 7, 8)], [F[i] for i in (2, 3, 4, 5, 6, 7)]; sl = [(20.2, 47.4), (21.0, 47.2), (25.6, 52.4), (25.2, 53.6), (24.4, 53.2)]
    return both_sides(stacked([(f(sl, 101.45, 102.6), AMB), (f(offset_in(sl, -0.45), 101.6, 102.8), BLACK), (f(a, 101.8, 103.6, 0.6) + f(b, 101.9, 103.6, 0.7), GREY_L)]))

def waist():
    """The skirt: a part of its own between the torso and the legs, and the joint for both. Its waist block (hidden in the
    deck in truck mode, the robot's waist in robot mode) carries the hip pins, over the middle of the thighs, with their
    pawls, stance grooves and lock sockets, and the bore of the torso's post: the torso lifts LIFT mm, its key clears the
    slot, and it turns 180 deg with the key resting on the block's top. The centre plate, the front skirts and the side
    skirts hang from it."""
    hy, hz = HIP; T = BLOCK_TOP
    blk = rnd(px(-24.2, 24.2, [(103.0, 45.0), (103.0, T), (134.0, T), (139.6, 50.0), (139.6, 44.0), (134.0, 42.6), (127.0, 42.0), (126.4, 37.0), (118.4, 45.0)], k=0.8), 0.6)
    blk = blk + rnd(px(-28.4, 28.4, [(127.6, 47.0), (127.6, T), (134.0, T), (139.6, 50.0), (139.6, 45.0)], k=0.5), 0.4)
    col = union([rnd(px(-5.8, 5.8, [(103.4, 28.0), (103.4, 46.0), (138.0, 46.0), (138.0, 38.0), (133.0, 29.0), (121.0, 27.0)], k=0.6), 0.5),
                 rnd(union([cyl((0.0, POST_Y, 21.0), 'z', 5.8, 20.0, 64)]), 0.5), box(-5.0, 5.0, 103.4, POST_Y, 13.0, 30.0)])       # round below: the thighs twist past it
    for s in (1, -1):                                                                           # room for the thigh to swing 45 deg forward
        blk = blk - hull([(s * x, y, z) for x in (5.9, 30.0) for y, z in ((128.2, 33.8), (117.0, 45.0), (95.0, 45.0), (95.0, 20.0), (128.2, 20.0))])
    body = union([blk, col])
    for s in (1, -1):
        for x0, x1 in ((1.0, 5.6), (24.4, 33.2)):                                                # the outer one closes the side of the waist
            body = body + px(*sorted((s * x0, s * x1)), [(hy - 5.0, hz + 2.0), (hy - 7.5, 47.5), (hy + 4.6, 47.5), (hy + 4.6, hz + 2.0)], k=0.2) + cyl((s * (x0 + x1) / 2, hy, hz), 'x', HIP_R, x1 - x0, 96)
        body = body - cyl((s * 15.0, hy, hz), 'x', RATCHET_R + PIN_C, 18.8, 96)                  # room for the toothed knuckle
        body = body - box(*mirror_box((12.0, 18.0, hy - 8.4, hy - 5.7, 33.0, 48.0), s))        # slot for the hip pawl
        body = body - union([M.sphere(0.95, 20).translate([s * x, y, z]) for x, y, z in stance_groove()])
        body = body - hip_sockets(s)                                                            # stance-dog sockets (hip lock)
        for i, (ya, yb, za, zb) in enumerate(HANG_BARS):                                         # the side skirt hanger's captive bars
            body = body - box(*mirror_box((12.0, 30.0, ya - SC, yb + SC, za - SC, zb + SC), s)) - box(*mirror_box((9.8, 11.7 + SIDE_OUT, ya - SC, yb + (1.6 if i == 0 else 0.0) + SC, za - (0.0 if i == 0 else 0.8) - SC, zb + (0.0 if i == 0 else 0.8) + SC), s))
    y = POST_Y                                                                                   # the post's bore, flange chamber and key slot
    body = body - cyl((0.0, y, 48.0), 'z', 3.6 + SC, 20.0, 64) - cyl((0.0, y, 13.0 + (LIFT + 2.8) / 2), 'z', 4.6 + SC, LIFT + 2.8, 64)
    keys = box(-RIB_X - SC, RIB_X + SC, 101.3, y + 1.0 + SC, FOOT_Z - SC, T + 1.0) + box(-RIB_X - SC, RIB_X + SC, 113.0 - SC, 126.4 + SC, FOOT_Z + LIFT - SETTLE - SC, T + 1.0)
    keys = keys + union([M.sphere(0.65, 16).translate([s * (RIB_X + 0.05), yy, zz]) for s in (1, -1) for yy, zz in ((104.6, 29.6), (228.0 - 104.6, 29.6 + LIFT - SETTLE))])      # the foot's slot in the truck, its socket on the robot, and the clicks
    keys = keys + union(torso_feet(SC, 40.0)) + union([q.rotate([0.0, 0.0, 180.0]).translate([0.0, 2 * POST_Y, LIFT - SETTLE]) for q in torso_feet(SC, 10.0)])      # the shaft the torso's feet rise through in the truck, and their sockets on the robot
    keys = keys + box(-FEET_X[1] - SC, FEET_X[1] + SC, FEET_Y[0] - SC, FEET_Y[0] + 2.4 + SC, 32.0, 60.0)
    keys = keys + grille_socket()                                                                  # the socket in the front for the grille's foot
    body = body - keys - back_room() - latch_room() - ctip_room()
    lug = [back_lug(*sorted((s * a, s * b))) for s in (1, -1) for a, b in BLUGS]
    body = body + (union(lug) - latch_room() - keys)
    body = grooves(body, [slot((-24.0, 103.0, zz), (24.0, 103.0, zz), (0, -1, 0), 0.6, 0.6) for zz in (47.6, 52.0)])
    rib = keys
    body = body - box(-33.0, 33.0, 127.8, 139.0, T - 1.0, T + 1.0)                                # the deck lies over it there
    P = [(body, DARK), (union([cyl((s * 18.9, *BSH), 'x', 1.0, 29.4, 40) for s in (1, -1)] + [cyl((0.0, *LATCH), 'x', 1.1, 9.4, 40)]), SILVER)]
    P.append((union([M.sphere(0.42, 16).translate([s * x, a, b]) for s in (1, -1) for x, (a, b) in ((31.3, (135.4, 54.9)), (5.95, (127.4, 55.0)), (4.2, latch_pt(5.6, 66.5)))]), GREY_D))      # clicks: back skirt in its bed, latch shut and open
    P += [(px_(-6.5, 6.5, [(101.0, zz), (101.0, zz + 2.6), (103.6, zz + 3.0), (103.6, zz - 0.4)], 0.4, 0.3) ^ box(-7, 7, 102.6, 104, 30, 60) - rib, GREY) for zz in (47.0, 50.0, 53.0)]
    P += [(cyl((s * 14.6, hy, hz), 'x', PIN_R, 27.0, 64), SILVER) for s in (1, -1)]
    P += [(rhull([(s * x, hy + r * np.cos(a), hz + r * np.sin(a)) for x, r in ((32.6, 3.6), (33.7, 3.6), (34.0, 3.2)) for a in np.radians(np.arange(22.5, 360, 45))], 0.15), GREY) for s in (1, -1)]
    # centre plate (robot front): light grey, tapering down, with a large amber lamp at its top, on a green body in which the tip slides
    pk = ctip_room(); C = []
    C.append((rhull([(s * w, y, z) for s in (1, -1) for y, e, k in ((98.6, 0.9, 0.0), (99.5, 0.0, 0.0), (100.6, 0.0, 0.0), (104.6, 0.0, 1.0)) for w, z in ((9.3 - e - 2.4 * k, 40.6 - e), (8.9 - e - 2.6 * k, 31.0), (7.1 - e - 1.0 * k, 13.0), (6.7 - e - 0.8 * k, 9.9 + e))], 0.35), GREEN))      # narrower behind: the thighs swing past it
    C.append((plate_y([(-8.6, 43.4), (8.6, 43.4), (8.2, 36.0), (5.4, 11.6), (-5.4, 11.6), (-8.2, 36.0)], 99.8, 97.0, 1.1, 0.35, [0.6, 0.6, 0.0, 0.9, 0.9, 0.0]), GREY_L))
    C.append((plate_y([(-6.0, 42.0), (6.0, 42.0), (5.0, 31.4), (-5.0, 31.4)], 98.4, 96.7, 0.3, 0.2), BLACK)); C.append((plate_y([(-5.2, 41.2), (5.2, 41.2), (4.3, 32.3), (-4.3, 32.3)], 98.0, 96.4, 0.7, 0.2), AMB))
    C.append((plate_y([(-3.4, 39.4), (3.4, 39.4), (2.9, 34.4), (-2.9, 34.4)], 98.0, 96.1, 0.3, 0.15), LAMP_W))
    C.append((plate_y([(-2.4, 16.2), (2.4, 16.2), (2.1, 14.6), (-2.1, 14.6)], 98.4, 97.25, 0.2, 0.1), BLACK))
    cl = [slot((-6.9, 97.0, 28.0), (6.9, 97.0, 28.0), (0, -1, 0), 0.6, 0.7), slot((-5.6, 97.1, 19.4), (5.6, 97.1, 19.4), (0, -1, 0), 0.6, 0.8), slot((0.0, 97.0, 28.0), (0.0, 97.0, 19.4), (0, -1, 0), 0.5, 0.6)]
    P += [(grooves(q, cl) - keys - pk if c == GREY_L else q - keys - pk, c) for q, c in C]
    # its counterpart behind: a light grey plate that runs down and forward under the latch, on the housing of the post, with a green tip
    P.append((hull([(s * w, a, b) for s in (1, -1) for w, a, b in ((2.5, 119.2, 13.0), (2.5, 119.2, 30.0), (2.5, 136.0, 30.0), (2.2, 128.0, 13.0))]) - keys, DARK))
    P.append((rhull([(s * w, a, b) for s in (1, -1) for w, a, b in ((4.8, 133.0, 31.0), (4.8, 136.4, 31.0), (4.2, 137.7, 30.6), (3.5, 132.4, 25.0), (3.7, 135.0, 25.0), (3.2, 136.0, 24.8), (2.5, 129.0, 15.6), (2.6, 130.6, 15.0), (2.0, 132.0, 15.2))], 0.3) - keys, GREY_L))
    P.append((rhull([(s * w, a, b) for s in (1, -1) for w, a, b in ((2.1, 124.0, 16.0), (2.6, 129.6, 16.2), (2.0, 130.4, 15.6), (1.2, 122.0, 9.4), (0.7, 124.4, 10.4), (1.0, 127.2, 13.8))], 0.3) - keys, GREEN))
    P += [(q - keys, c) for q, c in hip_flanks()]
    # the arms that carry the front skirts: from under the block forward to a knuckle behind each plate, with the hinge pin
    a, z = SKH
    for s in (1, -1):
        X = sorted((s * 17.0, s * 21.8))
        P.append((union([box(*X, a, 108.4, z - 1.7, z + 0.9), box(*X, 105.8, 108.4, z - 1.7, 46.4), cyl((s * 19.4, a, z), 'x', 1.7, 4.8, 48)]) - keys, DARK)); P.append((cyl((s * 19.45, a, z), 'x', 0.9, 9.7, 32), SILVER))
        P.append((M.sphere(0.42, 16).translate([s * 21.68, a + 0.9, z - 0.95]), DARK))
    return P

def ctip_room(c=SC):
    """Cut from the centre plate: the guide its green tip slides in, wider above, so that the tip's shoulders stop on its mouth."""
    return box(-4.8 - c, 4.8 + c, 100.4 - c, 103.4 + c, 0.0, 25.4) + box(-5.5 - c, 5.5 + c, 100.4 - c, 103.4 + c, 11.9 - c, 25.4) + union([M.sphere(0.75, 16).translate([0.0, 103.4 + c, z]) for z in (23.0, 23.0 - CTIP)])

def centre_tip():
    """The green tip of the centre plate: slides CTIP mm down out of its body, stopped by its shoulders, with a click at both ends."""
    q = rhull([(s * w, y, z) for s in (1, -1) for w, z in ((4.8, 25.0), (4.8, 16.4), (2.5, 8.4)) for y in (100.4, 103.4)], 0.3) + rbox(-5.5, 5.5, 100.4, 103.4, 22.9, 25.0, 0.3)
    q = grooves(q, [slot((-3.0, 100.4, 13.6), (3.0, 100.4, 13.6), (0, -1, 0), 0.5, 0.5)])
    return [(q, GREEN), (M.sphere(0.42, 16).translate([0.0, 103.4, 23.0]), GREEN), (rbox(-1.5, 1.5, 100.34, 101.0, 10.4, 11.4, 0.1), AMB)]

def front_skirt():
    """Side A front skirt: a sharp green plate, higher outside than at the centre plate, so that the two hang in a V, with an amber lamp in a light grey frame.
    Its hinge along X is hidden behind it; it lifts forward with the thigh."""
    a, z = SKH; o = [(9.9, 38.4), (27.4, 43.3), (29.2, 41.4), (29.2, 27.8), (25.6, 23.2), (13.6, 17.4), (9.9, 20.4)]
    room = box(16.65, 22.15, 99.7, 112.0, 30.0, 60.0) + cyl((19.4, a, z), 'x', 2.05, 5.5, 48)                              # the arm of the hinge
    pl = plate_y(o, 100.6, 96.9, 1.3, 0.4, [0.0, 0.7, 0.9, 0.5, 0.0, 0.0, 0.0])
    kn = union([box(14.5, 24.4, 98.6, a, z - 1.7, z + 0.9), cyl((19.45, a, z), 'x', 1.7, 9.9, 48)]) - room
    P = [(grooves(pl - room, [slot((10.0, 97.0, 25.6), (29.0, 97.0, 30.8), (0, -1, 0), 0.6, 0.8), slot((15.4, 97.0, 27.0), (15.4, 97.0, 18.2), (0, -1, 0), 0.6, 0.8)]), GREEN), (kn, GREEN)]
    P.append((plate_y([(16.6, 26.0), (27.6, 29.0), (27.6, 28.2), (24.9, 24.8), (16.6, 21.2)], 98.4, 96.5, 0.7, 0.25), GREEN))
    P.append((plate_y([(11.8, 36.2), (27.0, 40.4), (27.0, 33.8), (25.0, 32.4), (11.8, 28.8)], 98.2, 96.3, 0.7, 0.25), GREY_L)); P.append((plate_y([(13.0, 35.1), (25.8, 38.7), (25.8, 34.5), (24.4, 33.5), (13.0, 30.4)], 98.0, 96.1, 0.15, 0.1), BLACK))
    P.append((plate_y([(13.6, 34.6), (25.2, 37.8), (25.2, 34.9), (24.0, 34.1), (13.6, 31.3)], 98.0, 95.95, 0.6, 0.15), AMB)); P.append((plate_y([(15.4, 33.8), (23.4, 36.0), (23.4, 35.2), (15.4, 33.0)], 98.0, 95.82, 0.15, 0.1), LAMP_W))
    bore = cyl((19.7, a, z), 'x', 0.9 + SC, 40.0, 32); dim = M.sphere(0.65, 16).translate([22.15, a + 0.9, z - 0.95])
    return [(q - bore - dim, c) for q, c in P]

def side_hanger():
    """Side A side-skirt hanger: it slides out of the waist block on two flat dark bars. On the robot it is the green hip armour: its upper box fills the deck beside the
    block in the truck, its rear plate covers the hip joint."""
    pl = rbox(24.5, 28.4, 105.1, 126.8, 38.8, 55.4, 0.6) - box(20.0, 28.5, 112.6, 130.0, BED_Z - 0.3, 60.0)
    P = [(pl, GREEN)]
    for i, (ya, yb, za, zb) in enumerate(HANG_BARS):
        q = union([rbox(10.1, 25.6, ya, yb, za, zb, 0.4), rbox(10.1, 11.3, ya, yb + (1.6 if i == 0 else 0.0), za - (0.0 if i == 0 else 0.8), zb + (0.0 if i == 0 else 0.8), 0.3)])
        P.append((grooves(q, [slot((x, ya, za), (x, ya, zb), (0, -1, 0), 0.6, 0.6) for x in (14.6, 16.8, 19.0, 21.2, 23.4)]), DARK))
    top = rnd(hull([(x, y, z) for y in (113.2, 126.8) for x, z in ((28.25, 56.0), (32.8, 56.0), (33.7, 55.0), (33.7, 50.0), (32.6, 44.6), (28.25, 44.6))]), 0.4); cap = box(0.0, 40.0, 100.0, 140.0, 55.15, 60.0)
    P += [(top - cap, GREEN), (grooves(top ^ cap, [slot((29.4, y, 56.0), (32.6, y, 56.0), (0, 0, 1), 0.5, 0.45) for y in (115.6, 118.2, 120.8, 123.4)]), DARK)]
    P.append((rbox(27.6, 33.2, 113.35, 126.6, 41.7, 50.0, 0.35), GREEN))
    P.append((rhull([(x, y, z) for x, e in ((33.0, 0.0), (33.6, 0.0), (34.0, 0.5)) for y, z in ((114.6 + e, 52.4 - e), (125.4 - e, 52.4 - e), (125.4 - e, 46.0 + e), (122.4 - e, 43.0 + e), (114.6 + e, 43.0 + e))], 0.2), GREEN))
    P.append((rhull([(x, y, z) for x in (33.4, 34.15) for y, z in ((116.4, 50.0), (122.0, 50.0), (122.0, 48.8), (116.4, 48.8))], 0.15), AMB))
    x, z = SSH
    P.append((union([box(x - 1.3, x + 1.3, y0, y0 + 2.0, z, 39.4) for y0 in (105.0, 124.2)] + [cyl((x, 115.6, z), 'y', 0.9, 20.8, 32)]), GREEN_D))
    return P

SK_TOP, SK_BOT = [(25.0, 102.0), (25.6, 101.7), (33.6, 119.0), (33.6, 124.0), (31.0, 128.2), (25.0, 128.2)], [(25.0, 104.5), (25.6, 104.2), (32.4, 118.0), (32.4, 121.5), (30.0, 125.4), (25.0, 125.4)]      # the side skirt in plan (X, Y), at Z 35 and at Z 11.6
SK_BL = [(26.3, 110.4), (31.1, 119.4), (31.1, 121.2), (29.6, 122.9), (26.3, 122.9)]      # its blade in plan: the same wedge, smaller

def skirt_face(u, z, h):
    """A point on the side skirt's slanted outer face: u from its front edge (0) to its outer edge (1), at height z, h above it."""
    f = np.clip((z - 11.6) / 23.4, 0.0, 1.0); a, b = [np.array(SK_BOT[i]) * (1 - f) + np.array(SK_TOP[i]) * f for i in (1, 2)]; d = (b - a) / np.linalg.norm(b - a)
    return (*(a + (b - a) * u + np.array([d[1], -d[0]]) * h), z)

def side_skirt():
    """Side A side skirt: green armour that hangs beside the thigh like a blade: its broad face looks half forward, half outward, with a raised panel and a thin
    amber line down its length. It is hinged on the hanger (flares out); a blade slides down out of it."""
    x, z = SSH
    pl = rnd(hull([(a, b, 35.0) for a, b in SK_TOP] + [(a, b, 11.6) for a, b in SK_BOT]), 0.5) + rhull([(a, b, c) for a in (25.0, 28.4) for b, c in ((101.8, 33.0), (104.5, 33.0), (104.5, 41.0), (103.0, 41.0))], 0.3)
    pl = pl + rhull([(a, b, c) for a, b in ((30.6, 113.6), (31.4, 113.6), (33.4, 118.6), (33.4, 124.0), (31.2, 127.8), (30.6, 127.8)) for c in (33.0, 39.2)], 0.3)
    hng = union([cyl((x, 115.6, z), 'y', 1.6, 16.6, 40), box(x - 1.2, x + 1.2, 107.4, 123.8, 33.0, z)])
    room = union([box(x - 1.8, x + 3.2, a - 0.35, b + 0.35, 35.2, 45.0) for a, b in ((104.95, 107.05), (124.15, 126.25))] + [cyl((x, b, z), 'y', 2.0, 2.8, 32) for b in (106.0, 125.2)] + [box(24.0, 30.4, 104.8, 129.0, 35.2, 45.0)])
    pl = grooves(pl, [slot(skirt_face(-0.05, zz, 0.0), skirt_face(1.05, zz, 0.0), (0.91, -0.42, 0), 0.6, 0.7) for zz in (31.2,)])
    pan = [(0.16, 27.0), (0.86, 27.0), (0.86, 16.0), (0.5, 13.0), (0.16, 13.6)]
    P = [(union([pl - room, hng]), GREEN), (rhull([skirt_face(u, c, h) for u, c in pan for h in (-0.5, 0.1)] + [skirt_face(0.5 + (u - 0.5) * 0.88, 20.0 + (c - 20.0) * 0.93, 0.7) for u, c in pan], 0.2), GREEN)]
    P.append((rhull([skirt_face(u, c, h) for u, c in ((0.74, 26.2), (0.81, 26.2), (0.74, 14.0), (0.67, 14.0)) for h in (0.0, 1.0)], 0.12), AMB))
    pk = blade_body(0.0, 33.4, SC + 0.05) + blade_body(13.5, 33.4, SC + 0.05, 0.9) + union([M.sphere(0.75, 16).translate([26.3 - SC - 0.05, 117.0, c]) for c in (31.6, 31.6 - BLADE)])
    return [(q - pk - cyl((x, 115.6, z), 'y', 0.9 + SC, 21.5, 32), c) for q, c in P]

def blade_body(z0, z1, c=0.0, lip=0.0):
    """The blade's section, grown by c, between two heights; lip: as much more at its front and rear edges (its shoulders)."""
    return M.extrude(ccw(SK_BL).offset(c, JoinType.Miter) + (ccw([(a, b + d) for (a, b), d in zip(SK_BL, (-lip, 0.0, lip, lip, lip))]).offset(c, JoinType.Miter) if lip else CS()), z1 - z0).translate([0.0, 0.0, z0])

def side_blade():
    """Side A lower blade: slides down out of the side skirt, stopped by its shoulders; it has the skirt's own faces and carries the amber line on to a point."""
    f = lambda z, k: [(27.6 + (a - 27.6) * k, 121.6 + (b - 121.6) * k, z) for a, b in SK_BL]
    pl = rnd(hull(f(33.0, 1.0) + f(20.0, 1.0) + f(12.4, 0.62) + f(9.6, 0.28)), 0.3) + blade_body(30.8, 33.0, -0.05, 0.9)
    a, b = np.array(SK_BL[0]), np.array(SK_BL[1]); d = (b - a) / np.linalg.norm(b - a); n = np.array([d[1], -d[0]])
    at = lambda u, h, z: (*(a + (b - a) * u + n * h), z)
    return [(pl, GREEN), (hull([at(u, h, z) for h in (-0.7, 0.06) for u, z in ((0.72, 28.6), (0.80, 28.6), (0.80, 20.0), (0.72, 20.0))]) + hull([at(u, h, z) for (u, z), hh in (((0.72, 20.2), (-0.7, 0.06)), ((0.80, 20.2), (-0.7, 0.06)), ((0.60, 14.4), (-1.9, -0.9)), ((0.66, 14.4), (-1.9, -0.9))) for h in hh]), AMB), (M.sphere(0.42, 16).translate([26.3, 117.0, 31.6]), GREEN)]

STK = (120.9, 130.5)

def stack_boxes():
    """Side A: two silver boxes at the stack feet, each with a pocketed panel holding a raised L bracket, bolted."""
    P = []
    for y0, y1 in ((113.5, 123.5), (125.5, 137.5)):
        body = cut(rbox(30.2, 41.0, y0, y1, 41.0, 56.0, 0.9), rbox(40.3, 43.0, y0 + 1.8, y1 - 1.8, 43.0, 54.0, 0.6))
        top = rbox(32.4, 39.0, y0 + 1.4, y1 - 1.4, 54.9, 57.0, 0.4)                               # their tops are the front of the robot's forearm: a sunk panel with a raised plate
        P.append((body - top, SILVER)); P.append((box(32.4, 39.0, y0 + 1.4, y1 - 1.4, 54.5, 54.95), BLACK))
        P.append((rhull([(x, y, z) for z, e in ((54.6, 0.0), (55.5, 0.0), (56.0, 0.6)) for x, y in ((33.2 + e, y0 + 2.2 + e), (38.2 - e, y0 + 2.2 + e), (38.2 - e, y1 - 3.6 - e), (36.8 - e, y1 - 2.2 - e), (33.2 + e, y1 - 2.2 - e))], 0.15), GREY_L))
        P.append((box(40.3, 40.7, y0 + 1.8, y1 - 1.8, 43.0, 54.0), DARK))
        P.append((rbox(40.5, 41.6, y0 + 2.8, y0 + 4.4, 44.2, 52.6, 0.35), SILVER))             # L bracket
        P.append((rbox(40.5, 41.6, y0 + 2.8, y1 - 2.8, 44.2, 45.8, 0.35), SILVER))
        P.append((rbox(40.5, 41.3, y1 - 4.6, y1 - 3.2, 48.0, 52.6, 0.3), GREY_L))
        P.append((bolts('x', 41.0, [(y0 + 1.0, 55.0), (y1 - 1.0, 55.0), (y0 + 1.0, 42.0), (y1 - 1.0, 42.0)], r=0.35, h=0.6), GREY_D))
    return P

def _zrev(profile, c, n=64):
    """Solid of revolution about a vertical axis through c: profile = [(radius, z offset)]."""
    return revolve_x(profile, (0, 0, 0), n).rotate([0, -90, 0]).translate(list(c))

SHOE_Z, RAIL_Z = (84.6, 89.0), (57.0, 90.6)

def stack_arm():
    """Side A: the arm that carries the stacks. One end turns on a pin behind the cab, the other holds the rail between the two pipes."""
    x, y = SARM; ym = sum(STK) / 2; z0, z1 = SHOE_Z
    q = cyl((x, y, (z0 + z1) / 2), 'z', 2.7, z1 - z0, 56) + hull([(a, b, z) for a, b in ((x - 0.4, y + 2.3), (x + 1.4, y - 2.3), (35.2, ym - 2.6), (35.2, ym + 2.6)) for z in (z0, z1)])
    q = q + rbox(34.2, 38.6, ym - 4.0, ym + 4.0, z0, z1, 0.4)
    q = q - box(36.0, 37.7, ym - 2.7, ym + 2.7, 80.0, 95.0) - box(37.0, 39.0, ym - 1.3, ym + 1.3, 80.0, 95.0) - cyl((x, y, 88.0), 'z', 1.4 + SC, 12.0, 40)
    q = q - union([M.sphere(0.7, 16).translate([x + 2.0 * np.cos(t), y + 2.0 * np.sin(t), z0]) for t in np.radians((60.0, -30.0))])
    return [(q, GREY_D), (M.sphere(0.45, 16).translate([36.05, ym, z0 + 2.2]), GREY_D)]

def stack_bracket():
    """Side A: the bracket behind the upper cab that carries the stack arm's pin: a shelf under the pipes' feet on the robot."""
    x, y = SARM; z0, z1 = 75.2, 83.0
    out = ((x + 3.0, y - 2.0), (x + 3.0, y + 1.6), (x + 1.2, y + 3.0), (x - 1.8, y + 3.0), (x - 2.8, y - 5.6), (x - 1.0, y - 6.4))
    arm = rnd(hull([(a, b, z) for a, b in ((15.6, 111.0), (24.2, 111.0), (24.6, 113.4), (17.2, 115.0)) for z in (z0 + 0.6, z1)] + [(a, b, z) for a, b in out[-2:] for z in (80.4, z1)]) + hull([(a, b, z) for a, b in out for z in (80.0, z1)]), 0.5)      # its outer end is high enough for the doors to pass under it when the upper cab turns
    post = cyl((x, y, 83.0), 'z', 2.7, 2.6, 56) + cyl((x, y, 85.4), 'z', 1.4, 10.0, 40) + cyl((x, y, 90.1), 'z', 2.7, 1.6, 56)
    pocket = rbox(20.6, 26.4, 114.6, 121.6, z1 - 0.5, z1 + 2.0, 0.3)
    return [(arm - pocket, SILVER), (post, SILVER), (M.sphere(0.5, 16).translate([x + 2.0 * np.cos(np.radians(-30.0)), y + 2.0 * np.sin(np.radians(-30.0)), 84.3]), SILVER)] + [(rbox(20.8, 26.2, b, b + 1.0, z1 - 0.8, z1 - 0.1, 0.1), GREY_D) for b in (115.2, 117.4, 119.6)]

def stacks():
    """Side A: thick chrome stacks: ribbed base sleeve and clamp, perforated heat shield on the outer side with straps,
    a two-tier collar at roof height, a smooth bend over to the rear and an open tip with a dark bore."""
    X, R = STX, 3.0
    ym = sum(STK) / 2
    P = [(rnd(hull([(a, b, z) for z in (56.3, 57.4) for a, b in ((X - 3.6, STK[0] - 2.2), (X - 1.8, STK[0] - 4.2), (X + 1.0, STK[0] - 4.2), (X + 3.0, STK[0] - 1.8), (X + 3.0, STK[1] + 1.8), (X + 1.0, STK[1] + 4.2), (X - 1.8, STK[1] + 4.2), (X - 3.6, STK[1] + 2.2))]), 0.3), GREY_D)]          # foot plate joining the pair
    rail = box(36.3, 37.4, ym - 2.4, ym + 2.4, 56.6, RAIL_Z[1]) + box(37.2, 42.0, ym - 1.0, ym + 1.0, 56.6, RAIL_Z[1] - 0.4) + box(35.2, 41.0, ym - 2.4, ym + 2.4, 56.3, 57.5) + box(35.2, 38.4, ym - 2.4, ym + 2.4, SHOE_Z[1] + 0.3, RAIL_Z[1])
    P.append((rail - union([M.sphere(0.65, 16).translate([36.05, ym, SHOE_Z[0] + 2.2 - d]) for d in (0.0, PIPE_UP)]), SILVER))      # the rail its arm holds, with an end stop at each end and a click for truck and robot
    for y in STK:
        P.append((cyl((X, y, 70.9 - SINK / 2), 'z', R, 29.2 - SINK, 64), CHROME))
        rib = [(0, -3.6), (3.9, -3.6), (4.1, -3.3)]                                              # ribbed base sleeve
        for k in range(5):
            z = -2.6 + k * 1.3
            rib += [(4.1, z - 0.35), (3.75, z - 0.15), (3.75, z + 0.15), (4.1, z + 0.35)]
        rib += [(4.1, 3.3), (3.9, 3.6), (0, 3.6)]
        P.append((_zrev(rib, (X, y, 60.0)), SILVER))
        P.append((_zrev([(0, -0.7), (4.3, -0.7), (4.45, -0.4), (4.45, 0.4), (4.3, 0.7), (0, 0.7)], (X, y, 64.3)), CHROME))   # clamp ring
        P.append((cyl((X + 4.2, y, 64.3), 'x', 0.55, 1.4, 6), GREY_D))                         # clamp bolt
        shield = (cyl((X, y, 69.3), 'z', 3.95, 7.4, 64) - cyl((X, y, 69.3), 'z', 3.35, 12.0, 64)) ^ box(X - 0.6, X + 5.0, y - 5.0, y + 5.0, 60.0, 80.0)
        holes = [cyl((X + 3.6, y + dy, z), 'x', 0.42, 2.0, 12) for dy in (-2.0, 0.0, 2.0) for z in (67.5, 69.3, 71.1)]
        P.append((shield - union(holes), SILVER))
        P += [(cyl((X, y, z), 'z', 4.15, 0.8, 64), GREY_D) for z in (65.8, 72.8)]              # straps
        P += [(cyl((X + 4.1, y + dy, z), 'x', 0.32, 0.6, 6), GREY_D) for z in (65.8, 72.8) for dy in (-1.2, 1.2)]
        P.append((_zrev([(0, -2.6), (4.0, -2.6), (4.25, -2.2), (4.25, 0.0), (3.7, 0.3), (3.7, 2.0), (3.5, 2.3), (0, 2.3)], (X, y, 76.0)), SILVER))   # two-tier collar
        P.append((cyl((X, y, 76.15), 'z', 4.3, 0.5, 64), GREY_D))
        P.append((cyl((X, y, 80.4), 'z', 3.35, 0.9, 64), GREY_L))
        rb = 4.8; zc = 85.5 - SINK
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
    P.append((rhull([(x, y, z) for x in (34.6, 44.0) for y, z in ((108.4, 13.0), (108.4, 31.0), (114.0, 32.0), (119.0, 32.0),
                                                                     (119.0, 12.0), (112.0, 11.5))], 0.9), SILVER))
    P.append((rhull([(x, y, z) for x in (43.4, 44.3) for y, z in ((110.0, 20.0), (110.0, 30.0), (114.6, 30.6), (117.8, 30.6),
                                                                     (117.8, 20.0))], 0.3), GREY_L))   # raised face on the block
    pan = grooves(rbox(30.0, 44.0, 119.4, 141.0, 11.0, 31.0, 1.0), [slot((44.0, 119.6, 15.4), (44.0, 140.8, 15.4), XA, 0.45, 0.5),
                                                                    slot((44.0, 137.0, 15.4), (44.0, 137.0, 30.8), XA, 0.45, 0.5)])
    P.append((pan, GREEN))
    for y in (126.0, 131.5):                                                                  # yellow //
        P.append((rhull([(x, yy, z) for x in (43.7, 44.5) for yy, z in ((y, 16.4), (y + 3.0, 16.4), (y + 8.0, 29.6), (y + 5.0, 29.6))], 0.25), YEL))
    P.append((bolts('x', 44.0, [(121.2, 29.2), (139.2, 29.2), (121.2, 13.2), (139.2, 13.2), (134.6, 29.2)], r=0.4, h=0.6), GREY_D))
    P.append((rbox(30.0, 34.0, 119.4, 141.0, 31.0, 40.0, 0.7), DARK))                        # up to the stack boxes
    tank = [(0.0, -9.6), (3.2, -9.6), (3.9, -9.0), (4.0, -8.0), (4.0, 8.0), (3.9, 9.0), (3.2, 9.6), (0.0, 9.6)]
    P.append((revolve_x(tank, (0, 0, 0), 40).rotate([0, 0, 90]).translate([37.2, 129.8, 36.4]), GREY))   # air tank
    P += [(cyl((37.2, y, 36.4), 'y', 4.25, 1.1, 40), GREY_D) for y in (123.6, 136.0)]      # straps
    P += [(rbox(36.4, 38.0, y - 0.5, y + 0.5, 31.8, 33.4, 0.2), GREY_D) for y in (123.6, 136.0)]
    P.append((cyl((37.2, 119.6, 36.4), 'y', 1.0, 1.2, 16), SILVER))                          # end valve
    return P

# ================================================================== rear body (legs), rear wheels, tail (feet)

def facet(pts, z0, z1, e=0.8, top=None, k=0.35):
    """A convex plate on the shin's front (robot side = low Z): outline pts (X from the shin's middle, Y) at height z0, bevelled by e to its
    face at z1; top gives each corner its own face height instead."""
    q = np.array(pts, float); c = q.mean(0); n = len(q); ins = []
    for i in range(n):
        a, b, d = q[i - 1], q[i], q[(i + 1) % n]; u, v = b - a, d - b; u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
        nu, nv = np.array([-u[1], u[0]]), np.array([-v[1], v[0]])
        if nu @ (c - b) < 0: nu, nv = -nu, -nv
        ins.append(b + e * (nu + nv) / (1 + nu @ nv))
    zt = top if top else [z1] * n
    return rnd(hull([(15.0 + x, y, 14.6) for x, y in q] + [(15.0 + x, y, z0) for x, y in q] + [(15.0 + x, y, z) for (x, y), z in zip(ins, zt)]), k)

KN_X, KN_Y, KN_UP = 7.0, (151.6, 176.6), 22.0              # the knee piece: half width, its place in the truck (Y), how far it slides up out of the V
SPINE = 65.4                                               # height of the light grey spine plates in the bed (truck): the back of the robot's legs

ROAD = 4.5                                                  # nothing but the wheels comes lower than this (truck: 4.2 mm over the road)

def lifted(P, z1, z0):
    """The pieces with everything below z1 pressed together, so that what was at z0 lies at ROAD: the truck's ground clearance."""
    def f(v):
        v = np.array(v, float); v[:, 2] = np.where(v[:, 2] < z1, z1 - (z1 - v[:, 2]) * (z1 - ROAD) / (z1 - z0), v[:, 2]); return v
    return [(q.warp_batch(f), c) for q, c in P]

def shin_front():
    """Side A shin front (robot mode; the truck's hidden underside), after the new robot sheet: a light grey V-frame with an amber lamp at its point,
    a ribbed dark middle, a light grey lower plate that ends in two points at the ankle, green armour in facets left and right, a large amber
    lamp in a grey frame on the inner side. The V's arms reach out under the waist in the truck, and stand beside the knee on the robot."""
    P = []; mir = lambda pts, s: [(s * x, y) for x, y in pts]
    A = lambda pts, *a, **k: P.append((facet(pts, *a, **{q: v for q, v in k.items() if q != 'c'}), k['c']))
    P.append((box(6.0, 24.0, 176.0, 203.0, 9.6, 14.6), BLACK))                                    # the dark channel
    for s in (-1, 1):
        w = 17.5 if s > 0 else 14.5; i = s < 0
        # the V's arm, with a thin orange line
        o = lambda y: 14.5 - (y - 133.0) * 0.25; q = lambda y: 9.6 - (y - 131.0) * 0.32; fz = lambda y: 7.6 - (y - 131.0) * 0.095         # its outer and inner edge and its face
        P.append((rhull([(15.0 + s * x, y, z) for x, y, z in ((o(134.4), 134.4, 8.6), (12.4, 130.6, 9.0), (q(133.0), 133.0, 8.0), (o(134.4), 134.4, 11.4), (12.4, 130.6, 11.4), (q(133.0), 133.0, 11.4), (o(147.0) + 0.3, 147.0, fz(147.0) + 1.0), (9.4, 147.0, fz(147.0) + 0.3), (o(147.0) + 0.3, 147.0, 14.4), (9.4, 147.0, 14.4))], 0.6), GREY_L))
        P.append((rhull([(15.0 + s * x, y, z) for ya, yb in ((136.0, 153.0),) for y in (ya, yb) for x, z in ((o(y), fz(y) + 1.0), (q(y), fz(y)), ((o(y) + q(y)) / 2, fz(y) - 0.3), (o(y), 6.95), (q(y), 6.95))], 0.3), GREY_L))
        P.append((rhull([(15.0 + s * x, y, z) for y in (152.4, 169.0) for x, z in ((o(y), fz(y) + 0.8), (max(q(y), -0.4), fz(y)), ((o(y) + max(q(y), -0.4)) / 2, fz(y) - 0.3), (o(y), 6.95), (max(q(y), -0.4), 6.95))], 0.3), GREY_L))
        P.append((rhull([(15.0 + s * x, y, z) for x, y in ((o(147.0) - 0.2, 147.0), (9.6, 147.0), (9.6, 158.0), (9.4, 176.0), (10.6, 176.0)) for z in (6.6, 14.6)], 0.3), GREY_D))      # and its foot, beside the knee piece's slot
        P.append((rhull([(15.0 + s * x, y, z) for y in (137.5, 160.0) for x, z in ((o(y) - 1.2, fz(y) + 0.1), (o(y) - 2.2, fz(y) - 0.4), (o(y) - 1.2, fz(y) + 2.0), (o(y) - 2.2, fz(y) + 2.0))], 0.15), ORANGE))
        # green armour: a high plate beside the V that comes to a point, a lower one down to the ankle
        A(mir([(14.5, 142.6 if i else 135.6), (w, 143.0 if i else 138.4), (w, 172.0), (w - 1.6, 187.0), (7.4, 195.0), (6.0, 190.0), (6.2, 172.0), (10.4, 152.0)], s), 11.6, 0, 0.9, [9.6, 11.2, 10.4, 10.4, 7.8, 7.0, 6.6, 7.4], c=GREEN)
        A(mir([(12.9, 158.6), (w - 1.2, 164.0), (w - 2.2, 180.0), (9.2, 187.6), (8.4, 176.0)], s), 8.6, 0, 0.5, [7.4, 9.0, 8.8, 6.4, 5.8], c=GREEN)
        P.append((rhull([(15.0 + s * x, y, z) for x, y, z in ((13.6, 166.4, 7.4), (12.9, 166.0, 7.2), (9.6, 181.2, 5.7), (10.2, 182.0, 5.9), (13.6, 166.4, 9.0), (12.9, 166.0, 9.0), (9.6, 181.2, 7.6), (10.2, 182.0, 7.6))], 0.15), ORANGE))
        if i: A(mir([(9.0, 206.0), (w - 1.4, 208.4), (w - 3.4, 221.4), (10.0, 221.4)], s), 11.8, 0, 0.8, [9.4, 11.6, 11.8, 9.4], c=GREEN)
        else: A(mir([(11.0, 192.0), (w, 187.0), (w, 206.0), (w - 2.0, 221.4), (10.0, 221.4), (10.2, 206.0)], s), 11.8, 0, 0.9, [7.8, 10.8, 10.6, 11.4, 9.0, 8.0], c=GREEN)
        # the lower plate's wing: from beside the ribs down to a point at the ankle
        A(mir([(5.3, 199.0), (8.8, 187.4), (11.2, 199.0), (11.8, 212.0), (11.2, 221.4), (9.0, 221.4), (7.4, 212.0)], s), 7.6, 0, 0.6, [5.2, 6.6, 7.2, 7.4, 8.6, 7.8, 5.2], c=GREY_L)
        P.append((rhull([(15.0 + s * x, y, z) for x, y, z in ((10.4, 190.0, 7.6), (9.8, 190.0, 7.3), (11.2, 199.0, 7.9), (10.6, 199.0, 7.5), (10.4, 190.0, 9.0), (9.8, 190.0, 9.0), (11.2, 199.0, 9.0), (10.6, 199.0, 9.0))], 0.12), BLACK))
    A([(-6.2, 165.4), (6.2, 165.4), (4.9, 178.4), (-4.9, 178.4)], 6.2, 3.4, 0.9, c=GREY_L)        # the V's point ...
    P.append((rbox(10.9, 19.1, 170.2, 175.8, 3.0, 5.0, 0.3), BLACK)); P.append((rbox(11.6, 18.4, 170.9, 175.1, 2.7, 4.6, 0.3), AMB)); P.append((rbox(13.0, 17.0, 172.2, 173.8, 2.5, 3.4, 0.2), LAMP_W))      # ... with its lamp
    P = [(q - box(5.6, 24.4, 130.0, 178.0, 6.95, 13.7) if c in (GREY_L,) and q.bounding_box()[4] < 180.0 and q.bounding_box()[5] < 7.2 else q, c) for q, c in P]
    P += [(facet([(-3.7, y), (3.7, y), (3.4, y + 1.7), (-3.4, y + 1.7)], 8.8, 6.6, 0.4, k=0.2), GREY) for y in np.arange(179.6, 198.0, 2.85)]
    for s in (-1, 1): P.append((rhull([(15.0 + s * x, y, z) for x in (4.5, 5.6) for y in (178.0, 200.0) for z in (7.0, 12.0)], 0.3), GREY_D))      # the channel's rails
    A([(-6.6, 199.8), (6.6, 199.8), (7.6, 207.0), (7.4, 213.2), (-7.4, 213.2), (-7.6, 207.0)], 6.2, 4.4, 0.8, c=GREY_L)       # the lower plate ...
    A([(-6.4, 198.2), (6.4, 198.2), (6.6, 200.6), (-6.6, 200.6)], 7.0, 5.6, 0.4, c=GREY)
    P.append((rbox(10.4, 19.6, 203.6, 210.8, 4.1, 5.4, 0.15), BLACK)); P.append((rbox(10.9, 19.1, 204.1, 210.3, 3.8, 5.2, 0.3), GREY_L))         # ... with its square panel
    # the lamp on the inner side: amber in a grey frame, turned half to the front
    P.append((rhull([(x, y, z) for y, x, z in ((187.0, 4.2, 9.4), (187.0, 1.2, 15.2), (191.0, 4.6, 7.4), (206.0, 4.6, 7.4), (191.0, 0.4, 15.6), (206.0, 0.4, 15.6), (210.0, 4.8, 9.6), (210.0, 1.6, 15.0), (190.0, 5.6, 15.4), (207.0, 5.6, 15.4), (191.8, 0.4, 22.0), (204.6, 0.4, 22.0), (191.8, 5.0, 22.0), (204.6, 5.0, 22.0))], 0.4), GREY))
    at = lambda u, y, h: (4.6 - 0.456 * u - 0.89 * h, y, 7.4 + 0.89 * u - 0.456 * h)              # on its slanted face: u from the front edge, h above it
    for pts, h0, h1, c in ((((1.5, 193.6), (4.4, 190.6), (7.3, 193.0), (7.3, 204.2), (4.4, 206.6), (1.5, 203.8)), -0.8, 0.35, AMB), (((3.3, 195.6), (5.4, 194.8), (5.4, 202.6), (3.3, 201.8)), -0.4, 0.55, LAMP_W)):
        P.append((rhull([at(u, y, h) for u, y in pts for h in (h0, h1)], 0.15), c))
    return lifted(P, 8.4, 2.5)

def knee_slot(c=0.0):
    """The knee piece's outline in the shin (grown by c): a slab with a flange either side; swept over its slide."""
    y0, y1 = KN_Y; f = lambda up: box(15.0 - KN_X - c, 15.0 + KN_X + c, y0 - up - c, y1 + c, 7.3 - c, 13.2 + c) + box(15.0 - KN_X - 1.8 - c, 15.0 + KN_X + 1.8 + c, y0 - up - c, y1 + c, 10.2 - c, 13.2 + c)
    return f(0.0) if c == 0.0 else f(60.0)

def knee_cap():
    """Side A knee piece: in the truck it lies in a slot behind the V's point; on the robot it slides KN_UP mm up and stands between the V's arms: a dark
    green piece in facets with orange cheeks, ribbed below."""
    y0, y1 = KN_Y; P = []; w = KN_X
    base = (rhull([(15.0 + s * x, y, z) for s in (1, -1) for x, y, z in ((w - 2.6, y0, 13.2), (w, y0 + 3.4, 13.2), (w, y1, 13.2), (w - 2.4, y0 + 0.4, 9.6), (w, y0 + 3.8, 10.0), (w, y1, 9.6), (w - 1.6, y1, 9.0))], 0.4) +
            box(15.0 - w - 1.8, 15.0 + w + 1.8, y0 + 5.0, y1, 10.2, 13.2) - union([hull([(15.0 + s * (w + a), y, z) for a, y in ((0.0, y0 + 4.9), (1.9, y0 + 4.9), (1.9, y0 + 7.0)) for z in (10.0, 13.4)]) for s in (1, -1)]))
    P.append((base, DARK))
    P.append((rhull([(15.0 + s * x, y, z) for s in (1, -1) for x, y, z in ((3.2, y0 + 0.2, 10.6), (3.9, y0 + 2.6, 8.0), (4.2, y0 + 9.0, 7.4), (3.6, y0 + 16.0, 7.4), (3.2, y0 + 0.2, 12.6), (4.4, y0 + 2.6, 12.0), (4.6, y0 + 9.0, 12.0), (3.9, y0 + 16.0, 12.0))], 0.4), GREEN))
    for s in (1, -1):
        P.append((rhull([(15.0 + s * x, y, z) for x, y, z in ((4.5, y0 + 1.2, 10.4), (6.7, y0 + 4.2, 11.0), (6.8, y0 + 12.0, 10.6), (4.4, y0 + 18.0, 8.6), (5.0, y0 + 7.0, 7.9), (4.5, y0 + 1.2, 12.6), (6.7, y0 + 4.2, 12.6), (6.8, y0 + 12.0, 12.6), (4.4, y0 + 18.0, 12.6))], 0.3), ORANGE))
    P.append((rbox(12.9, 17.1, y0 + 8.4, y0 + 9.0, 7.32, 8.0, 0.1), BLACK))
    P += [(rhull([(15.0 + s * x, y + d, z) for s in (1, -1) for x, d, z in ((3.8, 0.0, 9.6), (3.8, 1.6, 9.6), (3.5, 0.4, 8.0), (3.5, 1.2, 8.0))], 0.15), GREY_D) for y in (y0 + 16.8, y0 + 19.2, y0 + 21.6)]
    P.append((M.sphere(0.5, 16).translate([15.0, y1 - 3.0, 13.1]), DARK))                        # slide detent
    return P

def spine_plate():
    """The light grey raised plate on the back of the leg, with two louvred fields; in the truck a pair of louvred boxes in the bed."""
    P = []; t = SPINE; X = lambda x: 15.0 + x
    pl = lambda pts, z0, z1, e, c, k=0.4: P.append((rhull([(X(x), y, z0) for x, y in pts] + [(X(x), y, z1 - e) for x, y in pts] + [(X(x * (1 - e / 9.0)), y + (e * 0.8 if y < 0.5 * (min(q[1] for q in pts) + max(q[1] for q in pts)) else -e * 0.8), z1) for x, y in pts], k), c))
    pl([(-10.4, 146.4), (10.4, 146.4), (8.6, 165.4), (-8.6, 165.4)], 59.0, t, 1.6, GREY_L)
    for s in (1, -1):
        P.append((rhull([(X(s * x), y, z) for x, y, z in ((10.8, 142.8, 60.0), (8.2, 143.6, 60.0), (6.8, 149.0, 60.0), (10.4, 150.0, 60.0), (10.4, 143.4, 63.2), (8.6, 144.0, 63.6), (7.2, 149.0, t - 0.2), (9.0, 150.0, t - 0.2))], 0.4), GREY_L))
        P.append((rhull([(X(s * x), y, z) for x, y, z in ((6.4, 199.0, 59.0), (9.0, 201.0, 59.0), (11.6, 214.0, 59.0), (11.8, 221.4, 59.0), (9.0, 221.4, 59.0), (6.4, 212.0, 59.0), (6.4, 199.0, t - 1.6), (8.2, 201.0, t - 2.4), (10.8, 214.0, t - 3.2), (11.2, 221.2, 61.6), (9.4, 221.2, 62.0), (6.4, 212.0, t - 1.6))], 0.4), GREY_L))
    pl([(-8.6, 164.8), (8.6, 164.8), (7.2, 194.0), (-7.2, 194.0)], 59.0, t, 1.6, GREY_L)
    pl([(-6.8, 193.4), (6.8, 193.4), (7.4, 200.2), (-7.4, 200.2)], 59.0, t - 1.0, 0.6, GREY_L)
    pl([(-7.6, 199.6), (7.6, 199.6), (8.4, 213.6), (-8.4, 213.6)], 59.0, t - 0.4, 0.9, GREY_L)
    cuts = []
    for y0, y1, w0, w1, n in ((151.4, 160.6, 5.6, 5.2, 4), (168.6, 191.4, 4.9, 4.2, 8)):
        cuts.append(hull([(X(s * w), y, z) for s in (1, -1) for w, y in ((w0, y0), (w1, y1)) for z in (t - 2.6, t + 1.0)]))
        P.append((hull([(X(s * w), y, z) for s in (1, -1) for w, y in ((w0 + 0.1, y0 - 0.1), (w1 + 0.1, y1 + 0.1)) for z in (t - 3.2, t - 2.5)]), BLACK))
        for i in range(n):
            y = y0 + 0.5 + i * (y1 - y0 - 0.8) / n; w = w0 + (w1 - w0) * (y - y0) / (y1 - y0) + 0.05
            P.append((hull([(X(s * w), yy, z) for s in (1, -1) for yy, z in ((y, t - 2.7), (y + 1.9, t - 2.7), (y + 0.5, t - 0.7), (y + 1.1, t - 0.7))]), GREY_D))
    pn = [slot((X(a), b, t - 0.4), (X(c), d, t - 0.4), (0, 0, 1), 0.5, 0.5) for a, b, c, d in ((-4.4, 203.0, 4.4, 203.0), (4.4, 203.0, 4.4, 210.4), (4.4, 210.4, -4.4, 210.4), (-4.4, 210.4, -4.4, 203.0))]
    return [((q - union(cuts) - union(pn)) if c == GREY_L else q, c) for q, c in P]

def in_taper(y, z):
    """How far the shin's inner side runs in towards the ankle at this Y (truck), on its rear half and on its front half."""
    return np.clip((y - 206.0) / 16.5, 0.0, 1.2) * np.where(z > 33.4, 2.4, 0.8)

def inner_side(P, room):
    """The leg's inner side, sculpted into the 0.5 mm that the thigh's hollow leaves: facetted plates with bevelled edges over dark seams, as on the robot sheet: an
    upper green plate that runs out to a point, a lower one behind the amber lamp, light grey pieces along the back, thin orange lines. In the truck it
    lies against the other half, so nothing stands out."""
    run = lambda q: q.warp_batch(lambda v: np.asarray(v, float) + np.c_[in_taper(np.asarray(v)[:, 1], np.asarray(v)[:, 2]), np.zeros((len(v), 2))])
    bed = union([hull([(x, y, z) for y in (ya, yb) for x in (-2.0, 0.8 + float(in_taper(y, zt))) for z in (za, zb)]) for ya, yb in ((141.0, 206.0), (205.9, 223.0)) for za, zb, zt in ((14.0, 33.45, 20.0), (33.4, 61.0 if ya < 200 else 66.0, 50.0))])
    P = [(q - bed if c in (GREEN, DARK) else q, c) for q, c in P]
    def plate_(pts, c, e=1.2):
        a = ccw(pts); q = np.asarray(a.offset(-e, JoinType.Miter, 2.0).to_polygons()[0]); o = np.asarray(a.to_polygons()[0])
        return [(hull([(1.0, y, z) for y, z in o] + [(0.75, y, z) for y, z in o] + [(0.3, y, z) for y, z in q]), c)]
    R = []
    R += plate_([(142.0, 14.9), (142.0, 44.0), (149.0, 50.6), (166.0, 50.6), (178.4, 38.6), (185.4, 23.4), (180.6, 14.9)], GREEN)                                    # upper plate
    R += plate_([(142.2, 46.4), (148.2, 52.2), (167.0, 52.2), (171.2, 48.2), (171.2, 58.8), (142.2, 58.8)], GREEN) + plate_([(172.8, 46.6), (179.8, 39.8), (184.6, 42.6), (180.8, 58.4), (172.8, 58.4)], GREY_L)
    R += plate_([(187.0, 24.4), (181.0, 38.2), (187.2, 42.0), (199.0, 42.0), (205.6, 35.2), (205.6, 31.6), (201.6, 24.4)], GREEN) + plate_([(186.2, 43.6), (182.4, 58.8), (205.8, 58.8), (205.8, 37.2), (199.6, 43.6)], GREEN)
    tail = plate_([(207.0, 40.2), (207.0, 58.6), (212.4, 58.6), (220.0, 50.6), (220.0, 35.0), (211.6, 35.0)], GREEN) + plate_([(214.4, 58.4), (221.6, 50.8), (221.6, 58.4)], GREY_L, 0.7) + plate_([(207.0, 24.2), (207.0, 32.0), (221.6, 32.0), (221.6, 15.2), (211.6, 15.2)], GREEN)
    def line(pts, w=1.1):                                                                      # a thin orange line, let in flush
        return union([hull([(x, y, z) for x in (0.36, 0.95) for y, z in ((a[0], a[1] - w / 2), (a[0], a[1] + w / 2), (b[0], b[1] - w / 2), (b[0], b[1] + w / 2))]) for a, b in zip(pts, pts[1:])])
    og = [line([(147.0, 40.6), (150.4, 44.6), (163.0, 44.6), (171.0, 36.8)]), line([(150.0, 20.6), (166.0, 20.6), (172.0, 27.4)]), line([(189.0, 50.6), (197.0, 50.6), (202.4, 45.0)])]; ot = [line([(210.6, 44.0), (216.0, 39.6)])]
    dk = [hull([(x, y, z) for x in (0.42, 0.9) for y, z in q]) for q in (((149.0, 26.6), (153.6, 26.6), (153.6, 31.6), (151.0, 34.0), (149.0, 34.0)), ((190.6, 34.0), (196.6, 34.0), (196.6, 37.4), (190.6, 37.4)))]
    sl = [slot((0.3, *a), (0.3, *b), (-1, 0, 0), 0.5, 0.4) for a, b in (((157.0, 14.0), (157.0, 18.0)), ((157.0, 18.0), (161.6, 32.0)), ((161.6, 32.0), (161.6, 40.6)), ((152.0, 55.4), (166.0, 55.4)), ((187.0, 55.4), (202.0, 55.4)))]
    cut_ = lambda L, X: [(q - union(X) - union([o.translate([-0.3, 0, 0]) for o in X]), c) for q, c in L]      # the inlays sit a hair deeper than the plates' face
    R = cut_(R, og + dk + sl) + [(q, ORANGE) for q in og] + [(q, BLACK) for q in dk]; tail = cut_(tail, ot) + [(q, ORANGE) for q in ot]
    inside = box(0.0, 1.0, 141.6, 221.8, 14.3, 59.6)
    return keep(P + [((q ^ inside) - room, c) for q, c in R] + [((run(q) ^ box(0.0, 6.0, 141.6, 221.8, 14.3, 59.6)) - room, c) for q, c in tail])

def rear_body():
    """Side A half of the green rear body. Its core (between the wheels) is the robot's shin: hollow for the thigh, the shin's front underneath, two
    louvred light grey boxes in the bed on top. Its outer part, the wheel pod, is the bed's side: green armour in facets over the wheels."""
    P, D = [], []                                                                              # core, pod
    y0_, y1_ = RB_Y0, RB_Y1 + 2.0
    # ---- the core
    P.append((rbox(0.3, 30.1, y0_, RB_Y1, 36.0, 59.6, 0.6), GREEN))
    frame = rbox(0.3, 30.0, RB_Y0, RB_Y1, 14.0, 36.2, 1.0)
    frame = frame - cyl((15.0, HIP[0], HIP[1]), 'x', HIP_R + PIN_C, 32.0, 96)                  # clear of the hip lugs and knuckle
    frame = frame - box(5.6, 18.4, RB_Y0 - 1.0, 147.4, 13.0, 20.4)                             # slot for the thigh neck
    x0, x1, y0, y1, z0, z1 = ANKLE_TONGUE
    frame = frame - box(x0 - SC, x1 + SC, y0 - SC, FOOT_CUT, z0 - SC, z1 + SC)               # ankle pocket the foot's tongue slides in
    frame = frame - union([M.sphere(0.95, 20).translate([15.0, y, z1 + SC]) for y in (y0 + 4.0, y0 + 4.0 + ANKLE_SLIDE)])   # its detents
    ad = ANK_DISC; r_ = ANK_DISC_R + SC
    frame = frame - ankle_cuff(SC, True)
    P.append((frame, DARK))                                                                     # lower frame inside the wheels
    P += shin_front()
    P = [(q - knee_slot(SC) - union([M.sphere(0.8, 20).translate([15.0, KN_Y[1] - 3.0 - d, 13.2 + SC]) for d in (0.0, KN_UP)]), c) for q, c in P]
    P += spine_plate()
    for xa, xb, s in ((0.5, 4.2, 1), (29.9, 25.9, -1)):                                        # green ramps either side of the grey plate, stepped in facets
        for ya, yb, h in ((142.0, 164.6, 62.4), (165.2, 193.6, 61.8), (194.2, 221.4, 61.2)):
            P.append((rhull([(x, y, z) for x, z in ((xa, 58.8), (xa, h - 1.0), (xa + s * 1.2, h), (xb, 60.4), (xb, 58.8)) for y in (ya, yb)], 0.35), GREEN))
        P.append((rhull([(x, y, z) for x, z in ((xa + s * 0.5, 61.0), (xa + s * 1.3, 62.8), (xb - s * 0.8, 61.4), (xb - s * 0.8, 60.0)) for y in (147.6, 159.0)], 0.3), GREEN_D))
    # ---- the pod
    prof = [(30.4, 36.0), (44.0, 36.0), (46.3, 39.0), (46.3, 51.5), (38.2, 64.2), (33.8, 67.0), (30.4, 65.6)]
    body = rnd(hull([(x, y, z) for x, z in prof for y in (y0_, 226.0)] + [(x - (2.4 if x > 31 else 0.0), y1_, z - (2.6 if z > 60 else 0.0)) for x, z in prof]), 0.9)
    for wy in AXLES[1:]:
        body = cut(body, cyl((40.0, wy, WR), 'x', ARCH_R, 20.0, 96))
    D.append((grooves(body, [slot((46.3, 192.9, 38.0), (46.3, 192.9, 51.0), XA, 0.8, 0.7), slot((46.3, 147.0, 52.2), (46.3, 230.0, 52.2), (0.9, 0, 0.4), 0.8, 0.7),
                             slot((32.4, 193.4, 67.0), (46.0, 193.4, 52.4), (0.84, 0, 0.54), 0.7, 0.8)]), GREEN))
    for wy in AXLES[1:]: D += axle(wy, 30.7, RWX, RWW)
    D.append((pod_plate(), DARK))
    for wy in AXLES[1:]:
        D.append((arch('x', 31.0, 47.4, wy, WR, ARCH_R - 1.2, ARCH_R + 0.05, deg0=24, deg1=156, n=32, k=0.3) - box(30.0, 48.0, RB_Y1, 260.0, 0.0, 70.0), BLACK))
        RB = [(wy - 26.0, 36.2), (wy - 19.0, 47.0), (wy + 19.0, 47.0), (wy + 26.0, 36.2)]
        D.append(((band(45.2, 47.6, RB, 3.6, (wy, WR)) - cyl((40.0, wy, WR), 'x', WR + 1.2, 30.0, 128)) ^ box(40.0, 50.0, 156.0, 231.0, 0.0, 60.0), BLACK))      # it ends short of the tail (truck) and of the knee (robot)
        D.append((bolts('x', 47.6, [(wy - 12.6, 45.2), (wy - 5.0, 45.2), (wy + 5.0, 45.2), (wy + 12.6, 45.2)], r=0.38, h=0.55), GREY_D))
    side_ = range(len(D), len(D) + 10)
    for ya, yb in ((156.0, 191.5), (194.5, 231.0)):                                            # side armour on the upright band
        D.append((rnd(px(45.8, 47.0, [(ya, 45.8), (yb, 45.8), (yb - 1.0, 50.8), (ya, 50.8)], k=0.5), 0.45), GREEN))
    D.append((rbox(46.8, 47.5, 209.0, 217.0, 46.6, 50.2, 0.3), BLACK))                       # louvred vent
    D += [(rhull([(x, y, z) for x in (46.9, 47.7) for y in (209.6, 216.4) for z in (zz, zz + 0.55)] + [(46.9, y, zz + 1.0) for y in (209.6, 216.4)], 0.15), GREY_D) for zz in (46.9, 48.0, 49.1)]
    D.append((rbox(46.7, 47.6, 220.4, 226.6, 46.8, 50.0, 0.35), GREY_L)); D.append((rbox(47.2, 48.0, 221.2, 225.8, 47.5, 49.3, 0.3), AMB))                       # side marker
    D.append((rhull([(x, y, z) for x in (46.6, 47.4) for y, z in ((172.0, 47.0), (184.0, 47.0), (185.0, 48.4), (173.4, 48.4))], 0.2), AMB))     # a thin amber line
    D.append((bolts('x', 47.0, [(190.0, 47.0), (196.5, 47.0), (229.0, 47.0)], r=0.4, h=0.6), GREY_D))
    D.append((rnd(px(45.8, 47.2, [(185.0, 45.2), (201.0, 45.2), (197.4, 38.6), (189.6, 38.6)], k=0.4), 0.4), BLACK))   # bracket between the wheels
    D.append((rnd(px(47.0, 47.7, [(190.4, 44.4), (196.6, 44.4), (195.4, 40.4), (191.6, 40.4)], k=0.2), 0.2), GREY_D))
    lo, hi = np.array(prof[3]), np.array(prof[4]); e = (hi - lo) / np.linalg.norm(hi - lo); nn = np.array([e[1], -e[0]])                       # the slope over the wheels
    on = lambda pts, h0, h1, ins, c, k=0.3: D.append((rhull([(*(lo + e * u + nn * h0), y) for u, y in pts] + [(*(lo + e * u + nn * (h1 - 0.5 * ins)), y) for u, y in pts] +
        [(*(lo + e * (u + (ins if u < np.mean([q[0] for q in pts]) else -ins)) + nn * h1), y + (ins if y < np.mean([q[1] for q in pts]) else -ins)) for u, y in pts], k), c))
    D_n = len(D)
    on([(1.0, 157.0), (13.6, 151.0), (14.0, 188.0), (6.4, 191.4), (1.0, 184.0)], -0.4, 1.5, 1.2, GREEN); on([(1.0, 188.0), (7.0, 195.4), (14.0, 192.4), (14.0, 225.4), (1.0, 227.4)], -0.4, 1.5, 1.2, GREEN)
    on([(2.8, 160.0), (12.0, 156.0), (12.0, 168.0), (2.8, 171.0)], 1.2, 2.2, 0.6, GREEN); on([(3.0, 198.0), (12.0, 196.0), (12.0, 209.0), (3.0, 211.4)], 1.2, 2.2, 0.6, GREEN)
    on([(3.2, 175.6), (6.2, 173.6), (10.4, 176.4), (10.4, 184.0), (6.2, 187.0), (3.2, 185.0)], 1.2, 2.4, 0.5, GREY_L); on([(4.8, 176.8), (8.8, 178.0), (8.8, 183.0), (4.8, 184.4)], 2.0, 2.8, 0.3, AMB, 0.15)      # an amber lamp in a grey frame
    on([(5.4, 199.6), (6.2, 199.6), (9.8, 207.4), (9.0, 207.8)], 2.0, 2.45, 0.1, ORANGE, 0.1)
    on([(3.0, 213.0), (9.0, 210.6), (13.0, 213.4), (13.0, 224.0), (3.0, 226.0)], 0.0, 2.5, 0.8, GREY_L); on([(4.8, 214.8), (8.8, 213.2), (11.2, 215.0), (11.2, 222.2), (4.8, 223.6)], 2.0, 2.95, 0.4, AMB, 0.2)      # the rear corner: an amber lamp in a grey frame
    D[D_n:] = [(q.transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0]]), c) for q, c in D[D_n:]]
    def narrow(v):                                                                             # the bed's side runs in towards the cab (truck), over flares that keep their width: on the robot the leg narrows to the ankle
        v = np.array(v, float); v[:, 0] -= 7.5 * np.clip((236.0 - v[:, 1]) / 91.0, 0.0, 1.05) * np.clip((v[:, 0] - 31.5) / 14.8, 0.0, 1.1); return v
    D = [(q.warp_batch(narrow) if (n_ == 0 or n_ in side_ or n_ >= D_n) else q, c) for n_, (q, c) in enumerate(D)]
    # ---- hollows and magnets
    mags = [(204.0, 45.0), (200.0, 28.0)]                                                       # truck: the leg halves snap together
    pockets = union([cyl((0.3 + MAG_D / 2 - 0.5, y, z), 'x', MAG_R, MAG_D + 1.0, 48) for y, z in mags])
    hollow = box(*THIGH_SLEEVE) + box(*SLEEVE_EXT) + union([M.sphere(0.95, 20).translate([26.5, y, THIGH_SLEEVE[5]]) for y in (KB_BUMP_Y, KB_BUMP_Y - THIGH_SLIDE)])
    foot_ = box(-1.0, 31.0 + SC, FOOT_CUT - SC, 260.0, -5.0, 80.0) + (ankle_cuff(SC, True) ^ box(-1.0, 40.0, 200.0, 230.0, 15.4, 40.0))
    rake = hull([(x, y, z) for x in (30.0, 60.0) for y, z in ((130.0, 80.0), (146.8, 80.0), (146.8, 58.0), (156.0, 38.0), (156.0, 20.0), (130.0, 20.0))])                              # the bed side's front edge leans: on the robot the ankle joint shows behind it
    core_z, pod_z = shin_zone(), pod_zone() - pod_front() - rake - box(29.0, 31.3, FOOT_CUT - SC, 260.0, -5.0, 90.0); c0 = pod_socket()
    shin = [(q - pockets - hollow - foot_, c) for q, c in P]
    shin = inner_side([(q ^ core_z, c) for q, c in soft(keep(shin))], pockets + hollow); shin = keep([(q - peg_holes(), c) for q, c in shin]) + pod_boss()
    pod = [(q ^ pod_z, c) for q, c in soft(D)]; pod = keep([(q - c0, c) for q, c in pod]) + pod_pegs()
    shin += [(cyl((0.4 + MAG_D / 2, y, z), 'x', 3.0, MAG_D - 0.2, 48), GREEN) for y, z in mags]      # the magnets, pressed in after printing, their faces painted green
    return shin, pod

# ---- the wheel pod: the outer part of each shin (both rear wheels, their arches and the green side armour)
POD_AT = (189.0, 42.2)                                     # its pivot (Y, Z), along X, between the wheels and just above them
POD_OUT = 3.0                                              # it pulls out this far, turns 180 degrees and presses back in
POD_X = (30.1, 30.4)                                       # the seam: outer face of the shin's core, inner face of the pod
POD_PEG = ((205.0, 25.0), (173.0, 59.4))                   # its two pegs (Y, Z): half a turn apart round the pivot, so they fit the same two holes both ways
POD_BOSS = (31.5, 3.3, 4.4, 1.5)                           # the shin's boss: its flange's face X; radii of the neck and the captive head; the head's thickness

def shin_zone():
    return box(-1.0, POD_X[0], 100.0, 260.0, -5.0, 90.0) + box(-1.0, 32.7, 100.0, 222.0, -5.0, 14.2)

def pod_zone():
    return box(POD_X[1], 70.0, 100.0, 260.0, 14.45, 90.0)

def pod_front():
    """Cut from the pod's front end (truck): the rear body's front corners are swept back in plan. On the robot this is the leg's outer edge, drawn in
    towards the ankle, and the room the boot's side needs when the foot rolls."""
    return union([hull([(x, y, z) for x, y in q for z in (-5.0, 90.0)]) for q in (((29.0, 130.0), (29.0, 144.6), (35.0, 145.2), (35.0, 130.0)), ((34.9, 130.0), (34.9, 145.2), (48.6, 154.0), (60.0, 154.0), (60.0, 130.0)))])

def pod_plate():
    """The pod's inner plate, behind the tyres: it joins the axles to the armour above them."""
    y1, y2 = AXLES[1:]
    pl = hull([(x, y, z) for x in (POD_X[1], 32.6) for y, z in ((159.0, 45.0), (159.0, 25.0), (166.0, 14.5), (178.0, 14.5), (186.0, 21.0), (186.0, 45.0))]) + \
        hull([(x, y, z) for x in (POD_X[1], 32.6) for y, z in ((186.0, 45.0), (186.0, 21.0), (201.0, 21.0), (209.0, 14.5), (218.0, 14.5), (221.6, 19.0), (221.6, 45.0))])
    return pl

def pod_boss():
    """Fused to the shin's core: a flange, a neck and the captive head the pod turns on, with two click bumps on the head."""
    y, z = POD_AT; xf, rn, rh, th = POD_BOSS; x0 = xf + 0.3 + 2.4 + 0.3 + POD_OUT
    return [(cyl(((29.0 + xf) / 2, y, z), 'x', 8.6, xf - 29.0, 72), GREY_D), (cyl(((xf - 0.5 + x0 + 0.5) / 2, y, z), 'x', rn, x0 + 1.0 - xf, 48), SILVER), (cyl((x0 + th / 2, y, z), 'x', rh, th, 64), SILVER)] + \
        [(M.sphere(0.6, 16).translate([x0 + th / 2, y + s * (rh - 0.1), z]), SILVER) for s in (1, -1)]

def pod_socket():
    """Cut from the pod: the recess for the flange, the neck's bore, the head's room, and its clicks (home and pulled out)."""
    y, z = POD_AT; xf, rn, rh, th = POD_BOSS; xa = xf + 0.3 + 2.4; x0 = xa + 0.3 + POD_OUT
    return cyl(((29.0 + xf + 0.3) / 2, y, z), 'x', 8.6 + SC, xf + 0.3 - 29.0, 72) + cyl((xf + 1.5, y, z), 'x', rn + SC, 4.0, 48) + cyl(((xa + x0 + th + 0.3) / 2, y, z), 'x', rh + SC, x0 + th + 0.3 - xa, 64) + \
        union([M.sphere(0.8, 20).translate([x0 + th / 2 - d, y + s * (rh - 0.1), z]) for d in (0.0, POD_OUT) for s in (1, -1)])

def pod_pegs():
    out = []
    for y, z in POD_PEG:
        out.append((union([cyl((30.2, y, z), 'x', 1.6, 3.0, 40), hull([(x, y + r * np.cos(t), z + r * np.sin(t)) for x, r in ((28.8, 1.6), (28.0, 0.9)) for t in np.linspace(0, 2 * np.pi, 41)[:-1]])]), GREY_L))
    return out

def peg_holes():
    return union([cyl((29.4, y, z), 'x', 1.6 + 0.25, 3.6, 40) for y, z in POD_PEG])

KNEE_LUG = 6.0                                                 # radius of the knee's two round joint covers
THIGH_SLEEVE = (1.6, 28.3, RB_Y0 - 1.0, 192.3, 16.7, 54.3)     # the hollow in the shin (0.3 mm clearance round the thigh stack)
SLEEVE_EXT = (3.7, 28.3, 192.0, 219.3, 34.5, 54.3)            # its deeper back half, for the knee block's tail
KB_BUMP_Y = 214.0                                             # the shin-slide detent bump on the knee block (dimples at this Y and THIGH_SLIDE above)
TH_X = (1.9, 28.0); TH_Z = (17.0, 54.0)                       # the thigh stack's cross-section (fits the sleeve with 0.3 mm)

def rot_about(solid, p, axis, deg):
    """Rotate a solid by deg (right-hand rule) about the axis 'x', 'y' or 'z' through point p."""
    r = [deg if axis == a else 0.0 for a in 'xyz']
    return solid.translate([-p[0], -p[1], -p[2]]).rotate(r).translate(list(p))

def radial_box(c, ang, x0, x1, u0, u1, w):
    """Box along X from x0 to x1, from u0 to u1 out from the axis (through c, along X) and w wide, turned to angle `ang`
    (deg, 0 = +Y, towards +Z)."""
    b = box(x0, x1, c[1] + u0, c[1] + u1, c[2] - w / 2, c[2] + w / 2)
    return rot_about(b, (0.0, c[1], c[2]), 'x', ang)

def sector_x(c, r0, r1, a0, a1, x0, x1, n=6):
    """Annular sector prism along X (convex hull: fine for a narrow arc): radii r0..r1, angles a0..a1 (0 = +Y towards +Z)."""
    pts = []
    for a in np.linspace(np.radians(a0), np.radians(a1), n):
        for r in (r0, r1):
            for x in (x0, x1):
                pts.append((x, c[1] + r * np.cos(a), c[2] + r * np.sin(a)))
    return hull(pts)

def grooves_on(c, axis, r_c, angles, length, plane):
    """Axial grooves (radius GROOVE_R) round a knuckle along `axis` centred at c, at `angles` (deg) measured in `plane`
    (the two other axes, first = 0 deg): the teeth a pawl clicks into."""
    out = []
    i, j = ['xyz'.index(a) for a in plane]
    for a in angles:
        q = list(c); q[i] += r_c * np.cos(np.radians(a)); q[j] += r_c * np.sin(np.radians(a))
        out.append(cyl(tuple(q), axis, GROOVE_R, length, 24))
    return union(out)

def dimple_ring(pts):
    return union([M.sphere(0.95, 20).translate(list(q)) for q in pts])

def hip_yoke():
    """Side A hip yoke: the toothed hip knuckle on the waist's pin (r 6, teeth every 15 deg for the pawl), a neck and a
    plate over the top of the thigh stack, and the silver twist post under the plate's middle. In truck mode the plate
    sits in the top of the shin's hollow; in robot mode it is the hip block the thigh twists under."""
    P = []
    c = (12.0, HIP[0], HIP[1])
    kn = cyl(c, 'x', RATCHET_R, 12.0, 96) - cyl(c, 'x', PIN_R + PIN_C, 14.0, 64)
    kn = kn - grooves_on(c, 'x', GROOVE_C, [180 - t for t in HIP_CLICKS], 13.0, 'yz')
    kn = union([kn] + [sector_x(c, 4.9, 6.08, b - 10.0, b + 10.0, 17.9, 19.4, 9) for b in HIP_TEETH])   # stance dogs: lock the hip when the leg slides out
    kn = kn - cyl(c, 'x', PIN_R + PIN_C, 30.0, 64)
    P.append((kn, GREY))
    P.append((M.sphere(0.55, 16).translate([18.0, HIP[0], HIP[1] + HIP_DET]), GREY_D))          # stance detent bump
    y0, y1 = PLATE_Y
    plate = union([box(6.0, 18.0, HIP[0], y1, HIP[1] - 3.5, HIP[1] + 3.5), rnd(hull(thigh_ring(y0, 5.4, 24.6, 23.0, 49.0, 5.0, 5.0) + thigh_ring(y1, 4.2, 25.8, 21.4, 50.4, 5.4, 5.4)), 0.4)])
    plate = plate - cyl(c, 'x', PIN_R + PIN_C, 14.0, 64)
    P.append((plate, DARK))
    tx, tz = TWIST_AX
    P.append((union([cyl((tx, 147.15, tz), 'y', 3.0, 4.3, 48), cyl((tx, 148.55, tz), 'y', 5.5, 1.6, 64)]), SILVER))   # twist post and head
    P.append((union([cyl((tx, 145.95, tz - 8.0), 'y', 0.8, 1.9, 20), box(tx - 0.8, tx + 0.8, y1 - 0.4, y1, tz - 8.8, tz - 7.2)]), GREY_D))   # twist stop peg
    P.append((union([M.sphere(0.55, 16).translate([tx, y1 - 0.15, tz + FACE_DET['twist']]),
                     box(tx - 0.6, tx + 0.6, y1 - 0.5, y1 - 0.1, tz + FACE_DET['twist'] - 0.6, tz + FACE_DET['twist'] + 0.6)]), GREY_D))   # twist detent bump
    return P

def hull_cut(xe, sx):
    """Wedge that chamfers the carrier's lower side edge from (xe, 152) to (xe - 6 sx, 161)."""
    pts = [(xe, 152.0), (xe - 6.0 * sx, 161.5), (xe + 3.0 * sx, 161.5), (xe + 3.0 * sx, 152.0)]
    return hull([(x, y, z) for x, y in pts for z in (TH_Z[0] - 1.0, TH_Z[1] + 1.0)])

def thigh_carrier():
    """Side A twist carrier: turns under the yoke plate on the twist post (head captured inside it), clicking every
    15 deg (bump on the plate, ring of dimples on the carrier's top), stopped at +-30 deg by a peg in an arc groove.
    Its concave bottom rocks on the thigh's domed top, and its tongue carries the abduction pin's bore."""
    tx, tz = TWIST_AX; ax, ay = ABD_PIV
    body = thigh_shape() ^ box(0.0, 30.0, CARRIER_Y0, 160.9, 0.0, 80.0)
    body = body - cyl((ax, ay, 35.5), 'z', ABD_R + SC, 60.0, 160)                                 # concave rocker
    kn = cyl((12.0, HIP[0], HIP[1]), 'x', RATCHET_R + 0.4, 13.0, 96)
    body = body - union([rot_about(kn, (tx, 0.0, tz), 'y', a) for a in range(-33, 34, 3)])       # clear of the hip knuckle while twisting
    body = body - hull_cut(TH_X[1], +1) - hull_cut(TH_X[0], -1)
    body = body - cyl((tx, 146.65, tz), 'y', 3.0 + 0.35, 3.0, 48) - cyl((tx, 148.55, tz), 'y', 5.5 + 0.4, 2.3, 64)   # post bore, head cavity
    body = body - dimple_ring([(tx + FACE_DET['twist'] * np.sin(np.radians(b)), CARRIER_Y0, tz + FACE_DET['twist'] * np.cos(np.radians(b)))
                               for b in (-30, -15, 0, 15, 30)])
    body = body - union([cyl((tx - 8.0 * np.sin(np.radians(g)), 146.55, tz - 8.0 * np.cos(np.radians(g))), 'y', 1.15, 1.5, 20)
                         for g in range(-30, 31, 3)])                                                 # stop groove (+-30 deg)
    tongue = union([box(10.0, 20.0, 150.0, ay, 31.5, 39.5), cyl((ax, ay, 35.5), 'z', 4.5, 8.0, 48)])
    body = union([body, tongue]) - cyl((ax, ay, 35.5), 'z', 2.0 + 0.35, 12.0, 32)
    body = grooves(body, [slot((TH_X[0], 151.0, TH_Z[0]), (TH_X[1], 151.0, TH_Z[0]), (0, 0, -1), 0.4, 0.4),
                          slot((TH_X[1], 151.0, TH_Z[0]), (TH_X[1], 151.0, TH_Z[1]), (1, 0, 0), 0.4, 0.4)])
    P = [(body, GREY_L),
         (union([M.sphere(0.55, 16).translate([ax, ay - FACE_DET['abd'], 39.35]), box(ax - 0.6, ax + 0.6, ay - FACE_DET['abd'] - 0.6, ay - FACE_DET['abd'] + 0.6, 39.0, 39.4)]), GREY_D)]   # abduction detent bump
    return P

def thigh_ring(y, xa, xb, za, zb, cf, cb):
    """Points of the thigh's outline at Y = y: a box with its front (low Z) and back edges rounded off in two facets each."""
    out = []
    for x, s in ((xa, 1), (xb, -1)):
        for z, u, c in ((za, 1, cf), (zb, -1, cb)):
            out += [(x + s * c, y, z), (x + s * 0.3 * c, y, z + u * 0.3 * c), (x, y, z + u * c)]
    return out

TH_TOP, TH_BOT = (*TH_X, *TH_Z, 6.4, 6.0), (6.0, 23.9, 22.4, 54.0, 5.0, 4.4)          # the thigh's outline where it is widest (Y 145 to 164) and at the knee
TH_FRONT = lambda y: TH_TOP[2] + max(0.0, y - 164.0) * (TH_BOT[2] - TH_TOP[2]) / 23.0           # Z of its front face at this Y

def thigh_shape():
    """The thigh's outer shape: full at the hip, rounded in facets, tapering to the knee on both sides and in front; behind, it is cut away over the
    round knee joint. All of it lies inside the shin's hollow (truck)."""
    q = hull(thigh_ring(145.8, 4.0, 26.0, 21.2, 50.6, 5.4, 5.4) + thigh_ring(151.0, 2.5, 27.4, 18.2, 53.2, 6.2, 5.8) + thigh_ring(158.0, *TH_TOP) + thigh_ring(164.0, *TH_TOP) + thigh_ring(KNEE_AX[0], *TH_BOT))      # its top is domed, so the hip's cap runs on into it
    return q - hull([(x, y, z) for x in (-1.0, 31.0) for y, z in ((172.0, 54.3), (181.4, 41.6), (190.0, 41.6), (190.0, 60.0), (172.0, 60.0))])

def thigh_body():
    """Side A thigh: slim, light grey, rounded in facets, between the carrier and the knee. Domed top (rocks under the carrier for the abduction hinge: silver pin along
    Z through the carrier's tongue, which turns in a fan-shaped slot, clicks at 0, 15 and 30 deg); the dark, toothed knee knuckle at the back of its bottom
    face (the knee pawl clicks into it every 15 deg)."""
    ax, ay = ABD_PIV; ky, kz = KNEE_AX; z0, z1 = TH_Z; zm = 35.5; f = TH_FRONT
    blk = thigh_shape() ^ box(0.0, 30.0, 150.0, ky, 0.0, 80.0)
    blk = blk ^ union([cyl((ax, ay, 35.5), 'z', ABD_R, 60.0, 160), box(-10.0, 50.0, ay, 300.0, 0.0, 80.0)])   # domed top
    tong = union([box(10.0 - SC, 20.0 + SC, 147.0, ay, 31.5 - SC, 39.5 + SC), cyl((ax, ay, 35.5), 'z', 4.5 + SC, 8.6, 48)])
    fan = union([rot_about(tong, (ax, ay, 35.5), 'z', a) for a in range(-3, 34, 3)])          # fan slot for the tongue
    blk = blk - fan - dimple_ring([(ax + FACE_DET['abd'] * np.sin(np.radians(g)), ay - FACE_DET['abd'] * np.cos(np.radians(g)), 39.5 + SC) for g in (0, 15, 30)])
    # panel lines: a long one down the front that steps sideways round a small dark notch, one round the thigh above the knee, two down the outer side, a plate behind
    fr = lambda x0, y0_, x1, y1_: slot((x0, y0_, f(y0_)), (x1, y1_, f(y1_)), (0, 0, -1), 0.55, 0.6)
    lines = [fr(17.6, 153.0, 17.6, 164.0), fr(17.6, 164.0, 17.6, 168.6), fr(17.6, 168.6, 13.4, 172.6), fr(13.4, 172.6, 13.4, 181.6), fr(8.0, 181.6, 22.0, 181.6)]
    e = lambda y: TH_X[1] - max(0.0, y - 164.0) * (TH_X[1] - TH_BOT[1]) / 23.0; g = lambda y: TH_X[0] + max(0.0, y - 164.0) * (TH_BOT[0] - TH_X[0]) / 23.0
    for h_, n in ((e, 1), (g, -1)):
        lines += [slot((h_(a), a, za), (h_(b), b, zb), (n, 0, 0), 0.55, 0.6) for a, za, b, zb in ((156.0, 40.6, 164.0, 40.6), (164.0, 40.6, 171.0, 33.6), (171.0, 33.6, 185.0, 33.6), (171.0, 33.6, 171.0, 25.4))]
    lines += [slot((x0, y0_, z1), (x1, y1_, z1), (0, 0, 1), 0.55, 0.6) for x0, y0_, x1, y1_ in ((8.6, 156.0, 8.6, 166.4), (8.6, 166.4, 21.4, 166.4), (21.4, 156.0, 21.4, 166.4))]
    bk = lambda y: 54.3 - (y - 172.0) * 12.7 / 9.4; lines += [slot((8.6, y, bk(y)), (21.4, y, bk(y)), (0, 0.8, 0.6), 0.55, 0.6) for y in (175.4, 177.4)]
    blk = grooves(blk, lines)
    notch = hull([(x, y, z) for x, y in ((9.2, 162.2), (12.4, 162.2), (12.4, 166.4), (10.4, 166.4), (9.2, 165.0)) for z in (z0 - 1.0, z0 + 1.3)])
    side = [hull([(h_(168.0) + n * d, y, z) for d in (-1.5, 2.0) for y, z in ((167.4, 43.4), (170.2, 43.4), (170.2, 47.0), (167.4, 47.0))]) for h_, n in ((e, 1),)]
    blk = blk - notch - union(side)
    # knee knuckle: toothed, at the back of the bottom face, between the knee block's lugs
    kc = (14.95, ky, kz)
    neck = hull([(x, y, z) for x in (6.4, 23.5) for y, z in ((179.6, 44.0), (ky, 42.2), (ky, 47.6), (182.4, 47.6), (179.6, 45.0))]) ^ box(0.0, 30.0, 170.0, ky, 0.0, 80.0)
    kn = union([neck, cyl(kc, 'x', RATCHET_R, 20.3, 96)])
    cuts = cyl(kc, 'x', 2.0 + 0.35, 30.0, 40) + grooves_on(kc, 'x', GROOVE_C, list(range(0, 91, 15)), 20.3, 'yz') + union([radial_box(kc, KEY_ANG + a, KEY_TOOTH_X[0] - 0.3, 26.0, 4.85, 6.6, 1.7) for a in KNEE_LOCKS])   # bore, teeth, knee lock slots
    lug = union([cyl(((xa + xb) / 2, ky, kz), 'x', KNEE_LUG + 0.4, xb - xa, 64) for xa, xb in ((1.5, 4.8), (25.1, 28.4))])                        # room for the lugs
    P = [(blk - kn - cuts - lug, GREY_L), (kn - cuts - lug, DARK), (notch.translate([0, 0, 0.9]) ^ box(8.0, 14.0, 160.0, 170.0, z0 + 0.6, z0 + 1.7), BLACK),
         (rbox(TH_X[1] - 2.8, TH_X[1] - 1.8, 167.2, 170.4, 43.2, 47.2, 0.2) - fan, DARK),
         (cyl((ax, ay, 35.5), 'z', 2.0, 11.0, 32), SILVER)]                                            # abduction pin (fused to the slot walls)
    return P

def knee_block():
    """Side A knee block: hangs on the knee pin (silver, fused to its two grey lugs) at the back of the thigh's bottom; its
    body and back tail slide in the shin's hollow (the shin-slide detent bump is on its back). The knee bends back
    0..90 deg; at 0 the thigh's bottom face rests on it (no hyperextension)."""
    ky, kz = KNEE_AX
    kb = union([rbox(TH_X[0], TH_X[1], ky + 0.3, 192.0, 36.0, TH_Z[1], 0.8), rnd(hull(thigh_ring(ky + 0.3, 5.0, 24.9, 21.6, 40.0, 5.0, 0.5) + thigh_ring(192.0, 5.8, 24.1, 22.6, 40.0, 5.0, 0.5)), 0.5), rbox(4.0, 28.0, 191.0, 219.0, 34.8, 54.0, 0.6)])
    kb = kb - cyl((15.0, ky, kz), 'x', RATCHET_R + 0.4, 27.0, 96) - box(1.5, 28.5, ky - 1.0, ky + 6.4, kz, 56.0)
    kb = kb - box(12.0, 18.0, ky + 5.9, ky + 8.15, kz - 11.6, kz + 1.0)                                # slot for the knee pawl
    kb = kb - key_channel()
    kb = grooves(kb, [slot((5.0, y, TH_Z[1]), (25.0, y, TH_Z[1]), (0, 0, 1), 0.6, 0.5) for y in (ky + 4.0, ky + 6.5, ky + 9.0)])
    P = [(kb, DARK)]
    for xa, xb in ((1.9, 4.5), (25.4, 28.0)):
        lug = union([cyl(((xa + xb) / 2, ky, kz), 'x', KNEE_LUG, xb - xa, 72), box(xa, xb, ky + 0.3, 192.0, kz - 6.5, kz - 0.4)]) - key_channel(); xf, sg = (xa, 1) if xa < 15.0 else (xb, -1)
        lug = lug - (cyl((xf, ky, kz), 'x', 4.9, 1.2, 64) - cyl((xf, ky, kz), 'x', 4.2, 2.0, 64))                          # the round joint cover: a rim, a groove, a hub
        P.append((lug - box(0.0, 30.0, 192.0, 200.0, 30.0, 60.0), GREY_D)); P.append((cyl((xf + sg * 0.5, ky, kz), 'x', 2.6, 0.9, 48) - cyl((xf, ky, kz), 'x', 1.3, 0.8, 32), GREY))
    P.append((cyl((15.0, ky, kz), 'x', 2.0, 25.6, 40), SILVER))                                         # knee pin
    P.append((union([M.sphere(0.55, 16).translate([26.5, KB_BUMP_Y, TH_Z[1] - 0.15]), box(25.9, 27.1, KB_BUMP_Y - 0.6, KB_BUMP_Y + 0.6, TH_Z[1] - 0.5, TH_Z[1] - 0.1)]), GREY_D))
    return P

def key_channel():
    """The knee block's channel for the lock key (bar and tooth, 0.3 mm clearance, through both side faces) and its two
    detent dimples (locked / unlocked)."""
    ky, kz = KNEE_AX; c = (0.0, ky, kz)
    ch = union([radial_box(c, KEY_ANG, 1.0, 29.0, 6.1, 8.9, 3.0),
                radial_box(c, KEY_ANG, KEY_TOOTH_X[0] - 0.3, KEY_TOOTH_X[1] + KEY_TRAVEL + 0.3, 4.85, 6.8, 1.7),
                radial_box(c, KEY_ANG, TH_X[1] - 1.7, TH_X[1] + 1.0, 5.7, 9.9, 4.0)])               # pocket for the button
    a = np.radians(KEY_ANG)
    dims = union([M.sphere(0.95, 20).translate([x, ky + 8.9 * np.cos(a), kz + 8.9 * np.sin(a)]) for x in (18.6, 18.6 + KEY_TRAVEL)])
    return union([ch, dims])

def knee_key():
    """Side A knee lock key: a yellow bar through the knee block (flush with both side faces when locked) whose tooth sits
    in one of four deep slots in the thigh's knee knuckle (knee at 0, 30, 60 or 90 deg). Push its inner end (inside of the
    leg) to unlock: it pops 7 mm out of the outer face and the knee moves on its 15 deg clicks; push the stud back flush to
    lock. A detent bump holds it in either position."""
    ky, kz = KNEE_AX; c = (0.0, ky, kz)
    bar = radial_box(c, KEY_ANG, TH_X[0], TH_X[1] - 1.2, 6.4, 8.6, 2.4)
    tooth = radial_box(c, KEY_ANG, KEY_TOOTH_X[0], KEY_TOOTH_X[1], 5.15, 6.5, 1.1)
    head = rnd(radial_box(c, KEY_ANG, TH_X[1] - 1.4, TH_X[1], 6.0, 9.6, 3.4), 0.4)                 # 3.6 x 3.4 mm button, flush when locked
    a = np.radians(KEY_ANG)
    bump = M.sphere(0.55, 16).translate([18.6, ky + 8.45 * np.cos(a), kz + 8.45 * np.sin(a)])
    ribs = union([radial_box(c, KEY_ANG, TH_X[1] - 0.2, TH_X[1] + 0.0, 6.6 + 1.0 * i, 7.0 + 1.0 * i, 2.6) for i in range(3)])
    return [(union([bar, tooth, head]) - ribs, YEL), (bump, YEL)]

def knee_pawl():
    """Side A knee pawl, fused to the knee block at its root: a spring finger under the knee knuckle; its tooth drops into
    the knuckle's grooves every 15 deg of knee bend."""
    ky, kz = KNEE_AX
    f = box(12.4, 17.6, ky + 6.35, ky + 7.75, kz - 12.0, kz + 0.4)
    t = cyl((15.0, ky + TOOTH_C, kz), 'x', TOOTH_R, 5.2, 24)
    return [(f + t, GREY_D)]

def rear_wheel(k):
    return wheel_on_axle(AXLES[k], RWX, RWW)

F_TOP, F_LIP, F_SOLE = 222.4, 228.4, RB_Y1 + 8.0           # Y of the boot's top, of the seam between instep and toe, and of its sole (the truck's rear face)
F_SLOPE = (14.9, 0.47)                                     # the instep falls from F_TOP at this Z towards the toe, by this much per mm
CH_AX = (31.3, 236.5)                                      # the boot's outer side (the truck's tail corner with the mud flap) hinges here (X, Y), along Z
CH_X = 44.1                                                # its outer edge in the truck: the boot's height at the side
CH_Z = (34.0, 52.4)                                        # its hinge runs from here to here (Z)

def zy(x0, x1, pts, k=0.0, x0b=None, x1b=None):
    """Prism along X of the outline pts [(Z, Y)]; x0b, x1b: its ends at the outline's first two points (a taper)."""
    a = [(x, y, z) for i, (z, y) in enumerate(pts) for x in ((x0b if x0b is not None and i < 2 else x0), (x1b if x1b is not None and i < 2 else x1))]
    return rhull(a, k) if k else hull(a)

def on_slope(x0, x1, z0, z1, y0, m, h, t=2.0, k=0.35, c=0.7, x0b=None, x1b=None):
    """A plate lying on a slope of the boot: the slope passes (z1, y0) and falls m per mm towards the toe (low Z); the plate runs from z0 to z1,
    stands h proud of it, with bevelled edges c. x0b, x1b: its edges at the toe end."""
    n = np.array([-1.0, -1.0 / 1.0]); L = np.hypot(1.0, m); n = np.array([-m, -1.0]) / L                       # outward: up (-Y) and forward (-Z)
    x0b = x0 if x0b is None else x0b; x1b = x1 if x1b is None else x1b
    f = lambda z: y0 + (z1 - z) * m; out = []
    for d, e in ((-t, 0.0), (0.0, 0.0), (h, c)):
        for z, (xa, xb), s in ((z0, (x0b, x1b), 1), (z1, (x0, x1), -1)):
            zz = z + s * e; out += [(x, f(zz) + n[1] * d, zz + n[0] * d) for x in (xa + e, xb - e)]
    return rhull(out, k)

def apart(P, under=(GREEN, DARK, GREEN_D)):
    """Where a dark or green base and the plates on it are cut by the same cutter, only the plate keeps the cut face (no two colours in one place)."""
    out = []
    for i, (q, c) in enumerate(P):
        if c in under:
            b = np.array(q.bounding_box()); top = [r for r, d in P[i + 1:] if d not in under and (np.array(r.bounding_box())[:3] < b[3:]).all() and (np.array(r.bounding_box())[3:] > b[:3]).all()]
            if top: q = q - union(top)
        out.append((q, c))
    return keep(out)

def foot():
    """Side A boot, in the truck the tail of the rear body: its body (on the ankle), the toe, the heel and the outer side."""
    F, T, H, C = [], [], [], []
    y1 = F_SOLE - 3.0                                                                         # the tail panel's face
    z0, m_ = F_SLOPE; top, lip = F_TOP, F_LIP
    # ---- the body: green sides on a dark floor, the instep's slope in front, the tail panel (its sole) below
    F.append((rbox(0.4, 31.0, top, 231.2, z0 - 0.1, 52.8, 0.9) , GREEN))
    F.append((box(0.6, 30.8, 230.6, F_SOLE - 6.3, z0 - 0.1, 52.8), DARK))
    F.append((rbox(27.8, 31.0, F_SOLE - 7.0, F_SOLE - 0.2, 24.4, 52.8, 0.6), DARK))           # the sole's outer edge
    F.append((zy(0.8, 31.0, [(3.2, 228.1), (3.2, lip), (z0 + 0.4, lip), (z0 + 0.4, top + 0.3)], 0.12, 3.4, 29.6), GREEN))
    F += [(on_slope(a, b, 3.1, z0 + 0.6, top, m_, 0.9, x0b=c_, x1b=d_), GREY_L) for a, b, c_, d_ in ((1.4, 8.6, 3.0, 9.6), (22.4, 30.2, 21.0, 28.8))]          # light grey plates left and right of the tongue
    F.append((on_slope(9.9, 20.7, 3.1, 7.4, top + (z0 - 7.4) * m_, m_, 0.5), ORANGE))
    for xa, xb, xs in ((1.2, 7.4, -1), (23.2, 30.0, 1)):                                      # the instep's shoulders beside the ankle
        F.append((rhull([(x, y, z) for x in (xa, xb) for y, z in ((top - 0.4, 17.4), (top + 1.0, 14.6), (top + 1.0, 31.0), (top - 0.4, 30.2))], 0.3), GREY_L))
        F.append((rhull([(x, y, z) for x in (xa, xb) for y, z in ((top - 0.4, 32.2), (top + 1.0, 31.6), (top + 1.0, 47.0), (top - 0.4, 46.2))], 0.3), GREY_D))
    F = [(q ^ (box(-1.0, 60.0, 0.0, lip, -9.0, z0 + 0.2) + box(-1.0, 60.0, 0.0, 300.0, z0 - 0.2, 90.0)), c) for q, c in F]
    panel = rbox(0.4, 31.0, F_SOLE - 6.5, y1, 24.4, 52.9, 0.6)
    F.append((grooves(panel, [slot((0.3, y1, 33.8), (31.0, y1, 33.8), (0, 1, 0), 0.5, 0.5)]), DARK))
    F.append((rbox(1.6, 28.4, y1 - 0.5, y1 + 0.9, 25.6, 52.4, 0.4), GREEN))                   # the truck's green tail face on it (the robot stands on it)
    F.append((cut(rbox(0.4, 15.0, y1 - 0.4, y1 + 1.0, 35.5, 52.6, 0.6), box(0.0, 13.4, y1 + 0.4, y1 + 2.0, 37.0, 51.0)), BLACK))   # centre recess
    for z in (38.4, 42.8, 47.2):                                                              # light bar
        F.append((rhull([(x, y, zz) for x in (0.4, 12.4) for y in (y1, y1 + 0.9) for zz in (z, z + 2.6)] +
                        [(x, y1 + 1.3, zz) for x in (0.4, 11.8) for zz in (z + 0.5, z + 2.1)], 0.3), YEL))
        F.append((rbox(0.4, 10.6, y1 + 1.0, y1 + 1.6, z + 0.85, z + 1.75, 0.25), LAMP_W))
    F.append((rnd(py(y1 - 0.5, y1 + 3.0, [(16.0, 38.4), (27.6, 38.4), (27.6, 52.6), (16.0, 52.6)], k=1.3), 0.8), GREEN))           # raised green block
    F.append((grooves(rbox(18.2, 25.4, y1 + 2.3, y1 + 2.95, 41.0, 50.4, 0.3), [slot((18.2, y1 + 3.5, 45.7), (25.4, y1 + 3.5, 45.7), (0, 1, 0), 0.35, 0.35)]), GREEN_D))
    F.append((bolts('y', y1 + 2.4, [(17.2, 39.8), (26.4, 39.8), (17.2, 51.2), (26.4, 51.2)], r=0.4, h=0.6), GREY_D))
    F.append((rnd(py(y1 - 0.5, y1 + 2.4, [(19.4, 32.0), (22.4, 28.0), (30.9, 28.0), (30.9, 36.4), (22.4, 36.4)], k=0.6), 0.5), BLACK))                       # the tail lamp's bezel
    F.append((rnd(hull([(x, y, z) for x, z in ((21.8, 32.1), (23.8, 29.5), (30.4, 29.5), (30.4, 34.9), (23.8, 34.9)) for y in (y1 + 2.0, y1 + 2.7)]), 0.3), LAMP_R))
    F.append((rbox(24.6, 30.0, y1 + 2.3, y1 + 2.8, 31.5, 32.8, 0.25), LAMP_RW))
    F.append((rbox(0.4, 18.6, y1 - 0.5, y1 + 0.8, 24.4, 34.6, 0.4), BLACK))                  # lower frame
    F = lifted(F, 15.0, 3.0)
    # ---- the toe: a drawer under the instep; orange stripe between light grey plates, dark sole; in the truck the bumper
    sole = hull([(x, y, z) for y in (236.0, F_SOLE - 0.1) for x, z in ((4.0, 3.2), (26.6, 3.2), (31.1, 8.8), (31.1, 23.9), (0.6, 23.9), (0.6, 7.0))])
    T.append((grooves(rnd(sole, 0.7), [slot((0.0, F_SOLE, 12.0), (32.0, F_SOLE, 12.0), (0, 1, 0), 0.6, 0.6), slot((10.2, 239.0, 3.0), (10.2, 236.2, 3.0), (0, 0, -1), 0.5, 0.8), slot((20.6, 239.0, 3.0), (20.6, 236.2, 3.0), (0, 0, -1), 0.5, 0.8)]), DARK))
    tl, tm = lip + 0.4, 0.5; zt = 14.4
    T.append((zy(0.8, 31.0, [(3.5, 234.6), (3.5, 236.3), (zt, 236.3), (zt, tl)], 0.4, 4.4, 27.0), GREEN))
    T += [(box(xa, xb, tl, 236.2, zt - 1.0, 26.6), GREEN) for xa, xb in ((0.8, 2.9), (28.5, 31.0))]                                                                  # rails either side: they fill the boot's flanks behind the toe
    T += [(on_slope(a, b, 3.4, zt, tl + 0.35, tm, 0.75, x0b=c_, x1b=d_), GREY_L) for a, b, c_, d_ in ((1.6, 9.6, 5.4, 10.0), (21.0, 30.2, 20.6, 26.6))]
    T.append((on_slope(10.2, 20.4, 3.3, zt, tl + 0.35, tm, 1.0), ORANGE))
    T.append((rhull([(x, y, z) for x in (10.2, 20.4) for y, z in ((234.0, 3.2), (238.8, 3.0), (238.8, 5.0), (234.0, 5.0))], 0.4), ORANGE))      # the stripe turns down over the toe's edge
    T = [(q ^ (box(-1.0, 60.0, tl, 300.0, 0.0, zt) + box(-1.0, 60.0, F_SOLE - 6.2, 300.0, 0.0, 30.0) + box(-1.0, 2.9, tl, 300.0, 0.0, 30.0) + box(28.5, 60.0, tl, 300.0, 0.0, 30.0)), c) for q, c in T]
    T = lifted(T, 15.0, 3.0)
    x0, x1, ya, yb, za, zb = TOE_TONGUE
    T.append((rbox(x0, x1, ya, yb, za, zb, 0.5), BLACK)); T.append((M.sphere(0.55, 16).translate([x1 - 0.15, (ya + yb) / 2, zb - 3.0]), GREY_D))
    pocket = box(x0 - SC, x1 + SC, ya - SC, yb + SC, 5.0, zb + SC) + union([M.sphere(0.95, 20).translate([x1 + SC, (ya + yb) / 2, z]) for z in (zb - 3.0, zb - 3.0 - TOE_SLIDE)])
    rails = union([box(xa - 0.4, xb + 0.3, tl - 0.3, 236.6, 0.0, 27.0) for xa, xb in ((0.5, 2.9), (28.5, 33.0))])
    T.append((rbox(0.6, 8.0, F_SOLE - 0.6, F_SOLE + 0.0, 16.0, 21.0, 0.25), SILVER))         # hitch plate
    T += [(rbox(x, x + 8.0, F_SOLE - 0.7, F_SOLE - 0.02, 13.8, 15.4, 0.25), GREY_D) for x in (11.0, 21.6)]   # step plates
    T.append((bolts('y', F_SOLE - 0.6, [(10.0, 22.4), (24.0, 22.4), (30.0, 14.0)], r=0.42, h=0.6), GREY_D))
    # ---- the heel: a block of its own at the back; dark, two lighter corner blocks, a light grey cap over the ankle
    x0, x1, ya, yb, za, zb = HEEL_TONGUE
    H.append((rbox(0.5, 31.0, 226.4, F_SOLE - 0.4, 53.2, 60.2, 0.8), DARK))
    H += [(rhull([(x, y, z) for x in (xa, xb) for y, z in ((227.6, 53.4), (227.6, 59.6), (230.6, 61.4), (F_SOLE - 0.4, 61.4), (F_SOLE - 0.4, 53.4))], 0.7), GREY_D) for xa, xb in ((0.7, 8.4), (22.8, 30.8))]
    H.append((rhull([(x, y, z) for x, e in ((8.8, 1), (22.4, -1)) for y, z in ((top + 0.2, 53.4), (top + 0.2, 57.6), (226.6, 61.0), (229.6, 61.0), (229.6, 53.4))], 0.6), GREY_L))
    H += [(rhull([(x, y, z) for x in (xa, xb) for y, z in ((225.0, 53.4), (225.0, 57.4), (227.6, 59.4), (227.6, 53.4))], 0.5), GREY_L) for xa, xb in ((0.9, 8.2), (23.0, 30.6))]
    H.append((grooves(rbox(9.4, 21.8, 232.0, 240.4, 59.6, 60.8, 0.3), [slot((9.4, 236.2, 60.8), (21.8, 236.2, 60.8), (0, 0, 1), 0.5, 0.5)]), BLACK))
    H.append((rbox(0.5, 13.0, y1 + 1.0, F_SOLE - 0.2, 54.0, 60.0, 0.4), BLACK))              # the vent above the light bar
    H += [(rbox(0.5, 12.0, F_SOLE - 0.7, F_SOLE - 0.05, z, z + 0.8, 0.2), GREY_D) for z in (55.0, 56.8, 58.6)]
    H.append((rbox(x0, x1, ya, yb, za, zb, 0.5), GREEN_D)); H.append((M.sphere(0.55, 16).translate([(x0 + x1) / 2, yb - 0.15, 45.0]), GREY_D))
    core = (4.4, 27.0, 224.2, 233.2, 44.8, 53.6); H.append((rbox(*core, 0.5), DARK))           # its thick neck, telescoping into the body: no hole between body and heel
    hp = box(x0 - SC, x1 + SC, ya - SC, yb + SC, za - SC, 60.0) + union([M.sphere(0.95, 20).translate([(x0 + x1) / 2, yb + SC, z]) for z in (45.0, 45.0 + HEEL_SLIDE)])
    hp = hp + box(core[0] - SC, core[1] + SC, core[2] - SC, core[3] + SC, core[4] - SC, 60.0)
    # ---- the outer side: tail corner and mud flap; it folds up round CH_AX and stands beside the boot
    hx, hy = CH_AX; X = CH_X; a, b = CH_Z
    C.append((rbox(31.6, X, hy, y1 + 0.2, 24.5, 61.0, 0.6), GREEN))
    C.append((rhull([(x, y, z) for y in (y1 - 0.5, y1 + 2.2) for x, z in ((31.7, 38.2), (38.4, 38.2), (38.4, 60.4), (31.7, 60.4))], 0.6), DARK))              # heel side: a dark facet low down ...
    C.append((rhull([(x, y, z) for y, e in ((y1 - 0.5, 0.0), (y1 + 1.6, 0.0), (y1 + 2.4, 0.7)) for x, z in ((38.8 + e, 38.2 + e), (X - 0.2 - e, 40.2 + e), (X - 0.2 - e, 60.6 - e), (38.8 + e, 60.6 - e))], 0.4), GREY_L))    # ... under a light grey band
    C.append((rhull([(x, y, z) for y, e in ((y1 - 0.5, 0.0), (y1 + 1.8, 0.0), (y1 + 2.5, 0.6)) for x, z in ((31.7 + e, 27.4 + e), (40.0 - e, 27.4 + e), (X - 1.4 - e, 31.0), (X - 1.4 - e, 34.4), (40.0 - e, 37.4 - e), (31.7 + e, 37.4 - e))], 0.3), GREY_L))
    C.append((rhull([(x, y, z) for y in (y1 + 1.8, y1 + 2.8) for x, z in ((32.6, 29.4), (39.0, 29.4), (41.2, 32.0), (41.2, 33.4), (39.0, 35.4), (32.6, 35.4))], 0.3), AMB))                            # the lamp's outer half: amber in a grey frame
    C.append((rbox(33.4, 38.4, y1 + 2.5, y1 + 2.99, 31.6, 33.2, 0.2), LAMP_W))
    flap = [(31.8, 25.0), (31.8, 4.6), (33.4, 3.2), (35.6, 3.2), (X, 18.0), (X, 25.0)]
    C.append((rhull([(x, y, z) for x, z in flap for y in (236.7, 239.6)], 0.5), DARK))                                                                             # the mud flap ...
    C.append((rhull([(x, y, z) for y, e in ((239.0, 0.0), (F_SOLE - 0.8, 0.0), (F_SOLE - 0.1, 0.7)) for x, z in ((31.8 + e, 24.0 - e), (31.8 + e, 12.4 + e), (36.6 - e, 12.4 + e), (36.6 - e, 24.0 - e))], 0.3), DARK))        # ... the bumper's end on it: the sole's edge
    C.append((rhull([(x, y, z) for y, e in ((239.0, 0.0), (240.8, 0.0), (241.6, 0.8)) for x, z in ((36.9 + e, 24.0 - e), (36.9 + e, 10.4 + e), (X - 0.7 - e, 19.0 + e), (X - 0.5 - e, 24.0 - e))], 0.3), GREEN))                 # and a faceted green plate
    C.append((rhull([(x, y, z) for y, e in ((239.0, 0.0), (240.2, 0.0), (240.8, 0.6)) for x, z in ((32.6 + e, 11.8 - e), (32.6 + e, 5.4 + e), (34.4, 5.4 + e), (36.4 - e, 8.6), (36.4 - e, 11.8 - e))], 0.3), GREEN_D))
    C = lifted(C, 15.0, 3.0)
    bev_ = hull([(x, y, z) for x, y in ((X + 1.0, y1 - 0.4), (X + 1.0, F_SOLE + 1.0), (X - 2.6, F_SOLE + 1.0)) for z in (-1.0, 70.0)]); C = [(q - bev_, c) for q, c in C]
    seg = [(a, a + 4.4), (a + 4.8, b - 4.8), (b - 4.4, b)]
    F += [(cyl((hx, hy, (za_ + zb_) / 2), 'z', 2.0, zb_ - za_, 40) + box(28.0, hx, hy - 2.0, hy + 1.0, za_, zb_), DARK) for za_, zb_ in (seg[0], seg[2])]
    F.append((cyl((hx, hy, (a + b) / 2), 'z', 1.0, b - a, 24), SILVER))
    za_, zb_ = seg[1]
    kn = (cyl((hx, hy, (za_ + zb_) / 2), 'z', 2.0, zb_ - za_, 40) + box(hx, hx + 2.6, hy, hy + 2.0, za_, zb_)) - cyl((hx, hy, (za_ + zb_) / 2), 'z', 1.0 + 0.35, 30.0, 24); C.append((kn, DARK))
    room = cyl((hx, hy, (za_ + zb_) / 2), 'z', 2.35, zb_ - za_ + 0.7, 40)                       # room for its knuckle in the body, and for the body's knuckles in it
    croom = union([cyl((hx, hy, (p + q) / 2), 'z', 2.35, q - p + 0.7, 40) for p, q in (seg[0], seg[2])]) + cyl((hx, hy, (a + b) / 2), 'z', 1.35, b - a + 0.8, 24)
    n = len(C) - 1; C = [(q - croom if i != n else q, c) for i, (q, c) in enumerate(C)]
    nf = len(F) - 3; F = [(q - room, c) if i < nf else (q, c) for i, (q, c) in enumerate(F)]
    mg = lambda y, z: cyl((0.3 + MAG_D / 2 - 0.5, y, z), 'x', MAG_R, MAG_D + 1.0, 48); mp_ = ((227.6, 47.4), (233.4, 57.2))
    F = [((q - hp - pocket - rails - mg(*mp_[0])) if i < nf else q, c) for i, (q, c) in enumerate(F)]; H = [(q - mg(*mp_[1]), c) for q, c in H]
    for L, (y, z), c in ((F, mp_[0], GREEN), (H, mp_[1], DARK)): L.append((cyl((0.4 + MAG_D / 2, y, z), 'x', 3.0, MAG_D - 0.2, 48), c))                       # the leg halves' magnets, painted
    return keep(F), keep(T), keep(H), keep(C)

def tongue_plate():
    """The grey tongue over the instep, on the ankle block's front: in the truck it lies in the notch of the shin's lower plate."""
    P = [(rhull([(x, y, z) for x, y, z in ((9.6, 214.0, 18.6), (20.4, 214.0, 18.6), (9.4, 214.0, 15.0), (20.6, 214.0, 15.0), (9.6, 221.0, 18.6), (20.4, 221.0, 18.6), (8.6, 221.0, 12.0), (21.4, 221.0, 12.0))], 0.6), GREY_D),
         (rhull([(x, y, z) for x, y, z in ((8.6, 219.6, 15.8), (21.4, 219.6, 15.8), (8.6, 219.6, 12.4), (21.4, 219.6, 12.4), (9.4, 224.4, 8.4), (20.6, 224.4, 8.4), (9.4, 225.2, 10.4), (20.6, 225.2, 10.4))], 0.6), GREY)]
    P.append((rhull([(x, y, z) for x in (11.6, 18.4) for y, z in ((215.0, 14.8), (215.0, 13.7), (219.4, 11.9), (219.4, 13.6))], 0.25), GREY))
    return P

def tongue_room(c=SC):
    """The room for it in the shin and in the foot (which rolls +-15 degrees round it)."""
    q = hull([(x, y, z) for x, y, z in ((8.6 - c, 213.6, 19.0), (21.4 + c, 213.6, 19.0), (8.6 - c, 213.6, 13.0), (21.4 + c, 213.6, 13.0), (8.2 - c, 226.0, 19.0), (21.8 + c, 226.0, 19.0), (8.2 - c, 226.0, 5.0), (21.8 + c, 226.0, 5.0))])
    return q

ANK_DISC, ANK_DISC_R = (213.4, 27.0), 4.2                  # the round discs at the ankle's sides (Y, Z)

def ankle_cuff(c=0.0, room=False):
    """The grey cuff round the ankle: a facetted plate either side of the ankle tongue (truck: inside the shin's end). With c, and room: the pocket it slides out of."""
    out = []; y0 = 206.2 - c
    for xs in ((2.2, 6.6), (23.4, 29.6)):
        xa, xb = xs[0] - c, xs[1] + c; y1 = FOOT_CUT + 1.0 if room else 217.6
        if room: out.append(box(xa, xb, y0, y1, 18.4 - c, 32.6 + c)); continue
        o = xa if xs[0] < 15 else xb; i = xb if xs[0] < 15 else xa; s_ = 1 if xs[0] < 15 else -1
        out.append(rhull([(x, y, z) for x, e in ((i, 0.0), (o + s_ * 0.9, 0.0), (o, 0.9)) for y, z in ((y0 + e, 19.4 + e), (y0 + e, 31.6 - e), (212.6, 32.6 - e), (y1 - e, 30.2 - e), (y1 - e, 22.6 + e), (211.0, 18.4 + e))], 0.25))
    if room: out.append(box(8.4, 21.6, y0, FOOT_CUT + 1.0, 15.6, 19.0))
    return union(out) - cyl((29.0 + (0.3 if room else 0.0), *POD_PEG[0]), 'x', 2.6 if room else 3.0, 6.0, 40)              # clear of the wheel pod's peg

def ankle_tongue():
    """Side A ankle tongue: slides ANKLE_SLIDE mm down out of the shin's pocket (detent bump on top). Its lower end is a
    fork: two prongs carry the silver toe-up/down pin (along X) through the ankle block; face detents (a bump on each
    prong's inner face, dimples on the block's sides) click at -15, 0 and +15 deg."""
    x0, x1, ya, yb, z0, z1 = ANKLE_TONGUE
    Ay, Az = ANK_A
    blk = box(9.0, 21.0, 216.0, 240.0, 18.0, 32.0)                                             # fork: the notch between the prongs is just the room the block turns in, so no light shows over it
    t = rbox(x0, x1, ya, yb, z0, z1, 0.6) - union([rot_about(blk, (0.0, Ay, Az), 'x', a) for a in range(-16, 17, 2)])
    prongs = [union([box(xa, xb, 220.0, Ay + 1.0, z0, z1), cyl(((xa + xb) / 2, Ay, Az), 'x', 3.3, xb - xa, 40)]) for xa, xb in ((x0, 9.0), (21.0, x1))]
    t = union([t] + prongs)
    tp = union([q for q, _ in tongue_plate()]); tp = hull([v for v in np.asarray(tp.to_mesh().vert_properties)[:, :3]]); full = tp.translate([-15.0, 0.0, 0.0]).scale([1.08, 1.0, 1.0]).translate([15.0, 0.0, 0.0]) + ankle_block_solid(0.3); tp = tp ^ box(0.0, 30.0, 212.0, 219.0, 10.0, 22.5)
    tp = tp.translate([-15.0, 0.0, 0.0]).scale([1.05, 1.0, 1.0]).translate([15.0, 0.0, 0.0]); t = t - union([rot_about(tp.translate([0.0, dy_, dz_]), (0.0, Ay, Az), 'x', -a) for a in np.arange(1.5, 16.6, 1.5) for dy_, dz_ in ((0.0, 0.0), (-0.4, 0.0), (-0.4, 0.35))])       # room for the instep's tongue when the toe points up
    P = [(t, DARK), (cyl((15.0, Ay, Az), 'x', 1.5, 17.0, 24), SILVER)]
    P.append((ankle_cuff(), GREY_D))
    for xa, xb, s in ((2.2, 6.4, -1), (23.6, 29.6, 1)):                                          # round ankle covers either side, on the grey cuff: they fill the gap under the shin
        xo = xb if s > 0 else xa; dy, dz = ANK_DISC
        P[-1] = (P[-1][0] - (cyl((xo, dy, dz), 'x', ANK_DISC_R + 0.1, 1.6, 48) - cyl((xo, dy, dz), 'x', ANK_DISC_R - 0.6, 2.0, 48)) - cyl((xo, dy, dz), 'x', ANK_DISC_R - 1.9, 1.4, 48), GREY_D)
        P += [(cyl((xo - s * 0.75, dy, dz), 'x', ANK_DISC_R - 1.8, 0.3, 48), BLACK), (cyl((xo - s * 0.5, dy, dz), 'x', 1.3, 0.8, 24), GREY_L)]
    P.append((rhull([(x, y, z) for x, y, z in ((9.0, 206.4, 18.4), (21.0, 206.4, 18.4), (9.8, 206.4, 16.2), (20.2, 206.4, 16.2), (9.0, 212.6, 18.4), (21.0, 212.6, 18.4), (9.4, 212.6, 16.0), (20.6, 212.6, 16.0))], 0.4), GREY))      # and a plate on its front, over the instep's tongue
    room = union([rot_about(full.translate([0.0, *d]), (0.0, Ay, Az), 'x', -a) for a in np.arange(-15.5, 15.6, 1.0) for d in ((0.0, 0.0), (-0.35, 0.0), (0.0, -0.32), (0.0, 0.32))]) + (union([rot_about(box(-1.0, 40.0, 217.2, 260.0, 0.0, 60.0), (0.0, Ay, Az), 'x', a) for a in (-15.5, 0.0, 15.5)]))
    P[2:] = [(q - room, c) for q, c in P[2:]]
    P += [
         (M.sphere(0.55, 16).translate([15.0, ya + 4.0, z1 - 0.15]), GREY_D)]                     # slide detent bump
    for x in (8.85, 21.15):                                                                     # toe up/down detent bumps
        P.append((M.sphere(0.55, 16).translate([x, Ay, Az - FACE_DET['ank_x']]), GREY_D))
    return P

def ankle_block_solid(grow=0.0):
    """The ankle block's outline (grown by `grow` for the foot's cavity)."""
    g = grow; Bx, By = ANK_B
    return union([box(9.3 - g, 20.7 + g, 216.3 - g, 229.8 + g, 18.3 - g, 31.7 + g),
                  box(9.3 - g, 20.7 + g, 222.4 - g, 229.8 + g, 18.3 - g, 38.0 + g),
                  box(3.6 - g, 26.4 + g, 227.4 - g, 229.8 + g, 22.0 - g, 38.0 + g),
                  cyl((Bx, By, 28.15), 'z', 2.9 + g, 19.7 + 2 * g, 48)])

def ankle_block():
    """Side A ankle block (a gimbal): turns on the tongue's X pin (toe up / down, +-15 deg) and carries the foot on a Z pin
    (roll, +-15 deg). Face detents for the roll: bumps on its wing's back face, dimples in the foot's cavity wall."""
    Ay, Az = ANK_A; Bx, By = ANK_B
    b = union([rbox(9.3, 20.7, 216.3, 229.8, 18.3, 31.7, 0.5), rbox(9.3, 20.7, 222.4, 229.8, 18.3, 38.0, 0.5),
               rbox(3.6, 26.4, 227.4, 229.8, 22.0, 38.0, 0.5), cyl((Bx, By, 28.15), 'z', 2.9, 19.7, 48)])
    b = b - cyl((15.0, Ay, Az), 'x', 1.5 + 0.35, 14.0, 24) - cyl((Bx, By, 28.15), 'z', 1.5 + 0.35, 22.0, 24)
    d = FACE_DET['ank_x']
    b = b - dimple_ring([(x, Ay - d * np.sin(np.radians(a)), Az - d * np.cos(np.radians(a))) for x in (9.3, 20.7) for a in (-15, 0, 15)])
    P = [(b, GREY)] + tongue_plate()
    for sx in (-1, 1):
        P.append((union([M.sphere(0.55, 16).translate([Bx + sx * FACE_DET['ank_z'], By, 37.85]),
                         box(Bx + sx * FACE_DET['ank_z'] - 0.6, Bx + sx * FACE_DET['ank_z'] + 0.6, By - 0.6, By + 0.6, 37.5, 37.9)]), GREY_D))
    return P

def foot_cavity():
    """The pocket in the foot that the ankle block and the tongue's prongs move in: their outlines (grown 0.3 mm) swept
    over toe up/down +-15 deg and roll +-15 deg."""
    Ay, Az = ANK_A; Bx, By = ANK_B
    x0, x1, ya, yb, z0, z1 = ANKLE_TONGUE
    g = SC
    prong = union([box(xa - g, xb + g, 213.0, Ay + 1.0 + g, z0 - g, z1 + g) for xa, xb in ((x0, 9.0), (21.0, x1))] +
                  [cyl((15.0, Ay, Az), 'x', 3.3 + g, x1 - x0 + 2 * g, 40)])
    sweep_x = union([rot_about(prong, (0, Ay, Az), 'x', a) for a in range(-15, 16, 3)])
    inner = union([sweep_x, ankle_block_solid(g)])
    return union([rot_about(inner, (Bx, By, 0), 'z', b) for b in range(-15, 16, 3)])

def foot_joint_parts():
    """Fused to the foot: the roll pin (along Z, through the ankle block) and the roll detent dimples (returned as a cutter)."""
    Bx, By = ANK_B
    d = FACE_DET['ank_z']
    dims = dimple_ring([(Bx + sx * d * np.cos(np.radians(b)), By - sx * d * np.sin(np.radians(b)), 38.3) for sx in (-1, 1) for b in (-15, 0, 15)])
    return [(cyl((Bx, By, 28.9), 'z', 1.5, 28.0, 24), SILVER)], dims

# ================================================================== assembly
# ================================================================== the head, its collar and the roof it comes out of
HATCH0 = (105.0, 89.5); HATCH = (HATCH0[0], HATCH0[1] - SINK)                      # the roof hatch's hinge (Y, Z), along X, in the two halves of the fairing left beside it
NECK0 = (99.5, 89.0); NECK = (NECK0[0], NECK0[1] - SINK)                        # the collar's hinge (Y, Z), along X, just in front of it
HATCH_X, PIT_X = 13.15, 13.4               # half widths: the hatch, and the well in the cab the head is stored in
HEAD_AT = (101.0, 70.4)                    # the head's own frame in the truck: chin at this Y, face at this Z (it lies face down, crown forward)
HEAD_AX = 8.6                              # the post the head turns on: this far behind its face, in the middle

def head_stored(P):
    """From the head's own frame (x, y = depth from the face, z = height from the chin) to where it lies in the truck."""
    T = [[1.0, 0.0, 0.0, 0.0], [0.0, 0.0, -1.0, HEAD_AT[0]], [0.0, 1.0, 0.0, HEAD_AT[1]]]
    return [(q.transform(T), c) for q, c in P]

def both_sides(P):
    return P + [(q.mirror([1, 0, 0]), c) for q, c in P]

def head_shape():
    """The robot's head (robot sheet: helmet), standing up, face to -Y, chin at Z = 0. It is built in depth: seen from above the face is a
    prow, its middle 5 mm ahead of its cheeks. A faceted green helmet; a crest that leans back from a lit gem at the brow over the crown;
    brow ridges over deep-set slanted eyes; a keeled light grey mouth plate; faceted cheek guards that run back to the ears; round ears with
    an orange ring; two broad swept fins; a raised spine and a neck guard behind."""
    P = []; SW = 0.62
    prow = lambda x, d=0.0: d + SW * max(abs(x) - 0.9, 0.0)                                          # the face's surface: Y at X, d deeper
    def both(pts): return [(sx * x, y, z) for sx in (1, -1) for x, y, z in pts]
    def block(front, back, r=0.2):
        """A facetted solid between front points (x, depth, z), measured from the prow, and the same outline at Y = back."""
        return rnd(hull([(x, prow(x, d), z) for x, d, z in front] + [(x, back if np.isscalar(back) else prow(x, d) + back[0], z) for x, d, z in front]), r)
    # helmet: octagon rings
    def ring(z, w, yf, yb, cf=2.6, cb=3.6): return both([(w * 0.48, yf, z), (w, yf + cf, z), (w, yb - cb, z), (w * 0.52, yb, z)])
    crown = rnd(hull(ring(21.6, 3.9, 6.6, 12.2, 1.2, 1.6) + ring(19.6, 6.4, 4.2, 13.9, 2.0, 3.0) + ring(15.6, 8.1, 2.9, 15.6) + ring(11.4, 8.5, 3.6, 16.1) + ring(8.4, 8.4, 4.4, 16.0)), 0.5)
    jaw = rnd(hull(ring(11.0, 8.3, 4.6, 15.6) + ring(5.6, 7.9, 4.2, 15.0) + ring(2.6, 6.0, 4.0, 13.2) + ring(0.9, 4.0, 4.0, 11.0, 1.6, 2.0)), 0.5)
    face_cut = union([hull([(sx * x, y, z) for x, z in ((0.0, 14.2), (7.5, 14.2), (7.9, 9.0), (6.4, 2.6), (2.9, -1.0), (0.0, -1.0)) for y in (-6.0, prow(x, 1.7))]) for sx in (1, -1)])
    cuts = [slot((sx * 3.6, 3.0, 18.0), (sx * 5.0, 15.6, 17.2), (sx * 0.75, 0.0, 0.7), 0.45, 1.0, 2.0) for sx in (1, -1)]                  # panel lines along the crown's facets
    cuts += [hull(both([(5.0, -1.0, 17.0)]) [k:k + 1] + [(sx * x, y, z) for x, y, z in ((4.9, 6.0, 17.4), (6.6, 1.0, 16.0), (6.9, 6.2, 16.6), (6.6, 6.0, 15.8))]) for k, sx in enumerate((1, -1))]     # a small notch in each brow facet
    P.append((grooves((crown + jaw) - face_cut, cuts), GREEN))
    # the dark face behind it all, a prow itself
    P.append((union([hull([(sx * x, y, z) for x, z in ((0.0, 14.3), (7.3, 14.3), (7.7, 9.0), (6.2, 2.6), (2.8, 0.3), (0.0, 0.3)) for y in (prow(x, 1.3), 6.5)]) for sx in (1, -1)]), BLACK))
    # mouth plate: a keel down the middle, a facet to each cheek, undercut below the eyes
    P.append((rnd(hull(both([(1.0, 0.55, 7.3), (4.9, prow(4.9, 0.5), 7.7), (4.4, prow(4.4, 0.25), 5.0), (1.9, 0.75, 1.3), (1.2, 0.2, 5.0)]) + both([(1.0, 3.6, 7.3), (4.9, 4.6, 7.7), (4.4, 4.6, 5.0), (1.9, 3.6, 1.3)])), 0.25), GREY_L))
    P.append((rnd(hull(both([(0.7, 0.0, 5.3), (1.75, 0.45, 4.6), (1.95, 0.75, 2.0), (0.9, 0.35, 2.0), (0.7, 2.0, 6.2), (1.95, 2.4, 2.0), (1.75, 2.0, 5.2)])), 0.15), GREY))                       # its raised middle
    P.append((rnd(hull(both([(1.3, 0.1, 2.5), (2.0, 0.6, 1.5), (1.4, 0.35, 0.1), (1.3, 3.2, 2.7), (2.1, 3.2, 1.5), (1.4, 3.2, 0.0)])), 0.2), BLACK))      # chin vent
    P.append((rnd(hull(both([(0.8, 0.0, 1.95), (1.05, 0.05, 1.5), (0.8, 0.0, 0.5), (0.8, 1.8, 1.95), (1.05, 1.8, 1.5), (0.8, 1.8, 0.5)])), 0.12), GREY))
    # crest: a deep spear that leans back 24 degrees from its point at the brow, and runs on over the crown
    cy = lambda z, d=0.0: d + 0.05 + 0.45 * max(z - 12.6, 0.0) + 0.5 * max(12.6 - z, 0.0) * 0.4                                                    # the crest's front face: Y at height z
    spear = lambda pts, d, t: hull([(sx * x, cy(z, d) + dd, z) for sx in (1, -1) for x, z in pts for dd in (0.0, t)])
    P.append((rnd(spear([(0.12, 8.9), (2.1, 12.6), (2.2, 21.0), (1.5, 22.3)], 0.55, 4.6) + hull(both([(1.35, cy(21.9, 0.3), 21.9), (1.4, cy(12.8, 0.05), 12.8), (2.2, cy(21.0, 0.9), 21.0), (2.1, cy(12.6, 0.9), 12.6), (0.1, cy(9.6, 0.1), 9.6), (0.12, cy(8.9, 0.9), 8.9)])), 0.2), GREY))
    P.append((rnd(hull(both([(1.5, 5.6, 22.3), (2.1, 8.0, 21.6), (1.7, 11.4, 21.9), (1.2, 13.0, 20.6), (2.2, 5.6, 19.0), (1.9, 12.4, 19.0)])), 0.3), GREY))
    P.append((spear([(0.1, 10.4), (1.35, 12.8), (1.3, 20.9)], -0.02, 1.0), BLACK))
    P.append((rnd(spear([(0.85, 16.4), (0.8, 20.3)], -0.3, 1.2), 0.12), AMB))
    P.append((rnd(hull([(sx * x, cy(z) + d, z) for sx in (1, -1) for x, z, d in ((0.35, 15.9, -0.55), (0.45, 13.0, -0.6), (0.95, 15.9, 0.0), (1.05, 13.0, 0.0), (0.08, 11.1, -0.1), (0.95, 15.9, 1.0), (1.05, 13.0, 1.0), (0.08, 11.1, 1.0))]) ^ box(-5.0, 5.0, 0.0, 20.0, 0.0, 30.0), 0.1), LAMP_W))          # the gem, cut to a ridge
    Q = []
    # eye: deep under the brow
    Q.append((block([(1.3, 0.95, 7.45), (4.5, 0.75, 8.2), (6.1, 0.55, 10.4), (3.6, 0.8, 9.5), (1.3, 0.95, 8.4)], [2.0], 0.1), LAMP_W))
    # brow ridge: stands 1.5 mm over the eye, rising to the temple
    Q.append((rnd(hull([(x, prow(x, d), z) for x, d, z in ((0.25, 0.3, 8.1), (3.4, -0.65, 9.55), (6.9, -0.9, 11.2), (7.3, -0.6, 12.3), (3.4, -0.2, 11.1), (0.25, 0.75, 9.6))] + [(x, prow(x, 2.4), z) for x, z in ((0.25, 8.3), (3.4, 9.9), (6.9, 11.5), (7.3, 12.4), (3.4, 11.3), (0.25, 9.6))]), 0.15), GREEN))
    # forehead: two dark plates, the outer one runs back to the temple
    Q.append((rnd(hull([(x, prow(x, d), z) for x, d, z in ((1.9, 0.75, 13.0), (4.6, 0.15, 12.9), (7.2, 0.0, 13.4), (7.6, 0.4, 14.9), (4.6, 0.7, 15.0), (1.9, 1.2, 14.6))] + [(x, 6.6, z) for x, z in ((1.9, 13.0), (7.2, 13.2), (7.6, 14.9), (1.9, 14.6))]), 0.25), GREY_D))
    for k, (a, l) in enumerate(((68.0, 4.3), (52.0, 4.8), (36.0, 4.7))):                              # brow feathers, each layer further forward
        e, n = np.array([np.sin(np.radians(a)), np.cos(np.radians(a))]), np.array([np.cos(np.radians(a)), -np.sin(np.radians(a))])
        o = np.array([0.7, 9.7 + 0.4 * k]); pts = []
        for t, ww in ((0.0, 0.4), (0.72, 1.0), (1.0, 0.35)):
            for sg in (1, -1):
                q = o + e * l * t + n * sg * 0.85 * ww
                pts += [(q[0], prow(q[0], 0.95 - 0.38 * k - (0.3 if sg < 0 else 0.0)), q[1]), (q[0], prow(q[0], 2.2), q[1])]
        Q.append((rnd(hull(pts), 0.12), GREY))
    # cheek guard: a front edge that frames the face and a side that runs back to the ear
    Q.append((rnd(hull([(x, y, z) for x, y, z in ((6.8, prow(6.8, -0.55), 11.2), (7.0, prow(7.0, -0.7), 6.8), (6.1, prow(6.1, -0.6), 3.0), (7.9, 4.7, 12.6), (8.6, 5.6, 11.6), (8.5, 5.4, 6.4), (7.2, 5.0, 2.4), (8.6, 8.4, 11.0), (8.5, 8.6, 6.0), (7.3, 8.2, 2.8), (6.4, 6.0, 11.2), (6.0, 6.0, 3.0))]), 0.25), GREY_D))
    Q.append((rnd(hull([(x, y, z) for x, y, z in ((6.1, prow(6.1, -0.6), 3.2), (5.5, prow(5.5, -0.5), 4.4), (2.5, 0.75, 1.0), (3.0, 1.1, -0.0 + 0.1), (6.9, 5.0, 2.6), (6.8, 7.8, 2.4), (3.6, 5.6, 0.2), (2.6, 4.0, 1.4), (5.4, 6.0, 4.0))]), 0.25), GREY_D))       # jaw
    Q.append((rnd(hull([(x, prow(x, d), z) for x, d, z in ((5.2, 0.05, 6.4), (6.3, -0.25, 7.6), (5.75, -0.4, 4.7), (4.4, 0.05, 2.9), (4.1, 0.35, 3.7))] + [(x, prow(x, 1.6), z) for x, z in ((5.2, 6.4), (6.3, 7.6), (5.75, 4.7), (4.4, 2.9), (4.1, 3.7))]), 0.15), AMB))              # cheek strip
    # ear: dark drum, orange ring, amber middle
    ey, ez = HEAD_AX, 8.8
    Q.append((rnd(cyl((9.0, ey, ez), 'x', 4.55, 2.6, 56), 0.5), BLACK))
    Q.append((revolve_x([(2.3, 9.9), (2.3, 11.15), (2.7, 11.4), (3.3, 11.4), (4.15, 10.8), (4.3, 10.2), (4.3, 9.9)], (0.0, ey, ez), 64), ORANGE)); Q.append((cyl((10.4, ey, ez), 'x', 2.5, 1.0, 40), BLACK))
    Q.append((rnd(cyl((11.2, ey, ez), 'x', 1.55, 1.7, 40), 0.35), AMB))
    # fin: a wedge-shaped root at the temple and a broad blade swept back, thick at the front edge
    Q.append((rnd(hull([(7.6, 3.6, 12.2), (8.3, 3.4, 11.6), (9.2, 5.2, 15.6), (8.4, 4.4, 16.6), (7.2, 4.4, 15.0), (7.4, 12.2, 12.4), (9.4, 11.4, 13.4), (9.3, 11.6, 16.0), (7.2, 11.8, 16.2)]), 0.3), GREEN))
    Q.append((rnd(hull([(8.0, 4.5, 13.4), (9.7, 5.2, 13.2), (9.3, 10.2, 13.2), (8.0, 10.2, 13.4), (9.5, 8.0, 24.0), (10.9, 8.5, 23.6), (10.8, 11.3, 25.6), (9.9, 11.4, 25.9)]), 0.25) -
              hull([(x + dx, y, z) for dx in (0.0, 3.0) for x, y, z in ((9.35, 7.4, 15.6), (9.15, 9.0, 15.6), (10.35, 9.5, 22.4), (10.35, 10.4, 23.0))]), GREEN))
    Q.append((rnd(hull([(7.9, 2.95, 12.0), (8.5, 3.3, 13.6), (9.6, 6.2, 19.0), (9.3, 4.4, 14.0), (8.6, 3.9, 11.8), (7.9, 5.0, 12.4), (9.2, 6.8, 18.6), (9.0, 6.0, 14.0)]), 0.15), AMB))
    P += both_sides(Q)
    # behind: a raised spine with a dark bar, a neck guard with two uprights, a dark vented nape
    P.append((rnd(hull(both([(3.1, 14.1, 18.3), (2.2, 11.9, 20.8), (3.9, 16.6, 12.6), (3.6, 16.7, 8.6), (3.9, 13.0, 8.6), (3.0, 11.0, 19.0)])), 0.35), GREEN))
    P.append((rnd(hull(both([(1.3, 17.0, 9.6), (1.3, 17.0, 12.8), (1.2, 14.65, 18.4), (1.2, 13.6, 19.4), (1.3, 13.0, 18.6), (1.3, 13.0, 9.6)])), 0.25), DARK))
    P.append((rnd(hull(both([(0.9, 17.5, 10.6), (0.9, 17.5, 13.0), (0.9, 16.3, 15.6), (0.9, 14.0, 10.6), (0.9, 14.0, 15.6)])) ^ box(-3.0, 3.0, 0.0, 17.25, 0.0, 30.0), 0.12), GREY))
    P.append((rnd(hull(both([(6.9, 13.6, 5.2), (7.1, 13.8, 7.6), (5.2, 17.0, 5.4), (5.4, 17.2, 7.8), (6.6, 10.6, 5.2), (6.6, 10.6, 7.8)])), 0.3), GREEN))
    P += both_sides([(rnd(hull([(x, y, z) for x, y, z in ((5.0, 16.9, 6.4), (6.7, 14.6, 6.4), (5.2, 16.6, 11.6), (6.9, 14.4, 11.6), (5.0, 13.0, 6.4), (6.7, 12.0, 6.4), (5.2, 13.0, 12.6), (6.9, 12.0, 12.6))]), 0.25), GREEN)])
    P.append((rnd(hull(both([(4.9, 15.9, 5.6), (4.2, 13.6, 1.9), (4.9, 11.0, 5.6), (4.2, 10.0, 1.9)])), 0.3), DARK))
    P += [(rbox(-3.3, 3.3, 12.0, 15.35 + 0.62 * (z - 4.4), z, z + 0.7, 0.2), GREY_D) for z in (2.7, 4.0)]
    return P

def xsweep(parts, bands, c, step=5.0, a1=-90.0):
    """The space a part turning about the collar's hinge needs, grown by c: in each band of |x| its side view (convex outline),
    swept from 0 to a1 degrees."""
    solid = union([q for q, _ in parts]); out = []
    for x0, x1 in bands:
        sl = solid ^ box(x0 - c, x1 + c, 0.0, 200.0, 0.0, 200.0)
        v = np.asarray(sl.to_mesh().vert_properties)[:, 1:3]
        ring = [(c * np.cos(t), c * np.sin(t)) for t in np.linspace(0, 2 * np.pi, 13)[:-1]]
        q = np.unique(np.round(v, 2), axis=0); d = [q[np.argmax(q @ np.array([np.cos(t), np.sin(t)]))] for t in np.linspace(0, 2 * np.pi, 73)[:-1]]
        pts = np.array([(y + a, z + b) for y, z in np.unique(d, axis=0) for a, b in ring]) - NECK0
        def at(deg):
            t = np.radians(deg); y, z = pts[:, 0] * np.cos(t) - pts[:, 1] * np.sin(t) + NECK0[0], pts[:, 0] * np.sin(t) + pts[:, 1] * np.cos(t) + NECK0[1]
            return np.vstack([np.c_[np.full(len(y), x), y, z] for x in (x0, x1)])
        ang = np.linspace(0.0, a1, int(round(abs(a1) / step)) + 1); P = [at(a) for a in ang]
        out += [M.hull_points(np.vstack([p, q])) for p, q in zip(P, P[1:])]
    s = union(out)
    return s + s.mirror([1, 0, 0])

def click_path(x, r, c, point, a1, ridge):
    """The groove a click bump (centre x, radius r, on a side face) runs in, grown to c, round the hinge at point from 0 to a1
    degrees: a dimple at each end and a ridge just before it."""
    s = np.sign(a1); y, z = c
    at = lambda a: M.sphere(r, 20).translate([x, y, z]).transform(kin.about((0.0, *point), (1, 0, 0), a)[:3].tolist())
    A = [at(a) for a in np.linspace(s * ridge, a1 - s * ridge, int((abs(a1) - 2 * ridge) / 5.0) + 2)]
    g = union([at(0.0), at(a1)] + [M.batch_hull([p, q]) for p, q in zip(A, A[1:])])
    return g + g.mirror([1, 0, 0])

COLLAR_CLICK = (104.4, 72.6)               # the collar's click bumps (Y, Z) on its side edges, and the roof hatch's two pairs
HATCH_CLICK, HATCH_SNAP = (101.6, 92.9), (81.6, 85.9)
POST_R, FLANGE_R, HEAD_CLICKS = 2.6, 4.4, 30       # neck post, its captive flange inside the head, one click of the head (deg)

def neck_post(c=0.0):
    """The post the head turns on, from the collar into the head: a coned flange holds the head on. With c: its bore in the head."""
    prof = [(0.0, -2.8 - 4 * c), (POST_R + c, -2.8 - 4 * c), (POST_R + c, 4.4 - 0.4 * c), (FLANGE_R + c, 6.2 - 0.4 * c), (FLANGE_R + c, 8.0 + c), (0.0, 8.0 + c)]
    return revolve_x(prof, (0, 0, 0), 64).rotate([0, -90, 0]).translate([0.0, HEAD_AX, 0.0])

def head():
    P = [(q - neck_post(0.3), c) for q, c in head_shape()]
    dim = dimple_ring([(3.55 * np.sin(np.radians(a)), HEAD_AX + 3.55 * np.cos(np.radians(a)), 8.3) for a in range(0, 360, HEAD_CLICKS)])
    return head_stored(keep([(q - dim, c) for q, c in P]))

def collar():
    """The collar under the head, stored upright behind it: a plate with raised lapels, two arms to its hinge pins in the fairing,
    a stop tab and a click bump on each edge, a green gorget at the throat, and the post the head turns on."""
    ny, nz = NECK0; P = []
    plate = hull([(s * x, y, z) for s in (1, -1) for x, z in ((13.1, 72.0), (11.4, 70.0), (13.1, 84.0)) for y in (103.9, 105.5)] + [(s * x, 103.3, z) for s in (1, -1) for x, z in ((12.6, 72.4), (11.1, 70.6), (12.6, 84.0))])
    P.append((plate, DARK))
    P.append((rnd(hull([(s * x, y, z) for s in (1, -1) for x, y, z in ((5.6, 104.4, 70.35), (3.4, 104.4, 74.6), (5.0, 102.95, 70.9), (3.1, 102.95, 74.1))]), 0.25), GREY_D))          # gorget
    P.append((rnd(cyl((0.0, 102.7, HEAD_AT[1] + HEAD_AX), 'y', 4.3, 1.8, 56), 0.4), BLACK))                                                      # neck ring
    P += head_stored([(neck_post(), GREY)])
    bump = [M.sphere(0.55, 16).translate([s * 3.55, HEAD_AX, 7.85]) for s in (1, -1)]
    P += head_stored([(union(bump), GREY_D)])
    P += [(rbox(-9.4 + 0.25 * k, 9.4 - 0.25 * k, 103.0, 104.0, 78.0 + 0.0 * k + z, 78.9 + z, 0.2) - box(-4.8, 4.8, 100.0, 105.0, 60.0, 90.0), GREY_D) for k, z in enumerate((-2.6, -0.6, 1.4, 3.4))]      # ribs either side of the neck
    Q = []
    disc = [(x, ny + 2.3 * np.cos(t), nz + 2.3 * np.sin(t)) for x in (11.35, 13.1) for t in np.linspace(0, 2 * np.pi, 49)[:-1]]
    Q.append((hull(disc) + box(11.35, 13.1, 97.35, 100.6, 81.0, nz), BLACK))                                                                 # arm
    Q.append((hull([(x, y, z) for x in (11.35, 13.1) for y, z in ((97.35, 82.0), (99.2, 84.0), (105.5, 84.0), (105.5, 79.6), (98.6, 79.6))]), BLACK))
    Q.append((rnd(hull([(x, y, z) for x, y, z in ((10.95, 97.6, 81.0), (13.1, 97.4, 81.0), (10.95, 98.4, 76.0), (13.1, 97.9, 76.0), (11.2, 103.9, 70.6), (13.1, 103.9, 71.4), (10.95, 101.6, 71.0), (12.7, 101.2, 71.4), (10.95, 104.0, 81.0), (13.1, 104.0, 81.0))]), 0.35), GREY_D))      # lapel
    Q.append((rnd(hull([(x, y, z) for x in (10.7, 11.6) for y, z in ((99.4, 79.6), (100.0, 76.4), (102.4, 73.2), (102.4, 74.4), (101.0, 77.2), (100.4, 79.6))]), 0.2), AMB))
    pin = hull([(x, ny + r * np.cos(t), nz + r * np.sin(t)) for x, r in ((12.0, 1.6), (15.9, 1.6), (16.5, 1.0)) for t in np.linspace(0, 2 * np.pi, 49)[:-1]])
    Q.append((pin, SILVER))
    Q.append((hull([(x, y, z) for x in (12.0, 14.5) for y, z in ((103.6, 83.8), (105.3, 83.8), (105.3, 81.8), (103.6, 81.8))]), DARK))              # stop tab
    Q.append((M.sphere(0.9, 24).translate([12.75, *COLLAR_CLICK]), GREY_D))
    return P + both_sides(Q)

def hatch_zone(c=0.0):
    """The middle strip of the cab's roof and fairing that opens: from just behind the light bar back to its hinge, with a round
    rear end. In a band at each side only its skin is left, so the collar's arms fit under it."""
    hy, hz = HATCH0; X = HATCH_X + c
    def ext(poly, x0, x1): return px(x0, x1, poly)
    under = [(70.0, 82.2), (78.2, 82.2), (84.5, 87.0), (88.0, 88.0), (105.0, 88.0)]
    main = union([hull([(s * 11.0, y, z) for s in (1, -1) for y, z in ((a[0], a[1]), (b[0], b[1]), (a[0], 100.0), (b[0], 100.0))]) for a, b in zip(under, under[1:])])
    reach = cyl((0.0, hy, hz), 'x', 32.4 + c, 60.0, 256) ^ box(-20.0, 20.0, 60.0, hy, 80.0, 100.0)
    roll = cyl((0.0, hy, hz), 'x', 5.1, 22.0, 128)
    band = []
    u2 = under[:4] + [(96.9, 88.0)]
    for s in (1, -1):
        xx = sorted((s * 10.8, s * X))
        band += [hull([(x, y, z) for x in xx for y, z in ((a[0], a[1]), (b[0], b[1]), (a[0], 100.0), (b[0], 100.0))]) for a, b in zip(u2, u2[1:])]
        band.append(box(*xx, 96.8, hy + 0.01, 91.7, 100.0))
        band.append((cyl((s * 12.0, hy, hz), 'x', 5.1, 10.0, 128) ^ box(*xx, hy, 107.8, 91.9, 100.0)) + (cyl((s * 12.0, hy, hz), 'x', 5.1, 10.0, 128) ^ box(*xx, hy, 110.0, 92.7, 100.0)))
        band.append(cyl((s * (10.8 + X) / 2, hy, hz), 'x', 2.8, X - 10.8, 64))
    return ((main + union(band)) ^ reach) + roll + union(band[-1:] + band[len(band) // 2 - 1:len(band) // 2] + [b for b in band if b.bounding_box()[1] >= hy - 0.01])

def rear_round():
    """Cut from the whole fairing: the same round rear edge as the hatch, so roof and hatch end flush."""
    hy, hz = HATCH0
    b = box(-40.0, 40.0, hy, 120.0, 84.1, 100.0)
    return b - cyl((0.0, hy, hz), 'x', 5.1, 90.0, 160) - box(-41.0, 41.0, 100.0, hy + 5.1, 80.0, hz)

def roof_hatch(full):
    """The hatch itself: the roof's own pieces inside its outline, hinge pins, two pairs of click bumps, a lip for a fingernail
    behind the light bar, and a sculpted inside, which faces up behind the robot's head."""
    z = hatch_zone(); hy, hz = HATCH0
    rec = rnd(hull([(s * x, y, zz) for s in (1, -1) for x, y in ((8.6, 87.6), (9.6, 90.0), (9.6, 97.6), (8.6, 99.0)) for zz in (86.0, 89.2)]), 0.4)
    side = union([rbox(*sorted((s * 10.0, s * 12.0)), 88.6, 95.6, 87.0, 88.7, 0.3) for s in (1, -1)])
    slots = union([rbox(x - 1.4, x + 1.4, 74.8, 77.6, 81.0, 82.9, 0.3) for x in (-8.4, -4.2, 0.0, 4.2, 8.4)])
    P = [(q - rec - side - slots, c) for q, c in keep([(q ^ z, c) for q, c in full])]
    end = box(-20.0, 20.0, 70.0, 74.0, 70.0, 86.3)                                                # its front end, hidden against the light bar, is green: on the robot it stands over the spine plate, below the head
    P = keep([(q - end, c) for q, c in P] + [(union([q for q, _ in P]) ^ end, GREEN)])
    P += [(rbox(-8.9, 8.9, y, y + 1.3, 88.15, 90.2, 0.3), GREY_D) for y in (88.4, 90.8, 93.2, 95.6)]
    P += [(rbox(*sorted((s * 10.3, s * 11.7)), 88.9, 95.3, 88.2, 89.6, 0.25), AMB) for s in (1, -1)]
    P += [(rhull([(x, y, zz) for x in (-6.4, 6.4) for y, zz in ((75.0, 83.6 + SINK), (77.6, 83.6 + SINK), (75.3, 85.5 + SINK), (76.0, 85.7 + SINK))], 0.3), BLACK)]
    for s in (1, -1):
        P.append((hull([(s * x, hy + r * np.cos(t), hz + r * np.sin(t)) for x, r in ((12.0, 1.5), (16.2, 1.5), (16.8, 0.9)) for t in np.linspace(0, 2 * np.pi, 49)[:-1]]), SILVER))
        P += [(M.sphere(0.9, 24).translate([s * 12.8, *b]), GREY_D) for b in (HATCH_CLICK, HATCH_SNAP)]
    return P

def well_lining(P):
    """The cab's orange body is dark around the well (seen under the open roof, round the robot's neck), with a ribbed plate in
    front of the collar."""
    L = sunk(box(-14.95, 14.95, 72.4, 107.2, 63.5, 83.2) + box(-13.45, 13.45, 100.0, 111.2, 82.0, 84.3)); out = []
    for q, c in P:
        if c == ORANGE and not (q ^ L).is_empty():
            out.append((q ^ L, DARK)); q = q - L
        out.append((q, c))
    ribs = union([rbox(*sorted((s * 3.3, s * 8.9)), y, y + 0.9, 80.6, 81.88, 0.2) for s in (1, -1) for y in (73.9, 75.6, 77.3)])
    return [(q - sunk(box(-9.6, 9.6, 73.3, 78.8, 81.3, 83.0)), c) if c == DARK else (q, c) for q, c in out] + [(sunk(ribs), GREY_D)]

def head_well(hd, nk):
    """Cut from the upper cab: the roof hatch's opening, the well the head lies in (the exact space the head and its collar sweep
    as they swing up), the sockets of both hinges, the collar's stop recesses and the clicks."""
    hy, hz = HATCH0; ny, nz = NECK0; X = HATCH_X + 0.3
    top = (cyl((0.0, hy, hz), 'x', 32.7, 60.0, 256) ^ box(-X, X, 60.0, hy, 81.9, 110.0)) + box(-X, X, hy - 0.1, 105.9, 81.9, 110.0) + box(-X, X, 105.8, 125.0, 84.1, 110.0)
    well = xsweep(hd, ((0.0, 2.6), (2.6, 8.0), (8.0, 11.2), (11.2, 12.4)), 0.4) + xsweep(nk, ((0.0, 5.8), (5.8, 10.6), (10.6, PIT_X)), 0.4)
    well = well ^ box(-PIT_X, PIT_X, 0.0, 200.0, 0.0, 200.0)
    well = well + cyl((0.0, CHEST_Y, 69.8), 'z', 9.0, 0.8, 96)                                # opens the boss's socket below
    cuts = [top, well, rear_round()]
    for s in (1, -1):
        cuts.append(cyl((s * 15.0, ny, nz), 'x', 1.9, 3.7, 48)); cuts.append(cyl((s * 15.1, hy, hz), 'x', 1.8, 4.1, 48))
    tab = np.array([(103.3, 84.1), (105.6, 84.1), (105.6, 81.5), (103.3, 81.5)])
    def tabs(a, d=0.0):
        pts = [kin.about((0.0, ny, nz), (1, 0, 0), a) @ np.array([x, y, z, 1.0]) for x in (13.0, 14.8) for y, z in tab]
        return M.hull_points(np.array(pts)[:, :3] + [0.0, 0.0, d])
    steps = np.linspace(0.0, -90.0, 19); T = [tabs(a) for a in steps]
    rec = union([M.batch_hull([p, q]) for p, q in zip(T, T[1:])])
    rec = rec - box(13.0, 16.0, 80.0, ny, 85.03, 90.0)                                       # the ceiling the tab stops against, collar level
    cuts += [rec, rec.mirror([1, 0, 0])]
    cuts.append(click_path(12.75, 1.15, COLLAR_CLICK, NECK0, -90.0, 8.5))
    cuts.append(click_path(12.8, 1.15, HATCH_CLICK, HATCH0, -180.0, 27.0))
    cuts += [M.sphere(1.15, 24).translate([s * 12.8, *HATCH_SNAP]) for s in (1, -1)]
    return union(cuts)

GROUPS = dict(          # truck part -> what it is on the sheet (the robot part each becomes is decided as joints are added)
    chest="upper cab: roof with its two lamp pods and fairing, mirrors, the hinges of the two windshield halves. It turns 180 degrees with the nose hanging on it: its front carries the two chest halves. The louvred rack behind it, between the stacks, is the robot's back: two orange frames with light grey bezels and dark louvres, and a light grey spine plate between them", spine='rear half of the raised middle of the hood: a swing arm on a hinge at the foot of the windshield; it lowers the front half with the grille below the windows', chassis='torso base: the lift-and-turn post, and a wide web across the back of the cab that stands on a rib and two feet in the skirt', waist="skirt: a part of its own that joins the torso to the legs and carries the load between them. Dark waist block with the post's bore, the sockets for the torso's feet, both hip pins with their round covers, the bed of the back skirt, the light grey centre plate with its amber lamp in front, a second one behind, and the lower pair of flank plates beside the belly", fskirt_='front skirt: sharp green plate with an amber lamp in a light grey frame, on a hinge hidden behind it; lifts with the thigh', ctip='green point of the centre plate: slides down out of it', shang_='side skirt hanger: green hip armour with an amber marker, slides out on two captive flat bars', sskirt_='side skirt: green armour plate that looks half forward, half out, with an amber line; flares out', sblade_='side skirt\'s lower blade, slides down out of it',
    slink_='shoulder link: hidden behind the front wheel; its shaft slides, turns and locks in the cab side', 
    farm_="forearm: the panel behind the front wheel and the step box are its pointed elbow guard; the low side panel, the air tank and the silver stack boxes are the forearm behind it, with light grey plates under the tank's outer face", fist_='fist, inner half (thumb, index and middle finger): slides out of the end of the door on its neck', fing_='fist, outer half (ring and little finger): stored folded on top of the inner half, swings round beside it',  cab="lower cab: cab floor and door bases; carries the shoulder shafts, the round boss the upper cab turns on, and under its floor the bar the waist latch closes over. Its front wall, under the hood in the truck, is the robot's lower back: an amber lamp under each back panel, light grey vertebra plates that step down to the waist, and flank plates", roof="roof hatch: the middle of the cab roof and fairing; opens 180 degrees back and lies behind the robot's head. Its front end, hidden against the light bar, is green: the robot's collar over the spine plate", neck='collar under the head: swings up out of the cab with it', head='the robot\'s head: stored face down in the cab under the roof hatch; turns on its post',
    hood='front half of the raised middle of the hood, with the twin scoops: carries the grille; folds flat against the rear half, out of sight behind the grille', grille="grille of four broad silver plates with turned-back ends and a short one over them, on a black core with a cap over its hinge, and a light grey flank plate with an amber slash on each side: the robot's abs; its foot stands in a socket in the front of the skirt", door_='forearm armour: the cab side with its window and roof edge, unfolds at the elbow; the fist lives in it. The ribbed air tank behind the cab is part of it: the drum that hides the elbow', lamp_='headlight unit: the upper light band in its black housing, on an upright pin beside the grille; folds 70 degrees back along the side of the belly', fender_='shoulder and upper arm in one: front fender, the armour block under the hood, and a slim light grey upper arm that tapers to a black elbow with round covers', crown_='fender crown: the top of the front fender over the wheel, hinged along its inner edge; flips 180 degrees in, bares the wheel, and its hidden light grey side is the front of the upper arm', vent_='shoulder top: stored in the empty engine bay; a dark cap with an amber line and a closed louvred air intake in an orange frame, slides 16 mm up out of the shoulder', shell_="forearm shell: the outer face of the green side tank and the silver block beside it, on a hinge along the tank's top edge; flips 180 degrees over the silver boxes and shows an orange shell with three closed light grey plates", wing_="shoulder blade: the hood's outer strip with a light grey rivet band and an amber lamp, on a hidden post; lifts, turns 106 degrees outwards and drops back in, where a key locks it: its tip stands high beyond the wheel, its lamp end hangs low beside the chest", bump_='bumper end with the fog lamp, the silver post, the band with the lower lamp and half of the centre bumper: folds 180 degrees round and lies flat behind the shoulder; the top of the lamp band shows there as a light grey trim with a lamp', fwh_='front wheel', fplate_='forearm plate: orange and dark green armour under the door, slides up over the hollow at the elbow', stack_='pair of chrome stacks: slides up on the rail of its arm; rises over the shoulder beside the head', thigh_='thigh: slim, light grey, in facets, with a panel line and a small notch; domed top on the abduction pin, dark round knee joint with its toothed knuckle', rbody_='inner half of the green rear body = shin: light grey V-frame with an amber lamp, ribs and lower plate on its underside; the two louvred boxes in the bed are the plate on its back', pod_='wheel pod: the outer part of the shin with both rear wheels, their arches and the bed\'s side with its amber lamps; pulls out, turns 180 degrees and presses back in, so the wheels are at the back of the leg', rwh1_='first rear wheel', rwh2_='second rear wheel', tail_='rear face half with the light bar and the tail lamp = the boot\'s body: sloping instep, green flanks, dark sole (on the ankle block)',
    pec_='half of the windshield, one block in layers: light grey visor band with a grab handle, black pane in a dark bevel with crossed wipers, light grey lower frame, orange frame and side, and under it a dark housing with an amber lamp, the cowl of the truck. It tilts 38 degrees forward on its hinge at the foot of the glass, so the raked window stands upright and the lamp hangs over the belly: one side of the chest', sarm_='stack arm: on a pin on the back of the upper cab, with the rail the stacks slide on; swings 90 degrees in',
    bshelf_='back skirt bracket: lies in the truck\'s deck; swings 270 degrees up, back and down behind the hip. The arm on its back carries the back of the torso, its lower edge leans on the skirt', bskirt_='back skirt flap: green plate with a slanted amber lamp, hinged on the bracket; lifts when the thigh swings back', latch='waist latch: the light grey plate with the amber tongue on the skirt\'s back is a lever; pressed in, its hook holds the torso down on the skirt',
    hpawl_='hip pawl: spring finger in the skirt that clicks into the hip knuckle', hipj_='hip yoke: toothed hip knuckle, plate over the thigh, twist post', tcap_='twist carrier: turns under the hip plate, rocks on the thigh dome', kneeb_='knee block: hangs on the knee pin, slides in the shin', kpawl_='knee pawl: spring finger in the knee block', klock_='yellow knee lock key: push-push bar through the knee block, its tooth locks the knee at 0/30/60/90 deg', ankle_='ankle tongue with its fork and the round ankle covers (slides out of the shin)', anklb_='ankle block with the grey tongue over the instep: gimbal between the ankle tongue and the foot', heel_='top of the rear face half (upper vent) = the boot\'s heel block (slides back)', toe_='rear bumper half = the boot\'s toe: a wedge with an orange stripe between light grey plates, stored inside the foot (slides forward)', knee_='knee piece: dark green with orange cheeks; slides up out of the slot behind the V-frame', cheek_='outer side of the boot: the truck\'s tail corner with its lamp and mud flap, folds up on a hinge')

def _dark_in(reg, P, c=BLACK):
    """The pieces, with everything inside a region in one dark piece."""
    return whole([(q - reg, k) for q, k in P] + [(union([q for q, _ in P]) ^ reg, c)])

def carve(m, target, movers, label, ts, c=0.3, spare=None):
    """Cuts from a part the space that other parts pass through during one stroke, between the times ts: each of their pieces as a plain convex body, grown by c; spare stays (a hinge pin)."""
    P = kin.run(m); k = next(i for i, s in enumerate(m.strokes) if s[1].startswith(label)); p = m.parts[target]; tools = []
    pts = lambda q: np.asarray(q.to_mesh().vert_properties)[:, :3].astype(float); grow = np.array([(a, b, d) for a in (-c, c) for b in (-c, c) for d in (-c, c)])
    def rough_hull(d):
        h = hull(np.unique(np.round(pts(d) / 0.2) * 0.2, axis=0).tolist())
        return pts(d.hull() if h.is_empty() else h)                                              # (a thin slab can vanish in the rounding)
    rough = {n: [rough_hull(d) for q, _ in m.parts[n].pieces for d in q.decompose() if d.volume() > 0.5] for n in movers}
    place = lambda T, v: (v @ T[:3, :3].T + T[:3, 3])
    B = np.array(p.solid.bounding_box()); body = union([q for q, _ in p.pieces]); body.num_tri()
    Q = [kin.apply(m, P[k], m.strokes[k][2], t) for t in ts]
    for n in movers:
        T = [np.linalg.inv(q[target]) @ q[n] for q in Q]
        for v in rough[n]:
            for a, b in zip(T, T[1:] or T):
                w = np.concatenate([place(a, v), place(b, v)])
                if (w.max(0) + c < B[:3]).any() or (w.min(0) - c > B[3:]).any(): continue
                h = hull((w[:, None] + grow).reshape(-1, 3).tolist())
                if not (h ^ body).is_empty(): tools.append(h)
    if tools: s = union(tools) - (spare or M()); s.num_tri(); m.parts[target] = kin.Part(p.name, p.parent, whole([(q - s, col) for q, col in p.pieces], 0.15), p.role)

def add_skirt(m):
    m.side('fskirt_', 'waist', soft(front_skirt()), 'frame')
    m.side('shang_', 'waist', side_hanger(), 'frame')
    m.side('sskirt_', 'shang_', soft(side_skirt()), 'frame')
    m.side('sblade_', 'sskirt_', side_blade(), 'frame')
    m.add('ctip', 'waist', centre_tip(), 'frame')
    m.side('bshelf_', 'waist', back_shelf(), 'frame')
    m.side('bskirt_', 'bshelf_', back_flap(), 'frame')
    m.add('latch', 'waist', latch(), 'frame')

def add_legs(m):
    shin, pod = rear_body()
    m.side('hpawl_', 'waist', hip_pawl(), 'leg')
    m.side('hipj_', 'waist', soft(hip_yoke()), 'leg')
    m.side('tcap_', 'hipj_', soft(thigh_carrier()), 'leg')
    m.side('thigh_', 'tcap_', soft(thigh_body()), 'leg')
    m.side('kneeb_', 'thigh_', soft(knee_block()), 'leg')
    m.side('kpawl_', 'kneeb_', knee_pawl(), 'leg')
    m.side('klock_', 'kneeb_', knee_key(), 'leg')
    rel = union([box(x - 1.2, x + 1.2, 140.0, 151.2, 15.8, 17.0) for x in (6.0, 24.0)])         # clears the carrier's bolt heads
    trm = tongue_room(); m.side('rbody_', 'kneeb_', keep([(q - rel - trm, c) for q, c in shin]), 'rear')
    hr = cyl((*CH_AX, (CH_Z[0] + CH_Z[1]) / 2), 'z', 2.4, CH_Z[1] - CH_Z[0] + 1.0, 40)                                # room for the hinge of the boot's side
    m.side('pod_', 'rbody_', keep([(q - hr, c) for q, c in pod]), 'rear')
    m.side('rwh1_', 'pod_', rear_wheel(1), 'wheel')
    m.side('rwh2_', 'pod_', rear_wheel(2), 'wheel')
    m.side('knee_', 'rbody_', soft(knee_cap()), 'leg')
    m.side('ankle_', 'rbody_', soft(ankle_tongue()), 'leg')
    m.side('anklb_', 'ankle_', soft(ankle_block()), 'leg')
    clear = cyl((WX, AXLES[2], WR), 'x', WR + 1.0, 20.0, 128)                                   # the last wheel's clearance
    cav = foot_cavity()
    cav = union([cav, hull([(x, y, z) for x, y in ((28.6, 221.0), (31.6, 221.0), (31.6, 227.0)) for z in (12.0, 63.0)])])   # roll clearance: chamfer on the foot's hidden outer top edge
    pin, dims = foot_joint_parts()
    body, toe, heel, side = foot(); tr = union([rot_about(tongue_room(0.4), (*ANK_B, 0), 'z', b) for b in (-15, 0, 15)]).hull()
    m.side('tail_', 'anklb_', apart([(s - clear - cav - dims - tr, c) for s, c in body]) + pin, 'rear')
    m.side('toe_', 'tail_', apart([(s - clear, c) for s, c in toe]), 'rear')
    m.side('heel_', 'tail_', heel, 'rear')
    m.side('cheek_', 'tail_', [(s - clear, c) for s, c in side], 'rear')

def add_strokes(m):
    # step 2: the robot
    m.stroke('Stacks', f'stacks: each pair of pipes slides {PIPE_UP:.0f} mm up on the rail between them, clear of the arms', kin.slide_move('stack_', (0, 0, PIPE_UP)))
    m.stroke('Arms', f'arms: each side of the truck (fender with the hood\'s outer strip, wheel, step, door and side panel) slides {SH_OUT + SH_TEL:.1f} mm out: {SH_OUT:.1f} on its shoulder shaft and {SH_TEL:.0f} along its shoulder pin',
             kin.slide_move('slink_', (SH_OUT, 0, 0)), kin.slide_move('fender_', (SH_TEL, 0, 0)))
    m.stroke('Stacks', 'stacks: each pair swings 90 degrees in on its arm and stands side by side behind the cab, bends outwards: the robot\'s exhausts, rising over the shoulders', kin.rot_move('sarm_', (*SARM, 0), (0, 0, 1), -90.0))
    m.stroke('Legs', f'thighs: each hollow shin slides {THIGH_SLIDE:.0f} mm down its thigh and knee block (detents at both ends)',
             kin.slide_move('rbody_', (0, THIGH_SLIDE, 0)))
    m.stroke('Skirt', f'side skirts: each slides {SIDE_OUT:.1f} mm out on its hanger, clear of the leg; the ends of its two bars leave the shaft over the torso\'s feet, and the torso is free to lift', kin.slide_move('shang_', (SIDE_OUT, 0, 0)))
    m.stroke('Skirt', f'waist: the torso lifts {LIFT:.0f} mm on its post, up off the skirt that joins it to the legs',
             kin.slide_move('chassis', (0, 0, LIFT), sides=False))
    m.stroke('Legs', f'stance: each leg slides {SPREAD - UNLOCK:.1f} mm outwards along its hip pin', kin.slide_move('hipj_', (SPREAD - UNLOCK, 0, 0)))
    m.stroke('Legs', 'hips: each leg swings down 90 degrees on its hip pin in the skirt (the hip pawl clicks every 15 degrees)',
             kin.rot_move('hipj_', (12.0, HIP[0], HIP[1]), (1, 0, 0), -90.0))
    m.stroke('Legs', f'hip lock: push each leg the last {UNLOCK:.1f} mm out, and the lock dogs engage', kin.slide_move('hipj_', (UNLOCK, 0, 0)))
    m.stroke('Skirt', f'back skirt: each green plate swings {-BS_TURN:.0f} degrees up out of the deck, back and down behind its hip, and its flap hangs {BFLARE:.0f} degrees out. The grey arm on its back now reaches out under the torso\'s place',
             kin.rot_move('bshelf_', (0, *BSH), (1, 0, 0), BS_TURN), kin.rot_move('bskirt_', (0, *BFH), (1, 0, 0), BFLARE))
    m.stroke('Skirt', f'waist latch: pull the grey plate on the skirt\'s back {LATCH_OPEN:.0f} degrees out; its hook opens', kin.rot_move('latch', (0, *LATCH), (1, 0, 0), LATCH_OPEN, sides=False))
    m.stroke('Chest', 'chest: the whole nose (hood, grille and headlights) folds 90 degrees up in front of the windshield', kin.rot_move('spine', (0, *NOSE), (1, 0, 0), -90.0, sides=False))
    m.stroke('Chest', 'chest: the upper cab turns 180 degrees, and the nose turns with it to the robot\'s front; the cab behind it is the backpack',
             kin.rot_move('chest', (0, CHEST_Y, 0), (0, 0, 1), 180.0, sides=False))
    m.stroke('Arms', 'shoulders: the shoulder link swings the whole side back and up beside the cab; it stays level',
             kin.rot_move('slink_', (24.0, *SHP), (1, 0, 0), SH_SWING), kin.rot_move('fender_', (24.0, *SHT), (1, 0, 0), -SH_SWING))
    m.stroke('Arms', f'shoulder lock: push each side back in {SH_LOCK:.1f} mm; the wing on the shaft drops into its socket in the cab', kin.slide_move('slink_', (-SH_LOCK, 0, 0)))
    m.stroke('Skirt', 'waist: the torso turns 180 degrees on the skirt; this also brings it over the legs',
             kin.rot_move('chassis', (0, POST_Y, 0), (0, 0, 1), 180.0, sides=False))
    m.stroke('Skirt', f'waist lock: the torso drops {SETTLE:.0f} mm onto the skirt: its feet sink into their sockets, its back lands on the back skirt\'s two arms, and it can\'t turn any more', kin.slide_move('chassis', (0, 0, -SETTLE), sides=False))
    m.stroke('Skirt', 'waist latch: press the grey plate back in; its hook closes over the bar under the torso, which can\'t lift off any more', kin.rot_move('latch', (0, *LATCH), (1, 0, 0), -LATCH_OPEN, sides=False))
    m.stroke('Chest', f'grille: it folds {GRL_FOLD:.0f} degrees on its hinge at the front of the hood, and hangs in front of the raised hood', kin.rot_move('grille', (0, *GRL), (1, 0, 0), GRL_FOLD, sides=False))
    m.stroke('Chest', 'nose: the rear half of the hood swings down on its hinge in front of the windshield, and lowers the front half with the grille below the windows: the robot\'s abs. The two halves of the hood close flat on each other behind it',
             kin.rot_move('spine', (0, *NOSE), (1, 0, 0), 180.0, sides=False), kin.rot_move('hood', (0, *FOLD), (1, 0, 0), -180.0, sides=False))
    m.stroke('Chest', f'headlights: each unit folds {LAMP_TURN:.0f} degrees back on its hinge beside the grille and lies along the side of the belly: the narrow waist', kin.rot_move('lamp_', (*LAMP_AX, 0), (0, 0, 1), LAMP_TURN))
    m.stroke('Chest', f'windshield: its two halves tilt {PEC_TILT:.0f} degrees forward on their hinges at the foot of the glass. The raked windows stand upright, their lower lip comes forward over the grille: the two sides of the chest', kin.rot_move('pec_', (0, *PEC_H), (1, 0, 0), PEC_TILT))
    m.stroke('Legs', f'ankles: each ankle tongue slides {ANKLE_SLIDE:.0f} mm out of its shin, taking the foot (detents at both ends)',
             kin.slide_move('ankle_', (0, ANKLE_SLIDE, 0)))
    m.stroke('Legs', f'wheel pods: pull the outer part of each shin, with its two wheels, {POD_OUT:.0f} mm out on its pivot', kin.slide_move('pod_', (POD_OUT, 0, 0)))
    m.stroke('Legs', 'wheel pods: turn each one 180 degrees, so the wheels come round to the back of the leg and the armour to its front', kin.rot_move('pod_', (0, *POD_AT), (1, 0, 0), 180.0))
    m.stroke('Legs', f'pod lock: press each pod {POD_OUT:.0f} mm back in; its two pegs drop into the shin, so it can\'t turn', kin.slide_move('pod_', (-POD_OUT, 0, 0)))
    m.stroke('Legs', f'toes: each toe (bumper with the toe lights) slides {TOE_SLIDE:.0f} mm forward out of the foot',
             kin.slide_move('toe_', (0, 0, -TOE_SLIDE)))
    m.stroke('Legs', f'heels: each heel (the top of the rear face) slides {HEEL_SLIDE:.0f} mm back on a tongue (detents at both ends)',
             kin.slide_move('heel_', (0, 0, HEEL_SLIDE)))
    m.stroke('Legs', 'boots: the outer side of each boot (tail corner with the mud flap) folds 90 degrees up on its hinge and stands beside the ankle', kin.rot_move('cheek_', (*CH_AX, 0), (0, 0, 1), -90.0))
    m.stroke('Legs', f'knees: each knee piece slides {KN_UP:.0f} mm up from behind the V and stands between its arms', kin.slide_move('knee_', (0, -KN_UP, 0)))
    m.stroke('Arms', 'arms: each side turns 90 degrees down on the shoulder joint: fender on top with the wheel behind it, forearm hanging', kin.rot_move('fender_', (24.0, *SHT), (1, 0, 0), -90.0))
    m.stroke('Arms', 'bumper ends: each folds 180 degrees round and lies flat behind its shoulder', kin.rot_move('bump_', (31.0, *BUMP_H), (1, 0, 0), 180.0))
    m.stroke('Arms', f'shoulder tops: slide the dark cap with the vent box {VUP:.0f} mm up out of the top of each shoulder', kin.slide_move('vent_', (0, -VUP, 0)))
    m.stroke('Arms', 'fender crowns: flip the crown of each fender 180 degrees in on its hinge; the wheel is bare, and its light grey side is the front of the upper arm', kin.rot_move('crown_', (CRH[0], 0, CRH[1]), (0, 1, 0), -180.0))
    m.stroke('Arms', f'shoulder blades: lift each blade (the hood\'s outer strip) {WPOP:.1f} mm forward on its post, up out of its bed', kin.slide_move('wing_', (0, 0, WPOP)))
    m.stroke('Arms', f'shoulder blades: turn each one {-WSWING:.0f} degrees: its back end swings up and out, beyond the wheel, and its front end with the amber lamp comes down beside the chest', kin.rot_move('wing_', (*WPIV, 0), (0, 0, 1), WSWING))
    m.stroke('Arms', f'blade lock: press each blade {WPOP:.1f} mm back in; the key under it drops into the second of its two slots, so it can\'t turn', kin.slide_move('wing_', (0, 0, -WPOP)))
    m.stroke('Arms', 'forearms: each cab side (door, window and roof edge) unfolds 180 degrees at the elbow and lies along the forearm', kin.rot_move('door_', (34.0, *DOOR_H), (1, 0, 0), -180.0))
    m.stroke('Arms', 'forearm shells: flip the outer face of each side tank 180 degrees over the silver boxes; its hidden side is the forearm\'s orange shell with the light grey plates', kin.rot_move('shell_', (SHX, 0, SHZ), (0, 1, 0), -180.0))
    m.stroke('Arms', f'forearm plates: slide the orange plate on the front of each forearm {FP_OUT:.0f} mm up over the hollow at the elbow', kin.slide_move('fplate_', (0, FP_OUT, 0)))
    m.stroke('Arms', f'fists: each fist slides {FIST_OUT:.1f} mm out of the end of the door, its outer half folded on top', kin.slide_move('fist_', (0, -FIST_OUT, 0)))
    m.stroke('Arms', 'fists: the outer half, with the ring and little finger, swings 180 degrees round beside the inner half', kin.rot_move('fing_', (FIST_AX[0], 0, FIST_AX[1]), (0, 1, 0), 180.0))
    m.stroke('Arms', f'fist lock: push each fist back in {FIST_BACK:.1f} mm; its peg drops into the end of the door, so it can\'t fold back', kin.slide_move('fist_', (0, FIST_BACK, 0)))
    m.stroke('Skirt', f'side skirts: flare out {FLARE:.0f} degrees', kin.rot_move('sskirt_', (SSH[0], 0, SSH[1]), (0, 1, 0), -FLARE))
    m.stroke('Skirt', f'side skirts: a blade slides {BLADE:.0f} mm down out of each', kin.slide_move('sblade_', (0, 0, -BLADE)))
    at = {q[0]: q for q in POSES}; mv = lambda k: kin.rot_move(at[k][2], at[k][3], at[k][4], at[k][5] * STANCE[k])
    m.stroke('Skirt', f'centre plate: its green tip slides {CTIP:.0f} mm down', kin.slide_move('ctip', (0, 0, -CTIP), sides=False))
    m.stroke('Legs', f"stance: turn each leg {STANCE['twist']} degrees out, swing it {STANCE['abd']} degrees to the side and roll its foot {STANCE['ank_z']} degrees in, one click each; the arms swing {STANCE['arm']} degrees forward, clear of the knees: the robot stands with its feet apart, soles flat", mv('twist'), mv('abd'), mv('ank_z'), mv('arm'))
    m.stroke('Head', 'roof: the middle of the cab roof and fairing opens 180 degrees back on its hinge; it is the top of the backpack',
             kin.rot_move('roof', (0, *HATCH), (1, 0, 0), -180.0, sides=False))
    m.stroke('Head', 'head: it swings 90 degrees up out of the cab with its collar, until the collar clicks level across the opening', kin.rot_move('neck', (0, *NECK), (1, 0, 0), -90.0, sides=False))

def build():
    m = kin.Model('H: Rover Mk II truck (step 1)')
    sc = shoulder_cut(1) + shoulder_cut(-1)
    m.add('waist', None, soft(waist()) + waist_deck(), 'frame')
    add_skirt(m)
    m.add('chassis', 'waist', soft(chassis()), 'frame')
    body = [(q - skirt_room(), c) for q, c in cab_grow(soft(cab()))]; fair = cab_grow(soft(fairing())); ub = union([q for q, _ in body])
    hatchp = sunk(body, True) + keep([(q - ub.translate([0.0, 0.0, SINK]), c) for q, c in fair]); full = body + keep([(q - ub, c) for q, c in sunk(fair)])
    dz = door_zone(0.25); dz = dz + dz.mirror([1, 0, 0])
    m.parts['chassis'] = kin.Part('chassis', 'waist', keep([(q - dz, c) for q, c in m.parts['chassis'].pieces]), 'frame')
    low, high = box(-60.0, 60.0, 0.0, 200.0, 0.0, SPLIT[0]), box(-60.0, 60.0, 0.0, 200.0, SPLIT[1], 150.0) + ring_step(True) - ring_ribs(0.3)
    fins = rnd(box(CRH[0] - 2.55, 40.0, 46.0, 73.2, CRH[1] - 2.95, CRH[1] + 2.45), 0.3); fins = fins + fins.mirror([1, 0, 0])      # room for the hinges of the fenders' crowns
    lowcut = sc + dz + fins + box(-40.0, 40.0, 40.0, 55.05, 30.0, 66.0) + cab_front_cut()
    back = box(-33.2, 33.2, 94.8, 120.0, 0.0, 70.0) + box(-40.0, 40.0, 40.0, 56.7, 30.0, 48.6)                                             # its back wall, inside the deck, is dark: on the robot it shows above the waist
    dk = box(-30.6, 30.6, 97.0, 114.0, 33.0, 62.0)                                                 # round the hollow for the folded nose the lower cab is dark
    cabp = [((q ^ low) - lowcut - back, c) for q, c in inner_dark(full)] + [((q ^ low ^ back) - lowcut, DARK) for q, c in full] + [(q - sc - fins, c) for q, c in cab_front() + cab_front_slats()]
    side = box(-36.0, 36.0, 56.6, 75.5, 30.0, 48.6) + box(-31.4, 31.4, 57.0, 75.5, 48.0, 60.4) + box(-31.4, 31.4, 75.0, 115.0, 30.0, 60.2) + box(-36.0, 36.0, 72.6, 75.5, 30.0, 60.0) + box(-31.6, 31.6, 54.0, 57.2, 52.8, 60.4); cabp = [(q - side, c) for q, c in cabp] + [(q ^ side, DARK if c != SILVER else c) for q, c in cabp]           # behind the shoulders it is dark: on the robot it is the recess beside the narrow belly
    cabp.append((rnd(hull([(s * x, y, z) for s in (1,) for x, y, z in ((14.9, 72.4, 33.6), (31.4, 72.4, 33.6), (31.4, 74.3, 33.6), (14.9, 74.3, 33.6), (14.9, 72.4, 31.0), (30.4, 72.4, 31.0), (30.4, 74.3, 31.0), (14.9, 74.3, 31.0))]), 0.3), DARK)); cabp.append((cabp[-1][0].mirror([1, 0, 0]), DARK))
    strut, pocket = belly_struts(); cabp = keep([(q - pocket - strut, c) for q, c in cabp] + [(union([q for q, _ in cabp]) ^ strut, GREY_D)])
    cabp = keep([(q - ring_step(False), c) for q, c in cabp]); foot = union([q for q, _ in cabp]) ^ box(-60.0, 60.0, 0.0, 200.0, SPLIT[0] - 0.6, SPLIT[0])
    ribs = ring_ribs() ^ M.extrude(foot.project(), 80.0)
    m.add('cab', 'chassis', _dark_in(dk, cabp) + [(ribs, DARK)] + chest_boss() + [(latch_bar(), GREY)], 'cab')
    hd, nk = head(), collar(); well = sunk(head_well(hd, nk)); hatch = sunk(roof_hatch(inner_dark(hatchp))); hd, nk = sunk(hd), sunk(nk)
    dr = cyl(((DRUM_X[0] + DRUM_X[1]) / 2, DRUM[0], DRUM[1]), 'x', DRUM[2] + 0.35, DRUM_X[1] - DRUM_X[0] + 0.8, 72); dr = dr + dr.mirror([1, 0, 0])      # clear of the elbow drums
    room = dr + dz + chest_room() + cyl((0.0, *NOSE), 'x', KN_R + 0.35, 2 * ARM_X + 0.6, 48) + well; front = pec_room()
    full = inner_dark(full)
    hol = box(-31.0, 31.0, 50.0, 74.4, SPLIT[1], 81.4) + box(-40.0, 40.0, 50.0, 75.0, 50.0, SPLIT[1] + 0.1) + both_solid(box(15.2, 35.0, 73.4, 110.9, SPLIT[1], 81.9))                                              # behind the windows, and along their foot, the upper cab is black
    hz_ = sunk(hatch_zone(0.3)); chestp = [((q ^ high) - room - front, c) for q, c in well_lining(full) + cab_core() + chest_trim() + cab_housing() + [(q - hz_, c) for q, c in roof_lamps()]] + [((q ^ high) - room, c) for q, c in nose_lugs() + [(pec_rib(), BLACK)]]
    m.add('chest', 'cab', _dark_in(hol, chestp) + both_sides([(q - dz, c) for q, c in pec_mount()]) + both_sides(stack_bracket()) + back_rack(), 'chest')
    m.side('pec_', 'chest', pec(), 'chest')
    m.add('roof', 'chest', hatch, 'chest')
    m.add('neck', 'chest', nk, 'chest')
    m.add('head', 'neck', hd, 'chest')
    m.add('spine', 'chest', spine(), 'hood')
    nc = nose_cuts(); m.add('hood', 'spine', keep([(q - nc, c) for q, c in nose_centre()]) + [(both_solid(cyl((9.2, *GRL), 'x', 0.8, 7.8, 40)), SILVER)], 'hood')
    m.add('grille', 'hood', keep([(q - knuckle_room(), c) for q, c in soft(grille())]) + [((grille_lug() + both_solid(M.sphere(0.4, 16).translate([H3_G[0] + 0.1, GRL[0], GRL[1] + 1.0]))) - cyl((0.0, *GRL), 'x', 0.8 + 0.3, 40.0, 40), GREY_D)] + grille_wings(), 'grille')
    m.side('slink_', 'cab', shoulder_link(), 'arm')
    door = door_armour(full)
    near = seam([q for q, _ in keep(cabp) + chest_boss() + keep(chestp) + door]) + box(30.0, 34.6, 73.0, 75.6, 33.9, 37.4) + box(29.9, 33.0, 74.9, 77.2, 32.6, 34.2) + box(33.0, 34.3, 73.0, 91.0, 33.2, 51.5) + \
        box(30.0, 34.3, 55.6, 58.5, 44.05, 46.0)       # 0.25 mm seam all round: the fender is a moving part
    m.side('fender_', 'slink_', keep([(q - near, c) for q, c in shoulder()]) + arm_pins(), 'fender')
    m.side('wing_', 'fender_', keep([(q - near, c) for q, c in wing_plate()]), 'fender')
    m.side('crown_', 'fender_', keep([(q - near, c) for q, c in crown()]), 'fender')
    m.side('vent_', 'fender_', vent(), 'fender')
    m.side('bump_', 'fender_', bumper_fold(), 'fender')
    m.side('lamp_', 'grille', headlight(), 'lamp')
    ton = lambda c: union([box(x - c, 0.5, 4.75 - c, 5.9 + 2 * c, z0 - c, z1 + c) for x, z0, z1 in ((-0.22, 10.8, 20.7),)])                 # side A's half of the centre bumper has a tongue that runs into side B's: no light through the seam
    for n, f in (('bump_A', lambda P: P + [(ton(0.0), BLACK)]), ('bump_B', lambda P: [(q - ton(0.3), c) for q, c in P])):
        p = m.parts[n]; m.parts[n] = kin.Part(p.name, p.parent, keep(f(p.pieces)), p.role)
    m.side('fwh_', 'fender_', front_wheel(), 'wheel')
    rest = seam([q.transform(kin.about((34.0, *DOOR_H), (1, 0, 0), -180.0)[:3].tolist()) for q, _ in door], (28.0, 33.5, 100.0, 111.0, 26.0, 33.0), (0.2, 0.2, 0.2))      # the unfolded door's roof edge clears the stack boxes
    m.side('farm_', 'fender_', keep([(q - rest, c) for q, c in forearm()] + [(q - near, c) for q, c in elbow_guard()]), 'arm')
    m.side('shell_', 'farm_', forearm_shell(), 'arm')
    m.side('door_', 'farm_', door, 'arm')
    m.side('fplate_', 'door_', forearm_plate(), 'arm')
    m.side('fist_', 'door_', fist(), 'arm')
    m.side('fing_', 'fist_', fist_half(), 'arm')
    m.side('sarm_', 'chest', stack_arm(), 'stack')
    m.side('stack_', 'sarm_', stacks(), 'stack')
    add_legs(m)
    add_strokes(m)
    five = (0.0, 0.25, 0.5, 0.75, 1.0); last = (0.6, 0.7, 0.8, 0.9, 1.0)                    # what the folding nose needs of the parts round it
    carve(m, 'chest', ['spine'], 'chest: the whole nose', five); carve(m, 'chest', ['spine', 'hood', 'grille'], 'nose: the rear half', (0.0, 0.2, 0.4) + last)
    carve(m, 'cab', ['spine'], 'chest: the whole nose', five); carve(m, 'cab', ['spine', 'hood', 'grille'], 'nose: the rear half', last); carve(m, 'waist', ['grille'], 'nose: the rear half', (0.8, 0.85, 0.9, 0.95, 1.0), 0.25)
    for s in 'AB': carve(m, 'pec_' + s, ['hood'], 'nose: the rear half', (0.75, 0.8, 0.85, 0.9, 0.95), 0.25, box(-15.3, 15.3, 0.0, 200.0, 0.0, 200.0))
    p = m.parts['cab']; m.parts['cab'] = kin.Part(p.name, p.parent, whole([(q - box(-29.4, 29.4, 109.0, 114.0, 36.0, 62.0), c) for q, c in p.pieces]), p.role)      # nothing thin left of its rear wall behind the folded nose
    for p in m.parts.values(): p.solid = p.solid.as_original()
    m.poses = POSES
    return m

# posable joints in robot mode: (key, label, part, point, axis, sign, lo, hi, clicks). A value v turns the part by sign * v
# degrees about the axis through the point (in its parent's frame); side B mirrors side A.
POSES = [
    ('hip', 'Hip swing (forward +)', 'hipj_', (12.0, HIP[0], HIP[1]), (1, 0, 0), -1, -45, 45, 15),
    ('twist', 'Thigh twist (toe out +)', 'tcap_', (TWIST_AX[0], CARRIER_Y0, TWIST_AX[1]), (0, 1, 0), -1, -30, 30, 15),
    ('abd', 'Leg out to the side', 'thigh_', (ABD_PIV[0], ABD_PIV[1], 35.5), (0, 0, 1), -1, 0, 30, 15),
    ('knee', 'Knee bend', 'kneeb_', (15.0, KNEE_AX[0], KNEE_AX[1]), (1, 0, 0), 1, 0, 90, 15),
    ('ank_x', 'Ankle: toe up +', 'anklb_', (15.0, ANK_A[0], ANK_A[1]), (1, 0, 0), -1, -15, 15, 15),
    ('ank_z', 'Ankle roll (+ keeps the sole flat with the leg out)', 'tail_', (ANK_B[0], ANK_B[1], 28.0), (0, 0, 1), 1, -15, 15, 15),
    ('fskirt', 'Front skirt lifts with the thigh', 'fskirt_', (19.4, *SKH), (1, 0, 0), -1, 0, 80, 5),
    ('bskirt', 'Back skirt lifts with the thigh', 'bskirt_', (19.0, *BFH), (1, 0, 0), 1, 0, 60, 5),
    ('sskirt', 'Side skirt swings out with the thigh', 'sskirt_', (SSH[0], 115.6, SSH[1]), (0, 1, 0), -1, 0, 15, 5),
    ('arm', 'Arm swing (forward +)', 'fender_', (24.0, *SHT), (1, 0, 0), 1, 0, 90, 15),
    ('elbow', 'Elbow bend', 'farm_', (36.0, *ELB), (1, 0, 0), 1, 0, 60, 30),
    ('head', 'Head turns (left +)', 'head', (0.0, 0.0, HEAD_AT[1] + HEAD_AX - SINK), (0, 1, 0), -1, -60, 60, HEAD_CLICKS)]

# named poses (values on the clicks): {key: (side A, side B)}; checked by pose_check_h.py, offered in the viewer
PRESETS = {      # every preset sits on lock positions (hip -45/0/45, knee 0/30/60/90), so the toy holds it; the arms are swung clear of the legs
    'Wide stance': {'abd': (30, 30), 'ank_z': (15, 15), 'twist': (15, 15), 'arm': (45, 45), 'elbow': (30, 30)},
    'Lunge': {'abd': (0, 0), 'twist': (0, 0), 'ank_z': (0, 0), 'hip': (45, 0), 'knee': (90, 0), 'ank_x': (0, -15), 'arm': (60, 45), 'elbow': (0, 30)},
    'Kneel': {'abd': (0, 0), 'twist': (0, 0), 'ank_z': (0, 0), 'hip': (45, 0), 'knee': (90, 0), 'ank_x': (15, 0), 'arm': (60, 30), 'elbow': (0, 60)},
    'Deep crouch': {'abd': (0, 0), 'twist': (0, 0), 'ank_z': (0, 0), 'hip': (45, 45), 'knee': (90, 90), 'ank_x': (15, 15), 'arm': (75, 75)},
    'Kick': {'abd': (0, 0), 'twist': (0, 0), 'ank_z': (0, 0), 'hip': (45, 0), 'knee': (0, 0), 'ank_x': (-15, 0), 'arm': (60, 45), 'elbow': (0, 30)},
    'Legs straight': {'abd': (0, 0), 'twist': (0, 0), 'ank_z': (0, 0), 'arm': (0, 0)},
    'Arms forward': {'arm': (90, 90)},
    'Guard': {'arm': (30, 60), 'elbow': (60, 30), 'head': (30, 30)}}

SKIRT_LIFT = ((0, 15, 30, 45), (0, 0, 5, 20))      # hip forward (deg) -> front skirt lift (deg)

BACK_LIFT = ((0, 15, 30, 45), (0, 20, 45, 60))       # hip back (deg) -> back skirt lift (deg)

TWIST_LIFT = ((0, 15, 30), (0, 0, 10))               # thigh twist toe-out (deg) -> side skirt pushed out (deg)

# locks: a joint off its lock positions is shown unlocked (hip: leg slid in along its pin; knee: key pushed out)
LOCKS = {'hip': ('hipj_', (-UNLOCK, 0.0, 0.0), HIP_LOCKS), 'knee': ('klock_', (KEY_TRAVEL, 0.0, 0.0), KNEE_LOCKS)}

def locked(key, v):
    return key not in LOCKS or any(abs(v - a) < 1e-6 for a in LOCKS[key][2])

TURNED = ('arm', 'elbow')      # joints on the torso, which has turned round: the robot's left arm is truck side B

def skirt_lift(hip):
    """How far (deg) a thigh swung `hip` degrees forward has pushed its front skirt up."""
    return float(np.interp(hip, SKIRT_LIFT[0], SKIRT_LIFT[1]))

def back_lift(hip):
    """How far (deg) a thigh swung `hip` degrees forward (negative: back) has pushed its back skirt up."""
    return float(np.interp(-hip, BACK_LIFT[0], BACK_LIFT[1]))

def side_lift(twist):
    """How far (deg) a thigh twisted `twist` degrees toe-out has pushed its side skirt out."""
    return float(np.interp(twist, TWIST_LIFT[0], TWIST_LIFT[1]))

def pose_moves(values, poses=POSES, unlock=()):
    """values: {key: (side A deg, side B deg)} -> kin moves in root-to-leaf order (apply with kin.apply on the robot pose). A leg joint that is not
    named keeps the angle it has in the robot's stance (STANCE).
    A lockable joint off its lock positions (or named in `unlock`) gets its unlock move first."""
    mv = []
    for key, (part, vec, _) in LOCKS.items():
        a, b = values.get(key, (0.0, 0.0))
        for suf, v in (('A', a), ('B', b)):
            if not locked(key, v) or key in unlock:
                mv.append(('slide', part + suf, tuple(np.array(vec) * ([1, 1, 1] if suf == 'A' else [-1, 1, 1])), None, None, None, False))
    for key, _, part, p, ax, sg, lo, hi, _c in poses:
        st = STANCE.get(key, 0.0); a, b = values.get(key, (st, st)); a, b = a - st, b - st
        if key in TURNED: a, b = b, a
        if key == 'fskirt':                                                                    # the rising thigh pushes the front skirt up
            a, b = (max(v, skirt_lift(h)) for v, h in zip((a, b), values.get('hip', (0.0, 0.0))))
        if key == 'bskirt':                                                                    # and the thigh swinging back pushes the back skirt up
            a, b = (max(v, back_lift(h)) for v, h in zip((a, b), values.get('hip', (0.0, 0.0))))
        if key == 'sskirt':                                                                    # the twisting thigh pushes the side skirt out
            a, b = (max(v, side_lift(t)) for v, t in zip((a, b), values.get('twist', (STANCE['twist'],) * 2)))
        if not part.endswith('_'):                                                                # a part in the middle (the head): one value
            if abs(a or b) > 1e-9: mv.append(('rot', part, tuple(p), tuple(ax), sg * (a or b), None, False))
            continue
        for suf, v in (('A', a), ('B', b)):
            if abs(v) > 1e-9:
                q = np.array(p, float) * ([1, 1, 1] if suf == 'A' else [-1, 1, 1])
                axv = np.array(ax, float) * ([1, 1, 1] if suf == 'A' else [1, -1, -1])
                mv.append(('rot', part + suf, tuple(q), tuple(axv), sg * v, None, False))
    return mv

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
