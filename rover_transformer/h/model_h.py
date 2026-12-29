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
import os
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
BRASS = (0.72, 0.53, 0.22)
GLASS_K = (0.05, 0.06, 0.075)
LAMP_W = (1.0, 0.93, 0.52)              # the white-hot core of a lit lamp (the shader makes it glow)
EYE = (0.66, 0.88, 1.0)                  # pale blue, for the robot's eyes (no other part has it)
LAMP_RW = (1.0, 0.45, 0.36)             # the bright core of a red tail lamp

# ------------------------------------------------------------------ key dimensions (from the sheet's side view)
L = 240.0
WR, WW = 21.0, 14.0                     # wheel radius, tyre width
WX = 46.0 - WW / 2                      # wheel centre X (side A): tyre X 32..46
AXLES = (48.0, 178.0, 221.0)            # front axle, rear tandem
ARCH_R = 23.4
CAB_Y1 = 112.0                          # cab back
ROOF_Z = 74.5
RB_Y0, RB_Y1 = 141.4, 242.0             # rear body (starts 0.4 mm behind the waist: the hip clearance)
HIP = (135.0, 35.5)                     # hip pin axis (Y, Z), along X, in the skirt: over the middle of the thigh
HIP_R, PIN_R, PIN_C = 5.6, 2.4, 0.4    # hip knuckle radius, pin radius, print-in-place clearance
LIFT, SETTLE = 29.2, 5.2                  # the torso rises this far on its post before it turns; turned, it drops back this far and its foot sinks into the skirt
POST_Y = 114.0                           # the torso's lift-and-turn post: vertical axis at this Y, X = 0
BLOCK_TOP = 56.0                         # top of the skirt's waist block (hidden in the deck and cab floor in truck mode)
UNLOCK = 1.6                             # the last bit of the stance slide pushes the hip's lock dogs home
SKH = (101.6, 38.0)                      # front skirt hinge (Y, Z), along X, hidden behind its plate
SSH = (30.4, 50.0)                       # side skirt hinge (X, Z), along Y, on its hanger
HANG_BARS = ((105.9, 109.3, 47.0, 53.8), (120.5, 124.3, 46.0, 50.4))   # the hanger's two flat guide bars (Y, Y, Z, Z)
BSH, BFH = (138.2, 54.0), (132.6, 54.4)     # back skirt (Y, Z), along X, stowed in the deck: the hinge of its brackets on the skirt's rear edge, and of its flap on the brackets
BS_TURN, BFLARE = -270.0, 26.0             # the brackets swing up, back and down behind the hips; the flap hangs this far out (deg)
BS_X, BRK_X = (6.3, 31.0), (6.9, 11.3)     # the brackets' part: full width; the arm that carries the torso's back (X)
BED_Z = 53.3                               # floor of the bed in the waist block's top that the back skirt lies in (truck)
LATCH, LATCH_OPEN = (137.4, 47.8), 28.0    # the waist latch's pivot (Y, Z), along X; its lower end pulls this far out (deg) to open it
SIDE_OUT, FLARE, BLADE = 8.8, 10.0, 17.0 # side skirts: slide out, flare (deg), blade slide
CTIP = 11.0                              # the centre plate's green tip slides this far down
STANCE = {'twist': 0, 'abd': 11, 'ank_z': 11, 'arm': 0, 'elbow': 30}   # the robot stands with its legs this far out, soles flat, its arms a little forward and its elbows bent, clear of the legs (deg, one click each): the values these joints have in the final pose
SHP = (55.7, 40.4)                         # shoulder shaft (Y, Z), along X, in the cab side: the shoulder link swings on it
SHT = (48.0, 21.0)                         # the shoulder joint (Y, Z): the front wheel's axle line; the link's tip carries the whole arm here
SH_OUT, SH_LOCK, SH_SWING = 27.2, 2.5, 148.0       # the whole side slides out, pushes back in to lock; swing of the link (deg)
SH_TEL = 12.0                              # and on along the shoulder pin: the shoulder's inner half fills the engine bay in truck mode, so it stands this much further out on the robot
SIDE_W = 4.0                               # the side panel, tank and stack boxes stand this much further out than first drawn: a wider forearm
FLARE_W = 2.0                              # and the wheel arch this much
ELB, ELB_R = (88.0, 22.5), 18.5            # elbow axis (Y, Z), along X, under the front wheel; what turns with the forearm in front of it stays this close to it, so it clears the tyre
DOOR_X, DOOR_Y, DOOR_Y1 = 15.6, 74.7, 101.0  # the lower door: everything outside |x| = 15.6 below the windows, from the door's front edge to its rear edge
DOOR_H = (99.3, 32.6)                      # its hinge on the elbow guard (Y, Z), along X, at its lower edge
HOOD_W, HOOD_END = 17.8, 46.4              # half width of the hood's centre piece, and its rear edge: it goes with the nose, the side pieces go with the fenders
FIST_OUT = 18.6                            # the fist slides this far out of the door's front edge
ROOF_UP, UP_X = 6.0, 1.08                  # the cab above the hood line: this much taller, and this much wider, than first drawn
SPLIT = (59.9, 60.3)                       # the cab splits here: top of the lower cab and the deck, underside of the upper cab (the chest)
CHEST_Y = 85.5                              # the upper cab, with the nose, turns about the vertical axis at this Y
RING = ((27.9, 58.0), (31.4, 56.6), (32.6, 54.1))         # a stepped joint between the two cabs: outside these radii from that axis the lower cab ends lower (radius, Z), and the upper cab and the windows' lips reach down over it
SINK = 3.0                                  # the stored head, its collar, the roof hatch and the fairing lie this much lower than first drawn
NOSE = (57.0, 63.9)                        # the nose's hinge (Y, Z), along X, in the foot of the windshield
FOLD = (29.2, 58.4)                        # the hood's middle folds here (Y, Z), along X, behind its scoops: its front half carries the grille, its rear half is the swing arm that lowers it below the windshield
GRL, GRL_FOLD = (9.2, 57.6), 90.0             # the grille's hinge (Y, Z), along X, under the cap of its chrome shell
PIPE_UP = 27.0                              # exhausts: they slide this far up on their rail before they swing in behind the cab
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
KNEE_AX = (186.0, 30.0)                 # knee pin (along X) at this Y, Z: in the drum at the bottom of the thigh, behind the knee guard
THIGH_SLIDE = 52.4                      # the shin slides down until its top is 13.4 mm under the knee pin: the knee block shows as the knee
ANK_A = (231.8, 28.0)                   # ankle pin for toe up / down (along X) at this Y, Z (foot frame)
ANK_B = (15.0, 237.2)                   # ankle pin for rolling the foot (along Z) at this X, Y
KEY_ANG = -65.0                         # knee lock key: its angle round the knee axis in the knee block (0 = +Y, towards +Z)
KEY_TRAVEL = 7.0                        # the key slides this far out (along +X) to unlock the knee
KEY_TOOTH_X = (16.8, 23.4)              # where its tooth sits in the knuckle when locked
ABD_CLICKS = (0, 11, 22, 33)            # the leg out to the side (deg)
ROLL = 11                               # the foot rolls this far to either side (deg, one click)
KNEE_LOCKS = (0, 30, 60, 90)            # knee angles the key can lock at
HIP_LOCKS = (-45, 0, 45)                # hip pose angles the stance dogs lock at (robot mode, legs slid out)
HIP_TEETH = (180.0, 225.0, 270.0)       # dog teeth on the hip knuckle's outer end (angles in the hip yoke)
HIP_SOCKETS = (45.0, 90.0, 135.0, 180.0, 225.0)      # sockets in the waist's outer lug face (135 is the load-bearing one)
FACE_DET = dict(twist=8.8, abd=9.0, ank_x=8.5, ank_z=9.6)   # face detents: bump radius from each axis
HIP_DET = 3.4                           # hip detents: bumps on the knuckle's end faces at this radius from the pin
MAG_R, MAG_D = 3.1, 2.2                 # magnet pockets for 6 x 2 mm disc magnets (press-fit after printing)
HOOD_Z = 38.7                               # the heel's hood starts here (Z)
HEEL_Z, HEEL_SLIDE = 51.4, 12.6         # the top of the rear face (above HEEL_Z) is the heel; it slides back this far
HEEL_TONGUE = (15.0, 23.4, RB_Y1 + 0.2, RB_Y1 + 4.6, 31.0, 52.0)
FOOT_CUT = 230.0                        # the shin's inner block below this (between the wheels) rides down with the foot
FOOT_Y0 = RB_Y1 - 0.2                   # the rear face starts here (on the foot block; the shin's outer edge is clipped clear)
ANKLE_TONGUE = (6.0, 24.0, 204.0, FOOT_CUT + 0.5, 18.0, 32.0)   # the foot's tongue in the shin frame (box)
ANK_DISC = (222.6, 25.0)                # the round joint covers on both sides of the ankle (Y, Z)
TOE_TONGUE = (3.5, 13.5, FOOT_Y0 + 1.3, FOOT_Y0 + 3.6, 22.5, 44.5)   # the toe's tongue in the foot's panel (box)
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

# ================================================================== the truck's front
def slab(poly, y0, y1, k=0.0):
    """A convex plate facing the front: outline poly (X, Z), from its face at y0 back to y1; the face's edges bevelled by k."""
    return hull([(x, y1, z) for x, z in poly] + [(x, y0 + k, z) for x, z in poly] + ([(x, y0, z) for x, z in offset_in(poly, k)] if k else []))

G_LOW, G_TOP, G_Y = (15.0, 21.4), (18.3, 59.6), -3.8        # the grille's frame: half width and Z at its foot and its top; its face (Y)
def grille_outline(d=0.0):
    """The frame's outline (X, Z), narrower towards the foot, its corners cut off; moved in by d."""
    (a, z0), (b, z1) = G_LOW, G_TOP; w = lambda z: a + (b - a) * (z - z0) / (z1 - z0)
    half = [(a - 2.8, z0), (w(z0 + 3.0), z0 + 3.0), (w(z1 - 5.2), z1 - 5.2), (b - 4.9, z1)]
    p = [(-x, z) for x, z in half] + half[::-1]
    return offset_in(p, d) if d else p

def grille_cap(c=0.0):
    """The rear part of the grille's top (grown by c), over the hinge: the frame's own outline down to where the hood begins; behind the frame it draws in, so its rear corners lie on the hood and not beside it."""
    (a, z0), (b, z1) = G_LOW, G_TOP; x = lambda z: b - 4.9 + (z1 - z) * 4.4 / 5.2; zb = 57.0
    return hull([(s_ * (x(zz) - d + c), yy, zz + (c if zz > zb + 1.0 else -c)) for s_ in (1, -1) for yy, zz, d in ((1.0 - c, zb, 0.0), (1.0 - c, z1, 0.0), (5.6 + 0.4 * c, zb, 0.0), (5.6 + 0.4 * c, z1, 0.0), (8.9 + c, z1, 2.6), (9.7 + c, z1 - 0.9, 2.6), (9.7 + c, zb, 2.6))])

BOW, BOW_Z, BOW_Y = 3.8, 55.0, 1.4                         # the grille's face curves in towards its foot: by up to BOW mm below BOW_Z; nothing behind BOW_Y moves
def abs_curve(q):
    def f(v):
        v = np.array(v); y, z = v[:, 1].copy(), v[:, 2]
        d = BOW * np.clip((BOW_Z - z) / (BOW_Z - G_LOW[1]), 0.0, 1.0) ** 1.6
        v[:, 1] = y + d * np.clip((BOW_Y - y) / (BOW_Y - G_Y), 0.0, 1.0)
        return v
    return q.refine_to_length(1.6).warp_batch(f)

def grille():
    """The grille, the robot's abs: one heavy grey frame with bevelled corners, a little narrower towards the foot, six broad slats that run from side to side in it, and a small
    vent scoop in its top bar, all one solid. Behind it is a hollow each side for the inner ends of the headlight blocks, on the robot; a black panel closes it to the front."""
    o = grille_outline(); inn = grille_outline(3.3); y = G_Y
    frame = slab(o, y, 1.5, 1.5) - slab(inn, y + 1.2, 3.0) - hull([(x, y - 0.1, z) for x, z in offset_in(o, 2.5)] + [(x, y + 1.25, z) for x, z in inn])
    n = 6; za, zb = inn[0][1] - 0.2, inn[3][1] + 0.2; p = (zb - za) / n; room = slab(grille_outline(3.0), -9.0, 5.0); slats = []
    for i in range(n):
        z = za + p * i + 0.55; h = p - 1.15
        slats.append(rnd(hull([(s * 20.0, yy, zz) for s in (1, -1) for yy, zz in ((y + 0.75, z + 0.4), (y + 0.5, z + h * 0.62), (y + 2.2, z + h), (0.4, z + h), (0.4, z - 0.1), (y + 1.4, z - 0.1))]), 0.2) ^ room)
    core = slab(grille_outline(1.0), 0.2, 1.5)                                                      # the black panel behind the slats
    mid = box(-3.6, 3.6, 1.0, 5.7, 37.0, 55.4) + box(-3.6, 3.6, 1.0, 3.6, 21.6, 37.5)                  # the spine that holds the headlight blocks' rails
    foot = hull([(s * x, yy, z) for s in (1, -1) for yy in (1.4, 3.6) for x, z in ((12.2, 21.5), (14.7, 24.4), (15.3, 27.5), (3.6, 33.2))])
    cap = grille_cap()                                                                              # the frame's top runs back over the hinge, its corners cut off like the frame's
    sc = rnd(hull([(s * w, yy, z) for s in (1, -1) for w, yy, z in ((6.8, y - 0.5, 56.6), (6.8, 1.0, 56.6), (5.6, y - 0.5, 60.3), (5.6, 0.4, 60.8), (4.4, 6.8, 59.9), (4.4, 6.8, 59.0))]), 0.3)
    mouth = hull([(s * w, yy, z) for s in (1, -1) for w, z in ((5.5, 57.3), (4.7, 59.7)) for yy in (y - 1.0, y + 1.4)])
    lou = union([box(-6.0, 6.0, y + 0.0, y + 1.6, z, z + 0.7) for z in (57.75, 58.75)]) ^ mouth
    tabs = both_solid(rnd(hull([(x, yy, z) for x, e_ in ((12.0, 0.0), (TAB_X, 0.5)) for yy in (1.5 + e_, 3.6 - e_) for z in (TAB_Z[0] + e_, TAB_Z[1] - e_)]), 0.2))      # tabs of its foot
    crown_ = (slab(o, 1.0, 7.0) - slab(grille_outline(3.3), 0.0, 9.0)) ^ box(-30.0, 30.0, 0.0, 5.6, 54.1, 70.0)      # its top is deeper: it closes the front of the hood
    grey = union([frame, crown_, cap, sc - mouth] + slats)
    return keep([(abs_curve(q), c) for q, c in [(grey, SILVER), (((core + mid) - grey) + ((mouth ^ box(-9.0, 9.0, y + 1.2, 1.0, 50.0, 62.0)) - lou), BLACK), (lou, GREY_D), (foot - grey, BLACK), (tabs, GREY_D)]])

TAB_X, TAB_Z = 16.9, (23.4, 26.0)                           # tabs on the grille's foot: they run into grooves in the skirt, and hold the torso down on it
# ---- the headlight blocks
LAMP_SL = (-11.4, 0.0, 5.9)                                 # each headlight block slides this far in and up behind the grille's frame
LAMP_MT = -1.0                                              # the ledges over and under its lamps stand this far in front of its face
LAMP_Z = (28.2, 46.8)                                       # a block's height in the truck
LAMP_P = ((15.4, 1.9), (40.4, 1.9), (47.4, 7.2), (47.4, 9.4))   # its face in plan (X, Y): flat, then the bevelled corner of the truck
def lamp_plan(d=0.0, back=True):
    """The block's plan, its face moved back by d: a thin inner half that fits behind the grille, a deeper outer half (two convex pieces)."""
    (x0, y0), (x1, _), (x2, y2), (_, y3) = LAMP_P; n = np.array([x2 - x1, y2 - y0]); n = n / np.linalg.norm(n); c = d * (1.0 - n[1]) / n[0] if d else 0.0
    f = [(x0, y0 + d), (x1 - c, y0 + d), (x2, y2 + d / n[0]), (x2, y3)]
    return [[f[0], (33.0, y0 + d), (33.0, 5.7), (x0, 5.7)], [(32.4, y0 + d)] + f[1:] + [(32.4, y3)]]

def lamp_bar(z0, z1, d, k=0.0, dk=0.0, xa=-9.0, xb=99.0):
    """A band of the headlight block from z0 to z1, its face d behind the block's; its edges bevelled by k in height and dk in depth; cut to X = xa..xb."""
    q = union([hull([(x, y, z) for x, y in a for z in (z0, z1)] + [(x, y, z) for x, y in b for z in (z0 + k, z1 - k)]) for a, b in zip(lamp_plan(d + dk), lamp_plan(d))])
    return q ^ box(xa, xb, -9.0, 30.0, z0 - 1.0, z1 + 1.0) if xa > -9.0 or xb < 99.0 else q

LAMP_E = ((40.4, 28.2), (45.8, 43.0))                         # the outer end of its lamps (X, Z): it slants, so on the robot the waist narrows downwards; the fender's corner stands beside it
def lamp_past(d=0.0, z0=20.0, z1=43.0):
    """What lies outside the slanting end of the lamps (moved out by d), up to the grey cap."""
    (xa, za), (xb, zb) = LAMP_E; x = lambda z: xa + (xb - xa) * (z - za) / (zb - za) + d
    return hull([(x_, y, z) for y in (-9.0, 30.0) for x_, z in ((x(z0), z0), (x(z1), z1), (60.0, z0), (60.0, z1))])

def lamp_faces():
    """Its back runs forward a little towards the outer end, and its underside rises: straight gaps would let light through from side to side."""
    z0, z1 = LAMP_Z; y1 = LAMP_P[3][1]
    return hull([(x, y, z) for z in (z0 - 5.0, z1 + 5.0) for x, y in ((40.0, y1), (47.4, y1 - 0.9), (60.0, y1 - 2.4), (60.0, y1 + 3.0), (40.0, y1 + 3.0))]) \
        + hull([(x, y, z) for y in (-9.0, 30.0) for x, z in ((35.0, z0), (42.0, z0 + 1.1), (60.0, z0 + 1.1), (60.0, z0 - 3.0), (35.0, z0 - 3.0))])

def lamp_back(x0=29.0, x1=49.0, d=0.0):
    """The rear half of the cap's top falls backwards, out of the way of the window's chin on the robot (d: moved up by that much)."""
    return px(x0, x1, [(3.6, 46.9 + d), (10.0, 44.0 + d), (14.0, 44.0 + d), (14.0, 49.0), (3.6, 49.0)])

def lamp_cover(c=0.0):
    """The fender's lip that lies on it (grown by c), under the hood's side piece, with a tongue up into that piece: no light through the seam."""
    p = [(33.0, 6.4), (39.8, 6.4), (47.3, 11.8), (47.3, 13.0), (33.0, 13.0)]
    lip = (lamp_back(33.0, 47.3, 0.3) ^ pz(40.0, WZ - 0.28, p)) if not c else M()
    return lip + (lamp_back(34.0 - c, 38.6 + c, 0.3 - c) ^ box(30.0, 40.0, 7.0 - c, 12.0 + c, 44.0, 48.2 + c))

def headlight():
    """Side A headlight, one block beside the grille: a grey cap on top, under it one tall amber lamp sunk in a black housing, and a narrow second lamp in an orange foot. Its inner end is tucked behind the grille's
    frame, its outer end slants in towards the foot. It slides on a slanting rail behind the grille: on the robot its inner half is hidden there and its lamps stand one above the other beside the abs."""
    z0, z1 = LAMP_Z; zf, zc = 33.0, 43.0; past = lamp_past()
    cap = lamp_bar(zc, z1, 0.0, 0.7, 0.7); foot = lamp_bar(z0, zf, 0.2, 0.6, 0.6); black = lamp_bar(zf - 0.1, zc + 0.1, 0.3)
    a, b = 34.7, 42.2; pit = lamp_bar(a, b, -0.2, xa=17.6) - lamp_bar(a - 1.0, b + 1.0, 1.0) - lamp_past(-1.3)
    P = []
    for lo, hi in ((35.0, 38.0), (38.9, 41.9)):                                                  # two long lamps, one above the other, their fronts blunt ridges from end to end
        m_ = (lo + hi) / 2; P += [(lamp_bar(m_ - 0.45, m_ + 0.45, 0.05, 0.2, 0.2, 21.0) - lamp_past(-4.2), LAMP_W), (lamp_bar(lo, hi, 0.2, (hi - lo) / 2 - 0.55, 1.2, 18.0) - lamp_past(-1.6), AMB)]
    c, d = 29.0, 32.4; h = (d - c) / 2; spit = lamp_bar(c - 0.4, d + 0.4, -0.2, xa=18.8) - lamp_bar(z0 - 1.0, zf + 1.0, 1.1) - lamp_past(-1.1)
    low = lamp_bar(c, d, 0.32, 0.5, 0.6, 19.2) - lamp_past(-1.5)                                 # under them the third, in three slanting louvres
    bars = union([hull([(x0 + (z - c) * 0.75 + e, y, z) for e in (0.0, 1.5) for y in (-9.0, 30.0) for z in (c - 1.0, d + 1.0)]) for x0 in (24.6, 31.6)])
    P += [(low ^ bars, ORANGE), (lamp_bar(c + h - 0.3, c + h + 0.3, 0.22, xa=21.0) - lamp_past(-3.4) - bars, LAMP_W), (low - bars, AMB)]
    B = stacked(P + [(cap, SILVER), (foot - spit, ORANGE), (black - pit, BLACK)])
    body = lamp_bar(z0, z1, 0.0)
    P = [((q ^ body), c) for q, c in B] + [(((lamp_bar(z0 + 0.6, z1 - 1.2, 1.0) - union([q for q, _ in B])) ^ body), BLACK)]
    sl = lamp_slot() + past + lamp_faces() + lamp_back(); return keep([(q - sl, c) for q, c in P])

def lamp_corner(g=0.35):
    """The fender's corner outside the headlight's slanting end, flush with it: orange, like the frame round the lamps; and the step that closes the seam behind the grey cap."""
    (z0, z1), zt, y1 = LAMP_Z, LAMP_E[1][1] - g, LAMP_P[3][1]; zb = z0 + 0.95; low = box(0.0, 47.4, -9.0, 30.0, zb, zt)
    q = (lamp_bar(z0, zt, 0.2) + hull([(x, y, z) for x, y in ((40.0, 8.6), (47.4, 8.6), (47.4, 10.4), (40.0, 10.4)) for z in (zb, zt)])) ^ lamp_past(g, z1=zt) ^ low
    return q + hull([(x, y, z) for x, y in ((40.0, y1 + 0.4), (47.4, y1 - 0.5), (47.4, 10.6), (40.0, 10.6)) for z in (zt - 1.0, z1 + 0.1)])

LR_AT, LR_S, LR_Y = (3.0, 50.0), (22.0, 25.0), (3.9, 5.5)    # its rail on the grille: where it starts (X, Z), where its end widens to a stop (mm along it), its front and back (Y)
LR_A, LR_L = np.degrees(np.arctan2(LAMP_SL[2], -LAMP_SL[0])), float(np.hypot(LAMP_SL[0], LAMP_SL[2]))      # it falls outwards by this angle (deg); the slide's length
def on_rail(q):
    """A solid drawn along the headlight's rail (X = mm along it, Z = height across it), put in its place on the grille."""
    return q.rotate([0.0, LR_A, 0.0]).translate([LR_AT[0], 0.0, LR_AT[1]])

def lamp_rail(c=0.0, back=0.0):
    """Side A: the rail behind the grille that a headlight block slides on (grown by c): a dovetail, wider at its outer end, so the block can't come off."""
    y0, y1 = LR_Y; f = lambda x0, x1, a, b: hull([(x, y, s * h) for s in (1, -1) for x in (x0, x1) for y, h in ((y0 - c, a + c), (y1 + c, b + c), (y1 + c + back, b + c))])
    return f, (1.9, 1.1), (2.5, 1.7)

def lamp_slot():
    """Cut from a headlight block: the rail's path, with the clicks for truck and robot."""
    f, n, w = lamp_rail(SC, 1.0); s0, s1 = LR_S
    q = f(8.0, s1 + SC, *n) + f(s0 - SC, s1 + LR_L + 0.4, *w) + union([M.sphere(0.7, 16).translate([19.0 + d, LR_Y[0] - SC + 0.15, 0.0]) for d in (0.0, LR_L)])
    return on_rail(q)

def grille_wings():
    """The grille part's side of the headlight blocks' slides: a rail each side with its click bump."""
    f, n, w = lamp_rail(); return both_sides([(on_rail(f(0.0, LR_S[1], *n) + f(*LR_S, *w)), BLACK), (on_rail(M.sphere(0.5, 16).translate([19.0, LR_Y[0], 0.0])), BLACK)])

def headlight_zone(c=0.0):
    """Side A: the room of the headlight block and its rail in the truck (grown by c). Nothing of the shoulder stands ahead of its back, or it could not slide out sideways."""
    z0, z1 = LAMP_Z; return box(-1.0, 60.0, -9.0, LAMP_P[3][1] + c, z0 - c, z1 + c)

# ---- the hood's centre piece
HOOD_T, HOOD_B = 58.15, 55.0                               # its top (just under the fold's plane) and underside
LIP_Y, TNG = 45.0, (15.3, 50.0)                            # the front edge of the windows' lower lips; between them the centre piece runs on to the windshield as a tongue (half width, rear end)
HOOD_F = 1.7                                               # its front end is this much lower: the hood rises to the windshield
RAMP = (9.6, 11.4, 21.0, 27.1)                              # the rise in front of the fold's barrel: half width on top, at its foot; where it begins and where it is as high as the barrel (Y)
RISE = (34.5, 45.4, 1.1)                                    # behind the fold the hood rises again to the foot of the windows: from, to (Y), by this much
def hood_mid(rear, c=0.0):
    """One half of the hood's centre piece, front or rear of the fold: plain orange with one broad bevel along each side, rising from the grille to the windshield. A black vent field lies in the rear half; the
    fold's barrel is the end of a low scoop in front of it."""
    T, B = HOOD_T, HOOD_B; fy, fz = FOLD; W = HOOD_W; v = 3.6; e = 1.9; P = []; r0, r1, ra, rb = RAMP; zt = fz + FOLD_R - 0.1
    if rear:
        a, b = fy + 0.25, HOOD_END; ya, yb, up = RISE; k = up / (yb - ya); tilt = lambda q: q.transform([[1, 0, 0, 0], [0, 1, 0, 0], [0, k, 1, -k * ya]])
        body = hull([(s * w, y, z) for s in (1, -1) for y in (a, b) for w, z in ((W, B), (W, T - e), (W - v, T))])
        body = body + hull([(s * w, y, z) for s in (1, -1) for w, y, z in ((TNG[0], b - 1.5, B), (TNG[0], TNG[1], B), (TNG[0], b - 1.5, T - e + 0.6), (TNG[0], TNG[1], T - e + 0.6), (W - v, b - 1.5, T), (W - v, TNG[1], T))])
        body = body + hull([(s * w, y, z + d) for s in (1, -1) for w, d in ((W - v, 0.0), (W, -e)) for y, z in ((ya, T - 0.02), (yb, T + up), (46.35, T + up), (46.35, T - 1.2), (ya, T - 1.2))])
        body = body + hull([(s * x, y, z) for s in (1, -1) for x in (W - v,) for y, z in ((44.0, T), (yb, T + up), (47.9, T + up + 0.3), (47.9, T - 1.0), (44.0, T - 1.0))])      # it rises to the foot of the windows
        tilt_cut = union([tilt(box(-9.5, 9.5, y, y + 1.0, T - 0.45, T + 1.0)) for y in (38.6, 41.6, 44.6)])          # three shallow louvre lines, plain orange: no dark field, no hole
        bed = hull([(s * x, 2 * fy - y, 2 * fz - z - g) for s in (1, -1) for x, y, z, g in ((r1 + 0.3, ra - 0.6, T - 1.0, 0.12), (r1 + 0.3, rb + 0.3, T - 0.4, 0.45), (r0 + 0.4, ra - 0.6, T - 0.7, 0.12), (r0 + 0.4, rb - 0.2, zt, 0.45), (r0 + 0.4, rb + 0.3, zt, 0.45), (r1 + 0.3, ra - 0.6, T - 6.0, 0.12), (r1 + 0.3, rb + 0.3, T - 6.0, 0.12))]) - hull([(s * x, 2 * fy - y, z) for s in (1, -1) for x, z in ((SCP[0] - 0.4, 2 * fz - SCP[2] - 0.45), (SCP[1] - 0.4, 2 * fz - zt - 0.45), (SCP[0] - 0.4, 40.12)) for y in (ra - 2.0, rb + 1.0)])      # the scoop lies in here once the hood is folded
        body = body - both_solid(box(ARM_X + 0.1, TNG[0] - 0.9, 49.0, 60.0, T - 0.75, T + 5.0))
        P += [(body - tilt_cut - bed, ORANGE)]
    else:
        a, b, f = 6.5, fy - 0.25, HOOD_F
        body = hull([(s * w, y, z) for s in (1, -1) for w, y, z in ((W - 1.0, a, B - 0.6), (W - 1.0, a, T - f - e - 0.3), (W - v - 1.0, a + 0.5, T - f - 0.3), (W, a + 3.0, B - 0.4), (W, a + 3.4, T - f * 0.86 - e), (W - v, a + 3.8, T - f * 0.86), (W, b, B), (W, b, T - e), (W - v, b, T), (W - v, b - 1.5, T))])
        top = lambda y: T - f * 0.86 * (b - 1.5 - y) / (b - 1.5 - a - 3.8)
        scoop = hull([(s * x, y, z) for s in (1, -1) for x, y, z in ((r1, ra, top(ra) - 0.05), (r0, ra, top(ra) - 0.05), (r0, rb - 0.4, zt), (r0, rb, zt), (r1, rb, T - 0.1), (r1, ra, T - 2.4), (r1, rb, T - 2.4))]) - scoop_dip()
        P += [(body + scoop, ORANGE)]
    lowp = box(-40.0, 40.0, 0.0, 60.0, 40.0, (T - e - (0.0 if rear else HOOD_F)) - 0.4); P = keep([(q - lowp, c_) for q, c_ in P] + [(union([q for q, _ in P]) ^ lowp, DARK)])                     # dark below its bevel: on the robot these sides show beside the grille
    return P

FOLD_R = 1.8                                               # the fold's barrel, a black bar across the hood
SCP = (2.9, 4.5, 58.95)                                     # the dip along the middle of the scoop: half width at its floor and at its top, its floor (Z)
def scoop_dip():
    return hull([(s * x, y, z) for s in (1, -1) for x, z in ((SCP[0], SCP[2]), (SCP[1], FOLD[1] + FOLD_R), (SCP[1], 70.0)) for y in (10.0, FOLD[0] + 6.0)])

FOLD_A, FOLD_B = ((0.0, 4.6), (7.7, 10.4)), ((4.9, 7.4),)     # its knuckles on the hood's front half, on its rear half (X)
# ---- the mudguard's top and rear slope
# ================================================================== front: bumper, grille, lamps, hood, fenders
def _disc(x0, x1, y, z, r, n=48):
    return cyl(((x0 + x1) / 2, y, z), 'x', r, x1 - x0, n)

def in_grille(p):
    """A grille-part point (or solid) of the truck, moved to where it is on the hood once the grille has folded down on it."""
    T = kin.about((0.0, *GRL), (1, 0, 0), GRL_FOLD)
    return p.transform(T[:3].tolist())

def barrel_end():
    """Cut from the fold's outermost knuckles: their ends run down to the hood at an angle."""
    y, z = FOLD; t = np.linspace(0, 2 * np.pi, 49)[:-1]; f = lambda r0, r1: hull([(x, y + r * np.cos(a), z + r * np.sin(a)) for x, r in ((8.6, r0), (10.5, r1)) for a in t])
    return (f(3.5, 3.5) - f(FOLD_R + 0.02, 1.15)) ^ box(8.6, 11.0, 0.0, 60.0, z - 0.3, 70.0)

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
    y, z = NOSE
    P = hood_mid(True)
    w = ARM_X; kn = hull([(x, y + KN_R * np.cos(t), z + KN_R * np.sin(t)) for x in (-w, w) for t in np.linspace(0, 2 * np.pi, 49)[:-1]] + [(x, *q) for x in (-w, w) for q in ((48.0, HOOD_B), (54.9, HOOD_B), (51.6, HOOD_T))])       # a narrow neck up to the hinge, between the two windows
    kn = kn - box(-6.0, 6.0, 40.0, 51.6, HOOD_T, 80.0)                                # clear of the grille's top, folded on it
    front = box(-6.0, 6.0, 40.0, 70.0, HOOD_T - 0.6, 80.0)
    P.append((kn ^ front, ORANGE)); P.append((kn - front, BLACK)); P.append((fold_barrel(FOLD_B), ORANGE))
    cut_ = rib_slot() + fold_barrel(FOLD_A, 0.3) + cyl((0.0, y, z), 'x', 1.45 + SC, 30.0, 48) + cyl((0.0, *FOLD), 'x', 1.0, 40.0, 40) + both_solid(hull([(x, 2 * FOLD[0] - y_ + (H3_R + 0.35) * np.cos(t), 2 * FOLD[1] - z_ + (H3_R + 0.35) * np.sin(t)) for x in (5.1, 12.1) for y_, z_ in (GRL, (12.0, 56.0)) for t in np.linspace(0, 2 * np.pi, 41)[:-1]]))      # (the last one: dents for the grille's hinge, folded on it)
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

H3_F, H3_G, H3_R = (5.4, 8.2), (8.5, 11.8), 1.8            # the grille's hinge: knuckles on the hood's front half, lugs on the grille (|X|); their radius

def nose_centre():
    """The front half of the hood's centre piece. It keeps its attitude while the swing arm lowers it, so on the robot it hangs upright under the chest,
    folded flat against the rear half and hidden behind the grille."""
    y, z = GRL; y1 = FOLD[0] - 0.25
    P = hood_mid(False)
    P.append((fold_barrel(FOLD_A) - scoop_dip().translate([0.0, 0.0, 0.45]) - both_solid(barrel_end()), ORANGE)); P.append((both_solid(cyl((5.0, *FOLD), 'x', 0.75, 10.0, 40)), SILVER))
    a, b = H3_F
    P.append((both_solid(hull([(x, y + H3_R * np.cos(t), z + H3_R * np.sin(t)) for x in (a, b) for t in np.linspace(0, 2 * np.pi, 41)[:-1]] + [(x, yy, zz) for x in (a, b) for yy, zz in ((12.4, 56.6), (12.4, 55.2), (9.4, 55.2))])), ORANGE))
    return P

def nose_cuts():
    """Cut from the hood's front half: the grille's lugs as they turn, the fold's other knuckles, and the clicks of the grille's hinge (truck, folded)."""
    y, z = GRL
    c = [both_solid(cyl((sum(H3_G) / 2, y, z), 'x', H3_R + 0.3, H3_G[1] - H3_G[0] + 0.6, 56)), fold_barrel(FOLD_B, 0.3)]
    c.append(both_solid(swept(grille_lug(0.3), GRL, 0.0, GRL_FOLD) ^ box(0.0, 30.0, 0.0, 30.0, 40.0, 70.0)))
    c += [M.sphere(0.6, 16).translate([s * H3_F[1], y + dy, z + dz]) for s in (1, -1) for dy, dz in ((0.0, 1.35), (-1.35, 0.0))]
    c.append((box(-14.0, 14.0, 0.0, 10.05, 50.0, 61.0) + swept(grille_cap(0.4), GRL, 0.0, GRL_FOLD) + both_solid(in_grille(px(12.0, HOOD_W + 1.0, [(1.0, 54.0), (6.0, 54.0), (6.0, 58.0), (1.0, 58.0)])))) - both_solid(cyl((sum(H3_F) / 2, y, z), 'x', H3_R, H3_F[1] - H3_F[0] + 0.01, 56)))          # where the cap of the grille goes as it folds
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


# ---- the bumper
BUMP_H, BUMP_KN = (8.4, 14.8), (28.3, 33.7)                 # its hinge (Y, Z), along X, behind its face; the shoulder's knuckle there
BUMP_Y, BUMP_Z = -4.6, (8.8, 20.6, 27.6)                    # its face; its underside, the top of its middle, the top of its ends
BUMP_X, BUMP_B = (34.4, 47.4), ((15.5, 24.8), (15.5, 14.0), (13.2, 8.8))      # where the bevelled corner starts and ends (X); its rear edge at the side (Y, Z)
def bumper_half():
    """Side A half of the bumper, one piece from the middle round the corner: a low middle under the grille's foot, a higher end beside it whose edge slopes away from the grille, bevelled along the top and with a
    large bevelled corner; sunk in it a black fog lamp field, the dark number field and a tow hook, and a thin amber line."""
    y, (z0, zm, z1) = BUMP_Y, BUMP_Z; xc, xe = BUMP_X; gx = lambda z: 15.8 + (z - zm) * 0.62
    face = lambda d, x0: [(x0, y + d), (xc - d * 0.42, y + d), (xe - d * 0.95, 5.0 + d * 0.3), (xe - d * 0.95, 9.0), (x0, 9.0)]
    end = hull([(x, yy, z) for z, d in ((z0, 1.8), (z0 + 1.8, 0.0), (23.6, 0.0), (z1, 3.2)) for x, yy in face(d, gx(z) if z > zm else 15.8)])
    side = hull([(x, *p) for x in (40.4, xe) for p in BUMP_B[:2] + ((13.2, 10.6), (6.0, 10.6), (6.0, 24.0), (8.0, z1), (9.6, z1))] + [(x, *p) for x in (40.4, xe - 1.6) for p in (BUMP_B[2], (6.0, 8.8), (6.0, 26.4))]) ^ hull([(x, yy, z) for z, d in ((z0, 1.7), (z0 + 1.8, 0.0), (23.6, 0.0), (z1, 3.2)) for x, yy in ((30.0, 40.0), (30.0, -20.0), (xe - d * 0.95, 40.0), (xe - d * 0.95, -20.0))])
    mid = hull([(x, yy, z) for x in (0.0, 22.0) for yy, z in ((y + 1.8, z0), (y, z0 + 1.8), (y, zm - 1.4), (y + 1.3, zm), (3.4, zm), (3.4, z0))])
    end = end + hull([(x, yy, z1 - 0.8) for x, yy in ((36.4, 2.6), (43.2, 7.4), (43.2, 9.0), (36.4, 9.0))] + [(36.4, 2.6, z1 - 0.05), (36.4, 9.0, z1 - 0.05)] + [(x, yy, z1 + 1.05) for x, yy in ((42.0, 6.9), (43.2, 7.8), (43.2, 9.0), (42.0, 9.0))])
    fld = [(19.4, 0.6), (33.0, 0.6), (36.0, 2.7), (36.0, 7.4), (19.4, 7.4)]; lou = union([box(17.0, 40.0, yy, yy + 0.75, z1 - 1.3, z1 - 0.25) for yy in (1.55, 3.0, 4.45, 5.9)])
    back = box(0.0, 24.0, 3.3, 5.6, 9.6, 21.0) + box(0.0, 18.2, 3.3, 5.6, 20.9, z1 + 0.4)                                                       # a black wall behind the seams round the grille's foot
    fog = [(21.4, 12.8), (33.2, 12.8), (34.4, 14.0), (34.4, 20.0), (32.0, 22.4), (22.6, 22.4), (21.4, 21.2)]
    pit = hull([(x, y - 0.1, z) for x, z in offset_in(fog, -0.9)] + [(x, y + 0.9, z) for x, z in fog]) + slab(fog, y + 0.8, y + 3.2)
    lens = slab([(23.8, 15.0), (32.0, 15.0), (32.0, 20.0), (23.8, 20.0)], y + 1.3, y + 3.6, 0.7)
    num = [(-1.0, 10.9), (8.6, 10.9), (9.4, 11.7), (9.4, 18.1), (8.6, 18.9), (-1.0, 18.9)]; npit = slab(num, y - 0.1, y + 1.4)
    npl = slab([(-1.0, 12.4), (7.6, 12.4), (7.6, 17.4), (-1.0, 17.4)], y + 0.55, y + 2.0, 0.4)
    hook = rnd(hull([(x, yy, z) for x in (12.0, 14.6) for yy, z in ((y - 1.0, 10.4), (y - 1.4, 12.0), (y - 1.4, 16.0), (y - 0.6, 18.4), (y + 1.4, 18.4), (y + 1.4, 10.4))]), 0.3) - rbox(11.0, 16.0, y - 0.7, y + 0.1, 12.0, 14.2, 0.2)
    amb = slab([(22.4, 10.4), (33.6, 10.4), (33.6, 11.5), (22.4, 11.5)], y - 0.2, y + 1.0, 0.15)
    sink = pz(z1 - 1.0, z1 + 3.0, fld); dark = pz(z1 - 1.5, z1 - 1.0, fld)
    grey = (end + side + mid) - pit - npit - sink; tab = box(0.0, TAB_X + 0.4, 1.0, 3.9, TAB_Z[0] - 0.4, 40.0) + box(0.0, 15.7, 1.0, 3.9, 21.1, 40.0)
    P = stacked([(hook, BLACK), (amb, AMB), (dark, BLACK), (lou ^ pz(z1 - 1.5, z1, fld), GREY_D), (grey, SILVER), (lens, DARK), (npl, DARK), ((pit + npit) ^ slab([(-1.0, 10.0), (40.0, 10.0), (40.0, 27.0), (-1.0, 27.0)], y + 1.3, y + 4.4), BLACK), (back ^ box(0.0, 60.0, 4.5, 60.0, 0.0, 60.0) - union([box(1.5, 16.6, 5.0, 9.0, zz, zz + 0.7) for zz in (22.4, 24.2, 26.0)]), GREY_L), (back, BLACK)])
    return [((q ^ box(0.12, 60.0, -20.0, 40.0, 0.0, 60.0)) - tab, c) for q, c in P] + [(px(*BUMP_L, bump_lip()), BLACK)]

BUMP_L = (42.2, 43.7)
def bump_lip(c=0.0):
    """A lip on the bumper's rear edge, behind the panel of the mudguard (Y, Z): no light through the seam from the side."""
    return offset_in([(13.0, 10.2), (16.1, 10.8), (16.9, 13.0), (17.1, 15.3), (16.7, 17.4), (15.6, 20.2), (13.0, 21.4)], -c)

def bumper_zone(c=0.0):
    """Side A's half of the bumper in the truck (grown by c), as convex pieces."""
    y, (z0, zm, z1) = BUMP_Y, BUMP_Z; xc, xe = BUMP_X; k = 0.6 * c
    q = pz(z0 - c, z1 + c, [(14.0 - c, y - c), (xc + k, y - c), (xe + c, 5.0 - k), (xe + c, 9.0 + c), (14.0 - c, 9.0 + c)]); s = px(40.4 - c, xe + c, [(6.0, z0 - c), (13.2 + k, z0 - c), (15.5 + c, 14.0 - k), (15.5 + c, 24.8 + k), (9.6 + k, z1 + c), (6.0, z1 + c)])
    return [q, s, hull([(x, yy, z) for x, z in ((35.0 - c, z1 - 1.0), (35.0 - c, z1 + c), (42.0, z1 + 1.1 + c), (44.4 + c, z1 + 1.1 + c), (44.4 + c, z1 - 1.0)) for yy in (-0.6, 9.0 + c)]), box(-1.0, 24.0, y - c, 3.4 + c, z0 - c, zm + c), box(-1.0, 24.0 + c, 3.3 - c, 5.6 + c, 9.6 - c, z1 + 0.4 + c), px(BUMP_L[0] - c, BUMP_L[1] + c, bump_lip(c))]

def bumper_fold():
    """Side A half of the bumper: it folds 180 degrees under the front corner on its hinge, so on the robot it lies across the back of the shoulder, a light grey band."""
    y, z = BUMP_H; x0, x1 = BUMP_KN; w = SC
    P = [(q - box(x0 - w, x1 + w, y - 2.6, 30.0, 0.0, BUMP_Z[2] - 2.4), c) for q, c in bumper_half()]                                       # the knuckle's arm passes here as it folds
    for a, b in ((x0 - 4.3, x0 - w), (x1 + w, x1 + 4.3)): P.append((cyl(((a + b) / 2, y, z), 'x', 2.2, b - a, 48), BLACK))
    dim = union([M.sphere(0.65, 16).translate([x0, y, z + d]) for d in (1.75, -1.75)])
    P = stacked([(cyl((31.0, y, z), 'x', 1.1, 12.8, 40), SILVER)] + [(q - dim, c) for q, c in P[::-1]])
    hid = box(19.0, 40.0, 8.2, 60.0, 11.5, 25.0)      # the bumper's rear face, out of sight in the truck; on the robot it is the top of the shoulder's back
    return keep([x for q, c in P for x in ([(q - hid, c), (q ^ hid, ORANGE)] if c in (SILVER, GREY_L) else [(q, c)])])

def bumper_room(c=0.35):
    """Cut from the shoulder and fender: the bumper in the truck, everything it sweeps through as it folds, its hinge, and the bed it lies in on the robot."""
    y, z = BUMP_H; x0, x1 = BUMP_KN; out = [cyl(((x0 + x1) / 2, y, z), 'x', 2.6, x1 - x0 + 9.6, 48)]
    for q in bumper_zone(c):
        at = [q.transform(kin.about((0.0, y, z), (1, 0, 0), a)[:3].tolist()) for a in np.arange(0.0, 181.0, 10.0)]; out += [M.batch_hull([a, b]) for a, b in zip(at, at[1:])]
    return union(out)

def bumper_knuckle():
    """The shoulder's side of the bumper's hinge: a knuckle on an arm that comes down from the shoulder's front, with the click."""
    y, z = BUMP_H; x0, x1 = BUMP_KN; q = hull([(x, y + 2.2 * np.cos(t), z + 2.2 * np.sin(t)) for x in (x0, x1) for t in np.linspace(0, 2 * np.pi, 41)[:-1]] + [(x, yy, 21.6) for x in (x0, x1) for yy in (y - 2.0, y + 2.2)]) + box(x0, x1, y - 2.0, 14.0, 21.2, 24.9)
    return [(q - cyl(((x0 + x1) / 2, y, z), 'x', 1.1 + SC, 30.0, 40), DARK), (M.sphere(0.45, 16).translate([x0, y, z + 1.75]), DARK)]

# ---- the mudguard, and its top that slides in
MG = [(21.4, 9.0), (21.4, 26.0), (25.4, 36.8), (34.6, 46.7), (61.4, 46.7), (70.9, 37.4), (74.7, 26.0), (74.7, 7.0)]      # the mudguard's outer edge (Y, Z)
MG_X = 51.2                                                # its outer face
def fender():
    """Side A front fender and mudguard: one continuous angular arch close round the front wheel, with an even edge, and the plain panel in front of it that runs flush from the headlight block and the bumper into the
    arch. Nothing of it stands higher than the underside of the hood's side piece."""
    wy = AXLES[0]; hole = cyl((40.0, wy, WR), 'x', ARCH_R - 0.6, 60.0, 128); top = 46.9; P = []
    pan = [px(34.4, 47.4, [(9.8, 28.4), (9.8, top), (36.0, top), (36.0, 28.4)]), px(34.4, 47.4, [(9.8, 28.0), (9.8, 34.0), (24.0, 34.0), (24.0, 24.6), (16.6, 24.6)]), px(34.4, 47.4, [(21.9, 9.0), (21.9, 34.0), (36.0, 34.0), (36.0, 9.0)]), px(44.2, 47.4, [(13.7, 9.0), (15.9, 14.0), (15.9, 30.0), (24.0, 30.0), (24.0, 9.0)]),
           px(34.4, 47.4, [(34.0, 40.0), (34.0, top), (62.0, top), (62.0, 40.0)]), px(34.4, 47.4, [(60.0, 34.0), (60.0, top), (62.0, top), (72.6, 37.0), (72.6, 34.0)]), px(34.4, 47.4, [(62.0, 7.0), (62.0, 36.0), (74.4, 36.0), (74.4, 7.0)])]
    P.append((union(pan) - hole, ORANGE))
    c = (wy, WR); guard = band(44.0, MG_X, MG, 4.6, c, k=1.3, rr=0.35)
    taper = pz(-5.0, 60.0, [(60.0, 61.6), (MG_X - 0.1, 61.6), (47.2, 74.2), (47.2, 90.0), (60.0, 90.0)])      # its rear leg runs in towards the door: on the robot the shoulder tapers down to the arm there
    end = pz(-5.0, 31.6, [(60.0, 70.4), (48.2, 70.4), (44.4, 74.9), (44.4, 90.0), (60.0, 90.0)]) + px(30.0, 60.0, [(70.2, 5.0), (75.0, 11.6), (90.0, 11.6), (90.0, 5.0)])                # and is bevelled: no ragged corners on the robot
    P = [(q - end, c_) for q, c_ in P]; P.append((guard - cyl((40.0, wy, WR), 'x', WR + 1.3, 60.0, 160) - taper - end, ORANGE))
    P.append((arch('x', 30.6, 45.0, wy, WR, ARCH_R - 1.3, ARCH_R - 0.4, deg0=20, deg1=212, n=48, k=0.3), BLACK))   # liner
    P.append((cyl((29.6, wy, WR), 'x', ARCH_R + 0.4, 2.4, 128) - cyl((29.6, wy, WR), 'x', 13.0, 4.0, 96) - box(20.0, 40.0, 0.0, 90.0, -9.0, 9.4), BLACK))      # and the arch's back wall, behind the tyre
    return P

CR_IN = 17.0                                               # its top slides this far in, over the root of the upper arm, and bares the wheel
CR_Y = (34.8, 73.8)                                        # its ends: the front bend of the arch, and the foot of its rear slope (Y)
CR_B = 31.75                                               # the underside of its rear slope (Z): it passes in front of the upper arm
CR_LIP = (48.3, 71.6, 29.2)                                # outside the arm it reaches lower, down to the mud flap: from X; to Y; underside
CR_T = ((31.2, 32.8), (38.7, 42.0), (40.2, 41.9))          # its tongue at the front end, a T: Y of the head, Z of the head, Z of the neck
CR_K = ((56.75, 46.8, 55.6), (73.8, 37.4, 50.6))           # the block on it, between the hood's side piece and the door: at its front and its rear end Y, outer face (X), top (Z)
def crown_zone(c=0.0):
    """Side A: the mudguard's top and rear slope with the block on it (grown by c), and the tongue at its front end."""
    a, b = CR_Y; (t0, t1), (h0, h1), (z0, z1) = CR_T; x0, x1 = 34.4 - c, MG_X + 1.0 + c
    q = pxs(x0, x1, [(a - c, 40.8 - c), (a - c, 48.0), (b + 1.2 + c, 48.0), (b + 1.2 + c, CR_B - c), (62.0 - c, CR_B - c), (62.0 - c, 37.0), (59.0, 40.8 - c)])
    return q + box(x0, 49.4 + c, t0 - c, t1 + c, h0 - c, h1 + c) + box(x0, 49.4 + c, t1 - 0.5, a + 1.6, z0 - c, z1 + c) + box(x0 - 0.3, 47.6 + c, CR_K[0][0] - c, b + 1.2 + c, 46.0, 60.0) + box(CR_LIP[0] - c, x1, 62.0 - c, CR_LIP[1] + c, CR_LIP[2] - c, CR_B + 1.0)

def pxs(x0, x1, poly):
    """A prism along X of any outline (Y, Z), also one with inward corners."""
    return M.extrude(ccw(poly), x1 - x0).transform([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]])

def crown_flange(c=0.0, d=0.0):
    """A low flange on the inner end of the mudguard's top (grown by c, drawn d mm inwards), behind the seam at its front end."""
    return px(34.5 - c - d, 35.7 + c, [(36.0, 41.2 - c), (36.0, 46.4 + c), (33.7 - c, 46.4 + c), (33.7 - c, 41.2 - c)])

def crown_block():
    """The block on the mudguard's rear slope: in the truck it runs on from the hood's side piece and falls to the door; on the robot it is the shoulder's lower end in front of the upper arm, that tapers down."""
    (y0, x0, z0), (y1, x1, z1) = CR_K; xi = 34.6
    q = rnd(hull([(xi, y0, 40.0), (xi, y0, z0), (39.4, y0, z0 - 0.4), (41.8, y0, 53.0), (x0, y0, 49.8), (x0, y0, 44.0), (xi, y1, CR_B + 1.0), (xi, y1, z1), (x1 - 1.6, y1, z1 - 0.2), (x1, y1, z1 - 1.8), (x1, y1, CR_B + 1.0)]), 0.25)
    return q

def crown():
    """Side A: the mudguard's top and its rear slope, with the block above it that closes the cab's front corner. On the robot it slides in on its tongue: the wheel is bare, and it is the tapered lower end of the
    orange shoulder, in front of the upper arm. The shoulder plate over it and the arm behind it keep it from tilting."""
    z = crown_zone(); P = keep([(q ^ z, c) for q, c in soft(fender()) if c != SILVER])
    a, b = CR_Y; (t0, t1), (h0, h1), (z0, z1) = CR_T
    tyre = cyl((40.0, *SHT), 'x', WR + 1.2, 60.0, 160)
    body = (rnd(px(34.4, 47.0, [(a + 0.1, 46.8), (61.2, 46.8), (61.2, 41.0), (a + 1.4, 41.0)]), 0.2) + px(34.4, 47.0, [(58.0, 46.8), (61.6, 46.6), (70.9, 37.3), (b, 34.4), (b, CR_B), (58.0, CR_B)])) - tyre; low = box(29.0, 47.6, 0.0, 44.6, WZ - 1.25, 60.0)      # (its inner edge is lower: on the robot it stands under the rib of the shoulder plate, and a groove for that rib once the plate has turned)
    P = stacked([(union([q for q, c in P if c == ORANGE] + [body, crown_block() - tyre]), ORANGE)] + [(q, c) for q, c in P if c != ORANGE])
    P.append((box(34.7, 49.2, t0, t1, h0, h1) + box(34.7, 49.2, t1 - 0.3, a + 1.6, z0, z1), DARK))
    P.append((box(29.8, 34.6, a + 0.3, 45.2, 43.2, 45.7) + box(29.8, 30.9, a + 0.3, 45.2, 39.6, 45.7), DARK))                    # closes the arch over the tyre from the inside
    P.append((crown_flange(), DARK))
    plate_path = union([wing_turned(wing_zone(0.35), a).translate([CR_IN, 0.0, WPOP]) for a in np.linspace(0.0, WSWING, 29)] + [wing_turned(wing_zone(0.35)).translate([CR_IN, 0.0, d]) for d in (0.0, WPOP)])
    tail = (hood_side() ^ pz(46.4, 80.0, tail_outline())) - plate_path                                               # the end of the hood's side piece, beside the windshield: it clears the plate as it turns
    P = [(union([q for q, c in P if c == ORANGE] + [tail]), ORANGE)] + [(q, c) for q, c in P if c != ORANGE]
    ring = cyl((31.75, *SHT), 'x', WR + 4.7, 1.3, 160) - cyl((31.75, *SHT), 'x', WR - 0.4, 3.0, 160)
    P.append(((ring ^ (box(30.0, 33.0, 38.0, 47.0, 40.2, 46.0) + box(30.0, 33.0, 35.4, 38.2, 40.85, 46.0) + box(30.0, 33.0, 46.9, 59.6, 34.5, 43.7))) + rhull([(xx, yy, zz) for xx in (31.25, 32.4) for yy, zz in ((62.1, 32.0), (62.1, 36.4), (64.2, 37.0), (68.4, 32.0))], 0.2)
               + box(32.0, 35.4, 62.1, 64.0, 34.4, 37.0) - cyl((40.0, *SHT), 'x', WR + 0.4, 17.9, 160), BLACK))      # its back wall behind the tyre
    dim = M.sphere(0.5, 16).translate([36.6, (t0 + t1) / 2, h0])
    under = box(20.0, CR_LIP[0], 60.0, 90.0, 0.0, CR_B)
    plate_at_rest = wing_turned(wing_zone(0.25)).translate([CR_IN, 0.0, 0.0])                        # where the squared shoulder plate comes to lie on the robot
    return [(q - low - under - plate_at_rest, c) for q, c in stacked(P)] + [(dim, DARK)]

def crown_room():
    """Cut from the fender and the shoulder for the mudguard's top: its place in the truck, its path inwards, the groove of its tongue and the two clicks."""
    z = crown_zone(0.3); a, b = CR_Y; (t0, t1), (h0, h1), (z0, z1) = CR_T; g = CR_IN + 0.3
    path = box(29.8 - g, 31.2, a, 45.5, 39.3, 46.2) + box(29.8 - g, 36.0, a, 45.5, 40.5, 46.2) + box(34.4 - g, 36.0, a - 0.3, b + 1.5, 40.5, 48.0) + pxs(34.4 - g, 36.0, [(58.4, 40.7), (61.4, 36.7), (61.7, CR_B - 0.3), (b + 1.5, CR_B - 0.3), (b + 1.5, 48.0), (58.4, 48.0)]) + box(34.4 - g, 36.0, t0 - 0.3, t1 + 0.3, h0 - 0.3, h1 + 0.3) + box(34.4 - g, 36.0, t1, a + 1.8, z0 - 0.3, z1 + 0.3)
    path = path + box(PEC_W + 0.55 - g, 47.7, TAIL_Y + 0.05, WEND[1] + 0.3, 46.1, 62.0) + crown_flange(0.3, CR_IN) + box(34.4 - g, 49.5, a - 0.3, a + 2.95, z0 - 0.3, 41.0)
    return z + path + union([M.sphere(0.7, 16).translate([36.6 - d, (t0 + t1) / 2, h0]) for d in (0.0, CR_IN)])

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

# The front wheel rides on an arm: pivot and knuckle both on print-in-place pins along Z. On the robot the arm swings 90 degrees out and the wheel stands high on the outer side of the shoulder.
WPIVOT, WKNUCK = (29.5, 28.5), (28.6, 48.0)                   # (X, Y) of the arm's pivot in the shoulder and of the knuckle at its end
WARM_Z = (23.3, 28.0)                                          # the arm is a flat link, 4.7 mm thick, above the shoulder pin's line
KN = (27.0, 31.0, 46.0, 50.0, 19.0, 23.0)                      # the knuckle block under the arm's end: it holds the axle
WPATH = [(0.0, 0.0), (30.0, 11.0), (60.0, 30.0), (90.0, -8.0)]     # (arm swing, wheel's yaw) at the ends of the three steps
WHEAD = (19.2, 20.4, 2.2)                                      # the head on the foot of the pivot pin (z0, z1, radius): it can't lift out
WCLICK = (-2.1, 0.9)                                           # the arm's click, from the pivot, in the truck; it rides under the arm

def warm_bar(c=0.0):
    return hull([(x + (r + c) * np.cos(a), y + (r + c) * np.sin(a), z) for (x, y), r in ((WPIVOT, 3.0), (WKNUCK, 2.8)) for a in np.linspace(0, 2 * np.pi, 33)[:-1] for z in (WARM_Z[0] - c, WARM_Z[1] + c)])

def pin_flange(c=0.0):
    """The wall that holds the outer end of the shoulder pin, under the wheel arm."""
    return box(24.9 - c, 31.0 + c, 42.0 - c, 54.0 + c, 13.0 - c, 23.0 + c)

def wpose(th, ph):
    """Truck pose -> arm swung th degrees, wheel yawed ph degrees: 3x4 for the knuckle, the arm's own 3x4."""
    A = kin.about((*WPIVOT, 0.0), (0, 0, 1), -th); N = kin.about((*WKNUCK, 0.0), (0, 0, 1), th + ph)
    return (A @ N)[:3, :4], A[:3, :4]

def wheel_room():
    """Everything the arm and the knuckle pass through on the way out: cut from the shoulder."""
    stations = [(a0 + (a1 - a0) * t, b0 + (b1 - b0) * t) for (a0, b0), (a1, b1) in zip(WPATH, WPATH[1:]) for t in np.linspace(0, 1, 11)]
    x0, x1, y0, y1, z0, z1 = KN
    knuck = box(x0 - 0.35, x1 + 0.35, y0 - 0.35, y1 + 0.35, z0 - 0.35, z1 + 0.3) + cyl((*WKNUCK, 28.8), 'z', 2.65, 2.2, 48) + cyl((30.5, WKNUCK[1], WR), 'x', AXLE_R + 0.4, 3.0, 40)
    out = []
    for th, ph in stations:
        N, A = wpose(th, ph); out += [warm_bar(0.3).transform(A), knuck.transform(N)]
    hz0, hz1, hr = WHEAD
    hole = cyl((*WPIVOT, (hz1 + WARM_Z[0]) / 2), 'z', 1.7, WARM_Z[0] - hz1 + 0.2, 48) + cyl((*WPIVOT, (hz0 + hz1) / 2), 'z', hr + 0.3, hz1 - hz0 + 0.6, 48)
    dx, dy = WCLICK; dimples = union([M.sphere(0.82, 20).translate([WPIVOT[0] + u, WPIVOT[1] + v, WARM_Z[0]]) for u, v in ((dx, dy), (dy, -dx))])
    return union(out) + hole + dimples

def wheel_arm():
    hz0, hz1, hr = WHEAD
    bar = warm_bar() - cyl((*WKNUCK, 25.6), 'z', 1.7, 8.0, 48)
    pin = cyl((*WPIVOT, (hz0 + WARM_Z[0] + 0.3) / 2), 'z', 1.4, WARM_Z[0] + 0.3 - hz0, 48) + cyl((*WPIVOT, (hz0 + hz1) / 2), 'z', hr, hz1 - hz0, 48)
    click = M.sphere(0.52, 20).translate([WPIVOT[0] + WCLICK[0], WPIVOT[1] + WCLICK[1], WARM_Z[0]])
    return [(bar + pin + click - box(31.2, 40.0, 0.0, 60.0, 15.0, 32.0), BLACK)]      # flat beside the tyre

def wheel_knuckle():
    a = axle(WKNUCK[1], x0=WKNUCK[0])
    x0, x1, y0, y1, z0, z1 = KN; top = WARM_Z[1] + 0.3
    block = box(x0, x1, y0, y1, z0, z1) + cyl((*WKNUCK, (z1 - 0.2 + top + 0.1) / 2), 'z', 1.4, top + 0.1 - z1 + 0.2, 48) + cyl((*WKNUCK, top + 0.5), 'z', 2.2, 1.0, 48)
    return [(block - a[0][0], DARK)] + a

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
            cuts += [slot((X1, y, 50.2), (X1, y, 73.6), (s, 0, 0)), slot((X1, y, 50.5), (X0, y, 50.5), (0, 0, 1))]
        cuts += [slot((X0, 74.5, 34.6), (X0, 106.2, 34.6), (s, 0, 0)),
                 rbox(*sorted((s * 33.3, s * 35.0)), 91.6, 96.8, 45.0, 47.4, 0.5),             # handle pocket
                 rbox(*sorted((s * 33.3, s * 35.0)), 78.6, 97.6, 36.3, 43.9, 0.6)]            # door inset panel
        cuts.append(slot((s * 30.4, 69.0, 74.0), (s * 30.4, CAB_Y1, 74.0), (s, 0, 0.3), 0.4, 0.4))
    P.append((grooves(body, cuts), ORANGE))
    for s in (1, -1):
        sx = lambda a, b: sorted((s * a, s * b))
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
        P.append((rbox(*sx(32.4, 33.35), 79.6, 96.6, 36.9, 43.3, 0.3), BLACK))              # the vent low on the door: a black field with four slanting louvres
        P += [(rhull([(s * x, y, z + d) for y in (80.2, 96.0) for x, d in ((33.2, -0.1), (33.2, 1.1), (34.15, -0.75), (34.15, 0.2))], 0.12), GREY_D) for z in (38.1, 39.5, 40.9, 42.3)]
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
    """The fairing on the cab's roof, as first drawn (sunk() puts it in place): an orange wedge that rises to the rear, with a sunk dark field with louvres in the middle between two orange rails."""
    P = []; mid = box(-13.15, 13.15, 74.0, CAB_Y1 + 1.0, 70.0, 100.0)
    fair = hull([(x, y, z) for x in (-25.0, 25.0) for y, z in ((76.0, 77.5), (CAB_Y1, 77.5))] +
                [(x, y, 87.0) for x in (-18.9, 18.9) for y in (100.0, CAB_Y1)] + [(x, 86.0, 84.0) for x in (-21.6, 21.6)] +
                [(x, 93.0, 86.6) for x in (-20.0, 20.0)])
    fr = rnd(fair, 1.2); P.append((fr - mid, ORANGE)); P.append((fr ^ mid, DARK))
    P += both_sides([(rnd(hull([(x, y, z) for x, e in ((13.4, 0.0), (18.6, 0.0)) for y, z in ((85.0, 82.0), (85.4, 84.6), (96.0, 88.8), (CAB_Y1, 88.8), (CAB_Y1, 84.0))] + [(20.4, y, z) for y, z in ((87.0, 82.0), (97.0, 87.4), (CAB_Y1, 87.4), (CAB_Y1, 84.0))]), 0.4), ORANGE)])
    P.append((rhull([(x, y, z) for x in (-12.6, 12.6) for y, z in ((94.0, 86.0), (CAB_Y1, 86.0), (CAB_Y1, 88.4), (96.4, 88.4))], 0.6), DARK))
    for s in (1, -1):                                                                        # louvres on its sides
        for t in (0.22, 0.38, 0.54):
            q = lambda y, dt=0.0, h=0.0: (s * (25.0 - 5.9 * (t + dt) + 0.9 * h), y, 77.5 + 9.5 * (t + dt) + 0.3 * h)
            P.append((rhull([q(y, dt, h) for y in (99.5, 109.5) for dt in (0.0, 0.07) for h in (-0.3, 0.45)], 0.2), DARK))
    return P

def roof_lamps():
    """The front of the cab's roof (in its final place), one piece from side to side: an orange header over the windshield, and on it a black bar with six amber lamps. On the robot it is the top edge of the
    chest."""
    H = lambda pts, r: rnd(hull([(s * x, y, z) for s in (1, -1) for x, y, z in pts]), r)
    head_ = H([(x, y, z) for x, e in ((32.4, 0.0), (34.4, 1.4)) for y, z in ((64.0 + e, 84.0), (64.0 + e, 85.0), (65.2 + e, 85.8), (72.4, 85.8 - e * 0.4), (72.4, 79.0), (68.0, 79.6))] + [(33.4, 76.0, 84.4), (33.4, 76.0, 80.0)], 0.4)
    bar = H([(x, y, z) for x, e in ((29.0, 0.0), (31.6, 1.2)) for y, z in ((66.4 + e, 85.4), (66.8 + e, 87.6 - e * 0.4), (72.2, 87.8 - e * 0.4), (72.2, 85.4))], 0.3)
    P = [(head_, ORANGE), (bar, BLACK)]; Q = []
    for c, w in ((6.4, 4.3), (16.6, 4.3), (26.8, 4.3)):                  # three lamps over each window
        pod = rnd(hull([(c + k * a, y, z) for k in (1, -1) for a, y, z in ((w, 65.6, 85.5), (w, 65.8, 88.0), (w - 0.9, 66.4, 89.0), (w - 0.9, 71.4, 89.0), (w, 72.2, 88.0), (w, 72.2, 85.5))]), 0.3)
        f = lambda e, y0, y1: hull([(c + k * (w - 1.1 - e), y, z) for k in (1, -1) for y, z in ((y0, 86.0 + e), (y0 + 0.25, 88.2 - e), (y1, 86.0 + e), (y1, 88.2 - e))])
        Q += [(pod - f(0.0, 60.0, 66.5), BLACK), (f(0.02, 66.1, 68.0) - f(0.65, 60.0, 66.6), AMB), (f(0.65, 65.95, 67.0), LAMP_W)]
    return keep(P + both_sides(Q))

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
PEC_W, PEC_IN, PEC_BACK = 42.0, 32.7, 72.0                  # its outer edge, the outer face of its inner body (beside the fixed cheek), and its back (Y)
PEC_FLOOR, PEC_LOW, PANE = RING[1][1] + 0.3, RING[2][1] + 0.3, (0.028, 0.034, 0.042)      # underside of the lips in the truck; the colour of the glass: near black
PEC_NIB, NIB = np.radians(262.0), 1                              # where the stop nib points (from +Y towards +Z), down into the lip, out of sight; the lug it stands on
PEC_LUG, PEC_LR, PEC_PIN = ((-6.6, -3.6), (-1.5, 1.5), (3.6, 6.6)), 1.6, (0.0, 13.2)      # the chest's hinge lugs (along the slanted hinge from PEC_C), their radius; their pin's middle and length

def gl(t, h):
    """A point (Y, Z) of the windshield's section: t mm up the glass, h mm out of it."""
    return (WS0[0] + GL_T[0] * t - GL_T[1] * h, WS0[1] + GL_T[1] * t + GL_T[0] * h)

PEC_YAW, PEC_X1 = 22.0, 20.0                               # each half also opens this far (deg), its outer end going back, about the upright line at this X through the hinge: on the robot the two windows are a V
PEC_C = np.array([PEC_X1, 57.5, 61.6])                      # a point on the hinge: behind the glass, in the window's foot
_R = kin.rot((0, 0, 1), PEC_YAW) @ kin.rot((1, 0, 0), PEC_TILT)      # one turn that does both, so each half needs only one hinge: a slanted pin
PEC_EYE = 2.7                                                # the window's eye round the hinge pin, its outer radius: nothing of the chest stands closer between the lugs
PEC_ANG = float(np.degrees(np.arccos((np.trace(_R) - 1.0) / 2.0)))
PEC_N = np.array([_R[2, 1] - _R[1, 2], _R[0, 2] - _R[2, 0], _R[1, 0] - _R[0, 1]]); PEC_N = PEC_N / np.linalg.norm(PEC_N)      # its direction, for side A
PEC_E2 = np.array([0.0, 1.0, 0.0]) - PEC_N * PEC_N[1]; PEC_E2 = PEC_E2 / np.linalg.norm(PEC_E2)
PEC_E3 = np.cross(PEC_N, PEC_E2)                              # with PEC_E2 (towards +Y) the frame across the pin: angles run from +Y towards +Z

def pec_at(s, r=0.0, t=0.0):
    """A point s mm along the hinge from PEC_C, r mm out from it at angle t (radians)."""
    return PEC_C + PEC_N * s + r * (np.cos(t) * PEC_E2 + np.sin(t) * PEC_E3)

def pec_rod(r, s0, s1, n=40):
    return hull([tuple(pec_at(s, r, t)) for s in (s0, s1) for t in np.linspace(0, 2 * np.pi, n + 1)[:-1]])

def pec_turned(q, f):
    """A solid turned with a windshield half by the part f of its swing (negative: the other way)."""
    return q.transform(kin.about(PEC_C, PEC_N, f * PEC_ANG)[:3].tolist())

def pec_swept(q, f0, f1, step=2.0):
    n = max(1, int(round(abs(f1 - f0) * PEC_ANG / step)))
    return union([pec_turned(q, f) for f in np.linspace(f0, f1, n + 1)])

def pec_arc(r, a0, a1, n=9):
    return [(PEC_H[0] + r * np.cos(t), PEC_H[1] + r * np.sin(t)) for t in np.radians(np.linspace(a0, a1, n))]

def pec_nose(c=0.3):
    """The space the nose's rear half sweeps through between and under the two halves, folding up and swinging down: its narrow neck, the hood's tongue, its rear corners; and the room of the hinge's lugs."""
    y, z = NOSE; w = ARM_X + c; X0, X1 = TNG[0] + c, HOOD_W + c; B, T = HOOD_B - c, HOOD_T + c; out = []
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
    r = PEC_LR + c
    nib = lambda a, b: hull([tuple(pec_at(x, p, PEC_NIB) + q * (np.cos(PEC_NIB + np.pi / 2) * PEC_E2 + np.sin(PEC_NIB + np.pi / 2) * PEC_E3)) for x in (a - c, b + c) for p, q in ((0.8, 1.2 + c), (0.8, -1.2 - c), (4.3 + c, 0.8 + c), (4.3 + c, -0.8 - c))])
    lug = lambda a, b: hull([tuple(pec_at(x, r, t)) for x in (a - c, b + c) for t in np.linspace(0, 2 * np.pi, 41)[:-1]] + [tuple(pec_at(x) + u * PEC_E2 + v * PEC_E3) for x in (a - c, b + c) for u, v in ((0.1, -1.3 - c), (5.5 + c, -1.3 - c), (5.5 + c, -0.3 + c))])
    return union([lug(a, b) for a, b in PEC_LUG] + [nib(*PEC_LUG[NIB]) for _ in (0,) if nibs])

PEC_CUT = -7.7                                                # the window block ends straight here (mm down the glass): no ragged tips over the hood
PEC_LIP, PEC_F = -11.4, 7.0                                  # the lower end of the windows' frames beside the grille (mm down the glass), and how far the frames stand out of it
PROW_X = 26.0                                              # the line (X) at which the turned window lies where the flat one did; inside of it stands forward
PROW = 0.0                                                 # (the windows are flat in the truck: the slanted hinge opens them into the V)
def th(y, z):
    """The inverse of gl(): a point (Y, Z) of the truck in the windshield's own frame (t, h)."""
    a, b = y - WS0[0], z - WS0[1]
    return (GL_T[0] * a + GL_T[1] * b, -GL_T[1] * a + GL_T[0] * b)

def bent(q):
    """A solid drawn flat in the windshield's frame (X, t, h), put on the truck: turned back by PROW towards its outer end."""
    g = np.array([[1, 0, 0, 0], [0, GL_T[0], -GL_T[1], WS0[0]], [0, GL_T[1], GL_T[0], WS0[1]]], float)
    k = np.array([[1, 0, 0, 0], [0, 1, 0, 0], [-PROW, 0, 1, PROW * PROW_X], [0, 0, 0, 1]], float)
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

def no_twins(P):
    """The same part, with no two colours in one place: a piece loses what lies in differently coloured pieces before it (two faces in one plane would flicker in a picture). The solid is not changed."""
    bb = [q.bounding_box() for q, _ in P]; out = []
    for i, (q, c) in enumerate(P):
        o = [P[j][0] for j in range(i) if P[j][1] != c and all(bb[i][k] < bb[j][k + 3] and bb[j][k] < bb[i][k + 3] for k in range(3))]
        if o:
            u = union(o)
            if (q ^ u).volume() > 0.01: q = q - u
        out.append((q, c))
    return keep(out)

PEC_TOP, PEC_SL, PEC_ST = 25.4, 0.1, 0.13                   # the top of the window block (mm up the glass); how much its outer edge leans in per mm of height, and its side per mm of depth

BROW = ((20.3, 6.2), (25.5, -0.3), 2.6)                     # the brow's face: its lower and upper edge (t, h), its thickness
def pec_x(t):
    """The block's outer edge (X) at height t."""
    return PEC_W - PEC_SL * max(t, 0.0)

def pec():
    """Side A half of the windshield: one of the two big windows of the robot's chest, one block. A dark pane sunk in one thick orange frame with bevelled corners, a wiper on it; on top a light grey brow plate with
    two round bolts that leans back, and under it a dark chin. In the truck it is half of a split windshield: the brow lies flat under the roof's edge there, the frame's foot runs down behind the hood."""
    ex = lambda x0, x1, pts: hull([(x, y, z) for x in (x0, x1) for y, z in pts]); lo = PEC_FLOOR; flat = lambda x0, x1, pts: bent(hull([(x, t, h) for x in (x0, x1) for t, h in pts])); T1 = PEC_TOP; W = pec_x; F = PEC_F; X0 = 0.45
    lim = cyl((0.0, *PEC_H), 'x', PEC_R, 90.0, 360) ^ (box(-1.0, 45.0, 40.0, PEC_BACK, lo, 100.0) + box(-1.0, 45.0, 40.0, 52.6, PEC_LOW, 60.0) + box(18.2, 45.0, 38.0, 49.0, 49.0, 60.0))
    out_ = plate([(X0, -9.6), (18.3, -9.6), (18.3, PEC_LIP), (34.0, PEC_LIP), (36.6, -10.0), (PEC_W, -4.4), (PEC_W, -2.4), (PEC_W, 0.0), (W(22.8), 22.8), (W(T1) - 1.6, T1), (X0, T1)], -26.0, 9.0)                  # its outline from the front
    side = bent(hull([(x, t, h) for t in (-14.0, 0.0, 26.0) for x, h in ((-1.0, 8.0), (-1.0, -24.0), (W(t) + 0.13 * PEC_ST * 4, 8.0), (W(t) - PEC_ST * 26.0, -24.0))]))
    lim = (lim ^ out_ ^ side) - cyl((0.0, CHEST_Y, PEC_LOW - 5.0), 'z', 43.2, 10.0, 160)              # (the last one: over the lower cab's front edge as the chest turns)
    (ta, ha), (tb, hb), th_ = BROW; u = np.array([tb - ta, hb - ha]); sl = float(np.hypot(*u)); u = u / sl; n = np.array([-u[1], u[0]]); at = lambda x, s, k: (x, ta + u[0] * s + n[0] * k, ha + u[1] * s + n[1] * k)
    core = ex(X0, PEC_IN, [(59.8, 62.95), (PEC_BACK, 62.95), (PEC_BACK, 79.0)] + pec_arc(PEC_R, 44.0, 60.0, 6) + [gl(24.8, -1.6), gl(4.0, -1.6)]) - flat(0.0, 45.0, [(-30.0, -0.6), (40.0, -0.6), (40.0, 20.0), (-30.0, 20.0)])
    back = flat(X0, PEC_W, [(-7.6, 0.6), (T1, -2.4), (T1, 2.0), (-7.6, 2.0)])                                                                                       # the plate all the layers stand on
    fr = [(X0, -3.6), (14.4, -3.6), (18.7, -7.2), (19.8, -7.8), (32.6, -7.8), (37.0, -5.0), (PEC_W, -1.6), (PEC_W, 0.0), (W(21.0), 21.0), (X0, 21.0)]; PN = [(3.0, -1.6), (W(-1.6) - 6.0, -1.6), (W(1.8) - 2.9, 1.8), (W(18.8) - 2.9, 17.9), (W(18.8) - 4.4, 19.4), (3.0, 19.4)]
    frame = plate(fr, 1.0, F, 1.6) - hull_of(plate(mitre(PN, -1.3), F - 0.1, 9.0), plate(PN, F - 1.3, F - 1.1)) - plate(PN, -1.0, 9.0)                                                                                  # one orange frame, with a step round the pane
    bz = plate(mitre(PN, -0.1), 1.0, F - 0.7) - plate(mitre(PN, 1.2), 3.0, 9.0); glass = plate(mitre(PN, 1.15), 1.5, F - 1.4)                                                                 # a black rubber frame round the glass
    chin = ex(18.3, PEC_W, [gl(t, h) for t, h in ((-7.0, 3.9), (PEC_LIP + 1.0, 3.9), (PEC_LIP, 3.3), (PEC_LIP, 2.0), (-7.0, 0.4))]) + flat(X0, PEC_W, [(-7.7, 0.4), (-9.6, 1.0), (-9.6, -4.0), (-4.0, -6.0), (2.4, -6.0), (2.4, 2.0), (-7.6, 2.0)])       # the dark housing under the window
    xm = (3.0 + W(4) - 2.9) / 2; arm = lambda a, b, w, h: along([a, b], w, 2.6, h, 0.2)
    wipe = arm((xm - 7.6, 2.6), (xm + 3.0, 1.4), 1.0, F - 0.5) + arm((xm - 2.6, 2.0), (xm + 8.6, -3.0), 1.0, F - 0.1) + bent(M.cylinder(2.2, 1.2, 1.2, 24).translate([xm + 8.6, -3.0, F - 1.6]))             # the wiper: a long blade, low on the pane, on a slanted arm from its outer corner
    rivets = union([bent(M.sphere(0.55, 16).translate([x, -5.4, F - 0.12])) for x in (5.0, 10.0, 15.0, 22.0, 28.0)])                                                                                    # a row of rivets under the glass
    fc = lambda x0, x1, s0, s1, k: [at(x, s, k) for x in (x0, x1) for s in (s0, s1)]; bx1 = W(20) - 1.3
    brow = bent(hull(fc(2.0, bx1 - 0.5, 0.5, sl - 0.5, 0.0) + fc(1.5, bx1, 0.0, sl, -0.55) + [(x, t, h) for x in (1.5, bx1 - 4.6) for t, h in ((ta - 0.25, 1.5), (tb - 2.4, -2.0))]))
    ax = np.array(at(0, 0, 1)) - np.array(at(0, 0, 0)); bolt = lambda x, r, k0, k1: bent(hull([tuple(np.array(at(x + r * np.cos(a), sl * 0.5 + r * np.sin(a), k))) for a in np.linspace(0, 2 * np.pi, 33)[:-1] for k in (k0, k1)]))
    bolts_ = union([bolt(x, 1.45, -1.0, 0.45) - bolt(x, 0.95, 0.15, 2.0) for x in (6.2, W(20) - 6.4)]); caps = union([bolt(x, 0.97, -0.5, 0.3) for x in (6.2, W(20) - 6.4)])
    edge = ex(PEC_IN + 1.85, 45.0, [(45.0, 54.0), (75.0, 54.0), (75.0, 90.0), (45.0, 90.0)]) - flat(0.0, 45.0, [(-30.0, 1.0), (40.0, 1.0), (40.0, 20.0), (-30.0, 20.0)]); low = flat(0.0, 45.0, [(-14.0, 9.0), (-4.9, 9.0), (-4.9, -26.0), (-14.0, -26.0)]) + flat(0.0, 45.0, [(-5.0, 0.3), (2.6, 0.3), (2.6, -26.0), (-5.0, -26.0)]) + flat(0.0, 45.0, [(2.5, 0.3), (10.6, -12.2), (15.0, -26.0), (2.5, -26.0)]) + flat(0.0, 45.0, [(8.0, -12.0), (19.4, -12.0), (19.4, -26.0), (8.0, -26.0)])
    q = lambda d: flat(30.0, 45.0, [(5.0 + d, -1.6 - d), (4.4 + d, -4.6), (10.4 + d, -12.4 + d * 0.6), (18.8 - d, -12.4 + d), (18.8 - d, -1.6 - d)]); win = q(0.0) ^ side_skin(side, 0.7); wd = q(0.0) ^ side_skin(side, 1.6) - win; wl = union([flat(30.0, 45.0, [(t, -1.0), (t + 0.8, -1.0), (t + 0.8, -14.0), (t, -14.0)]) for t in (7.6, 10.8, 14.0)]) ^ q(0.5) ^ side_skin(side, 1.0) - side_skin(side, 0.25)          # a sunk side vent with three ribs
    top = flat(X0, PEC_W, [(20.2, 2.4), (20.2, 1.0), (T1, -3.0), (T1, -1.5)])
    bev = bent(hull([(x, t, h) for t in (-18.0, 30.0) for x, h in ((W(t) - 2.2, F + 1.0), (W(t) + 4.0, F + 1.0), (W(t) + 4.0, F - 4.6))])); lim = lim - bev - box(37.2, 45.0, 40.0, 50.2, 50.0, 60.4) - flat(-1.0, 46.0, [(-40.0, -30.0), (PEC_CUT, -30.0), (PEC_CUT, 12.0), (-40.0, 12.0)])
    swin = (q(0.9) ^ side_skin(side, 1.3)) - side_skin(side, 0.65)                                                                                                                                      # the side window of this half's cab
    P = stacked([(caps, GREY), (bolts_, GREY_D), (wipe, BLACK), (rivets, GREY_D), (brow, ORANGE), (glass, PANE), (bz, BLACK), (frame, ORANGE), (chin, ORANGE), (swin, PANE), (wd, BLACK), (edge ^ low, ORANGE), (edge - win, ORANGE), (back, ORANGE), (top, ORANGE), (core, DARK)])
    arm_, lug = pec_nose(); y, z = PEC_H
    fix = union([pec_lugs(0.3, False), box(-34.9, 34.9, 57.3, 73.0, lo - 0.3, 62.92) - pec_rod(PEC_EYE, -8.2, 8.2), box(-41.0, 41.0, 57.3, 73.0, PEC_LOW - 0.6, lo), box(34.0, 41.0, 72.3, 73.6, 60.0, 72.0), lug, cheek(0.3), pec_rib(0.3), cyl((0.0, *NOSE), 'x', KN_R + 0.3, 2 * ARM_X + 0.6, 48), box(-ARM_X - 0.3, ARM_X + 0.3, NOSE[0] + NOSE[1] - HOOD_T - 0.3, 67.0, 48.0, NOSE[1])])
    room = arm_ + nose_tip() + pec_swept(fix, 0.0, -1.0) + pec_swept(grille_seen(0.3), 0.0, 1.0, 3.0) + pec_swept(pec_lugs(0.3), 0.0, -1.0 + 3.2 / PEC_ANG, 3.0) + pec_rod(1.05 + SC, PEC_PIN[0] + 0.1 - PEC_PIN[1] / 2 - 0.6, PEC_PIN[0] + 0.1 + PEC_PIN[1] / 2 + 0.6)
    room = room + pec_swept(box(-40.0, 0.25, 30.0, 90.0, 40.0, 100.0), 0.0, -1.0)                                        # the two halves never cross the middle
    room = room + union([M.sphere(0.72, 20).translate(list(pec_at(PEC_LUG[NIB][1] + 0.12, 2.7, t))) for t in (PEC_NIB, PEC_NIB - np.radians(PEC_ANG))])        # clicks: truck, robot
    room = room + box(36.0, 45.0, 62.2, 76.0, 56.4, 67.4) + box(36.0, 45.0, 69.4, 76.0, 67.0, 70.8)                                   # the back of the lower outer corner: the shoulder's wing passes it
    room = room + box(38.6, 45.0, 54.8, 60.6, 60.4, 65.3)                                                                            # and a small nick where the squared plate turns past
    split = pec_split(); hd = pec_header(); hu = union([q for q, _ in hd])
    return whole(hd + [((q ^ lim) - room - split - hu, c) for q, c in keep(P)], 0.05)

PEC_GAP = 4.0                                               # on the robot each half stops this far from the middle: a straight split, with the chest's machinery down it

def pec_split():
    """Cut from side A's half: all of it that would stand within PEC_GAP of the middle on the robot (turned back into the truck)."""
    return pec_turned(box(-200.0, PEC_GAP, -300.0, 400.0, -200.0, 300.0), -1.0)

def pec_header():
    """Side A half of the roof header and its lamp bar: each window carries its own roof lamps. In the truck the two halves lie 0.4 mm apart and read as one bar."""
    hz_ = sunk(hatch_zone(0.3)); side = box(0.2, 60.0, -500.0, 500.0, -500.0, 500.0) - pec_swept(box(-40.0, 0.25, -500.0, 500.0, -500.0, 500.0), 0.0, -1.0)      # (nor do the halves of the header cross the middle)
    return keep([((q ^ side) - hz_, c) for q, c in roof_lamps()])

def split_gear():
    """The machinery down the split between the windows, fixed to the cab's wall: a dark backing, two closed chrome pipe runs held by grey clamp blocks, and in front of them the windshield's narrow centre post."""
    B = PEC_BACK + 1.0; post = hull([(x, *gl(t, h)) for x in (-1.3, 1.3) for t, h in ((6.0, -3.5), (6.0, 3.0), (7.0, 4.0), (20.0, 4.0), (21.0, 3.0), (21.0, -3.5))])
    P = [(post, GREY_D), (box(-3.4, 3.4, 70.2, B, 63.0, 78.0), DARK)]
    for t in (8.0, 12.8, 17.6):                                                                    # clamp blocks: they carry the post and the pipes off the wall
        P.append((rnd(hull([(x, y, z) for x in (-1.7, 1.7) for y, z in (gl(t - 1.3, -3.0), gl(t + 1.3, -3.0), (B, gl(t - 1.3, -3.0)[1]), (B, gl(t + 1.3, -3.0)[1]))]), 0.25), GREY))
    for x in (-2.3, 2.3):
        P.append((rod((x, 68.2, 63.6), (x, 68.2, 77.4), 0.9, 20), SILVER))
        P += [(box(x - 1.1, x + 1.1, 67.0, B, z, z + 1.4), GREY_D) for z in (64.0, 75.6)]
    return P

def hull_of(*qs):
    return M.batch_hull(list(qs))

def grille_top(c):
    """Where the top of the grille and the headlight blocks stand on the robot, seen from the upper cab once the windows are tilted (grown by c): the windows' frames stay clear of them. Turned back into the truck's pose of the windows."""
    w = 0.1 + c                                                                                # a grille point (y, z) is at t = z - 61.56, h = 4.35 - y in the windows' own frame there
    o = grille_outline(-w); top = hull([(x, z, h) for x, z in o if z > 40 for h in (4.35 - (G_Y - w), 4.35 - (5.9 + w))] + [(s * (G_TOP[0] + w), 48.0, h) for s in (1, -1) for h in (4.35 - (G_Y - w), 4.35 - (5.9 + w))])
    cap = hull([(s * (x + w), z, 4.35 - y) for s in (1, -1) for x, z in ((13.4, G_TOP[1] + w), (15.7, 57.0), (17.8, 54.4)) for y in (G_Y + 1.0, 9.8 + w)]) + hull([(s * x, z, 4.35 - y) for s in (1, -1) for x, y, z in ((7.2, G_Y - 0.9, 56.0), (7.2, 2.0, 56.0), (6.0, G_Y - 0.9, 60.6), (6.0, 1.0, 61.1), (4.8, 8.0, 60.6))])
    lamps = union([hull([(s * x, z, 4.35 - y) for x, y in ((3.0, 1.62), (17.0, 1.62), (18.2, 1.62 + LAMP_MT), (30.2, 1.62 + LAMP_MT), (36.6, 7.0 + LAMP_MT), (36.6, 10.0), (3.0, 10.0)) for z in (33.0, LAMP_Z[1] + LAMP_SL[2] + 0.35)]) for s in (1, -1)])
    g = np.array([[1, 0, 0, 0], [0, GL_T[0], -GL_T[1], WS0[0]], [0, GL_T[1], GL_T[0], WS0[1]]], float)
    return (top + cap + lamps).translate([0.0, -61.56, 0.0]).transform(g.tolist())

def grille_seen(c):
    """grille_top() (drawn for the old, straight tilt) as the slanted hinge sees it: the closed window's frame."""
    old = kin.about((0.0, *PEC_H), (1, 0, 0), PEC_TILT); new = kin.about(PEC_C, PEC_N, PEC_ANG)
    return grille_top(c).transform((np.linalg.inv(new) @ old)[:3].tolist())

def clip_corners(poly, d):
    """A polygon with its square corners cut off by d."""
    p = np.asarray(poly, float); out = []
    for i in range(len(p)):
        u, v = p[i - 1] - p[i], p[(i + 1) % len(p)] - p[i]; u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
        out += [p[i] + u * d, p[i] + v * d] if abs(u @ v) < 0.4 else [p[i]]
    return out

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
    return a + s + both_solid(pec_rod(PEC_EYE + 0.3, -8.5, 8.5))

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
    P = [(pec_lugs(), BLACK), (pec_rod(1.05, PEC_PIN[0] - PEC_PIN[1] / 2, PEC_PIN[0] + PEC_PIN[1] / 2), SILVER), (M.sphere(0.65, 20).translate(list(pec_at(PEC_LUG[NIB][1] - 0.04, 2.7, PEC_NIB))), DARK)]
    P.append((grooves(rnd(cheek(), 0.25), [slot((34.25, 59.2, 61.0), (34.25, 73.6, 61.0), XA, 0.4, 0.3)] + [slot((34.25, 62.0 + d, 62.4), (34.25, 66.5 + d, 69.0), XA, 0.5, 0.35) for d in (0.0, 2.6, 5.2)]), ORANGE))
    return P

def whole(P, least=0.02):
    """The pieces without crumbs (specks a cut leaves behind)."""
    return keep([(union([d for d in q.decompose() if d.volume() > least] or [M()]), c) for q, c in keep(P)])

def inner_dark(pieces):
    """The cab's walls where the unfolded doors were: a thin dark skin on the faces the robot shows."""
    skin = union([box(*sorted((s * (DOOR_X - 1.0), s * 33.0)), DOOR_Y - 1.3, DOOR_Y, 30.0, 79.0) for s in (1, -1)])
    return keep([(q - skin, c) for q, c in pieces] + [(q ^ skin, DARK) for q, c in pieces])

def cab_front():
    """The lower cab's front wall, under the hood in the truck and the robot's lower back: a spine of five light grey vertebra plates that step down to the waist, between dark plates that step in towards the waist
    on both sides. In them is the housing of the shoulder shafts."""
    wh = both_solid(cyl((40.0, *SHT), 'x', WR + 1.0, 18.6, 96)); P = []                                     # clear of the front wheel
    P.append((rhull([(s * x, y, z) for s in (1, -1) for x, z in ((32.0, 48.0), (32.0, 43.0), (24.0, 33.0), (6.0, 32.6)) for y in (52.6, 56.2)] + [(s * x, 50.4, z) for s in (1, -1) for x, z in ((30.0, 47.0), (22.0, 34.2), (6.0, 33.8))], 0.4) - wh, DARK))
    for z0, z1, w0, w1, y in ((49.4, 53.6, 28.6, 29.2, 48.6), (44.9, 49.6, 30.2, 31.4, 46.0), (40.0, 45.1, 27.6, 30.2, 45.4), (35.2, 40.2, 23.2, 27.6, 46.0), (32.2, 35.4, 20.4, 23.0, 47.4)):              # stepped plates, narrower towards the waist
        q = rnd(hull([(s * x, yy, z) for s in (1, -1) for x, yy, z in ((w0, 56.4, z0), (w1, 56.4, z1), (w0 - 1.6, y, z0 + 0.7), (w1 - 1.6, y, z1 - 0.9), (w0 - 0.3, y + 2.2, z0), (w1 - 0.3, y + 2.2, z1))]), 0.3)
        P.append((grooves(q, [slot((s * 11.6, y, z0), (s * 14.4, y, z1), (0, -1, 0), 0.6, 0.6) for s in (1, -1)]) - wh, DARK))
    P += [(rhull([(s * x, y, zz) for s in (1, -1) for x, y, zz in ((w, 50.0, z), (w + 0.7, 50.0, z + 3.7), (w - 1.5, 44.5 + d, z + 0.7), (w - 1.1, 44.5 + d, z + 3.0), (w - 1.6, 45.3 + d, z + 3.9))], 0.35), GREY_L) for z, w, d in ((33.0, 4.2, 1.6), (37.3, 4.9, 0.4), (41.6, 5.7, 0.0), (45.9, 6.6, 0.2), (50.0, 7.4, 1.6))]
    P += [(rbox(-3.4, 3.4, 47.0, 54.0, 33.4, 53.4, 0.4), GREY_D)]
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
    mid_ = rnd(hull(lift(sp, 2.5, -1.0) + lift(sp, 2.5, 2.0) + lift(sp, 3.1, 2.6)), 0.15) - dent; well = hull(lift(sp, 2.3, -0.4) + lift(sp, 2.3, 4.0))
    P += [(rnd(hull(lift(sp, 0.0, -2.0) + lift(sp, 0.0, 0.7) + lift(sp, 1.0, 1.7)), 0.3) - dent - well, ORANGE), (mid_, GREY_L), ((hull(lift(sp, 1.5, -1.0) + lift(sp, 1.5, -0.1)) - mid_) - dent, BLACK), (rnd(hull(lift(pan, 0.6, 1.0) + lift(pan, 0.6, 2.1) + lift(pan, 1.1, 2.5)), 0.2), GREY_L), (hull(lift(pan, -0.4, 1.0) + lift(pan, -0.4, 1.85)), BLACK)]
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
    P = [(rbox(-24.0, 24.0, 50.6, 55.2, 52.8, 54.4, 0.4) + rbox(-14.8, 14.8, 54.4, 55.6, 53.0, 56.4, 0.3), BLACK)]                          # a black tray under the seam between hood and windshield
    return P + [(box(-28.6, 28.6, 56.2, 57.5, 48.0, 58.0), BLACK)]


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
WING = 338.5                                 # the lock wing's direction on the shoulder shaft (truck mode): away from the link

def on_link(q):
    """A solid given as it stands on the robot, x as in the truck, measured from the shoulder joint (y back, z up), laid into the link's own frame (truck)."""
    c, s = np.cos(np.radians(SH_SWING)), np.sin(np.radians(SH_SWING)); return q.transform([[1.0, 0.0, 0.0, 0.0], [0.0, -c, s, SHT[0]], [0.0, s, c, SHT[1]]])

JCOV = (18.5, -27.0, -7.4, 7.1)                # the round cover between chest and shoulder on the robot: centre (x, y, z from the shoulder joint) and radius
def joint_arm(c=0.0, dx=0.0):
    """The bar that carries the round cover, c bigger all round, and dx further inwards (the way the shoulder slides out along its pin)."""
    x, y, z, _ = JCOV; a, b = np.array([0.0, 0.0]), np.array([y + 3.6, z + 1.4]); u = (b - a) / np.hypot(*(b - a)); n = np.array([-u[1], u[0]]); b = b + u * c
    return on_link(hull([(xx, *(p + n * k)) for xx in (21.3 - c - dx, 24.5 + c) for p in (a, b) for k in (-3.0 - c, 3.0 + c)]))

def joint_room(c=0.35):
    """What the cover and its bar need cut from the shoulder: their place in the truck, and the way out of it."""
    x, y, z, r = JCOV; q = cyl((x, y - 0.4, z), 'y', r + c, 9.4, 64); return joint_arm(SC, SH_TEL) + on_link(M.batch_hull([q, q.translate([-SH_TEL, 0.0, 0.0])])) + box(9.0, 24.8, 18.0, 39.0, 8.0, 15.0)      # (and the thin rest under the bar)

def joint_cover():
    """Side A: a round cover in the gap between the chest and the shoulder: a light grey ring round a dark dished plate with a hub, like the cap of a big ball joint. It is part of the shoulder link; in the truck it lies behind the bumper."""
    x, y, z, r = JCOV; d = lambda r0, r1, y0, y1, n=64: cyl((x, (y0 + y1) / 2, z), 'y', r1, y1 - y0, n) - (cyl((x, (y0 + y1) / 2, z), 'y', r0, 40.0, n) if r0 else M())
    cone = lambda r0, r1, y0, y1, n=64: hull([(x + q * np.cos(t), yy, z + q * np.sin(t)) for q, yy in ((r0, y0), (r1, y1)) for t in np.linspace(0, 2 * np.pi, n, endpoint=False)])
    f = y - 4.6; well = cone(4.9, 4.5, f - 0.05, f + 1.5)
    P = [((cone(r - 0.7, r, f + 0.7, f + 1.4) + d(0, r, f + 1.3, f + 4.4) + d(0, r - 0.7, f + 4.3, f + 5.2) + d(0, r, f + 5.1, f + 8.6)) - d(0, 4.5, f, f + 2.4), DARK), (d(0, 4.6, f + 1.5, f + 2.6), BLACK), (cone(5.7, 6.1, f, f + 0.5) + d(0, 6.1, f + 0.4, f + 1.2) - well, GREY_L)]
    P.append((cone(2.2, 2.7, f + 0.3, f + 0.8, 6) + d(0, 2.7, f + 0.7, f + 1.8, 6), GREY))
    return [(on_link(q), c) for q, c in P]

def shoulder_link():
    """Side A shoulder link, hidden inboard of the front wheel in truck mode: a 10 mm shaft that slides and turns in the cab
    side, a flat bar, and an eye round the shoulder pin. A wing on the shaft's inner end runs in a keyway: it lets the side
    slide out, turns in a chamber, and drops into a socket when the side is pushed back in, which locks the raised shoulder."""
    y, z = SHP
    b = union([bar_x(21.2, 27.0, SHP, SHT, 3.6), cyl((24.1, *SHT), 'x', 5.8, 5.8, 64), cyl((13.8, y, z), 'x', 5.2, 26.4, 72),
               radial_box((0.0, y, z), WING, 0.6, 3.4, 0.0, 7.6, 3.0)])
    b = b - cyl((24.0, *SHT), 'x', PIN_S + SC, 12.0, 56)
    n = (np.array(SHP) - SHT) / np.hypot(*(np.array(SHP) - SHT)); a = np.degrees(np.arctan2(n[1], n[0]))
    b = b - union([cyl((x, y, z), 'x', 6.0, 3.4, 72) - cyl((x, y, z), 'x', 4.4, 4.0, 72) for x in (11.4, 17.0)])                       # what shows of it on the robot looks like a stepped piston: two wide necks between smooth collars, one long recess along both edges of the bar
    rung = box(20.0, 28.0, 7.4, 17.4, -5.0, 5.0) - box(19.0, 29.0, 6.0, 19.0, -2.9, 2.9)
    b = b - rot_about(rung, (0.0, 0.0, 0.0), 'x', a).translate([0.0, *SHT])
    b = b + (joint_arm() - cyl((24.0, *SHT), 'x', PIN_S + SC, 12.0, 56))
    return [(b, DARK), (M.sphere(0.55, 16).translate([27.0, *(np.array(SHT) + n * CLICK_R)]), GREY_D)] + joint_cover()                     # arm click

def shoulder_cut(s):
    """What the shoulder link needs cut from the cab side (side s = +-1): the shaft's bore, its keyway, the turning chamber
    with the lock socket, and the slot that hides the bar."""
    y, z = SHP
    c = union([cyl((20.0, y, z), 'x', 5.2 + SC, 40.4, 72), radial_box((0.0, y, z), WING, -0.1, 30.9, 0.0, 7.9, 3.6),
               cyl((29.2, y, z), 'x', 7.9, 3.4, 72), radial_box((0.0, y, z), WING + SH_SWING, 25.0, 28.7, 0.0, 7.9, 3.3),
               bar_x(20.9, 40.0, SHP, SHT, 3.95, 6.2)])
    return c if s > 0 else c.mirror([1, 0, 0])

TURN_R = (15.2, 26.7)                                      # the ring round the shoulder joint that the link's shaft turns through
CORE_X, UPPER_X, WALL_X = 0.9, 14.4, 15.4                   # inner faces of the shoulder (in truck mode the two sides nearly meet in the engine bay), of the upper arm, and of the solid outer half of the shoulder
PIN_S = 3.0                                                # shoulder pin radius
HUB_X = 8.9                                                # outer face of the hub at the pin's inner end: the link's eye runs along the pin between it and the wall
def shoulder_turn():
    """What the shoulder link needs cut from the shoulder. In truck mode it lies in a channel; pulled out along the pin, it
    turns in a slot between the hub and the wall. Turned, it is out of line with the channel, so the side can't slide back in."""
    wy, wz = SHT
    a0 = np.degrees(np.arctan2(SHP[1] - wz, SHP[0] - wy)); a1, a2 = a0 - 16.0, a0 + SH_SWING + 106.0
    n = np.array([np.cos(np.radians(a0)), np.sin(np.radians(a0))]) * CLICK_R
    return union([sector_x((0.0, wy, wz), *TURN_R, a1, a2, 0.0, WALL_X, 40), sector_x((0.0, wy, wz), 0.0, TURN_R[0] + 0.2, a1, a2, HUB_X, WALL_X, 40),      # the shaft and the bar, turning
                  bar_x(HUB_X, 27.4, SHT, SHP, 4.0), cyl(((HUB_X + 27.4) / 2, wy, wz), 'x', 6.2, 27.4 - HUB_X, 64), cyl((13.7, *SHP), 'x', 5.6, 27.4, 72),      # truck mode: the channel
                  cyl((27.2, wy + n[0], wz + n[1]), 'x', 0.95, 1.4, 24)] +
                 [M.sphere(0.95, 20).translate([WALL_X, wy + CLICK_R * np.cos(np.radians(t)), wz + CLICK_R * np.sin(np.radians(t))]) for t in a0 + SH_SWING + np.arange(0, 91, 15)])   # arm clicks

# ---- the shoulder plate: the hood's side piece
WPIV, WPOP, WSWING = (27.0, 27.0), 2.0, -90.0               # its pivot on the shoulder (X, Y), along Z; it lifts this far, turns this far outwards (deg) and drops back
WZ = 47.2                                                  # its underside
HS_IN = HOOD_W + 0.3                                       # its inner edge beside the hood's centre piece
STRIP = (5.6, 9.6, 44.4, 53.6)                             # the shelf that reaches on under the centre piece: inner edge (X), ends (Y), top (Z)
def lip_room(c=0.35):
    """The room of the windshield halves' lower frame, in front of the glass, taken off the hood's side piece."""
    return px(HS_IN - 1.0, PEC_W + 0.1 + c, [gl(PEC_LIP - c, PEC_F + c), gl(16.0, PEC_F + c), gl(16.0, -20.0), gl(PEC_LIP - c, -20.0)])

def wing_zone(c=0.0):
    """Side A: the space of the hood's side piece (grown by c): from the headlight block, over its back, to the windshield and beside its foot, out to the mudguard, and the shelf under the hood's centre piece."""
    q = [[(HS_IN - c, 6.1 - c), (40.0 + 0.4 * c, 6.1 - c), (47.4 + c, 11.4 - 0.4 * c), (47.4 + c, 45.6), (HS_IN - c, 45.6)], [(PEC_W + 0.7 - c, 44.0), (47.4 + c, 44.0), (47.4 + c, TAIL_Y + c), (PEC_W + 0.7 - c, TAIL_Y + c)],
         [(HS_IN - c, 40.0), (PEC_W + 0.8, 40.0), (PEC_W + 0.8, 49.0), (HS_IN - c, 49.0)]]
    z0 = WZ - 1.2 * c; x, y0, y1, zt = STRIP
    return union([pz(z0, 80.0, p) for p in q]) - (lip_room(0.42 - c) + box(0.0, PEC_W + 0.7 - c, 45.6 + c, 60.0, 0.0, 50.0)) + pz(z0, zt + 0.6 + c, shelf_outline(c)) + box(HS_IN + 0.7 - c, HS_IN + 2.1 + c, 10.6 - c, 44.2 + c, WZ - 0.9 - c, WZ + 1.0)

WEND = (54.6, 56.4)                                        # the outer corner of the hood's side piece is cut off between these (Y)
TAIL_Y = 49.0                                              # the shoulder plate ends here; behind it the hood's side piece belongs to the mudguard's top, so no thin tail stands off the robot's shoulder
def shelf_outline(c=0.0):
    x, y0, y1, _ = STRIP; return [(x - c, y0 - c), (HS_IN + 1.0, y0 - c), (HS_IN + 1.0, y1 + c), (x + 5.0, y1 + c), (x - c, y1 - 7.6 + c)]
def tail_outline():
    return [(PEC_W + 0.85, TAIL_Y + 0.35), (47.4, TAIL_Y + 0.35), (47.4, WEND[0]), (46.0, WEND[1]), (PEC_W + 0.85, WEND[1])]
HSIDE = ((5.8, 53.9, 53.0, 51.5, 49.9, 48.1, 28.0), (20.0, 55.0, 54.7, 52.8, 50.9, 48.7, 30.5), (54.0, 57.2, 58.6, 56.2, 53.0, 49.6, 37.4), (60.0, 57.2, 59.2, 56.8, 53.3, 49.8, 38.6))      # its faces at four places along the truck: Y; height at the inner edge, on the crease, below it, on the outer crease, at the outer edge; X of the crease
def hood_side(d=0.0):
    """The faces of the hood's side piece: a raised inner field that rises from the headlight to the windshield, a long crisp step along it, and a lower outer field with a second crease that falls to the mudguard."""
    x0, x1 = HS_IN - 0.4, 47.6; out = []
    for A, B in zip(HSIDE, HSIDE[1:]):
        up = [(x, y, z - d) for y, a, r, l, m, o, xr in (A, B) for x, z in ((x0, a), (xr, r), (xr + 1.5, l - 0.6))]; lo = [(x, y, z - d) for y, a, r, l, m, o, xr in (A, B) for x, z in ((x0, min(a, l)), (xr, l + 0.15), (41.6, m), (x1, o))]
        out += [hull(up + [(x, y, 44.0) for x, y, _ in up]), hull(lo + [(x, y, 44.0) for x, y, _ in lo])]
    return union(out)

WKEY = (2.0, (3.6, 8.6), 45.6)                             # the key under it: half width, from and to (mm in front of the pivot), underside
def wing_turned(q, a=WSWING):
    """A solid of the shoulder plate in the truck, turned a degrees on its post."""
    return q.transform(kin.about((*WPIV, 0.0), (0, 0, 1), a)[:3].tolist())

def wing_key(c=0.0, a=0.0):
    """The bar under the plate (grown by c), turned a degrees: it drops into one of two slots in the shoulder."""
    px0, py0 = WPIV; w, (l0, l1), z = WKEY
    return wing_turned(box(px0 - w - c, px0 + w + c, py0 - l1 - c, py0 - l0 + c, z - c, WZ + 0.6), a)

WPOST = (50.6, 1.3, 0.8)                                   # the captive head of the shoulder's post: underside of its cone, height of the cone, height of its rim
def wing_post(c=0.0, up=0.0):
    """The shoulder's post with its captive head (grown by c; up: stretched downwards by that much, as the plate lifts)."""
    x, y = WPIV; z, h, k = WPOST; t = np.linspace(0, 2 * np.pi, 49)[:-1]
    return cyl((x, y, (46.0 + z + 1.0) / 2), 'z', 2.6 + c, z + 1.0 - 46.0, 48) + hull([(x + r * np.cos(a), y + r * np.sin(a), zz) for r, zz in ((2.6 + c, z - c - up), (4.2 + c, z + h - c - up), (4.2 + c, z + h + k + c)) for a in t])

BAND = [(6.1, 13.0), (9.0, 10.0), (14.8, 10.0), (14.8, 41.0), (11.9, 44.0), (6.1, 44.0)]      # the grey band on the shelf (X, Y)
def wing_plate():
    """Side A shoulder plate, one big orange piece. In the truck it is the hood's side piece, from the headlight's cap to the windshield and out to the mudguard; a shelf on its inner edge, with the light grey band and its
    two round bolts, lies out of sight under the hood's centre piece. Lifted, turned and dropped back in, it is the front of the robot's shoulder, and the band runs across it, falling towards the chest."""
    z = wing_zone(); x, y0, y1, zt = STRIP; body = hood_side() ^ z
    shelf = pz(WZ, zt, shelf_outline()) + box(HS_IN, HS_IN + 1.6, y0, y1, WZ, zt)
    rim = box(HS_IN, 60.0, -5.0, 60.0, 40.0, 80.0)
    body = (body ^ rim) + shelf
    rib = box(HS_IN + 0.7, HS_IN + 2.1, 10.6, 44.2, WZ - 0.9, WZ + 0.5)                              # runs in a groove under it: no light through the seam
    body = body + rib
    brow = [(42.8, 13.0), (44.8, 11.6), (47.0, 14.0), (47.0, 42.6), (45.0, 44.6), (42.8, 43.0)]                 # a raised, chamfered brow along the outer edge: the top tier of the shoulder on the robot
    body = body + ((hood_side(-0.7) - hood_side(0.4)) ^ pz(44.0, 80.0, brow))
    body = body - lamp_cover(0.3) - wing_turned(lamp_cover(0.3), -WSWING)
    e = hull([(xx, yy, zz) for yy in (0.0, 60.0) for xx, zz in ((x - 0.1, WZ - 0.1), (x + 1.6, WZ - 0.1), (x - 0.1, WZ + 1.6))])
    tng = box(12.6, 15.4, 5.8, STRIP[1] + 1.0, WZ + 0.1, 52.8); body = body - e - tng                             # (a tongue into the grille's hollow back closes the slit between the two)
    intake = [(37.6, 27.0), (41.6, 26.0), (42.6, 36.0), (38.6, 38.2)]
    pit = pz(44.0, 80.0, intake) - hood_side(1.6); ribs = union([box(36.0, 44.0, yy, yy + 1.0, 44.0, 80.0) for yy in (28.6, 31.4, 34.2)]) ^ pz(44.0, 80.0, intake) ^ (hood_side(0.5) - hood_side(1.8))
    band_ = hull([(xx, yy, zz) for zz, d in ((zt - 1.4, 0.0), (zt + 0.1, 0.0), (zt + 0.55, 0.45)) for xx, yy in (offset_in(BAND, d) if d else BAND)]); bed = pz(zt - 1.0, zt + 1.0, offset_in(BAND, -0.5))
    slits = ((8.1, 8.9, 10.2, 11.7), (8.1, 12.5, 10.8, 11.7), (11.6, 12.5, 9.8, 11.7), (11.6, 15.2, 9.8, 10.8),      # where the band shows through the hood hinge's slits in the truck:
             (5.8, 8.2, 26.9, 28.0), (7.2, 8.2, 26.9, 31.5), (8.6, 11.2, 30.5, 31.5), (10.2, 11.2, 28.6, 31.5), (10.2, 15.2, 28.6, 30.0))      # thin light grey panel lines
    hinge_end = union([box(a, b, c, d, 53.0, 56.0) for a, b, c, d in slits])
    P = stacked([(band_ - hinge_end, GREEN), (band_ ^ hinge_end, GREY_L), ((bed ^ body), BLACK), (tng, BLACK), (ribs, GREY_D), ((pit ^ body) - hood_side(1.9) if False else M(), BLACK), (body - pit, ORANGE)])
    P.append(((hood_side(1.55) ^ pz(44.0, 80.0, offset_in(intake, -0.02)) ^ body) - hood_side(2.6), BLACK))
    ch = wing_post(0.35, WPOP); P = [(q - ch, c) for q, c in keep(P)]
    P.append((wing_key(), DARK)); px0, py0 = WPIV; z0, h, k = WPOST
    P += [(M.sphere(0.48, 16).translate([px0 + s * 4.5, py0, z0 + h - 0.62]), ORANGE) for s in (1, -1)]          # click: two opposed bumps in its chamber
    return keep(P)

def wing_socket():
    """Cut from the shoulder for the plate: its place in the truck and on the robot and the two slots of its key."""
    return union([wing_zone(0.3), wing_turned(wing_zone(0.3)), wing_key(0.3), wing_key(0.3, WSWING), box(-1.0, HS_IN + 0.3, -5.0, 60.0, WZ - 0.35, 80.0)])

# ---- the top of the shoulder: a closed vent housing
def ccw(pts):
    """The outline pts as a 2D section, whichever way round it is drawn."""
    a = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]))
    return CS([pts if a > 0 else pts[::-1]])

def grown2(pts, d):
    """A 2D section: the outline pts, grown by d."""
    return ccw(pts).offset(d, JoinType.Miter, 2.5)

VUP = 20.0                                                 # the vent housing slides this far up out of the shoulder (in the truck: forwards)
V_OUT = [(43.6, 4.0), (43.6, -9.0), (42.4, -10.2), (10.0, -10.2), (6.8, -7.0), (6.8, 15.4), (31.0, 15.4)]      # its outline on the robot (X, Y as in the truck; robot up is -Y): a squared shoulder cap, flat top and upright outer face
V_CR = [(41.0, 2.8), (41.0, -7.0), (39.8, -8.2), (13.0, -8.2), (11.0, -6.2), (11.0, 5.6), (33.4, 5.6)]      # the raised plate on its front, one step in
V_IN = [(39.4, 2.6), (39.4, -6.4), (19.0, -6.4), (19.0, 3.6)]             # its louvred mouth: one large square panel
V_BK = [(31.0, 7.2), (27.6, -0.8), (15.4, -0.8), (10.4, 4.8), (10.4, 11.6), (29.6, 11.6)]             # the opening in its back
VZ = (28.4, 43.0)                                          # its back and front (Z)
VCZ = 45.3                                                 # the front of the raised plate (Z): just under the hood's side piece
VTAIL = ((15.8, 23.0), (17.4, 21.4), (14.2, 19.3), (21.6, 25.6))       # its T rail behind it: X of the head and the neck, Y range of the head on the robot, Z of the head; the neck runs up to VNECK. The head's groove ends just above it: that is the stop
VNECK = 4.0
CR_STOP = (15.4, 17.4, 30.9, 36.2, 38.4, 48.0)                # the wall of the shoulder that stops the mudguard's top at the end of its slide: the cap is notched round it (X, Y, Z in the truck)
def vent():
    """Side A, drawn as on the robot: the cap of the shoulder, a swept orange housing that rises outwards, with a raised chamfered plate on its front and closed louvres in it. In the truck it is sunk in the shoulder, under the hood;
    on the robot it slides up on a T rail."""
    z0, z1 = VZ; H = lambda pts, a, b: ccw(pts).extrude(b - a).translate([0.0, 0.0, a]); mit = lambda pts, d: ccw(pts).offset(d, JoinType.Miter, 2.0).to_polygons()[0]
    lay = lambda pts, L: hull([(x, y, z) for d, z in L for x, y in mit(pts, d)])
    shell = lay(V_OUT, ((-1.4, z0), (0.0, z0 + 1.4), (0.0, z1 - 2.0), (-1.8, z1)))
    crest = lay(V_CR, ((0.0, z1 - 1.0), (0.0, z1 + 1.6), (-1.5, VCZ)))
    mouth = lay(V_IN, ((0.0, VCZ - 3.4), (0.0, VCZ - 1.0), (1.0, VCZ + 0.05))); rear = H(V_BK, z0 - 0.1, z0 + 1.2)
    P = [(shell + crest - mouth - rear, ORANGE), (H(V_IN, VCZ - 4.4, VCZ - 3.3), BLACK), (H(V_BK, z0 + 1.0, z0 + 2.0), BLACK)]
    fin = lambda x: hull([(xx, y, z) for y in (-12.0, 8.0) for xx, z in ((x, VCZ - 3.4), (x + 1.6, VCZ - 3.4), (x + 1.1, VCZ - 1.1), (x + 0.3, VCZ - 1.1))])
    P += [(fin(x) ^ mouth, DARK) for x in np.arange(19.8, 39.0, 3.2)]
    P += [(rbox(8.0, 34.0, yy, yy + 1.2, z0 + 0.2, z0 + 1.4, 0.2) ^ H(V_BK, z0, z0 + 2.0), GREY_D) for yy in (0.6, 3.2, 5.8, 8.4)]            # louvres in its back, too
    edge = [(43.6, 0.6), (43.6, -9.0), (42.4, -10.2), (33.0, -10.2), (33.0, -8.7), (41.6, -8.7), (42.0, -8.3), (42.0, 0.6)]      # a raised lip round its outer top corner
    P = stacked([(H(edge, z1 - 1.4, z1 + 0.6), ORANGE)] + P)
    (h0, h1), (n0, n1), (y0, y1), (zh0, zh1) = VTAIL
    P += [(box(h0, h1, y0, y1, zh0, zh1 - 1.0), DARK), (box(n0, n1, VNECK, 14.8, zh0, z0 + 1.4) + box(n0, n1, VNECK, y1, zh0, z0 - 0.3), DARK), (M.sphere(0.6, 16).translate([(h0 + h1) / 2, y1 - 2.0, zh0]), DARK)]                      # the T rail
    turn = cyl((0.0, *SHT), 'x', TURN_R[1] + 0.3, 2 * WALL_X + 0.6, 160)                                    # its hidden inner corner is bevelled round: there the shoulder link turns past
    tyre = cyl((40.0, *SHT), 'x', ARCH_R - 1.0, 19.6, 128)                                                 # and its outer lower one, round the wheel
    wall = box(*[v + d for v, d in zip(CR_STOP, (-0.3, 0.3, -0.3, 0.3, -0.3, 0.3))])
    return keep([(q.translate([0.0, VUP, 0.0]) - turn - tyre - crown_room() - wall, c) for q, c in P])

def vent_room(c=0.3):
    """Cut from the shoulder for its vent housing: its path from the truck to the robot, the T rail's groove and its two clicks."""
    z0, z1 = VZ; (h0, h1), (n0, n1), (y0, y1), (zh0, zh1) = VTAIL
    q = ccw(V_OUT).offset(c, JoinType.Miter, 2.0); sw = CS.batch_boolean([q.translate((0.0, d)) for d in np.linspace(-1.0, VUP, 30)], OpType.Add)
    cr = ccw(V_CR).offset(c, JoinType.Miter, 2.0); sc = CS.batch_boolean([cr.translate((0.0, d)) for d in np.linspace(-1.0, VUP, 30)], OpType.Add)
    path = [sw.extrude(z1 - z0 + 2 * c + 0.6).translate([0.0, 0.0, z0 - c]), sc.extrude(VCZ - z1 + 2 * c).translate([0.0, 0.0, z1 - c]), box(h0 - c, h1 + c, y0 - c, y1 + VUP + c, zh0 - c, zh1 - 1.0 + c), box(n0 - c, n1 + c, VNECK - 0.5, y1 + VUP + c, zh0 - c, z0)]
    return union(path) - box(*CR_STOP) + union([M.sphere(0.8, 16).translate([(h0 + h1) / 2, y1 - 2.0 + d, zh0]) for d in (0.0, VUP)])

# ---- the body of the shoulder
def shoulder_block():
    """The body of the shoulder behind the plate, hidden under the hood in the truck: it carries the plate's post and guides the vent housing. What shows of it on the robot is its orange top and its dark inner side."""
    b = rnd(hull([(x, y, z) for x, y in ((4.8, 13.4), (6.6, 11.6), (45.0, 11.6), (45.0, 34.0), (4.8, 34.0)) for z in (12.8, 46.9)]), 0.3)
    top = box(0.0, 60.0, 0.0, 14.6, 0.0, 60.0); lou = union([hull([(x, y, z) for x in (8.0, 25.0) for y, z in ((yy, 12.0), (yy + 2.2, 12.0), (yy + 2.2, 13.4), (yy, 14.6))]) for yy in np.arange(17.0, 32.0, 3.2)])
    out_ = box(31.0, 60.0, 0.0, 60.0, 0.0, 60.0); return [(b ^ (top + out_), ORANGE), (b - top - out_ - lou, DARK), (wing_post(), GREY)]

# the blade's pattern, as it lies on the robot's shoulder (X, Y as in the truck): the panel step, the light grey band, the lamp and its bezel, the dark edge under the band
def shoulder():
    """Side A shoulder and upper arm in one: the front fender with its mudguard, the block that fills the engine bay,
    the spine past the wheel, and the upper-arm block with the step box."""
    wy, wz = SHT
    turn = shoulder_turn() + joint_room()                                    # (and the bar of the round cover on the link)
    wheel = cyl((40.0, wy, wz), 'x', ARCH_R - 1.2, 19.0, 128)
    plug = box(0.0, 34.7, 44.4, 60.0, 31.6, 60.0) + box(0.0, 34.7, 54.6, 60.0, 31.6, 60.0)      # the shoulder shaft's housing on the cab's front wall
    front = headlight_zone(0.35) + box(0.0, 18.4, -8.0, 6.2, 0.0, 60.0)                 # headlight block, grille
    room = turn + wheel + plug + front + wing_socket() + crown_room() + vent_room() + bumper_room()
    post = [(q, c) for q, c in shoulder_block() if c == GREY]
    gz = guard_zone(0.35); core = rnd(px(WALL_X, 36.0, [(30.8, 12.8), (30.8, 40.4), (35.0, 40.4), (36.4, 34.6), (44.0, 34.6), (45.0, 31.0), (62.0, 31.0), (62.0, 12.8)], k=1.0), 0.6)
    core = grooves(core, [slot((WALL_X, yy, 12.8), (30.0, yy, 12.8), (0, 0, -1), 0.6, 0.6) for yy in (57.6, 66.0)])
    core = core - gz; recess = box(15.0, 31.5, 33.3, 80.0, 14.2, 28.6); arm = box(15.0, 31.5, 33.3, 80.0, 28.6, 40.0)          # beside the link the core is dark, so the joint sits in shadow; its front is the top of the light grey upper arm
    top_ = box(0.0, 60.0, 0.0, 39.0, 0.0, 60.0); P = [((core - room - recess - arm) ^ top_, DARK), (core - room - recess - arm - top_, GREY_L), ((core - room) ^ recess, BLACK), ((core - room) ^ arm, GREY_L)]
    P += [(q - room, c) for q, c in shoulder_block() if c != GREY] + post
    P += bumper_knuckle()
    bed = front + wing_socket() + crown_room() + vent_room() + bumper_room() + plug
    # spine: past the inner side of the wheel to the upper arm
    sp = px(27.4, 30.9, [(24.0, 12.8), (62.5, 12.8), (78.8, 13.2), (78.8, 29.0), (62.5, 29.0), (44.0, 31.4), (24.0, 34.0)], k=0.5)
    P.append((sp - room, DARK))
    P += upper_arm(turn, plug)
    P += [(q - bed - gz - box(30.85, 60.0, 61.0, 90.0, 0.0, 60.0) - box(30.85, 60.0, 57.6, 62.0, 36.0, 42.0), c) for q, c in soft(fender(), 0.5)]      # without its rear end: its slope is on the sliding top, its leg stands beside the elbow
    P.append((lamp_corner() - bumper_room() - crown_room() - vent_room(), ORANGE)); P.append((lamp_cover() - vent_room(), DARK))
    film = box(15.3, 15.54, 14.0, 47.0, 21.35, 24.95) + box(15.3, 23.35, 11.0, 26.0, 21.1, 21.4)      # two skins too thin to print
    return keep([(q - film, c) for q, c in P])

def octo(y, x0, x1, z0, z1, k):
    """An octagon round the arm at Y = y: corners cut by k."""
    return [(x, y, z) for x, z in ((x0 + k, z0), (x1 - k, z0), (x1, z0 + k), (x1, z1 - k), (x1 - k, z1), (x0 + k, z1), (x0, z1 - k), (x0, z0 + k))]

def upper_arm(turn, plug):
    """The upper arm: light grey, eight-sided, tapering from the shoulder to the elbow, with a sunk panel in front and behind and a cuff at its lower end; under it the dark round elbow. And the dark hub on the shoulder pin."""
    wy, wz = SHT; P = []
    sec = [(46.8, UPPER_X + 0.4, 30.6, 12.4, 31.4, 2.0), (57.0, UPPER_X, 30.6, 11.4, 31.4, 3.4), (74.6, 15.6, 29.8, 12.8, 30.0, 3.4), (75.1, 15.2, 30.2, 12.4, 30.4, 3.4), (77.2, 15.4, 30.0, 12.6, 30.0, 3.4), (81.2, 18.4, 28.4, 16.0, 26.4, 2.6)]
    up = union([rnd(hull(octo(a[0], *a[1:]) + octo(b[0], *b[1:])), 0.25) for a, b in zip(sec, sec[1:])])
    f0 = lambda u, v, h: (u, v, 31.4 - max(0.0, v - 57.0) * 0.0795 + h); b0 = lambda u, v, h: (u, v, 11.4 + max(0.0, v - 57.0) * 0.0795 - h)
    pan = [(19.6, 51.0), (25.6, 51.0), (26.6, 52.0), (26.2, 71.2), (25.0, 72.6), (20.4, 72.6), (19.2, 71.2), (18.8, 52.0)]
    cut_ = union([ringed(pan, [(0.45, -0.9), (0.0, 0.05), (0.0, 1.2)], at) for at in (f0, b0)]); cp = np.array([22.7, 61.8]); small = [tuple(cp + (np.array(q) - cp) * (0.74, 0.86)) for q in pan]
    fill = union([hull([at(u, v, h) for u, v in small for h in (-1.6, -0.35)]) for at in (f0, b0)])
    dark = box(10.0, 35.0, 74.2, 74.9, 0.0, 40.0) - rnd(hull(octo(73.0, 16.2, 29.2, 13.4, 29.4, 3.4) + octo(76.0, 16.2, 29.2, 13.4, 29.4, 3.4)), 0.2)
    side = rhull([(x, y_, z) for x, e in ((UPPER_X - 0.6, 0.6), (UPPER_X + 0.8, 0.0)) for y_, z in ((56.0 + e, 17.0 + e), (56.0 + e, 25.8 - e), (66.0 - e, 25.0 - e), (66.0 - e, 17.8 + e))], 0.2) - px(0.0, UPPER_X - 0.1, [(50.0, 10.0), (50.0, 35.0), (70.0, 35.0), (70.0, 10.0)])
    room = turn + plug
    collar = box(0.0, 40.0, 52.6, 57.4, 0.0, 45.0)
    ribs = union([box(0.0, 40.0, v, v + 0.9, 0.0, 45.0) for v in (59.4, 62.4, 65.4, 68.4)])
    rams = union([cyl((x, 61.8, z), 'y', 0.85, 20.0, 32) for x in (20.9, 24.5) for z in (f0(0, 61.8, -0.75)[2], b0(0, 61.8, -0.75)[2])])
    body = up - room - cut_ - dark - rams
    P.append((body - collar, DARK)); P.append((body ^ collar, BLACK)); P.append(((fill ^ up) - room - ribs - rams, GREY_D)); P.append(((rams ^ up) - room, SILVER)); P.append((side - room, GREY_D)); P.append(((up ^ dark) - room - rnd(hull(octo(73.0, 16.2, 29.2, 13.4, 29.4, 3.4) + octo(76.0, 16.2, 29.2, 13.4, 29.4, 3.4)), 0.2), DARK))
    P.append((union([bolts('z', (30.0 if n > 0 else 12.8), [(18.8, 76.2), (26.6, 76.2)], s=n, r=0.45, h=0.6) for n in (1, -1)]), GREY_D))
    eye = rnd(hull(octo(79.0, 18.9, 28.4, 16.2, 26.2, 2.0) + octo(88.0, 18.9, 30.6, 15.8, 28.6, 1.6)), 0.4) + (cyl((24.75, *ELB), 'x', EYE_R, 12.3, 96) ^ M.sphere(9.3, 96).translate([24.75, *ELB]))                              # the elbow: a dark round drum on a short neck, grooved like two rollers
    eye = eye - union([cyl((x, *ELB), 'x', 10.0, w, 96) - cyl((x, *ELB), 'x', EYE_R - 1.0, 2.0, 96) for x, w in ((20.6, 0.7), (24.75, 1.6), (28.9, 0.7))])
    dim = union([M.sphere(0.8, 20).translate([31.0, ELB[0] - 6.0 * np.cos(np.radians(t)), ELB[1] - 6.0 * np.sin(np.radians(t))]) for t in range(0, 91, 15)])
    P.append((eye - cyl((25.0, *ELB), 'x', 3.2 + SC, 20.0, 56) - dim, DARK))
    hub = cyl(((CORE_X + HUB_X) / 2, wy, wz), 'x', TURN_R[0] - 0.4, HUB_X - CORE_X, 128) ^ box(0.0, 30.0, wy - 26.0, wy + 24.0, 11.6, 31.3)      # round shoulder hub on the pin's inner end: smooth and dark, the shadow between chest and arm
    hub = grooves(hub, [slot((x, wy - 15.0, zz), (x, wy + 15.0, zz), (0, 0, n), 0.6, 0.6) for x in (3.4, 6.4) for zz, n in ((31.3, 1), (11.6, -1))])
    P.append((hub - plug - (cyl((CORE_X, wy, wz), 'x', 9.6, 1.6, 96) - cyl((CORE_X, wy, wz), 'x', 7.4, 3.0, 96)), DARK))
    P.append((cyl((CORE_X + 0.3, wy, wz), 'x', 5.0, 1.6, 64), GREY))
    return P

EYE_R = 8.2                                                # the elbow's drum
LEG_Z = 31.4                                               # the mudguard is cut across here: below this its rear leg belongs to the forearm

# ---- the shoulder plate
def guard_zone(c=0.0):
    """Side A: the mudguard's rear leg (grown by c). It turns with the forearm and stands beside the elbow; behind the elbow's axis level its edge is an arc round it, so it passes under the wheel."""
    ey, ez = ELB; x = 34.3 - c
    return (box(x, 65.4, 60.0, ey, -5.0, ez) + cyl(((x + 65.4) / 2, ey, ez), 'x', ELB_R + c, 65.4 - x, 160)) ^ box(x, 65.4, 60.0, 90.0, -5.0, LEG_Z + c)

def inlay(pts, w, at, d=0.6):
    """A dark line w wide along the points: (what to cut, what to fill it with). at(u, v, h): the point on a face, h over it."""
    cut, fill = [], []
    for (a, b), (c, d_) in zip(pts, pts[1:]):
        L = float(np.hypot(c - a, d_ - b)); n = np.array([-(d_ - b), c - a]) / L * w / 2; e = np.array([c - a, d_ - b]) / L * w * 0.4
        q = [(a - e[0] + n[0], b - e[1] + n[1]), (a - e[0] - n[0], b - e[1] - n[1]), (c + e[0] - n[0], d_ + e[1] - n[1]), (c + e[0] + n[0], d_ + e[1] + n[1])]
        cut.append(hull([at(u, v, h) for u, v in q for h in (-d, 1.0)])); fill.append(hull([at(u, v, h) for u, v in q for h in (-d - 0.4, -d + 0.15)]))
    return union(cut), union(fill)

def turned(P):
    """The lower door's half turn: from its place in the truck to its place on the forearm, and back."""
    T = kin.about((0.0, *DOOR_H), (1, 0, 0), 180.0)[:3].tolist()
    return [(q.transform(T), c) for q, c in P]

GV_IN, GV_OUT, GV_Z = (36.2, 70.6), (45.0, 68.2), 28.4      # the elbow guard's two points (X, Y); the floor of the V between them (Z)
D_LIP = ((33.2, 37.8), (75.0, 83.6), (32.5, 34.8))         # the lip on the door's lower edge (X, Y, Z in the truck)
SHX, SHY, SH_R = 47.0, 108.8, 1.95                          # hinge of the front tank's face (X, Y), upright, between the two tanks; radius of its barrel
TK = (11.0, 32.0)                                          # the silver tanks: underside and top (Z)

def tank(x0, x1, y0, y1, k=3.0, d=0.0):
    """A tank's eight-cornered prism along Y, its outer long edges cut by k."""
    z0, z1 = TK
    return hull([(x, y, z) for y in (y0, y1) for x, z in ((x0, z0 + d), (x1 - k, z0 + d), (x1 - d, z0 + k), (x1 - d, z1 - k), (x1 - k, z1 - d), (x0, z1 - d))])

def elbow_guard():
    """Side A elbow guard, the root of the forearm: the orange block behind the front tank's face with the mudguard's rear leg, split by a dark notch into the two points beside the elbow; the
    rear tank; a light grey collar low behind the elbow. It turns on the elbow pin and carries the lower door (the forearm's inner half) and the front tank's face."""
    ey, ez = ELB; z = guard_zone(); y, zh = DOOR_H; front = lambda u, v, h: (u, v, 32.6 + h)
    flap = pxs(34.7, 46.6, [(64.4, 13.0), (69.4, 9.9), (84.6, 9.9), (84.6, 12.0), (76.8, 31.1), (62.0, 31.1)]) - cyl((40.0, *SHT), 'x', WR + 1.4, 60.0, 160) - box(43.2, 60.0, 78.6, 90.0, 0.0, 40.0)
    P = [((flap ^ z) + (px(35.2, 42.6, [(69.6, 14.0), (72.0, 10.4), (86.0, 10.4), (86.0, 28.6), (70.6, 28.6)]) ^ z), BLACK)]      # the black mud flap behind the front wheel, one block up to the mudguard
    vq = [[(33.0, 60.0), (GV_IN[0], 60.0), GV_IN, (38.6, 77.0), (39.5, 87.4), (40.7, 87.4), (41.4, 77.0), GV_OUT, (GV_OUT[0], 60.0)], [(GV_IN[0], 60.0), GV_IN, (34.0, 74.6), (33.0, 74.6), (33.0, 60.0)], [(GV_OUT[0] - 0.02, 60.0), GV_OUT, (47.4, 74.0), (49.0, 74.0), (49.0, 60.0)]]
    vee = union([pz(GV_Z - 0.4, 45.0, q) for q in vq]); top_ = box(30.0, 50.0, 60.0, 90.0, GV_Z, 45.0)
    P = [(q - vee - top_, c) for q, c in P] + [((q ^ top_) - vee, ORANGE) for q, c in P]      # its top is orange: on the robot it runs on from the guard as two points beside the elbow
    body = rhull([(x, yy, zz) for yy in (73.4, 109.8) for x, zz in ((34.6, 9.6), (40.8, 9.6), (43.3, 12.1), (43.3, 30.4), (41.2, 32.6), (34.6, 32.6))], 0.4) + rhull([(43.0, 72.8, 30.4), (45.4, 73.0, 28.4), (47.0, 79.0, 28.0), (47.0, 79.5, 27.4), (43.0, 79.6, 30.4), (43.0, 74.4, 13.4), (47.0, 79.5, 15.6), (47.0, 78.4, 15.0), (43.0, 79.6, 12.6)], 0.25)
    slant = px(30.0, 60.0, [(60.0, 40.0), (73.0, 40.0), (73.0, 30.0), (75.4, 21.0), (83.4, 9.0), (83.4, 0.0), (60.0, 0.0)])                      # its top edge slants: high in front, low behind
    body = body - px(30.0, 60.0, [(70.0, 31.1), (76.6, 31.1), (79.4, 32.7), (79.4, 40.0), (70.0, 40.0)]) - slant
    house = rhull([(x, yy, zz) for x, e in ((34.6, 0.0), (42.6, 1.2)) for yy, zz in ((94.4 + e, 37.0 - e * 0.5), (102.4, 37.0 - e * 0.5), (104.0, 35.2), (107.4, 32.0), (107.4, 28.0), (88.0, 28.0))] + [(36.2, 84.0, 32.4), (40.6, 89.0, 32.4), (36.2, 86.0, 28.0)], 0.35)      # the closed housing of the door's hinge: it runs up to a point
    vent = px(41.7, 50.0, [(81.0, 14.2), (99.0, 14.2), (101.0, 16.2), (101.0, 25.6), (99.0, 27.6), (83.4, 27.6), (81.0, 25.2)])      # louvres in its outer face, behind the tank's face
    n0 = len(P); P += [(q, ORANGE) for q in (body, house)]
    P = P[:n0] + [(q - vee - vent, c) for q, c in P[n0:]] + [((vee ^ body ^ box(30.0, 50.0, 60.0, 90.0, 0.0, GV_Z + 0.2)), BLACK), (vent ^ box(40.0, 41.9, 70.0, 120.0, 0.0, 60.0), BLACK)]
    P += [(rhull([(x, yy + d, zz) for x, d in ((41.4, 0.0), (43.0, 1.0)) for yy in (a, a + 1.3) for zz in (14.6, 27.2)], 0.2) ^ vent, GREY_D) for a in (83.6, 86.8, 90.0, 93.2, 96.4)]
    P.append((cyl((33.4, ey, ez), 'x', 8.4, 4.4, 72), DARK))
    P.append((cyl((26.3, ey, ez), 'x', 3.2, 17.4, 56) + cyl((17.6, ey, ez), 'x', 5.6, 1.4, 64) - cyl((16.9, ey, ez), 'x', 3.4, 1.0, 48), GREY))                       # the elbow pin and its round cover on the body side
    P.append((M.sphere(0.55, 16).translate([31.2, ey - 6.0, ez]), GREY_D))                              # its click
    eye = cyl((24.5, ey, ez), 'x', EYE_R + 0.4, 13.4, 96)
    P.append(((rhull([(x, yy, zz) for x, e in ((17.0, 1.2), (18.4, 0.0), (29.0, 0.0)) for yy, zz in ((87.0 + e, 11.4 + e), (89.4 + e, 9.0 + e), (95.4, 7.4 + e), (97.2, 9.0 + e), (97.2, 18.4), (87.0 + e, 18.4))], 0.4) + rbox(27.6, 36.0, 88.0, 95.0, 9.8, 18.4, 0.4)) - eye, ORANGE))
    # ---- the rear tank: silver, eight-cornered, with a sunk panel on its top (the front of the robot's forearm) and a dark seam where the wrist guard begins
    tk = rnd(hull([(x if x < 36 else x - e, y_, min(max(zz, TK[0] + e), TK[1] - e)) for y_, e in ((110.6, 1.6), (112.4, 0.0), (126.0, 0.0), (134.8, 1.7), (136.9, 3.4)) for x, zz in ((34.6, 11.0), (43.6, 11.0), (46.8, 14.2), (46.8, 28.8), (43.6, 32.0), (34.6, 32.0))]), 0.3); top = lambda u, v, h: (u, v, TK[1] + h)
    seam_ = union([tank(30.0, 60.0, a, a + 0.9, 3.2, -2.0) - tank(30.0, 46.1 - d, a - 1.0, a + 2.0, 3.0, 0.7 + d * 0.8) for a, d in ((112.6, 0.0), (126.4, 0.1))])
    face = [(34.0, 109.0), (43.5, 109.0), (43.5, 117.4), (40.6, 124.0), (40.6, 131.0), (39.4, 133.0), (34.0, 133.0)]; plate = pz(29.8, 33.0, face); rim = pz(31.4, 33.0, [(33.0, 108.0), (44.0, 108.0), (44.0, 117.6), (41.1, 124.2), (41.1, 131.2), (39.6, 133.5), (33.0, 133.5)]) - plate                 # its top is an orange plate that narrows towards the wrist
    tl = [inlay(p, 0.7, top) for p in ([(41.4, 113.4), (41.4, 117.0), (38.6, 123.0), (38.6, 129.6)],)]; tc = union([a for a, _ in tl])
    P += [(tk - seam_ - plate - rim, SILVER), ((tk ^ plate) - tc, ORANGE), (tank(35.6, 45.9, 112.0, 127.6, 3.0, 0.9) - plate, DARK)] + [(b, BLACK) for _, b in tl]; P.append((box(34.7, 43.2, 107.0, 112.0, 12.0, 31.0) - box(30.0, 35.4, 109.0, 120.0, 0.0, 60.0), DARK)); P.append((rhull([(x, y_, zz) for x, y_, zz in ((35.6, 111.0, 9.8), (42.6, 111.0, 9.8), (43.6, 111.0, 11.6), (35.6, 111.0, 12.4), (35.6, 136.0, 9.8), (41.4, 136.0, 9.8), (42.2, 136.0, 12.4), (35.6, 136.6, 13.4))], 0.25), DARK))      # (its foot under the tank)
    for z0, z1 in ((11.8, 16.0), (27.0, 31.2)):                                                       # the tank face's hinge
        P.append((cyl((SHX, SHY, (z0 + z1) / 2), 'z', SH_R, z1 - z0, 48) + box(43.0, SHX, SHY - 0.9, SHY + 1.0, z0, z1), DARK))
    P.append((cyl((SHX, SHY, 21.5), 'z', 0.9, 18.0, 40), SILVER)); P.append((M.sphere(0.42, 16).translate([SHX, SHY - 1.35, 16.05]), GREY_D))
    ins = box(30.0, 35.5, 75.4, 98.0, 9.0, 30.4); P = [(q - ins, c) for q, c in P[:2 + n0]] + [(union([q for q, _ in P[:2 + n0]]) ^ ins, DARK)] + P[2 + n0:]                 # its side towards the elbow is dark
    hole = cyl((36.9, y, zh), 'x', 2.0 + SC, 8.8, 48) + cyl((40.6, y, zh), 'x', 2.9 + SC, 1.9, 48) + union([M.sphere(0.7, 16).translate([34.6, y, zh + d]) for d in (2.6, -2.6)])
    hole = hole + box(30.0, 35.4, 110.4, 124.6, 9.0, 30.6) + door_lip(0.3) + union([q for q, _ in turned([(door_lip(0.3), 0)])])
    return keep([(q - hole, c) for q, c in P])

def door_lip(c=0.0):
    """A lip on the door's lower outer edge (a small sill in the truck): on the robot it lies over the seam between the two halves of the forearm."""
    (x0, x1), (y0, y1), (z0, z1) = D_LIP
    return hull([(x, y, z) for x, z, e in ((x0, z0 - c, 0.0), (x1 + c, z0 - c, 0.0), (x1 + c, z1 + c - 0.9, 0.0), (x1 + c - 0.9, z1 + c, 0.9), (x0, z1 + c, 0.9)) for y in (y0 - c + e, y1 + c - e)])

DRUM_FLAT = 125.4                            # the drum's rear side is flat here: the back panels stand right behind it
DRUM, DRUM_X = (119.7, 67.45, 6.75), (15.4, 29.2)           # the air tank behind the cab (Y, Z, radius), along X

def air_tank():
    """Side A air tank behind the upper cab: a dark ribbed drum with a grey disc cap at its end, on a foot on the cab's back wall."""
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
    return [(d, DARK), (foot, DARK), (cap, GREY)]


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
    """The part of the cab side that goes to the forearm (grown by c): the lower door, below the seam under the windows."""
    x, y = DOOR_X - c, DOOR_Y - c
    return box(x, 40.0, y, DOOR_Y1 + c, 28.0, SPLIT[0] + c) + box(29.4 - c, 40.0, y, DOOR_Y1 + c, 53.6 - c, SPLIT[0] + c) + box(31.5 - c, 40.0, y, DOOR_Y1 + 2.7 + c, 37.8 - c, SPLIT[0] + c)      # (its outer skin reaches a little further back)

FP_Y, FP_OUT = (76.2, 95.0), 8.6             # the forearm plate in the door's underside (Y range in the truck); it slides this far up the forearm

def forearm_plate():
    """Side A forearm plate: flat armour on the front of the robot's forearm. In the truck it lies in the underside of the door; it slides up over the hollow at the elbow on two tongues.
    Orange with a double dark line; its inner upper corner is a light grey piece."""
    y0, y1 = FP_Y; at = lambda u, v, h: (u, v, 32.6 - h)
    q = rnd(hull([(x, y, z) for z, e in ((35.3, 0.0), (33.4, 0.0), (32.6, 0.8)) for x, y in ((18.7 + e, y0 + e), (31.0 - e, y0 + e), (31.0 - e, y1 - e), (28.6 - e, y1 - e), (22.6 - e * 0.5, y1 - 5.0 - e * 0.5), (18.7 + e, y1 - 5.0 - e))]), 0.15)
    ln = [inlay(p, 0.7, at) for p in ([(28.6, 77.8), (28.6, 85.4), (26.0, 89.2)],)]; cut_ = union([a for a, _ in ln])
    gr = pz(30.0, 34.3, [(10.0, 84.4), (20.9, 84.4), (23.0, 87.2), (23.0, 100.0), (10.0, 100.0)]); gp = pz(30.0, 34.3, [(10.0, 85.0), (20.6, 85.0), (22.4, 87.4), (22.4, 100.0), (10.0, 100.0)])
    face = M.hull_points(np.array([(x, y, 32.9) for x, y in ((19.3, 76.6), (30.9, 76.6), (30.9, 92.6), (24.2, 92.6), (23.0, 84.0), (19.3, 84.0))] + [(x, y, 30.0) for x, y in ((21.0, 78.4), (29.0, 78.4), (29.0, 83.6), (25.6, 83.6), (24.6, 81.6), (21.0, 81.6))], float))
    vee = union([hull([(x + dx, y + dy, z) for x, y in e for dx in (-0.4, 0.4) for dy in (-0.4, 0.4) for z in (28.0, 30.8)]) for e in (((22.2, 79.8), (26.8, 79.8)), ((26.8, 79.8), (27.8, 87.0)))])
    return keep([(face - vee - q, ORANGE), (face ^ vee - q, BLACK), (q - cut_ - gr, ORANGE), (q ^ gp, ORANGE), (box(17.2, 32.5, y0, y1 - 5.4, 34.4, 35.3) - q, ORANGE), (box(19.4, 23.4, 84.2, y1 - 5.6, 33.7, 34.5), BLACK), (M.sphere(0.5, 16).translate([24.8, 79.0, 35.05]), ORANGE)] + [(b ^ q, BLACK) for _, b in ln])

def forearm_bed():
    """Cut from the door for the forearm plate: its bed, the grooves of its tongues and its two clicks."""
    y0, y1 = FP_Y
    return box(18.4, 31.3, y0 - 0.3, 120.0, 28.0, 35.6) + box(16.9, 32.8, y0 - 0.3, y1 + FP_OUT - 5.1, 34.1, 35.6) + union([M.sphere(0.75, 16).translate([24.8, 79.0 + d, 35.05]) for d in (0.0, FP_OUT)])

GAR, FC = (17.6, 32.3, 36.6, 58.2), 2.7                     # the fist's garage in the door (X, X, Z, Z); the corners of its mouth, and of the hand, are cut by this much

def fist_garage():
    """The fist's garage, open at the door's front edge through a mouth with cut corners: the flange behind the hand has full corners and can't leave."""
    x0, x1, z0, z1 = GAR
    return union([box(x0, x1, 76.7, 93.7, z0, z1), box(x0, x1, 76.7, 99.6, 46.2, z1), hull(octo(70.0, x0, x1, z0, z1, FC) + octo(78.0, x0, x1, z0, z1, FC))] + [M.sphere(0.75, 16).translate([x1 - 0.2, 97.6 - d, 52.0]) for d in (0.0, FIST_OUT)])

def door_armour(cab_pieces):
    """Side A lower door: the cab's side below the windows, 18 mm thick. On the robot it is the inner half of the forearm; the fist lives in it, and its hidden faces are sculpted as armour:
    orange behind, with a sunk panel, light grey at the elbow and dark grey at the wrist towards the body."""
    P = keep([(q ^ door_zone() ^ box(0.0, 34.3, DOOR_Y + 0.15, 200.0, 0.0, 200.0), c) for q, c in cab_pieces]); y, z = DOOR_H; x = DOOR_X; zt = SPLIT[0]
    back = lambda u, v, h: (u, v, zt + h); inn = lambda u, v, h: (x - h, u, v)
    edge = hull([(a, b, c) for b in (70.0, 114.0) for a, c in ((x - 1.0, zt - 1.6), (x + 1.7, zt + 1.1), (x - 1.0, zt + 1.1))]) + pz(50.0, 62.0, [(x - 1.0, 98.4), (x + 1.8, 101.6), (x - 1.0, 101.6)]) + pz(28.0, 62.0, [(x - 1.0, 74.0), (x + 1.2, 74.0), (x, 88.0), (x - 1.0, 88.0)])      # its long inner edge and the corner at the elbow are cut off
    pan = ringed([(18.8, 78.0), (30.4, 78.0), (30.4, 87.4), (27.0, 92.2), (18.8, 92.2)], [(0.6, -0.7), (0.0, 0.05), (0.0, 1.0)], back)
    ln = [inlay(p, 0.7, lambda u, v, h: (u, v, zt - 0.7 + h), 0.4) for p in ([(27.8, 79.8), (27.8, 86.2), (25.2, 90.0)],)]
    side = [ringed(q, [(0.5, -0.8), (0.0, 0.05), (0.0, 1.0)], inn) for q in ([(77.0, 38.6), (84.6, 38.6), (84.6, 56.0), (77.0, 56.0)],)]; st = slot((x, 86.6, 30.0), (x, 86.6, 62.0), (-1, 0, 0), 0.9, 1.0)
    edge = edge + hull([(a, b, c) for a in (14.0, 33.2) for b, c in ((74.0, 32.0), (74.0, 35.2), (75.6, 33.9), (78.6, 32.0))]) + hull([(a, b, c) for b in (70.0, 114.0) for a, c in ((x - 1.0, 32.0), (x - 1.0, 35.4), (x + 0.1, 34.7), (x + 1.3, 33.0), (x + 1.6, 32.0))])      # and the edges of the robot's wrist and front, out of sight in the truck
    cuts = fist_garage() + forearm_bed() + edge + pan + side[0] + st + union([a for a, _ in ln]); lamp = rhull([(a, b, c) for a, b in ((20.4, 79.6), (21.4, 78.4), (23.4, 78.4), (24.4, 79.6), (24.4, 81.0), (23.4, 82.2), (21.4, 82.2), (20.4, 81.0)) for c in (35.6, 36.5)], 0.1)
    P = [(q - cuts - lamp, c) for q, c in P]
    lo, up = box(0.0, x + 1.6, 60.0, 86.6, 36.0, 70.0), box(0.0, x + 1.6, 86.6, 120.0, 36.0, 70.0)
    P = [(q - lo - up, c) for q, c in P] + [(q ^ lo, ORANGE) for q, _ in P] + [(q ^ up, ORANGE) for q, _ in P]
    end_ = box(15.0, 30.4, 95.4, 102.0, 28.0, 58.6); P = [(q - end_, c) for q, c in P] + [(union([q for q, _ in P]) ^ end_, DARK)]                 # its end at the elbow is dark
    P += [(rbox(x + 0.1, x + 1.2, a, a + 1.2, 40.0, 54.6, 0.2), DARK) for a in (78.4, 80.4, 82.4)] + [(lamp, AMB)] + [(b, BLACK) for _, b in ln]
    P.append((rhull([(a, b, c) for a, e in ((32.2, 0.0), (32.8, 0.0), (33.2, 0.5)) for b in (DOOR_Y + 0.2 + e, 103.6 - e) for c in (50.0 + e, 57.2 - e)], 0.1) - fist_garage(), ORANGE)); P.append((bolts('x', 33.2, [(79.0, 53.4), (97.0, 53.4)], s=1, r=0.5, h=0.6), GREY_D))      # a raised belt over the fist's garage
    P.append((door_lip(), ORANGE)); P.append((cyl((32.8, y, z), 'x', 3.0, 3.0, 56) + box(31.3, 34.2, y - 3.0, y + 1.7, z, 37.0) - forearm_bed(), ORANGE))
    P.append((cyl((37.0, y, z), 'x', 2.0, 7.8, 48) + cyl((40.6, y, z), 'x', 2.9, 1.3, 48), SILVER)); P.append((M.sphere(0.5, 16).translate([34.3, y, z + 2.6]), GREY_D))      # hinge pin, captive in the guard's housing, and its click
    return whole(P)

def fist():
    """Side A fist, in one piece, as it lies in the door: knuckles forwards, thumb down (on the robot: thumb to the front, back of the hand outwards, palm to the body). It is closed and holds nothing."""
    x0, x1, z0, z1 = GAR[0] + 0.3, GAR[1] - 0.3, GAR[2] + 0.3, GAR[3] - 0.3; P = []
    P.append((rbox(22.0, 30.6, 80.4, 93.2, z0 + 0.4, z1 - 0.4, 0.6), BLACK))                                  # palm
    P.append((rhull([(x, y, z) for x, e in ((28.6, 0.0), (30.6, 0.0), (x1 - 0.5, 0.9)) for y, z in ((82.4 + e, z0 + 1.0 + e), (82.4 + e, z1 - 1.0 - e), (92.4 - e, z1 - 1.0 - e), (92.4 - e, z0 + 1.0 + e))], 0.3), DARK))      # back of the hand
    P.append((rhull([(x, y, z) for x, e in ((x1 - 0.9, 0.0), (x1, 0.7)) for y, z in ((84.4 + e, z0 + 3.4 + e), (84.4 + e, z1 - 3.4 - e), (90.6 - e, z1 - 5.0 - e), (90.6 - e, z0 + 5.0 + e))], 0.15), GREY_D))      # its armour plate
    for k in range(4):                                                                                  # four curled fingers, each in three joints
        a = z0 + 0.05 + 5.25 * k; b = a + 4.75; d = (0.7, 0.0, 0.3, 1.1)[k]
        seg = lambda pts, rr=0.55: rnd(hull([(x, y, z) for x, y in pts for z in (a, b)]), rr)
        P.append((seg([(25.0, 82.0), (30.2, 82.0), (31.3, 80.8), (30.6, 77.6 + d), (25.4, 79.6 + d)]), DARK))
        P.append((seg([(30.2, 77.0 + d), (28.6, 75.2 + d), (20.4, 74.9 + d), (19.0, 76.2 + d), (20.0, 78.6 + d), (27.0, 79.4 + d)]), BLACK))
        P.append((seg([(20.4, 76.6 + d), (18.8, 76.0 + d), (x0, 77.8 + d), (x0, 83.6), (18.8, 85.0), (21.6, 84.4), (22.6, 80.0)]), DARK))
        P.append((rhull([(x, y, z) for x, e in ((30.2, 0.0), (x1 - 0.1, 0.55)) for y, z in ((77.4 + d + e, a + 0.45 + e), (77.4 + d + e, b - 0.45 - e), (81.4 - e, b - 0.45 - e), (81.4 - e, a + 0.45 + e))], 0.12), GREY_D))      # knuckle plate
    P.append((rhull([(x, y, z) for x, y in ((x0, 92.0), (22.8, 92.6), (22.8, 87.6), (20.6, 85.4), (x0, 86.0)) for z in (z0 + 0.2, z0 + 7.0)], 0.6), DARK))                # thumb
    P.append((rhull([(x, y, z) for x, y in ((x0, 86.6), (21.4, 85.0), (21.4, 80.8), (19.4, 79.4), (x0, 81.0)) for z in (z0 + 0.2, z0 + 4.6)], 0.6), BLACK))              # its tip, over the fingers
    env = hull(octo(60.0, x0, x1, z0, z1, FC) + octo(120.0, x0, x1, z0, z1, FC))
    P = [(q ^ env, c) for q, c in P]
    P.append((hull(octo(92.4, x0, x1, z0, z1, FC) + octo(93.4, x0, x1, z0, z1, FC)), DARK)); P.append((box(20.8, 29.2, 93.0, 97.0, 47.4, z1), DARK)); P.append((box(x0, x1, 95.7, 99.3, 46.5, z1), DARK))      # wrist, neck, flange
    P.append((M.sphere(0.5, 16).translate([x1 + 0.1, 97.6, 52.0]), DARK))
    return keep(P)


STK_X, STK_Y = 44.05, 125.7                                             # the exhaust's axis in the truck (X, Y)
STK_B, STK_Z = (5.15, 6.6), (57.6, 82.4)                      # the heat shield's box: half widths (X, Y), foot and top (Z)
PIPE_R, PIPE_Z = 3.7, (76.6, 107.0)                         # the pipe: radius, its foot in the box, its top
PIPE_IN = 12.4                                              # it sinks this far into its heat shield on the robot
def pipe_lugs(c=0.0, down=0.0):
    """The two lugs on the pipe's foot (grown by c; down: their groove, this much longer downwards)."""
    x, y = STK_X, STK_Y; z = PIPE_Z[0]; q = box(-0.95 - c, 0.95 + c, -5.5 - c, 5.5 + c, 0.0, 2.6 + 2 * c + down)
    return q.translate([x, y, z - c - down])

PIPE_BEND = (97.3, 6.0, 70.0, 1.4)                         # its short bent tip: where the bend begins (Z), its radius, its angle (deg), the straight end. It bends to the rear in the truck, so outwards on the robot

def pipe_run(r, a0, a1, z0, past=0.0):
    """The pipe's path as a solid of radius r: upright from z0, then round the bend from a0 to a1 degrees, and past mm straight on."""
    x, y = STK_X, STK_Y; zb, Rb = PIPE_BEND[:2]; disc = M.cylinder(0.02, r, r, 96).translate([0.0, 0.0, -0.01])
    def at(a, d=0.0):
        t = np.radians(a); return disc.rotate([-a, 0.0, 0.0]).translate([x, y + Rb * (1.0 - np.cos(t)) + d * np.sin(t), zb + Rb * np.sin(t) + d * np.cos(t)])
    D = ([disc.translate([x, y, z0])] if a0 == 0.0 else []) + [at(a) for a in np.linspace(a0, a1, max(2, int((a1 - a0) / 6.5) + 1))] + ([at(a1, past)] if past else [])
    return union([M.batch_hull([p, q]) for p, q in zip(D, D[1:])])

def stack_pipe():
    """Side A: the exhaust pipe, plain and polished, with a short bent tip and a dark bore. It slides in the heat shield's box on two lugs at its foot, which stop under the box's top and keep it from turning."""
    x, y = STK_X, STK_Y; z0 = PIPE_Z[0]; R = PIPE_R; A, past = PIPE_BEND[2:]
    tube = pipe_run(R, 0.0, A, z0, past); bore = pipe_run(R - 0.8, 0.0, A, PIPE_BEND[0] - 6.0, past + 5.0)
    dim = [M.sphere(0.5, 16).translate([x + 0.95, y + s * 4.7, z0 + 1.3]) for s in (1, -1)]
    return keep([((tube - bore) + pipe_lugs(), CHROME), (pipe_run(R - 0.8, 0.0, 14.0, PIPE_BEND[0] - 6.0), BLACK), (union(dim) - tube - pipe_lugs(), GREY_D)])

def tank_face():
    """Side A: the outer face of the front silver tank. It folds 180 degrees back on an upright hinge onto the rear tank; its hidden side is a closed armour plate on the outside of the forearm:
    a light grey frame with louvres, and below it the wrist guard."""
    x0, xm = 43.6, 45.7; z0, z1 = TK; at = lambda u, v, h: (x0 - h, u, v); full = rnd(tank(34.6, 47.0, 80.0, 107.2) ^ box(x0, 60.0, 0.0, 200.0, 0.0, 90.0), 0.25)
    lines = union([tank(30.0, 60.0, a, a + 0.8, 3.0, -2.0) - tank(30.0, 46.4, a - 1.0, a + 2.0, 3.0, 0.4) for a in (82.8, 103.4)] + [slot((47.0, 83.2, zz), (47.0, 103.8, zz), XA, 0.5, 0.5) for zz in (15.4, 27.6)] + [slot((47.0, 93.4, 15.4), (47.0, 93.4, 27.6), XA, 0.5, 0.5)])
    ring = lambda q, d0, d1=0.7: ringed(q, [(d1, -d0), (0.0, 0.05), (0.0, 1.0)], at)
    louv = ring([(91.4, 14.8), (102.4, 14.8), (104.4, 16.8), (104.4, 26.2), (102.4, 28.2), (91.4, 28.2)], 1.7, 0.4); gap_ = box(x0 - 1.0, x0 + 1.5, 86.4, 88.0, 12.2, 30.8)
    slope = hull([(a, b, c) for c in (0.0, 60.0) for a, b in ((x0 - 1.0, 87.0), (x0 + 0.3, 87.0), (x0 + 1.8, 79.0), (x0 - 1.0, 79.0))]); nick = box(x0 - 1.0, x0 + 1.7, 82.6, 87.0, 18.4, 24.6)
    inner = full ^ box(0.0, xm, 0.0, 200.0, 0.0, 90.0)
    P = [(full - inner - lines, SILVER), (inner - louv - gap_ - slope - nick - lines, ORANGE), (box(xm - 0.35, xm + 0.1, 84.0, 104.6, 14.0, 28.4), BLACK)]
    disc = lambda r, a, b: cyl(((a + b) / 2, 97.6, 21.5), 'x', r, b - a, 64)                       # the round elbow disc of the robot's forearm, sunk flush in the louvre bed
    P += [(disc(6.3, x0 + 0.1, xm) - disc(4.6, x0 - 1.0, xm - 0.6), SILVER), (disc(4.6, x0 + 0.7, xm - 0.55), BLACK), (disc(2.4, x0 + 0.1, x0 + 0.75), SILVER)]
    bi, bo = [(90.0, 13.6), (90.0, 29.4), (105.8, 13.6), (105.8, 29.4)], [(85.0, 14.2), (85.0, 28.8), (101.8, 14.2), (101.8, 28.8)]; sink = union([cyl((x0, u, v), 'x', 0.75, 0.9, 20) for u, v in bi] + [cyl((47.0, u, v), 'x', 0.7, 0.9, 20) for u, v in bo])
    P = [(q - sink, c) for q, c in P] + [(bolts('x', x0 + 0.45, bi, s=-1, r=0.45, h=0.45), GREY), (bolts('x', 46.55, bo, r=0.42, h=0.45), GREY_D)]                    # (sunk heads: nothing stands out of either face)
    P.append((cyl((SHX, SHY, 21.5), 'z', SH_R, 10.4, 48) + box(45.8, 47.4, 106.6, SHY, 16.35, 26.65), DARK))
    return keep([(q - cyl((SHX, SHY, 21.5), 'z', 0.9 + 0.25, 40.0, 40) - union([cyl((SHX, SHY, zz), 'z', SH_R + 0.3, 5.4, 48) for zz in (13.6, 29.4)] + [M.sphere(0.55, 16).translate([SHX, SHY + d, 16.2]) for d in (1.35, -1.35)]), c) for q, c in P])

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

FLAP_R = 1.8                                                 # radius of the knuckle of the back skirt's flap
def back_shelf():
    """Side A bracket of the back skirt (drawn stowed in the truck's deck). On the robot it hangs behind the waist block: its top arm reaches back
    under the torso's floor and carries it, its lower edge leans against the block, like a shelf bracket. The flap hangs from it."""
    (y, z), (fy, fz) = BSH, BFH; x0, x1 = BS_X; T = BLOCK_TOP
    body = px(x0, x1, [(134.5, 53.6), (134.5, T), (y, T), (y + 1.4, z + 1.4), (y + 1.4, z - 1.0), (y - 1.0, 53.6)]) + cyl(((x0 + x1) / 2, y, z), 'x', 2.1, x1 - x0, 64)
    kn = union([box(a, b, fy, 135.0, 53.6, T) + cyl(((a + b) / 2, fy, fz), 'x', 1.6, b - a, 48) for a, b in ((x0, 12.6), (26.6, x1))]) + cyl((19.6, fy, fz), 'x', 0.75, 14.4, 32)      # (with the flap's hinge pin between them)
    body = body - cyl(((12.6 + 26.6) / 2, fy, fz), 'x', FLAP_R + 0.3, 14.0, 48)
    arm = px(*BRK_X, back_turned([(138.0, 56.6), (153.6, 56.75), (153.6, 56.4), (152.3, 55.5), (150.8, 54.6), (141.4, 50.6), (138.6, 50.4), (137.4, 52.0)]), k=0.3)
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
    pl = pz(54.2, T, out); pl = pl + union([box(12.9, 26.3, 130.0, fy, 53.7, T), cyl((19.6, fy, fz), 'x', FLAP_R, 13.4, 48)]) - cyl((19.0, fy, fz), 'x', 1.0, 60.0, 32)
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
    n = np.array([np.cos(np.radians(BFLARE)), np.sin(np.radians(BFLARE))]); b = np.array([y - (fz - z), z + fy - y]); u = np.array([n[1], -n[0]]); e = b - (FLAP_R + 0.35) * n
    for s in (1, -1):
        X = lambda a, c: sorted((s * a, s * c))
        Q += [box(*X(6.0, 31.3), 126.9, 145.0, BED_Z, 60.0), box(*X(5.9, 28.2), 112.9, 128.0, BED_Z, 60.0), box(*X(5.9, 17.4), 111.0, 113.0, BED_Z, 60.0), cyl((s * 18.65, fy, fz), 'x', FLAP_R + 0.3, 25.3, 48),
              (cyl((s * (BRK_X[0] + BRK_X[1]) / 2, y, z), 'x', 16.1, BRK_X[1] - BRK_X[0] + 0.6, 128) ^ box(-60.0, 60.0, 100.0, 141.3, 0.0, 80.0)), cyl((s * 18.65, y, z), 'x', 2.45, 25.3, 64),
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

HIP_FL = ((45.4, 47.8, 27.6), (48.5, 50.5, 23.8), (51.2, 53.0, 22.0), (53.7, 55.6, 23.6))      # the ribbed flank slats on the skirt's waist block: from Z, to Z, out to X: pinched in the middle

def hip_flanks():
    """The front of the waist block where the robot's belly meets the skirt: on each side of the abs a column of chamfered ribs, pinched in above the hips, over a dark
    recessed backing, with a grey strut running up and in across them. In the truck they lie in the cab's floor."""
    rib = lambda z0, z1, x1, y0: rhull([(x, y, z) for x, z in ((17.4, z0), (x1, z0), (x1 - 0.5, z1), (17.4, z1)) for y in (103.6, y0 + 0.7)] + [(x, y0, z) for x, z in offset_in([(17.4, z0), (x1, z0), (x1 - 0.5, z1), (17.4, z1)], 0.55)], 0.15)
    P = [(union([rib(z0, z1, x1, 101.6) for z0, z1, x1 in HIP_FL[::2]]), GREY_L), (union([rib(z0, z1, x1, 102.2) for z0, z1, x1 in HIP_FL[1::2]]), GREY)]
    strut = hull([(x + d, y, z) for x, z, w in ((25.6, 46.0, 1.7), (18.8, 55.4, 1.0)) for d in (-w, w) for y in (101.6, 102.9)])
    back = hull([(x, y, z) for x, z in ((17.4, 45.8), (25.0, 45.8), (20.4, 51.6), (21.6, 55.4), (17.4, 55.4)) for y in (102.8, 103.6)])
    return both_sides(stacked([(strut, DARK)] + P + [(back, BLACK)]))

PIPE_AT = (96.6, 42.6, 8.0)                               # the chrome plumbing under the grille (robot and waist frame): its middle (Y), its height (Z), its half width; it stays behind the latch's bar and clear of the skirt's plates

def belly_pipes():
    """The robot's chrome plumbing under the grille: a closed cross pipe with two flanges that turns back into the waist at both ends. Solid; it joins nothing but the waist."""
    y, z, w = PIPE_AT; L = [rod((-w, y, z), (w, y, z), 1.6, 32)]
    for s in (1, -1):
        L += [M.sphere(1.6, 32).translate([s * w, y, z]), rod((s * w, y, z), (s * w, 101.2, z), 1.6, 32), rod((s * 5.6, y, z), (s * 6.8, y, z), 2.2, 32)]
    return [(union(L), SILVER)]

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
    keys = keys + both_solid(box(14.4, 17.3, 101.0, 113.1, 44.8, 45.6))                              # (no thin floor under the hanger's shaft)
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
    P += [(rhull([(s * x, hy + r * np.cos(a), hz + r * np.sin(a)) for x, r in ((32.6, 3.6), (33.7, 3.6), (34.0, 3.2)) for a in np.radians(np.arange(22.5, 360, 45))], 0.15), SILVER) for s in (1, -1)]
    # centre plate (robot front): light grey, tapering down, with a large amber lamp at its top, on a green body in which the tip slides
    pk = ctip_room(); C = []
    C.append((rhull([(s * w, y, z) for s in (1, -1) for y, e, k in ((98.6, 0.9, 0.0), (99.5, 0.0, 0.0), (100.6, 0.0, 0.0), (104.6, 0.0, 1.0)) for w, z in ((9.3 - e - 2.4 * k, 40.6 - e), (8.9 - e - 2.6 * k, 31.0), (7.1 - e - 1.0 * k, 13.0), (6.7 - e - 0.8 * k, 9.9 + e))], 0.35), GREEN_D))      # narrower behind: the thighs swing past it
    C.append((plate_y([(-8.6, 43.4), (8.6, 43.4), (8.2, 36.0), (5.4, 11.6), (-5.4, 11.6), (-8.2, 36.0)], 99.8, 97.0, 1.1, 0.35, [0.6, 0.6, 0.0, 0.9, 0.9, 0.0]), GREY_L))
    C.append((plate_y([(-5.6, 42.6), (5.6, 42.6), (4.5, 35.4), (-4.5, 35.4)], 98.4, 96.7, 0.3, 0.2), BLACK)); C.append((plate_y([(-4.0, 41.2), (4.0, 41.2), (3.4, 37.0), (-3.4, 37.0)], 98.0, 96.35, 0.5, 0.2), AMB))
    C[1] = (C[1][0] + hull([(0.0, 95.95, 35.2), (0.0, 95.95, 15.6)] + [(u * sx, 97.4, w) for u, w in ((7.0, 36.0), (4.6, 12.6)) for sx in (1, -1)]), SILVER)      # the silver codpiece
    cl = [slot((s * 6.9, 97.0, 30.4), (s * 5.6, 97.0, 29.4), (0, -1, 0), 0.6, 0.7) for s in (1, -1)]
    P += [(grooves(q, cl) - keys - pk if c == SILVER else q - keys - pk, c) for q, c in C]
    # its counterpart behind: a light grey plate that runs down and forward under the latch, on the housing of the post, with a green tip
    P.append((hull([(s * w, a, b) for s in (1, -1) for w, a, b in ((2.5, 119.2, 13.0), (2.5, 119.2, 30.0), (2.5, 136.0, 30.0), (2.2, 128.0, 13.0))]) - keys, DARK))
    P.append((rhull([(s * w, a, b) for s in (1, -1) for w, a, b in ((4.8, 133.0, 31.0), (4.8, 136.4, 31.0), (4.2, 137.7, 30.6), (3.5, 132.4, 25.0), (3.7, 135.0, 25.0), (3.2, 136.0, 24.8), (2.5, 129.0, 15.6), (2.6, 130.6, 15.0), (2.0, 132.0, 15.2))], 0.3) - keys, GREY_L))
    P.append((rhull([(s * w, a, b) for s in (1, -1) for w, a, b in ((2.1, 124.0, 16.0), (2.6, 129.6, 16.2), (2.0, 130.4, 15.6), (1.2, 122.0, 9.4), (0.7, 124.4, 10.4), (1.0, 127.2, 13.8))], 0.3) - keys, GREEN))
    P += [(q - keys, c) for q, c in hip_flanks()]
    # the arms that carry the front skirts: from under the block forward to a knuckle behind each plate, with the hinge pin
    a, z = SKH
    for s in (1, -1):
        X = sorted((s * 17.0, s * 21.8))
        P.append((union([box(*X, a, 109.4, z - 1.7, z + 0.9), box(*X, 107.3, 109.4, z - 1.7, 46.4), cyl((s * 19.4, a, z), 'x', 1.7, 4.8, 48)]) - keys, DARK)); P.append((cyl((s * 19.45, a, z), 'x', 0.9, 9.7, 32), SILVER))
        P.append((M.sphere(0.42, 16).translate([s * 21.68, a + 0.9, z - 0.95]), DARK))
    return P

def ctip_room(c=SC):
    """Cut from the centre plate: the guide its green tip slides in, wider above, so that the tip's shoulders stop on its mouth."""
    return box(-4.8 - c, 4.8 + c, 100.4 - c, 103.4 + c, 0.0, 25.4) + box(-5.5 - c, 5.5 + c, 100.4 - c, 103.4 + c, 11.9 - c, 25.4) + union([M.sphere(0.75, 16).translate([0.0, 103.4 + c, z]) for z in (23.0, 23.0 - CTIP)])

def centre_tip():
    """The green tip of the centre plate, with two orange bars: slides CTIP mm down out of its body, stopped by its shoulders, with a click at both ends."""
    q = rhull([(s * w, y, z) for s in (1, -1) for w, z in ((4.8, 25.0), (4.8, 14.4), (3.6, 8.4)) for y in (100.4, 103.4)], 0.3) + rbox(-5.5, 5.5, 100.4, 103.4, 22.9, 25.0, 0.3)
    q = q - box(-3.5, 3.5, 100.0, 101.2, 13.2, 20.4)
    return [(q, GREEN_D), (box(-3.4, 3.4, 101.1, 101.6, 13.3, 20.3), BLACK), (M.sphere(0.42, 16).translate([0.0, 103.4, 23.0]), GREEN_D)] + [(rhull([(s * 3.4, y, z + d) for s in (1, -1) for y, d in ((101.3, 0.0), (101.3, 2.4), (100.42, 0.3), (100.42, 2.1))], 0.12), ORANGE) for z in (13.8, 17.4)]

FS_O = [(10.0, 40.6), (16.5, 44.0), (28.4, 44.0), (30.8, 40.8), (30.8, 19.0), (29.6, 13.4), (25.0, 16.2), (13.5, 25.8), (9.6, 30.6)]      # the front skirt's outline (X, Z): its lower edge falls to a point outside the thigh, so that the two flaps and the centre plate make a V
FS_F = lambda x: 97.5 + 0.17 * (x - 10.0)                   # Y of its broad face: it leans away outwards, round the hip
FS_B = lambda x: 101.0 + 0.3 * max(x - 22.0, 0.0)            # Y of its back

def fs_slab(pts, lift, e, back=None, k=0.16):
    """A chiselled plate on the front skirt's leaning face: outline pts (X, Z), standing `lift` mm proud of the face with its edges bevelled by e; behind, it reaches to `back` mm behind the face (None: the skirt's back)."""
    q = [tuple(p) for p in offset_in(pts, e)]
    rear = [(x, FS_B(x) if back is None else FS_F(x) + back, z) for x, z in pts]
    return rhull(rear + [(x, FS_F(x) - lift + e, z) for x, z in pts] + [(x, FS_F(x) - lift, z) for x, z in q], k)

def front_skirt():
    """Side A front skirt: a thick green flap that hangs to a point outside the thigh, so that the two and the centre plate make the V of a pelvis; its broad face leans
    away outwards and is chiselled into facets along a crease, with a light grey belt along its top edge, a dark recessed vent and a lighter keel down to the point.
    Its hinge along X is hidden behind it; it lifts forward with the thigh."""
    a, z = SKH
    room = box(16.65, 22.15, 99.7, 112.0, 30.0, 60.0) + cyl((19.4, a, z), 'x', 2.05, 5.5, 48)                              # the arm of the hinge
    door_ = box(29.5, 40.0, 99.0, 110.0, 34.6, 42.0)                # (the cab's door passes here in the truck)
    ridge = [(12.0, 34.0), (28.2, 28.6), (29.2, 15.8)]
    pl = fs_slab(FS_O, 0.0, 1.1, None, 0.3) + rhull([(x, FS_F(x) - 1.35, zz) for x, zz in ridge] + [(x, FS_F(x) + 0.3, zz) for x, zz in offset_in(FS_O, 1.1)], 0.16)
    kn = union([box(14.5, 24.4, 98.6, a, z - 2.0, z + 0.9), cyl((19.45, a, z), 'x', 2.0, 9.9, 48)]) - room
    belt = [(10.8, 39.9), (16.8, 43.2), (28.0, 43.2), (29.9, 40.7), (29.9, 36.6), (19.0, 35.8), (10.8, 36.2)]
    vent = [(18.6, 26.8), (27.0, 24.0), (27.0, 20.2), (23.8, 21.2)]
    keel = [(27.4, 31.0), (29.9, 33.4), (29.9, 19.4), (29.0, 15.4), (27.4, 16.2)]
    g = fs_slab(belt, 1.8, 0.6, 1.2) - slot((20.0, FS_F(20.0) - 1.8, 42.4), (18.0, FS_F(18.0) - 1.8, 36.4), (0, -1, 0), 0.55, 0.6) - slot((25.4, FS_F(25.4) - 1.8, 42.4), (23.4, FS_F(23.4) - 1.8, 36.4), (0, -1, 0), 0.55, 0.6)
    pit = fs_slab(vent, 3.0, 0.0, 0.0, 0.05)
    slats = union([fs_slab([(x, 20.0), (x + 1.1, 20.0), (x + 2.3, 28.0), (x + 1.2, 28.0)], -0.45, 0.2, 0.8, 0.05) for x in (19.2, 21.8, 24.4)]) ^ fs_slab(offset_in(vent, 0.2), 3.0, 0.0, 1.0, 0.05)
    lo = fs_slab(keel, 1.5, 0.5, 1.0)
    P = [(g - room, SILVER), (slats - room, GREY_D), (lo - g - pit - room, GREEN_D), (pl - pit - room, GREEN), (kn - pl, GREEN)]
    floor = (pl ^ fs_slab(vent, 3.0, -0.2, 1.3, 0.05)) - room
    P = P[:2] + [(floor - pit.translate([0.0, -0.6, 0.0]) - slats, BLACK)] + [(P[2][0], GREEN_D), (P[3][0] - floor, GREEN), P[4]]
    # ---- carved, not stuck on: a deep channel across the flap splits it into two plates, each face tilting into it; an eight-sided hip hub sunk in the upper one
    face = lambda x, zz, d: (x, FS_F(x) + d, zz)
    chan = hull([face(x, zz + dz, d) for x, zz in ((9.0, 37.6), (31.5, 20.6)) for dz, d in ((-1.5, -4.0), (1.5, -4.0), (-0.35, 1.3), (0.35, 1.3))])
    tilt = hull([face(x, zz, d) for x, zz in ((9.0, 35.6), (31.5, 18.6)) for d in (-4.0, 0.7)] + [face(x, zz, -4.0) for x, zz in ((9.0, 24.0), (31.5, 8.0))])      # the lower plate leans back into the channel
    hx, hz = 23.6, 33.0
    disc = lambda r, y0, y1: cyl((hx, (y0 + y1) / 2, hz), 'y', r, y1 - y0, 8)
    well = disc(5.0, 90.0, FS_F(hx) + 0.3) - disc(3.3, 90.0, FS_F(hx) + 0.3)
    cuts = chan + tilt + well
    hubc = disc(3.3, 90.0, FS_F(hx) + 0.3); eye = disc(1.5, 90.0, FS_F(hx) - 0.2)
    P = [(q - cuts - hubc, c) for q, c in P] + [(union([q for q, _ in P]) ^ (hubc - eye), GREY), (union([q for q, _ in P]) ^ eye - eye.translate([0.0, -1.6, 0.0]), DARK)]
    P = keep(P)
    bore = cyl((19.7, a, z), 'x', 0.9 + SC, 40.0, 32); dim = M.sphere(0.65, 16).translate([22.15, a + 0.9, z - 0.95])
    return [(q - bore - dim - door_, c) for q, c in stacked(P)]

def side_hanger():
    """Side A side-skirt hanger: a dark plate that slides out of the waist block on two flat bars and carries the side skirt's hinge near its top: two lugs with the pin between them.
    The side skirt hides it on the robot. Dimples in its rear edge hold the skirt closed, flared and pushed out."""
    x, z = SSH; pl = rbox(24.5, 28.4, 105.1, 126.8, 38.8, 55.4, 0.6) - box(20.0, 28.5, 112.6, 130.0, BED_Z - 0.3, 60.0)
    P = []
    for i, (ya, yb, za, zb) in enumerate(HANG_BARS):
        q = union([rbox(10.1, 25.6, ya, yb, za, zb, 0.4), rbox(10.1, 11.3, ya, yb + (1.6 if i == 0 else 0.0), za - (0.0 if i == 0 else 0.8), zb + (0.0 if i == 0 else 0.8), 0.3)])
        P.append((grooves(q, [slot((x_, ya, za), (x_, ya, zb), (0, -1, 0), 0.6, 0.6) for x_ in (14.6, 16.8, 19.0, 21.2, 23.4)]), DARK))
    lugs = union([box(27.6, x, a, b, z - 1.7, z + 1.7) + cyl((x, (a + b) / 2, z), 'y', 1.7, b - a, 40) for a, b in SS_LUG])
    clicks = union([M.sphere(0.6, 16).translate([p[0], 126.8, p[1]]) for p in [ss_bump(g) for g in SS_CLICKS]])
    pl = pl - cyl((x, 120.0, z), 'y', 2.05 + SC, 6.6, 40) - clicks
    slope = hull([(x_, y_, z_) for y_ in (100.0, 112.0) for x_, z_ in ((28.6, 41.0), (22.4, 56.0), (32.0, 56.0), (32.0, 41.0))])
    P += [(pl - slope + lugs, DARK), (cyl((x, 120.0, z), 'y', 0.9, 11.0, 32), SILVER)]
    P.append((grooves(rbox(24.9, 28.0, 104.6, 105.6, 40.6, 53.8, 0.3), [slot((24.0, 104.6, zz), (29.0, 104.6, zz), (0, -1, 0), 0.6, 0.5) for zz in (43.8, 47.2, 50.6)]) - slope, GREY_D))
    return P

SS_LUG = ((114.4, 116.6), (123.4, 125.6))                    # the hanger's two hinge lugs (Y)
SS_CLICKS = (0.0, 10.0, 15.0, 20.0)                          # the side skirt clicks at these angles (0 in the truck, FLARE on the robot)
SK_OUT = [(113.4, 55.2), (113.4, 36.0), (112.1, 26.4), (107.6, 21.0), (107.6, 13.0), (110.0, 9.8), (125.6, 9.8), (128.2, 13.0), (128.2, 40.0), (126.6, 44.6), (126.6, 55.2)]      # the side skirt seen from the side (Y, Z)
SK_X = lambda y, z: 34.4 - (z - 14.0) * 0.02                # X of its outer face, at Y and Z
SK_PL = (27.2, 32.55, 114.6, 125.0)                         # its lower plate: X, X, Y, Y; its front edge is wider (from SK_FR)
SK_FR = 27.2
def side_skirt():
    """Side A side skirt: one long green slab that hangs beside the hip and the thigh, hinged near its top on the hanger, so that all of it stands out at an angle; a dark
    raised panel on its broad outer face, a light grey strip and an amber marker on its front edge. A lower plate slides down out of it."""
    x, z = SSH; at = lambda u, v, h: (h, u, v)
    pl = ringed(SK_OUT, [(0, 28.8), (0, lambda u, v: SK_X(u, v) - 1.1), (1.1, SK_X)], at)
    kn = cyl((x, 120.0, z), 'y', 2.05, 6.0, 40) + box(x, x + 2.6, 117.0, 123.0, z - 1.7, z + 1.7)
    turn = lambda q: union([rot_about(q, (x, 0.0, z), 'y', a) for a in np.arange(0.0, SS_CLICKS[-1] + 2.1, 2.0)])                       # the hanger, seen from the skirt as it swings out
    room = union([cyl((x, (a + b) / 2, z), 'y', 2.0, b - a + 0.7, 40) for a, b in SS_LUG]) + turn(union([box(20.0, x, a - 0.35, b + 0.35, z - 2.0, z + 2.0) for a, b in SS_LUG])) + turn(box(20.0, 28.7, 100.0, 127.1, 38.0, 58.0)) + cyl((x, 120.0, z), 'y', 2.05, 12.0, 40)
    rows = [(36.6, 113.4, 27.4, 127.0), (33.4, 113.0, 23.8, 127.0), (26.4, 112.1, 24.0, 127.6), (21.0, 107.6, 24.4, 128.2), (13.0, 107.6, 25.2, 128.2), (9.8, 110.0, 26.0, 125.6)]      # Z, front edge (Y), inner face (X), rear edge (Y)
    ring_ = lambda z_, f, xi, b: [(xi, f + 3.0, z_), (xi + 2.6, f + 0.6, z_), (30.2, f, z_), (31.4, f + 0.1, z_), (31.4, b, z_), (xi + 1.6, b, z_), (xi, b - 1.8, z_)]
    front = union([rhull(ring_(*p) + ring_(*q), 0.25) for p, q in zip(rows, rows[1:])])      # its lower half is twice as thick, with a keel down its front edge, and tapers to its end
    bevel_ = union([hull([(x_, f + d, z_) for z_, f, _, _ in (p, q) for x_, d in ((31.4, -0.2), (35.6, -0.2), (35.6, 2.6))]) for p, q in zip(rows, rows[1:])])
    front = front - box(20.0, 29.4, 100.0, 127.4, 36.8, 60.0); pl = pl - bevel_
    pl = ((pl + front) - room) + kn
    fin = hull([(a, b, c) for a in (24.4, 30.0) for b in (127.15, 128.2) for c in (39.9, 42.5)]) + box(28.7, 30.6, 127.15, 128.2, 33.0, 42.5)                                              # it reaches behind the hanger's edge and carries the click bump
    ry = lambda z_: 116.6 + (z_ - 12.0) * 0.09                                                  # the crease down the outer face: its Y at Z
    facet = lambda run, drop: hull([(x_, ry(z_) + d, z_) for z_ in (8.0, 57.0) for x_, d in ((SK_X(0, z_) + 0.02, 0.0), (SK_X(0, z_) - drop, run), (40.0, run), (40.0, 0.0))])      # what the face loses on one side of the crease
    cut_ = facet(-10.0, 2.7) + facet(10.0, 2.2) + hull([(x_, y_, z_) for y_ in (100.0, 130.0) for x_, z_ in ((34.0, 46.0), (29.6, 57.0), (40.0, 57.0), (40.0, 46.0))])      # ... and its top outer corner: it flares downwards
    wing = plate_y([(22.8, 33.0), (27.6, 37.4), (31.4, 37.4), (31.4, 10.6), (28.6, 11.4), (22.8, 21.0)], 114.0, 108.4, 1.0, 0.25)          # it reaches in to the front flap: no gap beside the hip
    pl = (pl - cut_) + (wing - room - pl)
    P = [(pl, GREEN), (fin - cut_, GREEN_D), (M.sphere(0.42, 16).translate([25.2, 127.12, 41.2]), GREEN_D)]
    f = lambda d: (lambda u, v: SK_X(u, v) + d)
    ws = [(24.0, 31.2), (27.6, 34.6), (30.4, 34.6), (30.4, 30.4), (24.0, 25.0)]
    P.append((plate_y(ws, 108.9, 107.7, 0.45, 0.15) - room, GREY_L))
    P.append((plate_y([(24.0, 22.0), (29.6, 26.6), (29.6, 24.0), (25.0, 20.2)], 108.9, 107.9, 0.35, 0.12), BLACK))
    strip = hull([(x_, ry(z_) + d, z_) for z_, w in ((17.0, 0.5), (48.0, 1.0)) for d in (-w, w) for x_ in (SK_X(0, z_) - 0.9, SK_X(0, z_) + (0.25 if z_ < 32 else 0.6))])
    P.append((strip - hull([(x_, y_, z_) for y_ in (100.0, 130.0) for x_, z_ in ((34.0, 46.0), (29.6, 57.0), (40.0, 57.0), (40.0, 46.0))]), GREY_L))
    for z_, n_ in ((40.0, 0), (36.4, 1), (32.8, 2)):                                               # three louvres cut into the rear facet
        P[0] = (P[0][0] - slot((SK_X(0, z_) - 0.7, ry(z_) + 3.0, z_ - 1.2), (SK_X(0, z_) - 1.5, ry(z_) + 7.4, z_ + 0.6), (1, 0, 0), 0.6, 0.8), GREEN)
    e = lambda z0, z1, k: rhull([(a, 113.4 - (0.0 if zz > 36 else (36.0 - zz) * 0.26) + d, zz) for zz in (z0, z1) for a in (30.0, 33.0) for d in (0.5, -k)], 0.15)
    P.append((e(37.0, 46.6, 0.12), GREY_L)); P.append((e(47.4, 52.4, 0.6), AMB))
    a, b, c, d = SK_PL; k = SC; pk = box(a - k, b + k, c - k, d + k, 0.0, 34.0 + k) + box(a - k, b + k, c, d + 1.0 + k, 13.0, 34.0 + k) + union([M.sphere(0.75, 16).translate([a - k, 121.0, zz]) for zz in (31.6, 31.6 - BLADE)])
    return [(q - pk - cyl((x, 120.0, z), 'y', 0.9 + SC, 11.6, 32) if i < 1 else q, c) for i, (q, c) in enumerate(stacked(P[::-1])[::-1])]

def ss_bump(g):
    """Where the skirt's click bump is (X, Z) on the hanger's rear edge when the skirt has swung out by g degrees."""
    x, z = SSH; a = np.radians(g); dx, dz = 25.2 - x, 41.2 - z
    return x + dx * np.cos(a) - dz * np.sin(a), z + dx * np.sin(a) + dz * np.cos(a)

def side_blade():
    """Side A lower plate of the side skirt: slides down out of it, stopped by its shoulders, with a click at both ends; it makes the skirt longer, and ends in a point."""
    a, b, c, d = SK_PL
    pl = rhull([(x_, y, z) for x_ in (a, b) for y, z in ((c, 34.0), (c, 19.0), (d, 15.6), (d, 34.0))] + [(x_, y, z) for x_, y, z in ((a + 2.2, c + 5.0, 8.6), (b - 0.8, c + 5.0, 8.4), (b - 0.8, c + 6.2, 8.4), (a + 2.2, c + 6.2, 8.6))], 0.3) + rbox(a, b, c + 3.0, d + 1.0, 31.6, 34.0, 0.3)
    return [(grooves(pl, [slot((b, c + 2.0, 21.0), (b, d - 2.0, 21.0), (1, 0, 0), 0.5, 0.4)]), GREEN), (M.sphere(0.42, 16).translate([a, 121.0, 31.6]), GREEN)]

def _zrev(profile, c, n=64):
    """Solid of revolution about a vertical axis through c: profile = [(radius, z offset)]."""
    return revolve_x(profile, (0, 0, 0), n).rotate([0, -90, 0]).translate(list(c))

SHOE_Z, RAIL_Z = (84.6, 89.0), (57.0, 90.6)

def stack_arm():
    """Side A: the arm that carries the stack. One end turns on a pin behind the cab, the other holds the rail on the heat shield's inner side."""
    x, y = SARM; ym = STK_Y; z0, z1 = SHOE_Z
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
    return [(arm - pocket, DARK), (post, GREY_D), (M.sphere(0.5, 16).translate([x + 2.0 * np.cos(np.radians(-30.0)), y + 2.0 * np.sin(np.radians(-30.0)), 84.3]), GREY_D)] + [(rbox(20.8, 26.2, b, b + 1.0, z1 - 0.8, z1 - 0.1, 0.1), GREY_D) for b in (115.2, 117.4, 119.6)]

# ---- the side mirrors
MIR = (36.2, 75.6)                                         # their hinge (X, Y), upright, on the cab's side behind the windshield pillar
MIR_Z = (62.4, 77.6)                                       # underside of the lower lug, top of the upper lug
MIR_L, MIR_R = 2.0, (2.1, 0.95)                            # height of a lug; radii of the barrel and of the pin
def mirror_mount():
    """Side A: two lugs on the cab's side with the mirror's pin between them, and the click."""
    x, y = MIR; z0, z1 = MIR_Z; r, rp = MIR_R; t = np.linspace(0, 2 * np.pi, 49)[:-1]
    lug = lambda a: hull([(x + r * np.cos(k), y + r * np.sin(k), z) for z in (a, a + MIR_L) for k in t] + [(31.6, yy, z) for z in (a, a + MIR_L) for yy in (y - 1.4, y + 3.0)])
    return [(lug(z0) + lug(z1 - MIR_L), BLACK), (cyl((x, y, (z0 + z1) / 2), 'z', rp, z1 - z0 - 1.0, 40), SILVER), (M.sphere(0.45, 16).translate([x + 1.55, y, z0 + MIR_L]), BLACK)]

def mirror():
    """Side A mirror: a tall light grey housing with bevelled edges on two square arms, its dark glass to the rear. It turns on the pin between the two lugs: in the truck it stands out at the side, for the robot it
    folds 90 degrees back flat against the side window."""
    x, y = MIR; z0, z1 = MIR_Z; r, rp = MIR_R; a, b = z0 + MIR_L + SC, z1 - MIR_L - SC; xa, xb = x + 4.4, x + 11.6
    brl = cyl((x, y, (a + b) / 2), 'z', r, b - a, 56); arms = union([rbox(x, xa + 1.0, y - 0.9, y + 0.9, z, z + 1.9, 0.25) for z in (a + 0.2, b - 2.1)])
    bd = rhull([(u, y + v, w) for v, e in ((-1.2, 1.0), (-0.2, 0.0), (1.4, 0.0)) for u, w in ((xa + e, a - 0.8 + e), (xa + e, b + 1.6 - e), (xb - 1.2 - e, b + 1.6 - e), (xb - e, b + 0.2 - e * 0.5), (xb - e, a + 0.8 + e * 0.5), (xb - 1.2 - e, a - 0.8 + e))], 0.3)
    gl_ = lambda y0, y1: rbox(xa + 0.9, xb - 0.9, y0, y1, a + 0.5, b + 0.4, 0.2)
    lines = slot((xa, y - 1.2, a + 4.6), (xb, y - 1.2, a + 4.6), (0, -1, 0), 0.6, 0.5)
    cut_ = cyl((x, y, (a + b) / 2), 'z', rp + 0.3, 40.0, 48) + union([M.sphere(0.65, 16).translate([x + 1.55 * np.cos(k), y + 1.55 * np.sin(k), z0 + MIR_L + 0.05]) for k in (0.0, -np.pi / 2)])
    return keep([(q - cut_, c) for q, c in stacked([((gl_(y + 0.9, y + 1.42)), GREY_D), (bd - lines, SILVER), (brl + arms, BLACK)])])

def stacks():
    """Side A: the exhaust's heat shield, an upright box with bevelled corners and rows of holes on its three outer sides, on the rail its arm holds. The pipe slides in it."""
    x, y = STK_X, STK_Y; a, b = STK_B; z0, z1 = STK_Z; k = 1.5
    o = lambda d, e: [(x + s * (a - d - (e if j else 0.0)), y + t * (b - d - (0.0 if j else e))) for s, t, j in ((1, -1, 0), (1, -1, 1), (-1, -1, 1), (-1, -1, 0), (-1, 1, 0), (-1, 1, 1), (1, 1, 1), (1, 1, 0))]
    body = hull([(u, v, z) for z, d in ((z0, 0.0), (z1 - 0.7, 0.0), (z1, 0.7)) for u, v in o(d, k)])
    holes = [cyl((x + a, y + dy, z), 'x', 0.62, 4.0, 12) for j, dy in enumerate((-3.0, -1.0, 1.0, 3.0)) for z in np.arange(z0 + 3.4 + (j % 2) * 1.1, z1 - 2.6, 2.2)] + [cyl((x + dx, y + s * b, z), 'y', 0.62, 2.8, 12) for s in (1, -1) for j, dx in enumerate((-2.0, 0.0, 2.0)) for z in np.arange(z0 + 3.4 + (j % 2) * 1.1, z1 - 2.6, 2.2)]
    zf = PIPE_Z[0] - PIPE_IN - 0.3; bore = cyl((x, y, zf + 25.0), 'z', PIPE_R + SC, 50.0, 72) + (pipe_lugs(SC, 40.0) ^ box(0.0, 90.0, 0.0, 200.0, zf, 200.0))      # (closed at its foot: the pipe can't drop out)
    foot = hull([(u, v, z) for z, d in ((56.3, 0.9), (57.7, 0.9)) for u, v in o(d, k)]); lip = hull([(u, v, z) for z, d in ((z1 - 0.5, 1.4), (z1 + 0.9, 1.4), (z1 + 1.3, 1.8)) for u, v in o(d, 1.8)])
    clicks = union([M.sphere(0.65, 16).translate([x + 1.1, y + s * 4.7, PIPE_Z[0] + 1.3 - d]) for s in (1, -1) for d in (0.0, PIPE_IN)])
    rail = box(36.3, 37.4, y - 2.4, y + 2.4, 56.6, RAIL_Z[1]) + box(37.2, 39.0, y - 1.0, y + 1.0, 56.6, RAIL_Z[1] - 0.4) + box(35.2, 41.0, y - 2.4, y + 2.4, 56.3, 57.5)
    rail = rail + box(35.2, 38.4, y - 2.4, y + 2.4, SHOE_Z[1] + 0.3, RAIL_Z[1])                    # its head, the stop on the arm
    rail = rail - union([M.sphere(0.65, 16).translate([36.05, y, SHOE_Z[0] + 2.2 - d]) for d in (0.0, PIPE_UP)])
    cut_ = union(holes) + clicks + sleeve_ribs(0.3) + union([M.sphere(0.65, 16).translate([x - 3.65, y + s * (b - 0.5), SLV_Z[1] - 2.2 + d]) for s in (1, -1) for d in (0.0, SLV_UP)]); P = [(lip - box(0.0, x - a, 0.0, 200.0, 0.0, 200.0), GREY_D), (body, SILVER), (foot, GREY_D), (rail - body, GREY_D)]
    return keep([(q - bore - cut_, c) for q, c in P])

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

def ringed(poly, lay, at):
    """A solid from an outline poly (u, v), which may be hollow at places: lay = [(inset, height)] from its foot to its face, each level the outline moved in by
    `inset`; a height may be a plane, a function of (u, v). at(u, v, h) puts a point in its place."""
    p = np.asarray(poly, float); a = 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]); p = p if a > 0 else p[::-1]; n = len(p)
    R = [(np.array(mitre(p, d)) if d else p, h) for d, h in lay]
    V = np.vstack([np.array([at(u, v, h(u, v) if callable(h) else h) for u, v in q]) for q, h in R]).astype(float)
    F = [np.asarray(triangulate([R[0][0]]))[:, ::-1], np.asarray(triangulate([R[-1][0]])) + (len(R) - 1) * n]
    for r in range(len(R) - 1):
        i = np.arange(n); j = (i + 1) % n; A, B = r * n, (r + 1) * n; F += [np.c_[A + i, A + j, B + j], np.c_[A + i, B + j, B + i]]
    F = np.vstack(F).astype(np.uint32); t = V[F]
    if np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() < 0: F = F[:, ::-1]
    return M(Mesh(V.astype(np.float32), F))

def on_front(poly, zf, k, foot=15.0, s=1):
    """A bevelled plate on the shin's front: outline (X from the shin's middle, Y), mirrored for s = -1, face at Z = zf (a number or a plane), foot at Z = foot."""
    f = zf if callable(zf) else (lambda u, v: zf)
    return ringed([(s * x, y) for x, y in poly], [(0, foot), (0, lambda u, v: f(u, v) + k), (k, f)], lambda u, v, h: (15.0 + u, v, h))

CHAM = [(226.6, 55.6), (229.7, 52.5)]                       # the shin's back edge is cut off at the ankle from here to here (Y, Z); the heel fills the corner in the truck
def flank(xa, za, xb, zb, y0, y1, e=1.0, c=1.6, foot=51.9):
    """One green facet beside the spine on the deck: it falls from (xa, za) at the spine to (xb, zb) at the shin's edge, from y0 to y1, all its edges bevelled."""
    s = 1 if xb > xa else -1; t = lambda x: za + (x - xa) / (xb - xa) * (zb - za)
    return rhull([(x, y, z) for x, y, z in ((xa, y0, foot), (xb, y0, zb - 1.0 - 1.4), (xa, y1, foot), (xb, y1, zb - 2.4), (xa, y0, za - e), (xb, y0, zb - e), (xa, y1, za - e), (xb, y1, zb - e),
                                                 (xa, y0 + c, za), (xa, y1 - c, za), (xb - s * 0.7, y0 + c, t(xb - s * 0.7)), (xb - s * 0.7, y1 - c, t(xb - s * 0.7)))], 0.3)

def ring_groove(poly, zf, w=0.55, d=0.55):
    """Cut from a plate on the shin's front: a groove w wide and d deep along the inside of the outline (a panel's edge)."""
    f = zf if callable(zf) else (lambda u, v: zf); at = lambda u, v, h: (15.0 + u, v, h)
    lay = lambda e: [(e, lambda u, v: f(u, v) + d), (e, lambda u, v: f(u, v) - 2.0)]
    return ringed(poly, lay(0.0), at) - ringed(poly, [(w, lambda u, v: f(u, v) + d + 1.0), (w, lambda u, v: f(u, v) - 3.0)], at)

KN_X, KN_Y, KN_UP = 6.2, (151.6, 176.6), 22.0              # the knee piece: half width, its place in the truck (Y), how far it slides up out of the V
DECK = 57.0                                                # height of the deck's rail (truck): the back of the robot's legs
ROAD = 4.5                                                  # nothing but the wheels comes lower than this (truck: 4.2 mm over the road)

def lifted(P, z1, z0):
    """The pieces with everything below z1 pressed together, so that what was at z0 lies at ROAD: the truck's ground clearance."""
    def f(v):
        v = np.array(v, float); v[:, 2] = np.where(v[:, 2] < z1, z1 - (z1 - v[:, 2]) * (z1 - ROAD) / (z1 - z0), v[:, 2]); return v
    return [(q.warp_batch(f), c) for q, c in P]

# the shin's front: one closed, solid form (no panels that open). (Y, u of the inner edge, u of the outer edge, Z at the edge, Z at mid width, Z by the spine); u is X from
# the shin's middle. Lower Z stands further forward on the robot: the leg swells from the knee to the ankle. Nothing comes below FRONT_MIN (ground clearance of the truck).
FRONT_MIN = 1.8
SHIN_ST = ((146.0, -12.2, 13.0, 12.4, 10.8, 7.0), (162.0, -12.4, 13.4, 11.8, 9.8, 6.2), (178.0, -13.4, 14.4, 10.8, 8.6, 5.4), (196.0, -14.7, 14.9, 9.4, 6.8, 4.6),
           (211.0, -14.7, 14.9, 7.0, 4.6, 3.4), (220.0, -14.7, 14.9, 7.2, 5.0, 3.6), (229.6, -12.4, 14.6, 10.8, 8.6, 6.6))

def shin_base():
    """The green body under the layered armour: faceted, falling from the spine to both edges; all the pieces on it are fused to it."""
    def sec(y, ui, uo, ze, zm, zs):
        return [(15.0 + u, y, z) for u, z in ((ui, 14.0), (ui, ze + 0.9), (ui + 1.4, ze), (-9.6, zm), (-6.4, zs), (6.4, zs), (9.6, zm), (uo - 1.4, ze), (uo, ze + 0.9), (uo, 14.0))]
    q = union([hull(sec(*a) + sec(*b)) for a, b in zip(SHIN_ST, SHIN_ST[1:])])
    knee = hull([(15.0 + x, y, z) for x, y in ((-10.6, 120.0), (10.6, 120.0), (8.2, 160.0), (-8.2, 160.0)) for z in (-5.0, 40.0)])      # the knee guard's place, between the arms of the V
    return q - knee

def on_face(poly, zf, k=0.55, depth=2.2):
    """A bevelled armour piece standing on the shin: outline (u, Y), its face at Z = zf(u, v), sunk `depth` into the body under it."""
    return ringed(poly, [(0, lambda u, v: zf(u, v) + depth), (0, lambda u, v: zf(u, v) + k), (k, zf)], lambda u, v, h: (15.0 + u, v, h))

def lin(v0, z0, v1, z1, m=0.0, u0=6.0):
    """A face plane for on_face: z0 at Y = v0, z1 at Y = v1, rising m per mm outwards beyond |u| = u0 (one side of the leg only)."""
    return lambda u, v: z0 + (z1 - z0) * (v - v0) / (v1 - v0) + m * (abs(u) - u0)

def bead(pts, r):
    return union([hull([(a[0] + r * d[0], a[1] + r * d[1], a[2] + r * d[2]) for d in _BALL for a in (p_, q_)]) for p_, q_ in zip(pts, pts[1:])])

def shin_front():
    """Side A shin front (robot mode; the truck's hidden underside), solid from the knee to the ankle: a light grey V yoke over the knee joint, below it a long raised vented
    spine in a silver frame with a silver foot plate, layered green armour stepping away to both sides and swelling towards the ankle, an amber canister on the outer side and two
    rams on the inner side (all reliefs of the shin itself), orange points over the ankle."""
    P = []; fz = lambda u, v: 4.6 + (176.0 - v) * 0.074
    P.append((hull([(x, y, z) for z in (11.0, 18.0) for x, y in ((0.4, RB_Y0), (29.9, RB_Y0), (29.9, 206.0), (0.4, 206.0), (27.4, 229.6), (2.6, 229.6))]), GREEN_D))
    P.append((shin_base(), GREEN_D))
    # ---- the ankle: a heavy stepped block on each side of the spine's foot, under the plates that lap onto it
    for u0, u1, s in ((8.6, 16.6, 1), (8.0, 14.6, -1)):      # (the inner one stops at the truck's middle)
        m_ = lambda q: [(s * a, b) for a, b in q]
        z_ = lin(206.0, 3.6, 229.0, 2.6)
        P.append((on_face(m_([(u0, 208.0), (u1 - 4.6, 196.0), (u1, 203.0), (u1, 224.0), (u1 - 3.0, 229.6), (u0 + 0.6, 229.6), (u0 - 1.0, 220.0)]), z_, 1.6, 11.0), GREEN))
        P.append((on_face(m_([(u0 + 1.4, 212.4), (u1 - 2.4, 207.0), (u1 - 0.6, 211.0), (u1 - 0.6, 221.0), (u1 - 3.6, 226.4), (u0 + 1.4, 224.0)]), lambda u, v: z_(u, v) - 1.8, 1.2, 4.0), GREEN))
    # ---- the V yoke over the knee
    V = [(12.6, 130.6), (14.6, 132.6), (14.7, 136.0), (13.8, 146.0), (7.6, 165.6), (7.0, 178.0), (4.6, 180.6)]; I = [(10.0, 130.6), (2.6, 152.8)]
    v_ = on_front(V + [(-x, y) for x, y in V[::-1]] + [(-x, y) for x, y in I] + I[::-1], fz, 0.9, 11.4) - ring_groove([(2.9, 157.0), (2.6, 170.6), (-2.6, 170.6), (-2.9, 157.0)], fz)
    P.append((v_ - union([slot((15.0 + s * 9.2, 140.6, fz(0, 140.6)), (15.0 + s * 14.6, 143.4, fz(0, 143.4)), (0, 0, -1), 0.55, 0.6) for s in (1, -1)]), GREY_L))
    for s in (1, -1):                                                                              # a dark silver cheek lapping each arm of the yoke
        P.append((on_face([(s * a, b) for a, b in ((9.4, 146.0), (13.4, 140.0), (13.2, 150.0), (8.6, 166.0), (8.0, 160.0))], lin(140.0, 6.6, 166.0, 4.6, 0.1, 8.0), 0.55, 4.0), GREY))
    P.append((on_front([(-2.0, 156.4), (2.0, 156.4), (2.0, 158.8), (-2.0, 158.8)], lambda u, v: fz(u, v) - 0.8, 0.4, 8.0) + on_front([(-2.0, 171.0), (2.0, 171.0), (2.0, 173.4), (-2.0, 173.4)], lambda u, v: fz(u, v) - 0.8, 0.4, 8.0), GREY))
    ram_ = bead([(15.0, 157.8, fz(0, 157.8) - 0.1), (15.0, 172.4, fz(0, 172.4) - 0.1)], 0.9) + union([cyl((15.0, y, fz(0, y) - 0.1), 'y', r, t, 32) for y, r, t in ((159.4, 1.35, 1.4), (163.0, 1.35, 1.0), (168.4, 1.2, 6.0), (171.2, 1.45, 1.0))])
    P.append((ram_, BRASS))      # a hydraulic ram with its collars, both ends in the lugs
    # ---- the spine: a long frame with a louvred window in it
    sf = lin(180.0, 3.2, 214.0, 2.0)
    frame_ = [(-5.6, 182.0), (-3.4, 179.6), (3.4, 179.6), (5.6, 182.0), (5.6, 212.0), (3.6, 214.4), (-3.6, 214.4), (-5.6, 212.0)]
    bay = [(-3.7, 184.6), (3.7, 184.6), (3.7, 209.4), (-3.7, 209.4)]
    well = on_front(bay, lambda u, v: sf(u, v) - 3.0, 0.0, 30.0) ^ box(0.0, 32.0, 100.0, 240.0, -5.0, 30.0)
    inner = ringed(bay, [(0, -5.0), (0, lambda u, v: sf(u, v) + 1.5)], lambda u, v, h: (15.0 + u, v, h))
    P.append((on_face(frame_, sf, 0.9, 4.0) - inner, SILVER))
    P.append((ringed(bay, [(-0.3, lambda u, v: sf(u, v) + 1.5), (-0.3, lambda u, v: sf(u, v) + 4.0)], lambda u, v, h: (15.0 + u, v, h)), DARK))
    P += [(on_face([(-4.0, y_), (4.0, y_), (4.0, y_ + 1.7), (-4.0, y_ + 1.7)], lambda u, v: sf(u, v) + 0.45, 0.45, 1.8), GREY_L) for y_ in np.arange(186.0, 208.0, 3.2)]
    top = [(-3.0, 181.0), (3.0, 181.0), (2.4, 183.4), (-2.4, 183.4)]
    P.append((on_face(top, lambda u, v: sf(u, v) - 0.3, 0.3, 1.0), GREY))
    # ---- the foot plate under it, a slot in it
    ff = lin(214.0, 2.0, 224.0, 3.6)
    foot_ = [(-5.0, 214.8), (5.0, 214.8), (6.6, 218.0), (5.4, 224.6), (-5.4, 224.6), (-6.6, 218.0)]
    P.append((on_face(foot_, ff, 0.9, 4.0) - on_face([(-2.6, 217.6), (2.6, 217.6), (2.2, 219.6), (-2.2, 219.6)], lambda u, v: ff(u, v) - 3.0, 0.0, 4.0), GREY_L))
    # ---- the collar over the spine: a broad silver lip the yoke's stem drops into
    cf = lin(172.0, 3.6, 183.0, 2.6)
    P.append((on_face([(-7.6, 176.6), (-5.8, 173.8), (5.8, 173.8), (7.6, 176.6), (6.6, 181.6), (3.2, 183.2), (-3.2, 183.2), (-6.6, 181.6)], cf, 0.9, 4.0)
              - on_face([(-3.0, 176.4), (3.0, 176.4), (3.0, 178.4), (-3.0, 178.4)], lambda u, v: cf(u, v) - 3.0, 0.0, 4.0), GREY_L))
    # ---- green armour each side: lapping chiselled plates that step out from the body and swell towards the ankle, their upper edges framed in grey
    for s in (1, -1):
        m_ = lambda q: [(s * a, b) for a, b in q]
        upper = lin(160.0, 5.6, 196.0, 3.6, 0.45)
        P.append((on_face(m_([(7.0, 170.0), (10.4, 158.0), (14.8, 168.0), (14.8, 186.0), (9.4, 197.0), (5.8, 192.0), (5.8, 181.0)]), upper, 1.9, 6.0), GREEN))
        P.append((on_face(m_([(10.4, 157.2), (15.0, 167.6), (15.0, 176.0), (12.8, 173.0), (12.8, 169.0), (9.4, 161.0)]), lambda u, v: upper(u, v) - 0.8, 0.6, 2.4), GREEN))
        P.append((on_face(m_([(8.6, 174.0), (12.0, 171.0), (12.6, 184.0), (8.8, 190.0)]), lambda u, v: upper(u, v) - 0.9, 0.7, 2.4), GREEN))      # a second layer on it
        lower = lin(192.0, 3.4, 214.0, 1.9, 0.2)
        low_ = on_face(m_([(5.8, 197.0), (9.6, 201.0), (14.8, 190.0), (15.0, 213.0), (11.4, 223.0), (5.8, 214.0)]), lower, 2.2, 7.0)
        P.append((on_face(m_([(9.4, 199.4), (14.8, 188.6), (15.0, 194.4), (10.0, 204.4), (5.8, 200.4), (5.8, 195.8)]), lambda u, v: lower(u, v) - 0.7, 0.7, 2.6), GREEN))      # a chevron lip along its upper edge
        groove = on_face(m_([(11.6, 198.0), (12.4, 198.0), (12.4, 213.0), (11.6, 214.0)]), lambda u, v: lower(u, v) - 1.0, 0.0, 1.8)
        P.append((low_ - groove - on_face(m_([(6.0, 207.0), (9.0, 209.4), (9.0, 210.4), (6.0, 208.0)]), lambda u, v: lower(u, v) - 1.0, 0.0, 1.8), GREEN))
        ank = lin(212.0, 3.0, 229.0, 6.0, 0.3)
        P.append((on_face(m_([(5.6, 221.0), (10.8, 225.0), (14.6, 216.0), (14.2, 224.0), (10.2, 229.6), (6.4, 229.6)]), ank, 0.9, 6.0), GREEN))
        P.append((on_face(m_([(7.0, 213.8), (9.4, 216.6), (13.0, 211.0), (11.4, 222.6), (8.6, 225.4), (6.6, 219.0)]), lambda u, v: lower(u, v) - 0.3, 0.7, 2.8), ORANGE))
    # ---- outer side (u > 0): an amber canister in two silver saddles
    z_ = lambda y: 4.6 - (y - 186.0) * 0.07
    P.append((bead([(23.6, 188.0, z_(188.0)), (23.6, 204.0, z_(204.0))], 1.9), AMB))
    for y in (188.0, 196.0, 204.0): P.append((box(21.2, 26.0, y - 1.1, y + 1.1, z_(y) - 1.0, z_(y) + 4.0), SILVER))
    # ---- inner side (u < 0): two rams, each from a clevis block on the yoke end to one on the ankle end
    for x, r, col, collar, dz in ((6.4, 1.15, BRASS, CHROME, 0.0), (3.2, 0.95, CHROME, GREY, 1.1)):
        z = lambda y, dz=dz: 4.9 + dz - (y - 184.0) * 0.075
        P.append((bead([(x, 184.0, z(184.0)), (x, 209.0, z(209.0))], r), col))
        P.append((bead([(x, 195.0, z(195.0)), (x, 207.0, z(207.0))], r + 0.55), collar))
        for y in (183.4, 209.6): P.append((box(x - 1.5, x + 1.5, y - 1.5, y + 1.5, z(y) - 0.9, z(y) + 4.5), GREY_L))
    c_ = (15.0 - 10.2, 219.0)
    P.append(((cyl((*c_, 5.0), 'z', 3.1, 5.0, 40) - cyl((*c_, 2.5), 'z', 1.9, 2.4, 40)) + cyl((*c_, 4.2), 'z', 0.9, 3.0, 24), GREY))
    # ---- the front edge of the leg's outer side: two green plates with bevelled edges, the lower one standing out over the ankle
    for y0, y1, x0, x1, a, b in ((143.2, 187.6, 31.2, 31.6, 0.0, -2.4), (189.6, 226.6, 32.3, 32.3, -2.4, 2.4)):
        P.append((rhull([(x - d, y + e + lean * (16.9 - z) / 8.9, z) for y, x, e, lean in ((y0, x0, 1.4, a), (y1, x1, -1.4, b)) for d, e, z in ((2.6, 0.0, 8.0), (0.9, e, 9.6), (0.0, e, 11.4), (0.0, e, 15.6), (2.6, 0.0, 16.9), (5.0, 0.0, 16.9), (5.0, 0.0, 9.0))], 0.3), GREEN))
    low_cut = box(-20.0, 60.0, 100.0, 260.0, -20.0, FRONT_MIN)
    done, out = M(), []
    for q, c in P[::-1]:                                        # the later a piece is listed, the more it lies on top
        out.append((q - done - low_cut, c)); done = done + q; done.num_tri()      # (the whole piece joins `done`, not the trimmed one, and at once: else the booleans run out of memory)
    return out[::-1]

def ankle_draw(y):
    """How far the shin's inner side runs in towards the ankle at this Y (truck)."""
    return np.clip((np.asarray(y) - 206.0) / 23.7, 0.0, 1.0) * 2.1

_HEAL = {}
def healing(key):
    """Where the carving is filled in again so that no ridge or groove floor is left under 1.2 mm: 1 mm cells at each spot the wall measure (wall_check_h.py) found thin
    (heal_h.npz: point and face normal) and just outside it, joined into as few boxes as they allow (so the mesh stays light). Only ever used to hold a cutter back, or
    to fill inside the old faces, so it never adds to the outline."""
    if key not in _HEAL:
        a = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'heal_h.npz'))[key].astype(float)
        cells = set()
        for r in a:
            for t in (-0.3, 0.4, 0.9):
                cells.add(tuple(int(v) for v in np.floor(r[:3] + t * r[3:])))
        boxes = []
        while cells:                                                              # greedy: grow each box along X, then Y, then Z
            x, y, z = min(cells, key=lambda c: (c[2], c[1], c[0])); x1, y1, z1 = x + 1, y + 1, z + 1
            while (x1, y, z) in cells: x1 += 1
            while all((i, y1, z) in cells for i in range(x, x1)): y1 += 1
            while all((i, j, z1) in cells for i in range(x, x1) for j in range(y, y1)): z1 += 1
            cells -= {(i, j, k) for i in range(x, x1) for j in range(y, y1) for k in range(z, z1)}
            boxes.append(box(x, x1, y, y1, z, z1))
        _HEAL[key] = union(boxes); _HEAL[key].num_tri()
    return _HEAL[key]

def inner_side():
    """The leg's inner side: three large green plates with bevelled edges over a dark ground, a black vent and a small amber marker. In the truck it lies against the other half."""
    P = []; bed = [(142.0, 18.4), (142.0, 50.6), (229.2, 50.6), (229.2, 18.4)]
    at = lambda u, v, h: (h + float(ankle_draw(u)), u, v); pl = lambda q, c, e=0.8, x=0.32, f=2.4: (ringed(q, [(0, f), (0, x + e), (e, x)], at), c)
    def plate_(q, x=0.32, c=GREEN, e=0.8, n=5): return pl(curve(q, n), c, e, x)
    # a long back shell, a sweeping middle one, a front one and a pointed one over the ankle; the dark channel that parts them holds two rams and ribs
    back_ = plate_([(142.6, 38.0), (142.6, 50.2), (142.6, 50.2), (176.0, 50.2), (190.0, 47.6), (184.0, 42.4), (170.0, 41.4), (156.0, 36.6)], 0.32)
    lap = plate_([(143.4, 42.0), (156.0, 41.0), (170.0, 45.0), (178.0, 48.8), (160.0, 49.0), (143.4, 49.0)], 0.32)
    mid = plate_([(142.6, 19.0), (142.6, 19.0), (168.0, 19.2), (190.0, 25.0), (204.0, 36.0), (217.0, 45.0), (222.0, 50.2), (222.0, 50.2), (210.0, 50.2), (198.0, 43.0), (184.0, 33.0), (164.0, 29.4), (142.6, 31.0), (142.6, 31.0)], 0.75)
    top = plate_([(150.0, 21.0), (168.0, 21.6), (188.0, 28.0), (199.0, 36.6), (186.0, 31.0), (168.0, 26.6), (150.0, 27.4)], 0.32, GREEN, 0.45)
    front = plate_([(188.0, 19.2), (188.0, 19.2), (214.0, 19.2), (226.0, 20.0), (228.8, 26.0), (228.8, 26.0), (216.0, 32.0), (204.0, 28.4)], 0.55)
    ank = plate_([(208.0, 34.6), (220.0, 36.0), (228.8, 30.0), (228.8, 30.0), (228.8, 42.0), (222.0, 47.6), (214.0, 40.4)], 0.32)
    mid = (mid[0] - bent_line([(146.0, 24.6), (170.0, 23.4), (188.0, 30.0), (202.0, 41.0), (214.0, 51.0)], 0.9, at, -0.6, -3.0), mid[1])
    a = curve([(149.0, 44.0), (157.0, 44.6), (157.0, 46.6), (149.0, 46.4)], 2)
    lap = (lap[0] - ringed(a, [(0, 0.6), (0, -3.0)], at), lap[1])
    P += [(ringed(a, [(0.05, 1.0), (0.05, 0.45)], at), AMB), top, lap, (mid[0] - top[0], mid[1]), (back_[0] - lap[0], back_[1]), front, ank]
    ramline = lambda pts, r, col: P.append((bead([at(u, v, 0.32 + r) for u, v in pts], r), col))
    for pts, r, col in (([(146.0, 35.0), (162.0, 35.6)], 0.8, BRASS), ([(158.0, 35.4), (172.0, 37.0)], 0.6, CHROME), ([(186.0, 37.6), (204.0, 49.0)], 0.8, BRASS), ([(196.0, 44.0), (208.0, 51.0)], 0.6, CHROME),
                        ([(176.0, 36.4), (196.0, 45.6)], 0.5, GREY_D)):
        ramline(pts, r, col)
    for y_, z_ in ((148.0, 33.0), (152.6, 33.2), (176.0, 38.6), (180.4, 40.4)):
        P.append((ringed([(y_, z_), (y_ + 1.8, z_), (y_ + 1.8, z_ + 5.0), (y_, z_ + 5.0)], [(0, 1.2), (0, 0.34)], at), GREY_D))
    zone = union([ringed(curve(q, 4), [(0, 3.2), (0, -1.0)], at) for q in ([(152.0, 32.0), (174.0, 32.6), (196.0, 43.0), (206.0, 50.0), (194.0, 49.0), (173.0, 40.0), (152.0, 36.0)], [(196.0, 20.0), (214.0, 31.0), (222.0, 42.0), (208.0, 38.0), (192.0, 25.0)])])
    ribs_ = union([ringed([(y, 16.0), (y + 1.4, 16.0), (y + 8.4, 53.0), (y + 7.0, 53.0)], [(0, 2.3), (0, 0.34)], at) for y in np.arange(140.0, 222.0, 4.2)]) ^ zone
    P.append((ribs_, GREY_D))
    for y0_, y1_, f in ((141.35, 194.0, 0.6), (194.0, 206.0, 2.05)):          # the dark ground: over the thigh's hollow (to Y 194) only a shade below the plates, so the wall stays 1.2 mm
        z0_, z1_ = (18.4, 50.6) if f < 1.0 else (19.4, 50.0)
        P.append((ringed([(y0_, z0_), (y1_, z0_), (y1_, z1_), (y0_, z1_)], [(0, 3.35 if f > 1.0 else 1.85), (0, f)], at), DARK))
    P.append((ringed(bed, [(0, 3.0), (0, 0.5)], at) ^ healing('rbody'), DARK))                    # thin slits between the reliefs, filled
    done, out = M(), []
    for q, c in P:
        out.append((q - done, c)); done = done + q; done.num_tri()
    P = out
    return P, hull([(x, y, z) for y in (141.0, 206.0) for x in (-2.0, 1.5) for z in (18.4, 50.6)]) + hull([(x + float(ankle_draw(y)) * (x > 0), y, z) for y in (206.0, 230.0) for x in (-2.0, 1.5) for z in (18.4, 50.6)])

def knee_slot(c=0.0):
    """The knee piece's outline in the shin (grown by c): a slab with a flange either side; swept over its slide."""
    y0, y1 = KN_Y; f = lambda up: box(15.0 - KN_X - c, 15.0 + KN_X + c, y0 - up - c, y1 + c, 8.0 - c, 13.2 + c) + box(15.0 - KN_X - 1.6 - c, 15.0 + KN_X + 1.6 + c, y0 - up - c, y1 + c, 10.2 - c, 13.2 + c)
    return f(0.0) if c == 0.0 else f(60.0)

def knee_cap():
    """Side A knee guard: the joint's own armour. In the truck it lies in a slot behind the V's stem; on the robot it slides KN_UP mm up and stands on the yoke in
    front of the knee drum: two horns that reach up either side of it, and under them a slot with a brass ram in it."""
    y0, y1 = KN_Y; w = KN_X; P = []
    body = hull([(15.0 + s * x, y, z) for s in (1, -1) for x, y, z in ((w - 1.2, y0, 13.2), (w, y0 + 2.0, 13.2), (w, y1, 13.2), (w - 1.2, y0, 11.0), (w, y0 + 6.0, 8.6), (w, y1, 8.6))]) + box(15.0 - w - 1.6, 15.0 + w + 1.6, y0 + 5.0, y1, 10.2, 13.2)
    notch = hull([(x, y, z) for z in (0.0, 30.0) for x, y in ((10.6, y0 - 1.0), (19.4, y0 - 1.0), (17.6, y0 + 8.0), (12.4, y0 + 8.0))])      # between the horns: the drum
    bay = hull([(x, y, z) for z in (5.0, 11.8) for x, y in ((12.6, y0 + 9.6), (17.4, y0 + 9.6), (17.4, y1 - 3.0), (16.0, y1 - 1.4), (14.0, y1 - 1.4), (12.6, y1 - 3.0))])
    body = body - notch - bay
    horns = union([rhull([(15.0 + s * x, y, z) for x, y, z in ((4.4, y0 + 0.2, 11.0), (w, y0 + 0.2, 11.0), (w + 1.4, y0 + 7.0, 10.0), (w, y0 + 10.0, 8.0), (4.6, y0 + 8.0, 8.0),
                                                                 (4.4, y0 + 0.2, 13.2), (w, y0 + 0.2, 13.2), (w + 1.4, y0 + 7.0, 13.2), (4.6, y0 + 9.0, 13.2))], 0.3) for s in (1, -1)])
    rod_ = cyl((15.0, (y0 + 9.6 + y1 - 1.4) / 2, 10.9), 'y', 0.95, y1 - 1.4 - y0 - 9.6 + 0.8, 24)
    collar = union([cyl((15.0, y, 10.9), 'y', 1.45, h, 24) for y, h in ((y0 + 13.0, 6.0), (y1 - 3.4, 1.4))])
    ribs = union([box(x0, x1, y, y + 0.9, 8.0, 9.3) for x0, x1 in ((15.0 - w + 0.6, 12.2), (17.8, 15.0 + w - 0.6)) for y in np.arange(y0 + 12.0, y1 - 3.0, 2.6)])
    P.append(((horns ^ knee_slot()) - notch, SILVER))
    P.append((body - horns - ribs, GREY)); P.append(((rod_ + collar) - horns, BRASS))
    P.append((M.sphere(0.5, 16).translate([15.0, y1 - 3.0, 13.1]), DARK))                        # slide detent
    return P

def curve_band(pts, w):
    """A smooth band w wide along the line pts (X, Y), as one outline."""
    P = [np.array(q, float) for q in pts]; P = [2 * P[0] - P[1]] + P + [2 * P[-1] - P[-2]]; line = []
    for p0, p1, p2, p3 in zip(P, P[1:], P[2:], P[3:]):
        line += [0.5 * (2 * p1 + (p2 - p0) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (3 * p1 - p0 - 3 * p2 + p3) * t ** 3) for t in np.linspace(0.0, 1.0, 7)[:-1]]
    line.append(P[-2]); L, R = [], []
    for i, p in enumerate(line):
        d = line[min(i + 1, len(line) - 1)] - line[max(i - 1, 0)]; n = np.array([-d[1], d[0]]) / np.linalg.norm(d)
        L.append(tuple(p + n * w / 2)); R.append(tuple(p - n * w / 2))
    return L + R[::-1]

def deck():
    """The top of side A's rear body = the back of the robot's leg: a light grey spine in the middle of the leg, broad at the knee, stepped in beside a louvred channel, broad again
    at the square plate; angled green facets fall away from it to both edges. In the truck the two spines are the bed's two raised tracks."""
    xm = 15.0; f = lambda u, v, h: (u, v, h); sy = lambda q: [(xm + a, b) for a, b in q] + [(xm - a, b) for a, b in q[::-1]]; R = lambda a, b, c, d: [(a, c), (b, c), (b, d), (a, d)]
    P = [(hull([(x, y, z) for y in (RB_Y0, 229.7) for x, z in ((0.3, 48.0), (30.1, 48.0), (0.3, 52.6), (3.0, 53.5), (26.6, 53.5), (30.1, 50.4))]), GREEN_D)]
    top = sy([(8.8, 142.8), (9.4, 143.6), (9.4, 158.6), (7.2, 162.4), (7.2, 167.0)]); lv = R(xm - 5.0, xm + 5.0, 146.8, 157.4)
    P.append((ringed(top, [(0, 52.6), (0, DECK - 0.9), (0.9, DECK)], f) - ringed(lv, [(0, 53.9), (0, 60.0)], f), GREY_L)); P.append((box(xm - 5.1, xm + 5.1, 146.7, 157.5, 53.2, 54.1), BLACK))
    P += [(hull([(x, y + d, z) for x in (xm - 4.9, xm + 4.9) for d, z in ((0.0, 53.9), (2.0, 53.9), (0.4, 56.2), (1.2, 56.2))]), GREY_D) for y in (147.2, 149.8, 152.4, 155.0)]
    P.append((box(xm - 5.6, xm + 5.6, 166.0, 205.0, 52.8, 54.2), BLACK)); P += [(rhull([(x, y + d, z) for x in (xm - 5.4, xm + 5.4) for d, z in ((0.0, 53.6), (2.4, 53.6), (0.5, 55.7), (1.9, 55.7))], 0.2), DARK) for y in np.arange(168.0, 202.0, 3.75)]
    P += [(rhull([(xm + s * a, y, z) for y in (165.6, 205.4) for a, z in ((5.4, 53.0), (7.2, 53.0), (5.4, 56.0), (7.2, 55.6), (5.8, 56.4), (6.7, 56.4))], 0.2), GREY_L) for s in (1, -1)]
    sq = sy([(7.2, 203.6), (8.6, 205.2), (8.6, 217.8), (6.6, 220.9)]); g = sy([(4.9, 207.0), (4.9, 217.0)])
    P.append((ringed(sq, [(0, 52.6), (0, DECK - 1.0), (1.0, DECK - 0.1)], f) - (ringed(g, [(0, DECK - 0.7), (0, 60.0)], f) - ringed(g, [(0.6, DECK - 1.6), (0.6, 61.0)], f)), GREY_L))
    P += [(flank(xm + 9.6, 55.6, 30.1, 51.6, 142.4, 163.4), GREEN), (flank(xm + 7.5, 55.4, 30.1, 51.0, 164.6, 203.2), GREEN), (flank(xm + 8.9, 55.6, 30.1, 51.4, 204.6, 221.0), GREEN)]
    P += [(flank(xm - 9.6, 55.6, 0.4, 53.4, 142.4, 160.0), GREEN), (flank(xm - 7.5, 55.4, 0.4, 53.2, 161.2, 203.2), GREEN), (flank(xm - 8.9, 55.6, 0.4, 53.4, 204.6, 221.0), GREEN)]
    return deck_sculpt(P)

def deck_sculpt(P):
    """Two tapered channels a side carved into the green flanks (ribs and a ram lie in each): the back of the leg reads as lapping curved shells. Only cut into,
    and never below Z 53.1 (the wall over the thigh's hollow)."""
    green = [q for q, c in P if c == GREEN]; G = union(green)
    skin = lambda d: (G - G.translate([0.0, 0.0, -d])) ^ box(-5.0, 35.0, 100.0, 260.0, 53.1, 70.0)
    pz_ = lambda q: M.extrude(ccw(q), 30.0).translate([0.0, 0.0, 45.0])
    mir = lambda q: [(30.0 - x, y) for x, y in q]
    chans, adds = [], []
    for side in (lambda q: q, mir):
        big = curve([(22.6, 168.0), (22.6, 168.0), (26.6, 176.0), (28.4, 192.0), (27.6, 201.0), (27.6, 201.0), (23.6, 196.0), (22.4, 183.0)], 5)
        chans.append(pz_(side([(max(x, 23.8), y) for x, y in big])))           # (1.2 mm of ridge left beside the spine plate)
    C = skin(1.2) ^ union(chans)
    ribs = C ^ union([box(-5.0, 35.0, y, y + 1.2, 40.0, 70.0) for y in np.arange(171.0, 200.0, 3.3)]) ^ G.translate([0.0, 0.0, -0.8])
    for side in (1.0, -1.0):
        x = lambda u: 15.0 + side * u
        ram_ = union([bead([(x(9.4), 171.0, 53.6), (x(11.4), 197.0, 52.6)], 0.7)]) ^ G
        adds += [(ram_, BRASS)]
    R = union([q for q, _ in adds])
    cut_all = (C - ribs - R) - (G - G.translate([0.0, 0.0, 1.25]))             # and never within 1.25 mm of an underside
    return [(q - cut_all, c) for q, c in P] + [((ribs - R) ^ G, GREY_D), (R, BRASS), ((C.translate([0.0, 0.0, -0.35]) - C) ^ G, DARK)]

def heel_wedge(c=0.0):
    """The corner between the shin's cut-off lower end and the heel (Y, Z), c clear of the shin: in the truck the heel fills it, so the bed is whole."""
    (y0, z0), (y1, z1) = CHAM; k = c * 0.414
    return [(y0 + c, z0 + k), (y1 + k + 0.6, z1 + c - 0.6), (y1 + k + 0.6, 70.0), (y0 + c, 70.0)]

def outer_side(P, voids):
    """The shin's outer side (under the mudguard in the truck, bare on the robot): green shells lapping down the calf, parted by two tapered channels with ribs and a ram in each and by
    curved seams. Carved only; nothing comes within 1.25 mm of a hollow behind it."""
    at = lambda u, v, h: (30.1 + h, u, v)
    body = union([q for q, _ in P])
    reg = lambda q, d: ringed(q, [(0, -d), (0, 1.0)], at)
    near = voids ^ box(24.0, 30.0, 140.0, 210.0, 14.0, 53.0)
    under = union([near.translate([d, 0.0, 0.0]) for d in (0.45, 0.85, 1.25)])
    chans = [curve(q, 5) for q in ([(149.0, 37.0), (162.0, 34.6), (180.0, 36.4), (196.0, 41.0), (204.5, 46.0), (204.5, 46.0), (192.0, 46.4), (174.0, 43.4), (158.0, 43.0), (149.0, 45.0), (149.0, 45.0)],
                                   [(166.0, 20.0), (166.0, 20.0), (180.0, 23.0), (194.0, 30.0), (204.0, 40.0), (204.0, 40.0), (193.0, 36.6), (180.0, 31.0), (170.0, 28.0)])]
    tiers = [curve(q, 5) for q in ([(147.0, 20.0), (158.0, 21.0), (168.0, 27.0), (176.0, 33.0), (162.0, 31.6), (147.0, 32.0), (147.0, 32.0)], [(181.0, 19.0), (181.0, 19.0), (204.5, 19.0), (204.5, 34.0), (196.0, 26.0)])]
    seams = union([bent_line(q, 0.9, at, 0.9, 1.0) for q in ([(147.0, 47.0), (166.0, 46.0), (186.0, 48.6), (204.0, 49.0)], [(158.0, 48.0), (162.0, 43.0)], [(188.0, 46.4), (192.0, 48.6)], [(150.0, 24.0), (157.0, 30.6)])])
    boss = cyl((28.0, *POD_AT), 'x', 6.2, 10.0, 48)                                             # the pod's pivot boss stays whole
    cut = union([reg(q, 1.7) for q in chans] + [reg(q, 0.9) for q in tiers] + [seams]) - under - boss - healing('rbody')
    after = body - cut
    skin = after ^ box(29.75, 30.6, 146.0, 205.0, 18.0, 49.6)                                                  # the paint on what is left facing outwards
    flo = lambda qs, d, col: (union([ringed(q, [(0.02, -d - 0.4), (0.02, -d + 0.02)], at) for q in qs]) ^ after, col)
    paint = [flo(chans, 1.7, DARK), flo(tiers, 0.9, GREEN_D)]
    rest = union([q for q, _ in paint])
    paint.append((skin - rest - union([reg(q, 2.2) for q in chans]), GREEN))
    paint = [(q - healing('rbody'), c) for q, c in paint]
    ribs = union([ringed([(y, 16.0), (y + 1.3, 16.0), (y + 7.3, 52.0), (y + 6.0, 52.0)], [(0, -1.9), (0, -0.55)], at) for y in np.arange(142.0, 204.0, 3.5)]) ^ union([reg(q, 1.7) for q in chans]) ^ body
    rams = union([bead([at(u, v, -1.3) for u, v in q], 0.75) for q in ([(153.0, 40.8), (176.0, 40.0), (199.0, 44.4)], [(172.0, 24.4), (188.0, 30.0), (200.0, 38.0)])]) ^ body
    cols = union([bead([at(u, v, -1.3) for u, v in q], 1.05) for q in ([(160.0, 40.5), (165.0, 40.3)], [(186.0, 29.2), (189.6, 31.0)])]) ^ body
    relief = [(cols, CHROME), (rams - cols, BRASS), (ribs - rams - cols, GREY_D)]
    used = union([q for q, _ in relief + paint])
    return [(q - cut - used, c) for q, c in P] + relief + [(q - union([r for r, _ in relief]), c) for q, c in paint]

def rear_body():
    """Side A half of the dark green rear body. Its core is the robot's shin: hollow for the thigh, the shin's front underneath, the deck on top. Beside it hangs the wheel
    pod: both rear wheels on a plate, with the folding mudguard over them."""
    P = []; inner, bed = inner_side()
    P.append((hull([(x, y, z) for z in (17.0, 36.0) for x, y in ((0.3, RB_Y0), (30.1, RB_Y0), (30.1, 206.0), (0.3, 206.0), (28.4, 229.7), (2.4, 229.7))]) - bed, DARK))
    P.append((box(0.3, 30.1, RB_Y0, 229.7, 35.5, 50.0) - bed, DARK))
    side = box(26.9, 40.0, 100.0, 171.4, 17.2, 52.0); P = [(q - box(27.8, 40.0, 100.0, 170.6, 17.8, 52.0), c) for q, c in P] + [(union([q for q, _ in P]) ^ side, GREEN_D)]      # in front of the wheels the truck's side is green (on the robot the mudguard lies over it)
    P += [(q - bed, c) for q, c in soft(deck(), 0.4)] + shin_front()
    cz_ = lambda c: hull([(x, y, z) for x in (-5.0, 60.0) for y, z in heel_wedge(c)]); knee_ = hull([(x, y, z) for x in (-5.0, 60.0) for y, z in ((144.6, 57.1), (140.0, 52.9), (140.0, 60.0), (144.6, 60.0))])
    P = [(q - cz_(0.0) - knee_, c) for q, c in P]      # the lower edge of its back is cut off at an angle, for the ankle
    x0, x1, y0, y1, z0, z1 = ANKLE_TONGUE
    cut_ = cyl((15.0, *HIP), 'x', HIP_R + PIN_C, 32.0, 96) + box(5.6, 18.4, RB_Y0 - 1.0, 147.4, 13.0, 20.4)      # clear of the hip lugs and knuckle, and of the thigh's neck
    cut_ = cut_ + box(x0 - SC, x1 + SC, y0 - SC, 260.0, z0 - SC, z1 + SC) + union([M.sphere(0.95, 20).translate([15.0, y, z1 + SC]) for y in (y0 + 4.0, y0 + 4.0 + ANKLE_SLIDE)])   # the pocket the foot's tongue slides in, with its detents
    cut_ = cut_ + knee_slot(SC) + union([M.sphere(0.8, 20).translate([15.0, KN_Y[1] - 3.0 - d, 13.2 + SC]) for d in (0.0, KN_UP)])
    cut_ = cut_ + box(1.8, THIGH_SLEEVE[0] + 0.1, THIGH_SLEEVE[2], 194.0, THIGH_SLEEVE[4], 40.0)      # the thigh's thicker inner side
    cut_ = cut_ + box(*THIGH_SLEEVE) + box(*SLEEVE_EXT) + union([M.sphere(0.95, 20).translate([KB_BUMP_X, y, THIGH_SLEEVE[5]]) for y in (KB_BUMP_Y, KB_BUMP_Y - THIGH_SLIDE)])
    cut_ = cut_ + guard_bed() + peg_holes() + hull([(x, y, z) for x in (7.4, 22.6) for y, z in ANKLE_ROOM[:3] + [(260.0, 13.4), (260.0, 18.6)]]) + hull([(x, y, z) for x in (7.4, 22.6) for y, z in [(219.9, 13.5)] + ANKLE_ROOM[3:5] + [(260.0, 13.5)]])
    mags = [(204.6, 46.6), (199.0, 26.4)]                                                       # truck: the leg halves snap together
    cut_ = cut_ + union([cyl((0.3 + MAG_D / 2 - 0.5, y, z), 'x', MAG_R, MAG_D + 1.0, 48) for y, z in mags])
    zone = box(-1.0, POD_X[0], 100.0, FOOT_CUT - SC, -5.0, 90.0) + box(-1.0, 32.7, 100.0, FOOT_CUT - SC, -5.0, 17.1)
    shin = keep([((q ^ zone) - cut_, c) for q, c in soft(P, 0.6) + inner]) + pod_boss()
    broad = box(20.0, TH_W[1] + SC - DX, RB_Y0 - 1.0, 194.0, 14.65, 51.8) - along_y([(x - 1.25 if x < 60.0 else 70.0, z) for x, z in GUARD_BED], 120.0, 262.0)
    broad = broad + box(20.0, TH_W[1] + SC - DX, 190.0, 211.3, 23.7, 51.8)        # the broad thigh's pocket and the calf's room (cut after the widening): nothing is carved near them
    shin = keep(outer_side(shin, cut_ + broad))
    front_ = rhull([(x, y, z) for x, y in ((28.6, 137.4), (30.9, 137.4), (31.6, 138.4), (31.6, 144.0), (28.6, 144.0)) for z in (11.2, 50.0)], 0.3) - box(20.0, 40.0, 130.0, 140.6, 30.1, 46.8)
    shin.append((front_ - cut_, GREEN_D))      # a collar round its upper outer corner: it closes the slit behind the rear tank
    shin += [(cyl((0.4 + MAG_D / 2, y, z), 'x', 3.0, MAG_D - 0.2, 48), GREEN) for y, z in mags]      # the magnets, pressed in after printing, their faces painted
    return shin, pod()

# ---- the wheel pod: the outer part of each shin (both rear wheels, their arches and the green side armour)
POD_AT = (195.0, 42.2)                                     # its pivot (Y, Z), along X, between the wheels and just above them
POD_OUT = 3.0                                              # it pulls out this far, turns 180 degrees and presses back in
POD_X = (30.1, 30.4)                                       # the seam: outer face of the shin's core, inner face of the pod
POD_PEG = ((172.0, 42.2), (218.0, 42.2))                   # its two pegs (Y, Z): half a turn apart round the pivot, so they fit the same two holes both ways
POD_BOSS = (31.5, 3.3, 4.4, 1.5)                           # the shin's boss: its flange's face X; radii of the neck and the captive head; the head's thickness

def pod_plate():
    """The pod's inner plate, behind the tyres: it carries the axles and the mudguard's hinge."""
    return hull([(x, y, z) for x in (POD_X[1], 32.6) for y, z in ((162.0, 40.0), (164.0, 46.4), (229.0, 46.4), (232.0, 40.0), (232.0, 24.0), (226.0, 17.5), (172.0, 17.5), (165.0, 24.0))])

def pod():
    """Side A wheel pod: a plate with both rear axles, the housing of its pivot between them, the mudguard's fixed front end, and the hinges of the folding mudguard."""
    y, z = POD_AT; D = [(pod_plate(), BLACK), (cyl((35.4, y, z), 'x', 6.0, 10.0, 64), BLACK)]
    for wy in AXLES[1:]: D += axle(wy, 30.7, RWX, RWW)
    D.append((cyl((40.3, y, z), 'x', 4.0, 0.8, 48) - cyl((40.6, y, z), 'x', 2.2, 1.0, 32), GREY_D))
    D.append((hull([(x, a, b) for x in (32.0, 39.4) for a, b in ((189.0, 44.0), (210.0, 44.0), (199.5, 30.0))]), BLACK))
    c0 = pod_socket(); D = [(q - c0, c) for q, c in soft(D, 0.4)]
    return keep(D) + guard_nose() + pod_pegs() + guard_hinge()

def pod_boss():
    """Fused to the shin's core: a flange, a neck and the captive head the pod turns on, with two click bumps on the head."""
    y, z = POD_AT; xf, rn, rh, th = POD_BOSS; x0 = xf + 0.3 + 2.4 + 0.3 + POD_OUT
    return [(cyl(((29.0 + xf) / 2, y, z), 'x', 4.6, xf - 29.0, 72), GREY_D), (cyl(((xf - 0.5 + x0 + 0.5) / 2, y, z), 'x', rn, x0 + 1.0 - xf, 48), SILVER), (cyl((x0 + th / 2, y, z), 'x', rh, th, 64), SILVER)] + \
        [(M.sphere(0.6, 16).translate([x0 + th / 2, y + s * (rh - 0.1), z]), SILVER) for s in (1, -1)]

def pod_socket():
    """Cut from the pod: the recess for the flange, the neck's bore, the head's room, and its clicks (home and pulled out)."""
    y, z = POD_AT; xf, rn, rh, th = POD_BOSS; xa = xf + 0.3 + 2.4; x0 = xa + 0.3 + POD_OUT
    return cyl(((29.0 + xf + 0.3) / 2, y, z), 'x', 4.6 + SC, xf + 0.3 - 29.0, 72) + cyl((xf + 1.5, y, z), 'x', rn + SC, 4.0, 48) + cyl(((xa + x0 + th + 0.3) / 2, y, z), 'x', rh + SC, x0 + th + 0.3 - xa, 64) + \
        union([M.sphere(0.8, 20).translate([x0 + th / 2 - d, y + s * (rh - 0.1), z]) for d in (0.0, POD_OUT) for s in (1, -1)])

def pod_pegs():
    return [(union([cyl((29.9, y, z), 'x', 1.6, 2.6, 40), hull([(x, y + r * np.cos(t), z + r * np.sin(t)) for x, r in ((28.7, 1.6), (28.1, 1.1)) for t in np.linspace(0, 2 * np.pi, 41)[:-1]])]), GREY_L) for y, z in POD_PEG]

def peg_holes():
    return union([cyl((29.4, y, z), 'x', 1.6 + 0.25, 3.0, 40) for y, z in POD_PEG])

# ---- the folding mudguard: the truck's angular mudguard over both rear wheels; on the robot, once the pod has turned, it folds in beside the shin and stands off it at an angle: its underside is the shin's flared green calf
GD_AX, GD_TURN = (33.0, 51.0), -75.0                          # its hinge (X, Z), along Y, on the pod's plate; how far it folds (deg about +Y): nearly flat, neatly against the shin
GD_Y, GD_AT = (150.6, 249.8), (171.0, 221.0)                  # its length; the middles of its two hinges (Y)
GD_FIN = ((157.0, 43.0), (162.0, 43.0), (165.5, 33.0), (192.0, 33.0), (210.0, 38.0), (222.0, 43.6))      # its calf fin: the lip outside the tyres, (Y, lower edge Z); deepest at the ankle (truck front), gone before the knee (truck tail)
GD_TAIL = ((188.0, 36.0), (204.0, 38.0), (214.0, 40.0), (232.0, 44.0), (252.0, 45.5))
GD_OUT, GD_IN = [(31.0, 55.2), (40.5, 52.0), (46.0, 47.4), (47.0, 43.6)], [(44.8, 43.6), (43.9, 46.4), (39.6, 49.8), (31.0, 52.9)]      # its section (X, Z): outer face, inner face
GD_KN, GD_PIN = 2.3, 1.0                                      # radius of its knuckles and of its pins
def along_y(poly, y0, y1):
    """A prism along Y of the outline (X, Z)."""
    return M.extrude(ccw(poly), y1 - y0).transform([[1, 0, 0, 0], [0, 0, 1, y0], [0, 1, 0, 0]])

def guard_ends():
    """Cut from the mudguard: its two ends lean, the front one more."""
    y0, y1 = GD_Y; corner = hull([(x, y, z) for z in (30.0, 60.0) for x, y in ((38.0, y0 - 9.0), (39.0, y0 - 0.2), (47.2, y0 + 11.0), (60.0, y0 + 11.0), (60.0, y0 - 9.0))])      # and the front corner is cut off: on the robot the shin's side draws in there
    return corner + hull([(x, y, z) for x in (20.0, 60.0) for y, z in ((y0, 43.6), (y0 + 7.0, 57.6), (y0 - 9.0, 57.6), (y0 - 9.0, 43.0), (y0, 43.0))]) + hull([(x, y, z) for x in (20.0, 60.0) for y, z in ((y1, 43.0), (y1, 43.6), (y1 - 1.4, 57.6), (y1 + 9.0, 57.6), (y1 + 9.0, 43.0))])

def guard_face(k):
    """Points on the mudguard's outer face k (0 the broad top, 1 the slope, 2 the skirt): at(u from its upper edge, Y, height over it)."""
    (xa, za), (xb, zb) = GD_OUT[k], GD_OUT[k + 1]; e = np.array([xb - xa, zb - za]); e = e / np.hypot(*e); n = np.array([-e[1], e[0]])
    return lambda u, y, h: (xa + e[0] * u + n[0] * h, y, za + e[1] * u + n[1] * h)

def guard_nose():
    """Fused to the pod: the mudguard's front corner, which stays with the wheels, and the arch that runs on from it down in front of the first wheel. Its faces continue the mudguard's."""
    y0 = GD_Y[0]; sec = GD_OUT + GD_IN
    corner = hull([(x, y, z) for z in (30.0, 60.0) for x, y in ((39.9, y0 - 9.0), (39.9, y0 + 0.75), (47.2, y0 + 10.55), (60.0, y0 + 10.55), (60.0, y0 - 9.0))])
    front = hull([(x, y, z) for x in (20.0, 60.0) for y, z in ((y0 + 0.4, 40.0), (y0 + 0.4, 44.4), (y0 + 6.4, 57.6), (y0 - 19.0, 57.6), (y0 - 19.0, 40.0))])
    P = [(((along_y(sec, y0 - 1.0, y0 + 12.0) ^ corner) - front), GREEN)]
    st = [((151.6, 44.0), (156.0, 43.8)), ((151.6, 43.0), (160.2, 42.8)), ((151.6, 38.0), (161.4, 37.4)), ((152.0, 30.0), (156.9, 30.0)), ((153.6, 17.5), (156.1, 17.5))]      # down the arch: its front edge and its edge by the tyre (Y, Z)
    q = lambda p, x0, x1, xc: [(x0, *p[0]), (x0, *p[1]), (x1, p[0][0] + 1.3, p[0][1]), (x1, *p[1]), (xc, *p[0])]
    facet_ = pz(-5.0, 70.0, [(47.3, 160.6), (60.0, 160.6), (60.0, 140.0), (38.6, 140.0), (38.6, 150.9)]); P += [(rhull(q(st[i], 33.6, 47.0, 44.4) + q(st[i + 1], 33.6, 47.0, 44.4), 0.2) - facet_, GREEN if i < 3 else BLACK) for i in range(4)]
    P.append((hull([(x, y, z) for x in (31.4, 40.0) for y, z in ((157.0, 40.0), (164.0, 41.6), (165.2, 40.2), (158.6, 33.4))]), BLACK))
    ln = [slot((47.0, 150.0, 31.6), (47.0, 160.0, 31.6), XA, 0.55, 0.5)]; blk = (along_y(sec, y0 - 1.0, y0 + 14.0) - guard_ends()).translate([0.0, -0.3, 0.0])
    path = union([rot_about(blk, (GD_AX[0], 0.0, GD_AX[1]), 'y', -a) for a in np.arange(0.0, 48.1, 3.0)])                  # room for the mudguard's own corner while it folds
    return [(z_, c) for s, c in P for z_ in (grooves(s, ln) - path - facet_).decompose() if z_.volume() > 3.0]

def guard_hinge():
    """The pod's half of the mudguard's two hinges: two knuckles each, the pin between them, a click bump, and the bracket under the mudguard."""
    x, z = GD_AX; P = []
    for ym in GD_AT:
        for s in (1, -1):
            a, b = sorted((ym + s * 3.9, ym + s * 8.0))
            P.append((cyl((x, (a + b) / 2, z), 'y', GD_KN, b - a, 48) + box(x, x + 2.4, a, b, 44.0, z) + box(POD_X[1], x + 2.4, a, b, 42.0, 46.4) + hull([(u, y, w) for y in (a, b) for u, w in ((x + 1.0, 45.0), (x + 1.0, 50.6), (39.0, 49.4), (39.0, 48.0), (35.6, 44.6))]), BLACK))
            P.append((M.sphere(0.5, 16).translate([x + 1.8 * np.cos(np.radians(-60.0)), ym + s * 3.8 + s * 0.2, z + 1.8 * np.sin(np.radians(-60.0))]), BLACK))
        P.append((cyl((x, ym, z), 'y', GD_PIN, 15.6, 40), SILVER))
        P.append((rhull([(u, v, w) for v in (ym - 3.0, ym + 3.0) for u, w in ((POD_X[1], 45.6), (32.2, 45.6), (32.2, 47.4), (31.1, 49.31), (POD_X[1], 49.66))], 0.1), BLACK))      # hard stop between the knuckles: the mudguard's inner edge lands on it, so it can't be pushed flat
    return P

def guard_fin():
    """The mudguard's calf fin: a chiselled lip outside the tyres along its outer edge, creased along its middle. In the truck it is a fender lip over the tops of the rear wheels; on the
    robot it is the swelling front edge of the calf, widest below the knee and running out to nothing at the narrow ankle."""
    def lip(y, zl):
        zc = min(zl + 5.0, 43.4)
        return [(x, y, z) for x, z in ((47.15, 47.0), (48.4, 45.6), (50.0, zc), (50.0, zl + 1.6), (48.6, zl), (47.15, zl))]
    def root(y):                                                                   # on the mudguard's skirt, wholly above the tyres
        return [(x, y, z) for x, z in ((45.2, 46.6), (46.2, 47.7), (47.6, 46.0), (47.6, 43.8), (45.6, 44.2))]
    return union([rhull(lip(*a) + lip(*b), 0.2) + rhull(root(a[0]) + root(b[0]), 0.2) for a, b in zip(GD_FIN, GD_FIN[1:])])

def guard_fin_trim():
    """On the fin's crease: a raised armour strip in the fender's own green (on the truck it reads as one fender) and a small amber marker lamp."""
    bar = lambda st, w: rhull([(x, y + d * k, z + e) for (y, z), k in ((st[0], 1.0), (st[1], -1.0)) for x, e, d in ((48.6, -w, 0.0), (48.6, w, 0.0), (49.9, -w * 0.45, 1.6), (49.9, w * 0.45, 1.6))], 0.15)
    return [(bar(((169.0, 39.0), (178.0, 37.6)), 2.0) + bar(((177.0, 37.6), (190.0, 38.2)), 2.0), GREEN), (bar(((193.0, 40.2), (199.0, 41.4)), 1.1), AMB)]

def guard_sculpt():
    """The mudguard's carving, one (cutter, relief, normal of the face) per face. Long curved plates are parted by shallow recesses (painted darker): on the slope, the face you
    see on the robot's front, a tapered channel towards the knee with ribs and a ram in it and sweeping lower tiers towards the ankle. Nothing stands above the old faces (same
    outline) and every cutter is held 1.25 mm off the underside (in guard())."""
    out = []
    for k in (0, 1):          # (the skirt is covered by the side fin, which is left as it is: a cut behind it would be a closed pocket)
        at = guard_face(k); (xa, za), (xb, zb) = GD_OUT[k], GD_OUT[k + 1]; e = np.array([xb - xa, zb - za]) / np.hypot(xb - xa, zb - za); nrm = (-e[1], 0.0, e[0])
        if nrm[0] < 0: nrm = (-nrm[0], 0.0, -nrm[2])
        onface = hull([at(u, y, h) for u in (-0.4 - 2.0 * (k == 0), np.hypot(xb - xa, zb - za) + 0.3) for y in (140.0, 260.0) for h in (-3.0, 2.0)])       # a face's carving stays on that face
        reg = lambda q, d: ringed(q, [(0, -d), (0, 1.6)], at) ^ onface
        cuts, adds = [], []
        def tier(q, d=0.9, col=GREEN_D, n=5):
            q = curve(q, n); d = min(d, 0.6); cuts.append(reg(q, d)); adds.append((ringed(q, [(0.02, -d - 0.4), (0.02, -d)], at), col))
        def channel(q, d, ys, ux):
            q = curve(q, 5); d = min(d, 1.0); cuts.append(reg(q, d))
            adds.append((ringed(q, [(0.02, -d - 0.45), (0.02, -d)], at), DARK))
            adds.append((union([hull([at(u, y + v, h) for u in (-2.0, 14.0) for v in (0.0, 1.3) for h in (-d - 0.2, -0.45)]) for y in ys]) ^ reg(q, d), GREY_D))
            (u0, y0_), (u1, y1_) = ux
            line = lambda t, h: at(u0 + (u1 - u0) * t, y0_ + (y1_ - y0_) * t, h)
            adds.append((bead([line(0.0, -d), line(1.0, -d)], 0.62), BRASS)); adds.append((bead([line(0.55, -d), line(0.75, -d)], 0.85), SILVER))
        if k == 1:        # the slope (u 0..7.1 from its upper edge, y: 250 = knee, 150 = ankle)
            channel([(2.4, 195.0), (2.4, 195.0), (4.6, 212.0), (6.0, 233.0), (6.0, 233.0), (1.1, 233.0), (1.1, 233.0), (1.2, 214.0)], 1.5, np.arange(206.0, 232.0, 3.6), ((2.8, 204.0), (3.5, 231.5)))
            tier([(-1.5, 160.0), (2.0, 170.0), (3.2, 184.0), (1.6, 196.0), (-1.5, 203.0)], 1.0)                                     # the step along the upper edge
            tier([(9.0, 165.0), (5.0, 176.0), (4.2, 192.0), (6.0, 210.0), (9.0, 222.0)], 0.9)                                        # and along the lower one: a long plate stays between them
            tier([(2.6, 236.0), (2.6, 236.0), (6.4, 240.0), (9.0, 249.0), (1.0, 246.0)], 0.9, n=3)
        elif k == 0:      # the broad top (u 0..10)
            channel([(5.0, 197.0), (5.0, 197.0), (8.2, 208.0), (8.8, 231.0), (8.8, 231.0), (4.2, 231.0), (4.2, 231.0), (3.4, 213.0)], 1.5, np.arange(207.0, 230.0, 3.6), ((5.2, 205.0), (6.4, 229.0)))
            tier([(12.0, 150.0), (7.6, 164.0), (7.0, 180.0), (8.8, 194.0), (12.0, 204.0)], 0.9)
            tier([(-2.0, 170.0), (1.6, 182.0), (2.0, 196.0), (0.6, 208.0), (-2.0, 214.0)], 0.9)
        out.append((union(cuts), adds, nrm))
    return out

def guard():
    """Side A mudguard: three broad green faces over both rear wheels, the slope with two sunk panels inside a raised rim; a yellow cap on its rear corner; two knuckles under its
    inner edge. Its underside, over the tyres, is the robot's shin seen from the side: a stepped green panel that is broad at the knee and draws in towards the ankle."""
    x, z = GD_AX; y0, y1 = GD_Y; ends = guard_ends(); body = along_y(GD_OUT + GD_IN, y0, y1) - ends
    room = union([cyl((x, ym + s * 5.95, z), 'y', GD_KN + SC, 4.7, 48) for ym in GD_AT for s in (1, -1)])
    room = room + rot_about(cyl((35.0, *POD_AT), 'x', 6.35, 12.0, 64), (x, 0.0, z), 'y', -GD_TURN)                       # and for the housing of the pod's pivot, once folded
    cp = [(32.6, 54.66), (40.5, 52.0), (45.4, 47.9), (44.9, 47.3), (40.2, 51.2), (32.4, 53.9)]; cap = along_y([(a + 0.25, b + 0.75) if k < 3 else (a, b) for k, (a, b) in enumerate(cp)], y1 - 14.0, y1 - 0.6) - ends
    bed = along_y([(a + 0.4, b + 1.4) if k < 3 else (a, b) for k, (a, b) in enumerate([(31.0, 55.2), (40.5, 52.0), (46.0, 47.4), (45.3, 46.6), (40.1, 51.0), (31.0, 54.1)])], y1 - 15.0, y1 + 1.0)
    cap = cap.translate([0.0, 0.0, -0.75]).translate([-0.2, 0.0, 0.0]); body = body - bed
    kn = union([cyl((x, ym, z), 'y', GD_KN, 7.2, 48) + (box(x - 2.0, x + 2.5, ym - 3.6, ym + 3.6, z, 54.0) ^ along_y([(31.0, z), (31.0, 55.0), (36.0, 53.3), (36.0, z)], 100.0, 300.0)) for ym in GD_AT])
    bore = union([cyl((x, ym, z), 'y', GD_PIN + 0.35, 17.0, 40) for ym in GD_AT]) + union([M.sphere(0.7, 16).translate([x + 1.8 * np.cos(np.radians(a)), ym + s * 3.6, z + 1.8 * np.sin(np.radians(a))]) for ym in GD_AT for s in (1, -1) for a in (-60.0, -60.0 + GD_TURN)])
    carve = guard_sculpt()
    thick = along_y([(44.6, 43.7), (46.0, 45.6), (44.0, 49.2), (40.4, 51.9), (33.4, 54.2), (33.4, 50.2), (38.8, 47.8), (42.8, 45.0)], y0 + 2.0, y1 - 1.6) - ends
    thick = thick - union([box(30.0, 40.6, ym - 8.8, ym + 8.8, 40.0, 51.2) for ym in GD_AT]) - cyl((35.4, *POD_AT), 'x', 6.9, 12.4, 64)
    body = body + thick
    base = (body + guard_fin()) - room - bore                                                                   # the wall as it will be, hollows and all
    under = union([base - base.translate([d * n[0], 0.0, d * n[2]]) for _, _, n in carve for d in (0.45, 0.85, 1.25)])
    held = [(c - under, a, n) for c, a, n in carve]                                                             # no cutter comes within 1.25 mm of the underside
    cuts_ = union([c for c, _, _ in held]) - guard_fin()
    full, body = body, body - cuts_
    at0 = guard_face(0); step = lambda q, h: ringed(q, [(0, -0.6), (0, h - 0.9), (0.9, h)], at0)      # two thick lapping plates on the broad top, the higher one over the ankle
    armour = step([(3.6, 165.0), (7.4, 157.6), (9.7, 166.0), (9.7, 190.0), (7.0, 201.0), (3.6, 194.0)], 1.7) + step([(4.4, 203.0), (8.6, 197.0), (9.6, 208.0), (8.4, 222.0), (4.4, 214.0)], 1.0)
    full, body = full + armour, body + armour
    adds = [(q ^ (body if col in (DARK, GREEN_D) else full), col) for _, a, _ in held for q, col in a]           # paint lies under the carved face; reliefs stand on it
    # ---- the side of the shin: a thick front edge, and behind it three raised plates between the brackets of the hinges and the housing of the pivot
    zb = 43.15; edge = along_y([(39.9, 50.2), (39.9, zb + 0.9), (40.8, zb), (44.2, zb), (44.95, 43.7), (44.1, 46.8), (41.6, 49.4)], y0, y1)
    taper = hull([(a, y, b) for a in (30.0, 60.0) for y, b in ((y0 - 5.0, 40.0), (y0 - 5.0, 53.0), (y0 + 7.4, 53.0), (y0 + 9.4, 46.0), (y0 + 15.0, 40.0))])      # its lower corner is cut off at an angle, as on the sheet
    gap_ = hull([(a, v, b) for a, b, y in ((45.4, 41.0, 203.6), (45.4, 51.0, 203.6), (38.0, 41.0, 199.4), (38.0, 51.0, 199.4)) for v in (y - 1.1, y + 1.1)])       # the step between its upper and its lower half
    zt = zb + 0.05; big = rhull([(u, v, w) for v, e in ((228.6, 3.6), (y1 - 0.4, -1.4)) for u, w, k in ((33.4, 53.4, 0.0), (33.4, zt + 1.6, 0.0), (35.0, zt, 1.0), (41.0, zt, 1.0), (41.0, 51.2, 0.0)) for v in (v + e * k,)], 0.3) ^ along_y([(31.0, 54.6), (40.4, 51.4), (45.0, 47.4), (45.0, 40.0), (31.0, 40.0)], y0, y1)      # broad at the knee
    brk = union([hull([(u, v, w) for v in sorted((ym + s * 3.5, ym + s * 8.4)) for u, w in ((x, 40.0), (x, 51.0), (x + 1.0, 51.0), (39.45, 49.9), (39.45, 47.7), (36.0, 44.2), (36.0, 40.0))]) for ym in GD_AT for s in (1, -1)])                       # clear of the hinges' brackets
    plates = [(edge - gap_ - taper, GREEN), (big, GREEN)]; pivot_ = cyl((35.4, *POD_AT), 'x', 6.5, 10.8, 64)
    plates = [(q - ends - room - bore - pivot_ - union([cyl((x, ym, z), 'y', GD_KN + 0.5, 17.6, 48) for ym in GD_AT]) - brk, c) for q, c in plates]
    lamp = hull([(u, v, w) for u in (41.0, 43.0) for v in (222.0, 231.0) for w in (zb - 0.35, zb + 1.0)])
    fin = guard_fin() - room - bore
    adds = [(q - ends - room - bore, c) for q, c in adds]
    extra = union([q for q, _ in adds])
    tail = hull([(x, y, z) for x, dz in ((39.5, -1.0), (60.0, 1.6)) for y, z in [(y_, z_ + dz) for y_, z_ in GD_TAIL] + [(GD_TAIL[-1][0], 28.0), (GD_TAIL[0][0], 28.0)]])
    return keep([(q - tail, c) for q, c in adds + [(body - room - bore - extra, GREEN), (fin - body - union([q for q, _ in guard_fin_trim()]), GREEN),] + [(q - body - room - bore, c) for q, c in guard_fin_trim()] + [(kn - bore, GREEN), (cap - room - bore, YEL)] + [(q - lamp, c) for q, c in plates] + [(lamp, AMB)]])

def ankle_steps():
    """The light grey stepped plates in front of the ankle, on the tongue: they slide out of the shin with it and show between the shin and the instep."""
    P = []
    for y, z, w in ((207.0, 14.6, 6.4), (211.3, 14.2, 6.7), (215.6, 13.8, 7.0)):
        P.append((rhull([(15.0 + s * x, a, b) for s in (1, -1) for x, a, b in ((w, y, 18.6), (w, y + 4.0, 18.6), (w - 0.6, y + 0.4, z + 1.2), (w, y + 4.0, z), (w - 0.6, y + 1.2, z))], 0.3), GREY_L))
    return P

ANKLE_ROOM = [(206.6, 18.6), (206.6, 13.4), (219.9, 13.4), (221.4, 9.0), (260.0, 9.0), (260.0, 18.6)]      # the slot in the shin's front (Y, Z) that they slide in, open below the lower plate

GUARD_BED = [(60.0, 38.0), (30.3, 38.0), (28.7, 36.0), (28.05, 34.2), (28.05, 32.0), (28.25, 27.0), (29.7, 19.5), (32.2, 17.1), (60.0, 17.1)]

def guard_bed():
    """Cut from the shin: the bed in its outer side that the folded mudguard lies in (robot), 0.3 mm round it, and the room its inner edge swings through."""
    return along_y(GUARD_BED, 139.0, 260.0)

KNEE_LUG = 7.2                                                 # radius of the knee's two drum caps
DX = 5.4                                                       # the rear is this much wider on each side (110.6 mm over the mudguards): room for the broad thigh inside the shin
DECK_TOP = 155.8                                               # the shin's deck starts here: the piece in front of it rides on the hip yoke, so the deck never sweeps into the back of the thigh
TH_W = (2.1, 33.7)                                             # the thigh's widest, from its inner to its outer face
TH_SC = (TH_W[1] - TH_W[0]) / 24.2                             # its plates are drawn on a 24.2 mm wide blank and stretched this much across
THIGH_SLEEVE = (3.3, 26.7, RB_Y0 - 1.0, 198.2, 14.6, 51.8)     # the hollow in the shin (0.3 mm clearance round the thigh stack)
SLEEVE_EXT = (3.7, 26.7, 192.0, 219.3, 34.5, 51.8)            # its deeper back half, for the knee block's tail
KB_TAIL_Y = 200.0                                              # the knee block's tail is full width from here; above it, narrow, so that the thigh's sides stay
KB_BUMP_X, KB_BUMP_Y = 23.6, 214.0                            # the shin-slide detent bump on the knee block (dimples at this Y and THIGH_SLIDE above)
TH_X = (3.6, 26.4); TH_Z = (17.0, 51.5)                       # the thigh stack's cross-section (fits the sleeve with 0.3 mm)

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

def dimple_ring(pts, r=0.95):
    return union([M.sphere(r, 20).translate(list(q)) for q in pts])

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
    rest_ = px(BRK_X[0] - 0.35, BRK_X[1] + 0.35, [(139.2, 40.6), (140.1, 38.2), (142.0, 38.2), (142.0, 41.6), (139.2, 41.6)])      # room for the end of the back skirt's arm, which lies behind the knuckle in the truck
    return keep([(q - rest_, c) for q, c in P])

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
    tongue = union([box(10.6, 19.4, 150.0, ay, 31.5, 39.5), cyl((ax, ay, 35.5), 'z', 4.4, 8.0, 48)])
    body = union([body, tongue]) - cyl((ax, ay, 35.5), 'z', 2.0 + 0.35, 12.0, 32)
    def oval(y, a, b):                                                                            # a turntable: rounded, with three ring grooves
        t = np.linspace(0, 2 * np.pi, 28, endpoint=False)
        return [(15.0 + a * np.sign(np.cos(u)) * abs(np.cos(u)) ** (2 / 2.6), y, 35.6 + b * np.sign(np.sin(u)) * abs(np.sin(u)) ** (2 / 2.6)) for u in t]
    body = body ^ hull(oval(140.0, 10.8, 14.6) + oval(165.0, 10.8, 14.6))
    body = body - union([box(0.0, 30.0, y, y + 1.1, 0.0, 60.0) - hull(oval(y - 0.1, 9.9, 13.7) + oval(y + 1.2, 9.9, 13.7)) for y in (149.6, 153.2, 156.8)])
    P = [(body, GREY),
         (union([M.sphere(0.45, 16).translate([ax, ay - FACE_DET['abd'], 39.42]), box(ax - 0.5, ax + 0.5, ay - FACE_DET['abd'] - 0.5, ay - FACE_DET['abd'] + 0.5, 39.0, 39.4)]), GREY_D)]   # abduction detent bump
    room = deck_sweep()                                                                             # the deck's upper end swings up to here as the knee nears 90
    return keep([(q - room, c) for q, c in P])

def thigh_ring(y, xa, xb, za, zb, cf, cb):
    """Points of the thigh's outline at Y = y: a box with its front (low Z) edges cut off by cf, its back ones by cb."""
    out = []
    for x, s in ((xa, 1), (xb, -1)):
        for z, u, c in ((za, 1, cf), (zb, -1, cb)): out += [(x + s * c, y, z), (x, y, z + u * c)]
    return out

TH_TOP, TH_BOT = (6.0, 24.0, 21.5, 49.5, 4.0, 3.6), (4.4, 25.6, 21.0, 51.5, 3.0, 3.4)      # the thigh's outline at the hip (narrow) and at the knee
TH_SQ = (3.6, 26.4, 19.2, 51.5, 1.6, 3.0)                                                   # the section of the twist carrier above the thigh

def thigh_shape():
    """The thigh's outer shape: waisted under the hip yoke, then a squared block down to the knee; behind, it is cut away over the knee joint. All of it lies inside
    the shin's hollow (truck)."""
    rows = [(145.8, TH_TOP), (151.0, TH_TOP), (155.0, TH_SQ), (184.0, TH_SQ), (KNEE_AX[0], TH_BOT)]
    q = union([hull(thigh_ring(a, *u) + thigh_ring(b_, *v)) for (a, u), (b_, v) in zip(rows, rows[1:])])
    return q - hull([(x, y, z) for x in (-1.0, 31.0) for y, z in ((172.0, 51.8), (181.4, 39.1), (190.0, 39.1), (190.0, 60.0), (172.0, 60.0))])

# ------------------------------------------------------------------ thigh: long overlapping bevelled plates on a solid tapered body
TH_ST = (   # on the 24.2 mm blank (see TH_SC): Y (hip -> knee), inner X, outer X, front Z (on the crease), back Z: full from under the skirt nearly to the knee, then tapered
    (151.6, 5.6, 21.0, 18.6, 47.0), (157.5, 2.2, 25.4, 15.0, 51.5), (164.0, 2.2, 26.4, 14.6, 51.5), (168.0, 2.3, 26.2, 14.7, 51.5), (176.0, 3.0, 25.4, 15.3, 47.0), (182.0, 4.6, 23.6, 16.8, 41.0), (187.0, 5.8, 22.2, 20.0, 34.0))

def th_body(dx=0.0, dz=0.0):
    """The thigh's faceted body, its front creased down the middle; dx, dz shrink it (negative: grow) at the sides and at front and back."""
    def sec(y, xl, xr, zf, zb):
        xl, xr, zf, zb = xl + dx, xr - dx, zf + dz, zb - dz; xm = (xl + xr) / 2; c, k = 2.6, 1.3
        return [(x, y, z) for x, z in ((xl, zf + k + c), (xl + c, zf + k), (xm, zf), (xr - c, zf + k), (xr, zf + k + c), (xr, zb - c), (xr - c, zb), (xl + c, zb), (xl, zb - c))]
    return union([hull(sec(*a) + sec(*b)) for a, b in zip(TH_ST, TH_ST[1:])])

def th_x(y, k):
    """The inner (k = 1) or outer (k = 2) face of the thigh at Y."""
    return float(np.interp(y, [r[0] for r in TH_ST], [r[k] for r in TH_ST]))

def th_band(pts, w, z0=0.0, z1=60.0):
    """A strip w wide along the curve pts (X, Y), through Z: a seam or an edge, seen from the front."""
    return union([hull([(x + dx, y + dy, z) for x, y in (p, q) for dx, dy in ((w / 2, 0), (-w / 2, 0), (0, w / 2), (0, -w / 2)) for z in (z0, z1)]) for p, q in zip(pts, pts[1:])])

def th_front(poly, z1=31.0):
    """A region given in front view (X, Y)."""
    return M.extrude(ccw(list(poly)), z1)

def th_side(pts, x0, x1):
    """A region given in side view (Y, Z), through X."""
    return hull([(x, y, z) for x in (x0, x1) for y, z in pts])

def th_tube(pts, r, n=16):
    return union([hull([tuple(np.add(a, (r * d[0], r * d[1], r * d[2]))) for d in _BALL for a in (p, q)]) for p, q in zip(pts, pts[1:])])

_BALL = [(np.cos(t) * np.cos(p), np.sin(t) * np.cos(p), np.sin(p)) for t in np.linspace(0, 2 * np.pi, 13)[:-1] for p in np.linspace(-np.pi / 2, np.pi / 2, 7)]

def knee_sweep_room(body=None):
    """What the shin and the knee block pass through as the knee bends 0..90 about its pin, grown by the clearance: cut out of the back of the thigh."""
    ky, kz = KNEE_AX
    body = body or [box(3.5, 26.5, 193.6, 232.0, 51.6, 60.0), box(3.3, 26.7, KB_TAIL_Y, 222.0, 34.5, 52.1), box(9.0 - SC, 21.0 + SC, ky + 5.0, KB_TAIL_Y + 0.5, 34.5, 52.1)]
    out = []
    for q in body:
        b = q.bounding_box()
        P = [(x, y, z) for x in (b[0], b[3]) for y in (b[1], b[4]) for z in (b[2], b[5])]
        def turned(a, pts=P):
            c, s = np.cos(a), np.sin(a)
            return [(x, ky + (y - ky) * c - (z - kz) * s, kz + (y - ky) * s + (z - kz) * c) for x, y, z in pts]
        angs = np.radians(np.linspace(0, 92, 17))
        out += [hull(turned(a) + turned(b_)) for a, b_ in zip(angs, angs[1:])]
    return union(out)

def deck_sweep():
    """The path of the shin's deck and of the slide guide as the knee bends (with the clearance): the thigh and the twist block above it stay out of it, so the knee reaches 90."""
    return knee_sweep_room([box(TH_W[0] - SC, TH_W[1] + SC, DECK_TOP + THIGH_SLIDE - 0.4 - SC, 262.0, 51.6 - SC, 57.0 + SC), box(3.7 - SC, 26.7 + SC, 208.0 - SC, 222.0 + SC, 38.8 - SC, TH_Z[1] + 0.6)])

def thigh_armour(domain):
    """The thigh as coloured pieces: a solid tapered body (wide above the middle, narrow into the knee); on it long bevelled plates that lap one another, parted by
    shallow grooves; all rams and rings are reliefs that begin and end in the armour."""
    ky, kz = KNEE_AX
    env = th_body() ^ domain; core = th_body(1.5, 1.5) ^ domain
    fwd = lambda d: (th_body().translate([0.0, 0.0, -d]) ^ domain)                                     # the front face stood d further forward
    FRONT_HALF = 29.0
    def plate_front(poly, d, bevel=0.8):
        """A plate on the front with its edge bevelled: two steps of the outline."""
        big = th_front(poly, FRONT_HALF); small = th_front([tuple(map(float, q)) for q in mitre(poly, bevel)], FRONT_HALF)
        return (fwd(d - bevel * 0.6) ^ big) + (fwd(d) ^ small)
    # ---- front: a long upper plate that laps a pointed lower one over the knee
    mirror = lambda q: [(30.0 - x, y) for x, y in q][::-1]
    long_ = [(2.0, 154.0), (12.4, 151.0), (13.6, 167.0), (12.6, 178.0), (10.4, 182.5), (7.6, 180.0), (2.0, 164.0)]       # two long plates that follow the taper
    a_ = plate_front(long_, 0.45) + plate_front(mirror(long_), 0.45)
    keel = [(12.4, 151.0), (17.6, 151.0), (19.2, 165.0), (16.8, 173.0), (15.0, 176.0), (13.2, 173.0), (10.8, 165.0)]        # the keel plate that laps both of them
    ridge = plate_front(keel, 1.5, 1.1) - fwd(0.0)
    seams = union([th_band([(x, y) for x, y in q], 1.3, 0.0, 60.0) for q in (((6.2, 155.0), (6.4, 165.0), (10.0, 176.5)), ((23.8, 155.0), (23.6, 165.0), (20.0, 176.5)))])
    a_ = a_ - core - (seams ^ box(-5.0, 35.0, 100.0, 260.0, 0.0, 19.0))
    knee_ = [(5.6, 163.5), (15.0, 170.5), (24.4, 163.5), (22.0, 172.0), (15.0, 177.4), (8.0, 172.0)]                       # a pointed plate over the knee, on top of them all
    b_ = plate_front(knee_, 2.0, 0.9) - core
    ridge = ridge - th_front([(x, y - 1.0) for x, y in knee_])
    tip = (plate_front([(14.0, 171.4), (16.0, 171.4), (15.0, 176.0)], 2.6, 0.3) ^ th_front(knee_)) - fwd(1.4)
    # ---- the two sides and the back: plates in side view, the lower ones tucked under the upper ones
    def plate_side(pts, x0, x1, d):
        return (th_body(-d, 0.0) ^ domain ^ th_side(pts, x0, x1)) - core
    out_a = plate_side([(150.5, 24.0), (158.0, 19.0), (166.0, 20.0), (173.0, 27.0), (168.0, 36.0), (157.0, 37.0), (150.5, 32.0)], 20.0, 40.0, 0.0)
    out_b = plate_side([(167.0, 23.0), (175.0, 24.0), (183.0, 30.0), (184.0, 35.0), (174.0, 38.0), (169.0, 36.0), (174.4, 28.0)], 19.0, 40.0, 0.0)
    out_c = plate_side([(151.0, 38.6), (168.0, 38.0), (178.0, 36.0), (172.0, 46.0), (163.0, 52.0), (152.0, 52.0)], 20.0, 40.0, 0.0)
    in_a = plate_side([(150.5, 17.0), (164.0, 15.0), (174.0, 20.0), (170.0, 23.4), (158.0, 23.0), (150.5, 27.0)], -5.0, 10.0, 0.0)
    in_b = plate_side([(151.0, 40.0), (166.0, 40.4), (176.0, 36.0), (172.0, 45.0), (163.0, 52.0), (152.0, 52.0)], -5.0, 10.0, 0.0)
    plates = union([a_, b_, ridge, out_a, out_b, out_c, in_a, in_b])
    # ---- the back, closed: one solid surface, two long hamstring plates and a spine, parted by nothing deeper than a panel line
    skin = lambda d: env - env.translate([0.0, 0.0, -d])                          # the back face, d deep
    rear = skin(2.2) ^ box(-5.0, 35.0, 100.0, 260.0, 33.0, 60.0)
    lines = union([th_band(list(q), 0.9) for q in (((11.6, 152.0), (12.2, 170.0), (14.3, 181.0)), ((17.0, 152.0), (16.4, 170.0), (14.3, 181.0)),
                                                   ((2.0, 163.0), (7.0, 167.0), (12.2, 164.0)), ((26.6, 163.0), (21.6, 167.0), (16.4, 164.0)))])
    groove = (skin(0.45) ^ rear) ^ lines
    spine_ = rear ^ th_front([(11.6, 150.0), (17.0, 150.0), (16.4, 170.0), (14.3, 181.0), (12.2, 170.0)], 70.0)
    back_ = [(groove, DARK), (spine_ - groove, GREY_L), (rear - spine_ - groove, SILVER)]
    # ---- reliefs on the sides, fused to the body
    def ram(y0, y1, z0, z1, x_of, r, colr):
        p0, p1 = (x_of(y0), y0, z0), (x_of(y1), y1, z1); at = lambda t: tuple(np.add(p0, np.multiply(np.subtract(p1, p0), t)))
        rod_ = th_tube([p0, p1], r); col = th_tube([at(0.04), at(0.46)], r + 0.5) + th_tube([at(0.80), at(0.90)], r + 0.45)
        ends = union([box(q[0] - 1.1, q[0] + 2.0, q[1] - 1.3, q[1] + 1.3, q[2] - 1.5, q[2] + 1.5) for q in (p0, p1)])
        return rod_, col, ends
    inx = lambda y: th_x(y, 1) + 1.15
    r1, c1, e1 = ram(160.5, 179.0, 27.6, 29.6, inx, 0.95, BRASS)
    r2, c2, e2 = ram(161.0, 177.0, 35.6, 33.6, inx, 0.85, CHROME)
    # a round boss low on the outer side, and two bolt heads on the front
    ox = th_x(171.0, 2)
    boss = (cyl((ox - 1.2, 172.0, 31.0), 'x', 3.6, 2.4, 48) - cyl((ox, 172.0, 31.0), 'x', 2.4, 1.2, 48)) + cyl((ox - 0.9, 172.0, 31.0), 'x', 1.2, 1.8, 32)
    inner_side_ = box(2.1, 60.0, 100.0, 260.0, -5.0, 90.0)
    fill = (r1 + r2) ^ inner_side_; cols = (c1 + c2) ^ inner_side_; ends = (e1 + e2) ^ inner_side_
    body = core
    out, done = [], M()
    for q, c in [(boss, CHROME), (fill, CHROME), (cols, BRASS), (ends, GREY), (tip, ORANGE), (b_, SILVER), (ridge, GREY_L), (a_, SILVER), (plates - a_ - b_, SILVER)] + back_ + [(body, GREY)]:
        q = q - back_[0][0] if c != DARK else q
        out.append((q - done, c))
        done = done + q; done.num_tri()
    return out

def carrier_sweep():
    """Where the twist carrier stands as the thigh goes out to the side about the abduction pin, seen from the thigh: the thigh's top keeps out of it."""
    ax, ay = ABD_PIV
    env_ = box(3.9, 26.1, 100.0, ay, 0.0, 80.0) - cyl((ax, ay, 40.0), 'z', ABD_R, 90.0, 160)
    return union([rot_about(env_, (ax, ay, 35.5), 'z', float(a)) for a in np.linspace(0.0, ABD_CLICKS[-1], 23)])

def cap_sweep():
    """Where the piece of deck on the hip yoke stands as the thigh twists and goes out to the side, seen from the thigh."""
    cap = box(TH_W[0] - SC, TH_W[1] + SC, 141.0, DECK_TOP + SC, 50.1, 59.0); tx, tz = TWIST_AX
    turned_ = union([rot_about(cap, (tx, 160.0, tz), 'y', float(t)) for t in np.linspace(-30.0, 30.0, 13)])
    return union([rot_about(turned_, (ABD_PIV[0], ABD_PIV[1], 35.5), 'z', float(a)) for a in ABD_CLICKS])

def thigh_room():
    """The room in the shin that the thigh stows in (truck), as the thigh's own space: a little inside the pocket, and clear of the folded mudguard's bed."""
    bed = along_y([(x + DX - 1.55 if x < 60.0 else 70.0, z) for x, z in GUARD_BED], 120.0, 262.0)
    return box(TH_W[0], TH_W[1], 140.0, 260.0, 14.95, 51.5) - bed - box(-5.0, 45.0, 100.0, DECK_TOP, 50.1, 70.0)

def thigh_body():
    """Side A thigh: curved silver shells round a ringed core, with rams, hoses and a drum showing between them. Domed top (rocks under the carrier for the
    abduction hinge: silver pin along Z through the carrier's tongue, which turns in a fan-shaped slot, clicks at ABD_CLICKS). Its lower end curves round the knee:
    the dark toothed knee knuckle hangs there, in full view, between the two drum caps of the knee block (the knee pawl clicks into it every 15 deg)."""
    ax, ay = ABD_PIV; ky, kz = KNEE_AX; hi = ABD_CLICKS[-1]
    dome = [(16.2 + 15.0 * np.cos(np.radians(22.5 + 45.0 * k)), ay + 15.0 * np.sin(np.radians(22.5 + 45.0 * k))) for k in range(8)] + [(TH_W[0], ay + 2.0), (TH_W[1], ay + 2.0)]
    domain = union([hull([(x, y, z) for x, y in dome for z in (0.0, 80.0)]), box(-10.0, 50.0, ay + 2.0, 300.0, 0.0, 80.0)]) ^ box(-10.0, 50.0, 150.0, ky, 0.0, 80.0)   # domed top, full width below it
    tx_, tz_ = TWIST_AX                                                                                             # rounded where the twist would swing it into the skirt and waist
    domain = (domain ^ thigh_room() ^ (cyl((tx_, 160.0, tz_), 'y', 22.0, 40.0, 96) + box(-10.0, 50.0, 179.0, 300.0, 0.0, 80.0))) - carrier_sweep() - cap_sweep()
    tong = union([box(10.6 - SC, 19.4 + SC, 147.0, ay, 31.5 - SC, 39.5 + SC), cyl((ax, ay, 35.5), 'z', 4.4 + SC, 8.6, 48)])
    fan = union([rot_about(tong, (ax, ay, 35.5), 'z', a) for a in np.linspace(-1.5, hi + 1.5, 13)])          # fan slot for the tongue
    kc = (15.0, ky, kz)
    neck = hull([(x, y, z) for x in (7.0, 23.0) for y, z in ((174.0, kz - 3.0), (ky, kz - 3.6), (ky, kz + 2.6), (174.0, kz + 6.0))])
    kn = union([neck, cyl(kc, 'x', RATCHET_R, 17.0, 96)])
    cuts = cyl(kc, 'x', 2.0 + 0.35, 30.0, 40) + grooves_on(kc, 'x', GROOVE_C, list(range(0, 91, 15)), 17.0, 'yz') + union([radial_box(kc, KEY_ANG + a, KEY_TOOTH_X[0] - 0.3, 26.0, 4.85, 6.6, 1.7) for a in KNEE_LOCKS])   # bore, teeth, knee lock slots
    tube = lambda x0, x1, r, r2: cyl(((x0 + x1) / 2, ky, kz), 'x', r, x1 - x0, 72) - cyl(((x0 + x1) / 2, ky, kz), 'x', r2, x1 - x0 + 1.0, 72)
    bands = tube(8.6, 9.8, 6.1, 5.2) + tube(10.8, 12.0, 6.1, 5.2) + tube(18.0, 19.2, 6.1, 5.2) + tube(20.2, 21.4, 6.1, 5.2)      # bright rings on the drum
    lug = union([cyl(((xa + xb) / 2, ky, kz), 'x', KNEE_LUG + 0.4, xb - xa, 64) for xa, xb in ((3.2, 6.5), (23.5, 26.8))])                        # room for the drum caps
    holes = union([fan, kn, cuts, lug, dimple_ring([(ax + FACE_DET['abd'] * np.sin(np.radians(g)), ay - FACE_DET['abd'] * np.cos(np.radians(g)), 39.5 + SC) for g in ABD_CLICKS], 0.75)])
    wide = [[TH_SC, 0.0, 0.0, TH_W[0] - 2.2 * TH_SC], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]]
    kroom = cyl((15.0, ky, kz), 'x', KNEE_LUG + 0.55, 80.0, 72) + box(-9.0, 45.0, ky - 2.0, ky + 20.0, -5.0, kz + 3.0)
    kroom = kroom + box(-9.0, 45.0, ky - 8.6, ky + 2.0, -5.0, kz - 0.5)                                    # the front of the drum is bare
    room = kroom + deck_sweep()
    room = room + along_y([(-5.0, 10.0), (6.0, 10.0), (6.0, 15.0), (3.0, 24.0), (-5.0, 24.0)], 150.0, 176.0)                    # the inner front corner at the hip, chamfered: it clears the waist as the leg swings
    room = room + along_y([(21.0, 14.0), (40.0, 14.0), (40.0, 25.5), (33.7, 23.5)], 150.0, 167.0)                        # the outer front corner at the hip, chamfered: it clears the side skirt
    room = room + along_y([(29.7, 14.0), (40.0, 14.0), (40.0, 34.0), (30.4, 33.0)], 156.6, 165.6)                  # a nick in the outer front edge, where the side blade stands
    P = [((q.transform(wide) ^ domain) - holes - room, c) for q, c in thigh_armour(box(-5.0, 35.0, 100.0, 200.0, 0.0, 80.0))]
    knu = kn - cuts - lug
    mid = knu ^ box(13.2, 16.8, ky - 20.0, ky + 20.0, kz - 20.0, kz + 20.0)
    P = P + [(knu - bands - mid, GREY), (knu ^ bands, CHROME), (mid - bands, BRASS), (cyl((ax, ay, 35.5), 'z', 2.0, 11.0, 32), SILVER)]      # knuckle; abduction pin (fused to the slot walls)
    P = keep([(q - deck_sweep(), c) for q, c in P])
    loose = [d for d in union([q for q, c in P]).decompose() if d.volume() < 20.0]      # crumbs the cuts left hanging on nothing
    return keep([(q - union(loose), c) for q, c in P]) if loose else P

def knee_block():
    """Side A knee block: the shin's half of the knee joint. Two big drum caps (rim, sunk face, bolt heads, hub) on the knee pin, one either side of the thigh's
    toothed drum, joined below it by a yoke that carries the lock key, the pawl and two brass rams; behind, the tail that slides in the shin's hollow (the shin-slide
    detent bump is on its back). The knee bends back 0..90 deg."""
    ky, kz = KNEE_AX
    yoke = rnd(hull([(x, y, z) for x in (TH_X[0], TH_X[1]) for y, z in ((ky + 1.2, kz - 9.3), (ky + 1.2, kz - 3.0), (ky + 7.0, kz - 11.2), (ky + 10.6, kz - 11.2), (ky + 10.6, kz + 0.7), (ky + 5.5, kz + 0.7))]), 0.5)
    bed = along_y([(x + DX - 1.55 if x < 60.0 else 70.0, z) for x, z in GUARD_BED], 120.0, 262.0)
    ramp = [(191.8, 24.0), (192.4, 30.0), (195.4, 32.0), (197.8, 34.0), (199.6, 36.0), (203.6, 40.0), (205.8, 44.0), (208.2, 48.0), (208.2, TH_Z[1]), (211.0, TH_Z[1]), (211.0, 38.8), (203.4, 33.0), (203.4, 24.0)]
    calf = pxs(TH_X[0], TH_W[1] - 0.7, ramp) - bed                     # the calf's top: it ramps up from the knee just outside the thigh's swing, so there is no pit behind the knee
    prongs = union([box(x0, x1, 200.0, 212.0, 24.0, kz) + box(x0, x1, 208.0, 212.0, 24.0, 41.0) for x0, x1 in ((3.7, 5.8), (24.2, 26.3))])
    tail = rbox(4.0, TH_X[1], 208.0, 222.0, 38.8, TH_Z[1], 0.6)
    kb = union([yoke, calf, prongs, tail])
    kb = kb - cyl((15.0, ky, kz), 'x', RATCHET_R + 0.4, 17.8, 96) - union([cyl((x, ky, kz), 'x', KNEE_LUG, 3.0, 72) for x in (4.9, 25.1)])
    kb = kb - box(12.0, 18.0, ky + 5.9, ky + 8.15, kz - 9.9, kz + 1.0)                                 # slot for the knee pawl
    for x in (7.4, 22.6):                                                                              # a panel either side of the pawl, sunk in the yoke's face
        kb = kb - box(x - 1.7, x + 1.7, ky + 7.2, ky + 12.0, kz - 13.0, kz - 10.4)
    kb = kb - key_channel()
    face = calf - calf.translate([0.0, 1.0, -1.0])                          # the calf's sloping face: green like the shin, with its light spine carried up to the knee
    spine_ = face ^ box(10.0, 20.0, 100.0, 260.0, 0.0, 80.0); lines = face ^ (box(9.1, 10.0, 100.0, 260.0, 0.0, 80.0) + box(20.0, 20.9, 100.0, 260.0, 0.0, 80.0))
    P = [(kb - face, DARK), (spine_ ^ kb, GREY_L), ((face - spine_ - lines) ^ kb, GREEN), (lines ^ kb, DARK)]
    for x in (7.4, 22.6):                                                                              # the rams in them: rod and collar
        rod_ = cyl((x, ky + 9.0, kz - 9.9), 'y', 0.8, 5.0, 20) - key_channel()
        P.append((rod_, AMB)); P.append((cyl((x, ky + 10.2, kz - 9.9), 'y', 1.15, 1.4, 20) - key_channel(), SILVER))
    P.append((cyl((15.0, ky + 2.6, kz - 8.6), 'x', 2.1, 9.0, 32) - key_channel() - cyl((15.0, ky, kz), 'x', RATCHET_R + 0.4, 17.8, 96), SILVER))      # a bright sleeve across the yoke
    for xa, xb in ((TH_X[0], 6.2), (23.8, TH_X[1])):
        xf, sg = (xa, 1) if xa < 15.0 else (xb, -1)
        lug = union([cyl(((xa + xb) / 2, ky, kz), 'x', KNEE_LUG, xb - xa, 72), box(xa, xb, ky + 0.3, ky + 7.2, kz - 5.0, kz + 2.0)]) - key_channel()
        ring = lambda r0, r1, d: cyl((xf, ky, kz), 'x', r1, 2 * d, 64) - cyl((xf, ky, kz), 'x', r0, 2 * d + 1.0, 64)
        lug = lug - ring(3.0, 5.4, 0.8)                                                                # a sunk face inside the rim
        heads = union([cyl((xf + sg * 0.55, ky + 4.15 * np.cos(t), kz + 4.15 * np.sin(t)), 'x', 0.55, 0.7, 12) for t in np.radians([15, 75, 135, 195, 255, 315])])
        face = cyl((xf + sg * 0.5, ky, kz), 'x', 3.0, 0.9, 48) - cyl((xf, ky, kz), 'x', 1.7, 1.1, 32)
        sunk = cyl((xf, ky, kz), 'x', 5.4, 3.0, 64) - cyl((xf, ky, kz), 'x', 3.0, 4.0, 64)
        sunk = (lug ^ sunk) - heads
        hub = cyl((xf + sg * 0.5, ky, kz), 'x', 1.4, 1.0, 32) - cyl((xf, ky, kz), 'x', 0.5, 0.6, 16)
        P.append((lug - hub - face - heads - sunk, GREY_L)); P.append((sunk - key_channel(), DARK)); P.append((heads - key_channel(), CHROME)); P.append((face - key_channel(), BRASS)); P.append((hub - key_channel(), CHROME))
    P.append((cyl((15.0, ky, kz), 'x', 2.0, 22.4, 40), SILVER))                                         # knee pin
    P.append((union([M.sphere(0.55, 16).translate([KB_BUMP_X, KB_BUMP_Y, TH_Z[1] - 0.15]), box(KB_BUMP_X - 0.6, KB_BUMP_X + 0.6, KB_BUMP_Y - 0.6, KB_BUMP_Y + 0.6, TH_Z[1] - 0.5, TH_Z[1] - 0.1)]), GREY_D))
    return P

def key_channel():
    """The knee block's channel for the lock key (bar and tooth, 0.3 mm clearance, through both side faces) and its two
    detent dimples (locked / unlocked)."""
    ky, kz = KNEE_AX; c = (0.0, ky, kz)
    ch = union([radial_box(c, KEY_ANG, 1.0, 29.0, 6.1, 8.9, 3.0),
                radial_box(c, KEY_ANG, KEY_TOOTH_X[0] - 0.3, KEY_TOOTH_X[1] + KEY_TRAVEL + 0.3, 4.85, 6.8, 1.7),
                radial_box(c, KEY_ANG, TH_X[1] - 1.7, TH_X[1] + 1.0, 6.3, 9.9, 4.0)])               # pocket for the button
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
    head = rnd(radial_box(c, KEY_ANG, TH_X[1] - 1.4, TH_X[1], 6.6, 9.6, 3.4), 0.4)                 # 3.0 x 3.4 mm button, flush when locked
    a = np.radians(KEY_ANG)
    bump = M.sphere(0.55, 16).translate([18.6, ky + 8.45 * np.cos(a), kz + 8.45 * np.sin(a)])
    ribs = union([radial_box(c, KEY_ANG, TH_X[1] - 0.2, TH_X[1] + 0.0, 7.2 + 1.0 * i, 7.6 + 1.0 * i, 2.6) for i in range(2)])
    return [(union([bar, tooth, head]) - ribs, YEL), (bump, YEL)]

def knee_pawl():
    """Side A knee pawl, fused to the knee block at its root: a spring finger under the knee knuckle; its tooth drops into
    the knuckle's grooves every 15 deg of knee bend."""
    ky, kz = KNEE_AX
    f = box(12.4, 17.6, ky + 6.35, ky + 7.6, kz - 10.3, kz + 0.4)
    t = cyl((15.0, ky + TOOTH_C, kz), 'x', TOOTH_R, 5.2, 24)
    return [(f + t, GREY_D)]

def curve(pts, n=6):
    """A smooth closed outline through pts (Catmull-Rom); a point given twice stays a sharp corner."""
    out = []; m = len(pts)
    for i in range(m):
        p0, p1, p2, p3 = (np.array(pts[(i + k - 1) % m], float) for k in range(4))
        if np.allclose(p1, p2): continue
        if np.allclose(p0, p1): p0 = p1
        if np.allclose(p2, p3): p3 = p2
        for t in np.linspace(0.0, 1.0, n + 1)[:-1]:
            out.append(tuple(0.5 * (2 * p1 + (p2 - p0) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (3 * p1 - p0 - 3 * p2 + p3) * t ** 3)))
    return [q for i, q in enumerate(out) if np.hypot(*np.subtract(q, out[i - 1])) > 0.35]

def bent_line(pts, w, at, d, up=1.5, n=8):
    """Cutter for a curved panel groove, w wide and d deep, along the smooth line pts (u, v) on the face at(u, v, h)."""
    P = [np.array(q, float) for q in pts]; P = [2 * P[0] - P[1]] + P + [2 * P[-1] - P[-2]]; line = []
    for p0, p1, p2, p3 in zip(P, P[1:], P[2:], P[3:]):
        line += [0.5 * (2 * p1 + (p2 - p0) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (3 * p1 - p0 - 3 * p2 + p3) * t ** 3) for t in np.linspace(0.0, 1.0, n + 1)[:-1]]
    line.append(P[-2])
    return union([hull([at(q[0] + a, q[1] + b, h) for q in (p, p_) for a, b in ((w / 2, 0), (-w / 2, 0), (0, w / 2), (0, -w / 2)) for h in (-d, up)]) for p, p_ in zip(line, line[1:])])

def rear_wheel(k):
    return wheel_on_axle(AXLES[k], RWX, RWW)

F_TOP, F_LIP, F_SOLE = 230.4, 236.4, RB_Y1 + 8.0           # Y of the boot's top, of the seam between instep and toe, and of its sole (the truck's rear face)
F_X = (0.4, 27.9)                                          # its width above the sole (X)
F_SLOPE = (14.9, 0.47)                                     # the instep falls from F_TOP at this Z towards the toe, by this much per mm
CH_AX = (31.4, 247.4)                                      # the boot's outer side (the truck's tail corner with the mud flap) hinges here (X, Y), along Z
CH_X = 46.6                                                # its outer edge in the truck: the boot's height at the side
CH_Z = (24.6, 43.0)                                        # its hinge runs from here to here (Z)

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
    F, T, H, C = [], [], [], []; xa_, xb_ = F_X; sole = 247.5
    z0, m_ = F_SLOPE; top, lip = F_TOP, F_LIP; zb = HEEL_Z - 0.1
    # ---- the body: dark grey, the instep's slope in front with the light grey blocks and the orange stripe, the tail panel (its sole) below
    F.append((hull([(x, y, z) for z in (z0 - 0.1, zb) for x, y in ((xa_ + 2.4, top), (xb_ - 2.4, top), (xa_, top + 4.0), (xb_, top + 4.0), (xa_, sole), (xb_, sole))]), GREY_D))
    F.append((zy(xa_, xb_, [(3.2, 236.1), (3.2, lip), (z0 + 0.4, lip), (z0 + 0.4, top + 0.3)], 0.12, 3.0, 25.4), DARK))
    F += [(on_slope(a, b, 3.1, z0 + 0.6, top, m_, 0.9, 2.3, x0b=c_, x1b=d_), ORANGE) for a, b, c_, d_ in ((1.6, 8.2, 2.4, 8.8), (20.6, 27.0, 19.8, 26.0))]
    F.append((on_slope(9.2, 19.6, 3.1, 9.4, top + (z0 - 9.4) * m_, m_, 0.8), ORANGE))
    for xa, xb in ((3.2, 7.6), (20.8, 25.4)):                                                 # light grey shoulders beside the ankle, running on from the blocks
        F.append((rhull([(x, y, z) for x in (xa, xb) for y, z in ((top - 0.3, 17.0), (top + 1.0, 14.4), (top + 1.0, 34.0), (top - 0.3, 32.0))], 0.3), GREY_L))
    F = [(q ^ (box(-1.0, 60.0, 0.0, lip, -9.0, z0 + 0.2) + box(-1.0, 60.0, 0.0, 300.0, z0 - 0.2, 90.0)), c) for q, c in F]
    fr = lambda a, b, c, d, y0, y1, k=0.5: rbox(a, b, y0, y1, c, d, k)
    fl = lambda poly, lay, c: (ringed(poly, lay, lambda u, v, h: (u, F_SOLE + h, v)), c); rc = lambda a, b, c, d, k=0.0: [(a + k, c), (b - k, c), (b, c + k), (b, d - k), (b - k, d), (a + k, d), (a, d - k), (a, c + k)] if k else [(a, c), (b, c), (b, d), (a, d)]
    lamps_, mid = rc(15.4, 30.1, 32.6, 43.4, 1.2), rc(-3.0, 12.4, 26.2, 49.6)                    # the tail panel (the foot's sole): sunk dark in the middle with the hitch plate, a raised green frame outside round the twin tail lamps
    F.append((fr(0.4, 31.0, 24.4, zb, sole - 0.1, F_SOLE) - fl(lamps_, [(0.7, -1.7), (0.0, 0.05), (0.0, 1.0)], 0)[0] - fl(mid, [(0.7, -1.3), (0.0, 0.05), (0.0, 1.0)], 0)[0] - fl(rc(15.4, 30.1, 26.0, 30.2, 0.8), [(0.5, -0.9), (0.0, 0.05), (0.0, 1.0)], 0)[0] - fl(rc(15.4, 30.1, 45.6, 49.4, 0.8), [(0.5, -0.9), (0.0, 0.05), (0.0, 1.0)], 0)[0], GREEN_D))
    F.append((box(0.4, 11.6, F_SOLE - 2.0, F_SOLE - 1.25, 27.0, 48.8), DARK)); F.append((fl(rc(-8.0, 8.4, 32.0, 40.0, 1.0), [(0, -1.8), (0, -0.7), (0.5, -0.3)], 0)[0] ^ box(0.4, 30.0, 200.0, 300.0, 0.0, 90.0), GREY_D)); F.append((fl(rc(-6.4, 6.8, 33.6, 38.4, 0.6), [(0, -1.0), (0, -0.25), (0.2, -0.1)], 0)[0] ^ box(0.4, 30.0, 200.0, 300.0, 0.0, 90.0), BLACK))
    F += [(rbox(0.4, 10.6, F_SOLE - 1.6, F_SOLE - 0.7, z, z + 1.3, 0.2), GREY_D) for z in (28.6, 43.0, 45.8)]
    F.append((box(15.9, 29.6, F_SOLE - 2.2, F_SOLE - 1.65, 33.1, 42.9), BLACK)); F += [(fr(a, b, 34.0, 42.0, F_SOLE - 1.9, F_SOLE - 0.4, 0.5), LAMP_R) for a, b in ((16.3, 22.5), (23.1, 29.3))]; F += [(fr(a, b, 37.4, 38.6, F_SOLE - 0.7, F_SOLE - 0.3, 0.1), LAMP_RW) for a, b in ((17.4, 21.4), (24.2, 28.2))]
    F = lifted(F, 15.0, 3.0)
    # ---- the toe: a drawer under the instep: two light grey blocks, black between them
    tl, tm = lip + 0.4, 0.5; zt = 14.4; ts = 246.3
    T.append((hull([(x, y, z) for y in (243.6, ts + 0.3) for x, z in ((3.4, 3.2), (25.0, 3.2), (xb_, 7.4), (xb_, zt), (xa_, zt), (xa_, 6.4))]), BLACK)); T.append((hull([(x, y, z) for y in (ts, F_SOLE) for x, z in ((3.4, 3.2), (25.0, 3.2), (xb_, 7.4), (31.0, 13.0), (31.0, 23.9), (0.4, 23.9), (0.4, 6.4))]) - box(28.2, 40.0, 240.0, 247.45, 0.0, 30.0) - union([ringed(q, [(0.7, -0.9), (0.0, 0.05), (0.0, 1.0)], lambda u, v, h: (u, F_SOLE + h, v)) for q in ([(2.6, 8.4), (13.6, 8.4), (13.6, 21.8), (2.6, 21.8)], [(15.6, 8.4), (25.4, 8.4), (28.8, 13.4), (28.8, 21.8), (15.6, 21.8)])]), BLACK))
    T += [(rbox(a, b, F_SOLE - 1.4, F_SOLE - 0.35, z, z + 1.5, 0.2), DARK) for z in (12.4, 16.6) for a, b in ((3.2, 13.0), (16.2, 28.2))]
    T.append((zy(xa_, xb_, [(3.5, 242.6), (3.5, 244.3), (zt, 244.3), (zt, tl)], 0.4, 3.4, 25.0), GREY_D))
    T += [(box(xa, xb, tl, 244.2, zt - 1.0, 26.6), GREY_D) for xa, xb in ((xa_, 2.6), (26.3, xb_))]                                                                  # rails either side: they fill the boot's flanks behind the toe
    T += [(union([on_slope(a, b, 3.4, zt, tl + 0.35, tm, 1.2, x0b=c_, x1b=d_), rhull([(x, y, z) for x in (c_ + 0.1, d_ - 0.1) for y, z in ((242.0, 3.6), (241.6, 5.0), (246.4, 3.1), (246.4, 5.0))], 0.3)]), ORANGE) for a, b, c_, d_ in ((1.4, 8.4, 3.6, 8.8), (20.6, 27.2, 19.8, 25.0))]
    T.append((on_slope(9.3, 19.5, 3.3, zt, tl + 0.35, tm, 0.6), BLACK))
    T = [(q ^ (box(-1.0, 60.0, tl - 0.1, 300.0, 0.0, zt) + box(-1.0, 60.0, ts - 0.1, 300.0, 0.0, 30.0) + box(-1.0, 2.6, tl, 300.0, 0.0, 30.0) + box(26.3, 60.0, tl, 300.0, 0.0, 30.0)), c) for q, c in T]
    T = [(q - box(27.9, 40.0, 240.0, 260.0, 0.0, 24.3), c) for q, c in T]                         # (the boot's side reaches down beside it)
    T = lifted(T, 15.0, 3.0)
    x0, x1, ya, yb, za, z1 = TOE_TONGUE
    T.append((rbox(x0, x1, ya, yb, 13.0, z1, 0.5) + box(x0, x1, yb - 0.5, ts + 0.4, 13.0, 20.0), BLACK)); T.append((M.sphere(0.55, 16).translate([x1 - 0.15, (ya + yb) / 2, z1 - 3.0]), GREY_D))
    pocket = box(x0 - SC, x1 + SC, ya - SC, yb + SC, 0.0, z1 + SC) + box(x0 - SC, x1 + SC, yb, 246.4, 0.0, 24.2) + box(x0 - SC, x1 + SC, ya, 260.0, 0.0, 20.0 + SC) + union([M.sphere(0.95, 20).translate([x1 + SC, (ya + yb) / 2, z]) for z in (z1 - 3.0, z1 - 3.0 - TOE_SLIDE)])
    rails = union([box(xa - 0.4, xb + 0.3, y0_, 244.6, 0.0, 27.0) for xa, xb, y0_ in ((xa_, 2.6, tl - 0.3), (xa_, 3.0, 242.0), (26.3, xb_ + 1.0, tl - 0.3))]) + box(-1.0, 32.0, ts - SC, 260.0, 0.0, 24.2)
    # ---- the heel: a block of its own at the back, the end of the truck's deck, on a thick neck that telescopes into the body
    x0, x1, ya, yb, za, z1 = HEEL_TONGUE; h0 = HEEL_Z + 0.2
    H.append((rhull([(x, y, z) for y in (top - 0.2, F_SOLE) for x, z in ((0.4, h0), (30.6, h0), (30.6, 53.4), (26.0, 56.2), (4.0, 56.2), (0.4, 54.0))], 0.5), GREY_D))
    wd = heel_wedge(SC); (wy, wz), (wy1, wz1) = wd[0], wd[1]                                     # the corner over the shin's cut-off end: on the robot it stands up behind the ankle
    side_ = ((2.0, 1.0), (3.0, 0.0), (27.6, 0.0), (28.6, 1.0)); we = top - 0.25
    H.append((rhull([(x, y, z) for x, e in side_ for y, z in ((wy + e * 0.4, 56.2 - e * 0.3), (wy + e * 0.4, wz + 0.1), (we, wz + 0.1 - (we - wy)), (we, 56.2 - e * 0.3))], 0.25) + rhull([(x, y, z) for x, e in side_ for y, z in ((we - 0.2, 53.0), (top + 1.6, 52.0), (top + 1.6, 56.2 - e * 0.3), (we - 0.2, 56.2 - e * 0.3))], 0.25), GREY_D))
    pl_ = lambda q, z0, z1, k, c: (ringed(q, [(0, z0), (0, z1 - k), (k, z1)], lambda u, v, h: (u, v, h)), c)
    H.append(pl_([(8.8, 228.4), (21.2, 228.4), (24.4, 233.0), (24.4, 243.4), (5.6, 243.4), (5.6, 233.0)], 55.4, DECK - 0.2, 0.8, GREY)); H.append((rhull([(x, y, z) for x, e in ((1.0, 1.2), (2.2, 0.0), (28.8, 0.0), (30.0, 1.2)) for y, z in ((F_SOLE - 6.4, 54.4), (F_SOLE - 6.4, 56.4), (F_SOLE - 4.6, 58.6 - e), (F_SOLE, 58.6 - e), (F_SOLE, 54.4))], 0.3), GREY_L))      # a raised lip across the end of the deck: the heel's rear edge on the ground
    H += [(rbox(9.0, 21.0, y, y + 1.2, 56.2, DECK + 0.1, 0.15), DARK) for y in (234.6, 237.4, 240.2)]
    core = (5.8, 23.4, 233.8, 241.2, 39.7, 52.0); H.append((rbox(*core, 0.4), DARK)); H.append((rbox(x0, x1, ya - 0.65, yb, za, z1, 0.4), DARK)); H.append((M.sphere(0.55, 16).translate([(x0 + x1) / 2, yb - 0.15, za + 3.0]), GREY_D))
    pinr = cyl((ANK_B[0], ANK_B[1], 40.0), 'z', 1.5 + SC, 30.0, 24); H = [(q - pinr if i > 6 else q, c) for i, (q, c) in enumerate(H)]
    hp = box(x0 - SC, x1 + SC, ya - SC - 0.65, yb + SC, za - SC, 60.0) + union([M.sphere(0.95, 20).translate([(x0 + x1) / 2, yb + SC, z]) for z in (za + 3.0, za + 3.0 + HEEL_SLIDE)])
    # a hood over the back of the boot: closed sides and top, flush with it in the truck; when the heel slides out it bridges the gap
    sec = lambda d, za_, zb_, yb_=-0.5: hull([(x, y, z) for z in (za_, zb_) for x, y in ((xa_ + 2.4 + d * 0.4, top + d), (xb_ - 2.4 - d * 0.4, top + d), (xa_ + d, top + 4.0 + d * 0.2), (xb_ - d, top + 4.0 + d * 0.2), (xa_ + d, sole + yb_), (xb_ - d, sole + yb_))])
    neck_ = sec(1.9, HOOD_Z - 0.4, zb, 1.0) + box(-1.0, 40.0, 200.0, top + 3.0, HOOD_Z - 0.4, HOOD_Z + 0.7); flk = lambda z0, z1, c=0.0: box(-1.0, 3.4 + c, top + 3.3 - c, 260.0, z0, z1) + box(26.2 - c, 40.0, top + 3.3 - c, 260.0, z0, z1)      # its flanks reach a little further forward, so that they still lap over the boot when it is out
    hroom = (box(-1.0, 40.0, 200.0, sole - 0.2, HOOD_Z - 0.3, zb + 1.0) - neck_) + ((flk(HOOD_Z - 1.6, HOOD_Z, 0.3) ^ box(-1.0, 40.0, 200.0, sole - 0.2, 0.0, 60.0)) - sec(1.9, HOOD_Z - 1.7, zb, 1.0))
    H.append((((sec(0.0, HOOD_Z - 1.3, HEEL_Z + 0.8) ^ (box(-9.0, 60.0, 200.0, 260.0, HOOD_Z, 90.0) + flk(HOOD_Z - 1.4, HOOD_Z + 0.1)))) - hull([(x, y, z) for z in (HOOD_Z - 2.0, HEEL_Z + 0.3) for x, y in ((xa_ + 2.4 + 0.64, top + 1.6), (xb_ - 2.4 - 0.64, top + 1.6), (xa_ + 1.6, top + 4.32), (xb_ - 1.6, top + 4.32), (xa_ + 1.6, 260.0), (xb_ - 1.6, 260.0))]) - box(-1.0, 40.0, 200.0, top + 3.3, HOOD_Z - 1.0, HOOD_Z + 1.0), GREY_D))
    hp = hp + box(core[0] - SC, core[1] + SC, core[2] - SC, core[3] + SC, core[4] - SC, 60.0)
    # ---- the outer side: tail corner and mud flap; it folds up round CH_AX and stands beside the boot
    hx, hy = CH_AX; X = CH_X; a, b = CH_Z; o = [(31.7, 43.1), (X, 43.1), (X, 18.0), (37.0, 4.6), (31.8, 4.6)]
    dx, dz_ = 38.2, 35.6; disc = lambda r0, r1, y0, y1, n=48: cyl((dx, (y0 + y1) / 2, dz_), 'y', r1, y1 - y0, n) - (cyl((dx, (y0 + y1) / 2, dz_), 'y', r0, 9.0, n) if r0 else M())
    C.append((hull([(x, y, z) for x, z in o for y in (244.5, F_SOLE - 0.7)] + [(x + (0.7 if x < 33 else -0.7), F_SOLE, z + (0.7 if z < 6 else -0.7 if z > 43 else 0.3)) for x, z in o]) - disc(0, 5.4, F_SOLE - 1.3, F_SOLE + 1.0) - union([slot((32.0, F_SOLE, 28.0), (46.4, F_SOLE, 28.0), (0, 1, 0), 0.55, 0.6)]), GREY_D))
    C.append((disc(0, 5.3, F_SOLE - 1.8, F_SOLE - 1.2), BLACK)); C.append((disc(3.1, 4.7, F_SOLE - 1.6, F_SOLE - 0.1), GREY_L)); C.append((disc(0, 2.5, F_SOLE - 1.6, F_SOLE - 0.5, 6), GREY))      # the round cover of the ankle's joint, on the outside of the boot
    C.append((rhull([(x, y, z) for y, e in ((F_SOLE - 0.4, 0.0), (F_SOLE + 0.0, 0.5)) for x, z in ((33.0 + e, 27.3 - e), (33.0 + e, 9.0 + e), (36.6, 9.0 + e), (43.8 - e, 19.4), (43.8 - e, 27.3 - e))], 0.15), DARK))
    C.append((rhull([(x, y, z) for x, y, z in ((28.8, 246.4, 5.6), (28.8, F_SOLE - 0.5, 5.6), (29.4, F_SOLE, 6.2), (32.2, F_SOLE, 6.2), (32.2, 246.0, 5.6), (28.8, 246.4, 24.0), (28.8, F_SOLE - 0.5, 24.0), (29.4, F_SOLE, 24.0), (32.2, F_SOLE, 24.0), (32.2, 246.0, 24.0))], 0.15), DARK))      # turned up, its lower edge reaches the ground
    seg = [(a, a + 4.4), (a + 4.8, b - 4.8), (b - 4.4, b)]
    F += [(cyl((hx, hy, (za_ + zb_) / 2), 'z', 2.3, zb_ - za_, 40) + box(28.0, hx, hy, hy + 2.0, za_, zb_), DARK) for za_, zb_ in (seg[0], seg[2])]
    F.append((cyl((hx, hy, (a + b) / 2), 'z', 1.0, b - a, 24), SILVER))
    za_, zb_ = seg[1]
    kn = (cyl((hx, hy, (za_ + zb_) / 2), 'z', 2.3, zb_ - za_, 40) + box(hx, hx + 2.6, hy - 1.0, hy + 1.0, za_, zb_)) - cyl((hx, hy, (za_ + zb_) / 2), 'z', 1.0 + 0.35, 30.0, 24); C.append((kn, DARK))
    room = cyl((hx, hy, (za_ + zb_) / 2), 'z', 2.65, zb_ - za_ + 0.7, 40)                       # room for its knuckle in the body, and for the body's knuckles in it
    croom = union([cyl((hx, hy, (p + q) / 2), 'z', 2.65, q - p + 0.7, 40) + box(30.0, 33.0, 244.0, 246.0, p - 0.35, q + 0.35) for p, q in (seg[0], seg[2])]) + cyl((hx, hy, (a + b) / 2), 'z', 1.35, b - a + 0.8, 24)
    n = len(C) - 1; C = [(q - croom if i != n else q, c) for i, (q, c) in enumerate(C)]
    nf = len(F) - 3; F = [(q - room, c) if i < nf else (q, c) for i, (q, c) in enumerate(F)]
    mg = lambda y, z: cyl((0.3 + MAG_D / 2 - 0.5, y, z), 'x', MAG_R, MAG_D + 1.0, 48); mp_ = ((238.6, 31.0),)
    F = [((q - hp - pocket - rails - mg(*mp_[0]) - hroom) if i < nf else q, c) for i, (q, c) in enumerate(F)]
    nk = box(-1.0, 40.0, 200.0, sole - 0.2, HOOD_Z - 0.3, zb + 1.0); F = [(q - nk if i < nf else q, c) for i, (q, c) in enumerate(F)] + [(union([q for q, _ in F[:nf]]) ^ nk, DARK)]      # what the hood slides on is dark
    F.append((cyl((0.4 + MAG_D / 2, *mp_[0]), 'x', 3.0, MAG_D - 0.2, 48), GREY_D))                       # the leg halves' magnet, painted
    return keep(F), keep(T), keep(H), keep(C)

def tongue_plate():
    """The grey tongue over the instep, on the ankle block's front: in the truck it lies in the notch of the shin's lower plate."""
    P = [(rhull([(x, y, z) for x, y, z in ((8.0, 222.8, 17.8), (22.0, 222.8, 17.8), (8.6, 223.6, 13.6), (21.4, 223.6, 13.6), (8.0, 228.6, 16.2), (22.0, 228.6, 16.2), (8.2, 228.0, 11.8), (21.8, 228.0, 11.8))], 0.5), GREY_L),
         (rhull([(x, y, z) for x, y, z in ((8.2, 227.4, 16.0), (21.8, 227.4, 16.0), (8.2, 227.4, 12.6), (21.8, 227.4, 12.6), (8.8, 232.2, 8.6), (21.2, 232.2, 8.6), (8.8, 233.2, 10.6), (21.2, 233.2, 10.6))], 0.5), GREY)]
    P[0] = (P[0][0] + box(9.6, 20.4, 224.6, 231.0, 16.8, 18.8), GREY_L)
    P.append((rhull([(x, y, z) for x in (10.6, 19.4) for y, z in ((223.6, 14.6), (223.6, 13.0), (227.0, 11.2), (227.0, 13.6))], 0.25), GREY))
    return P

def tongue_room(c=SC):
    """The room for it in the shin and in the foot (which rolls +-15 degrees round it)."""
    q = hull([(x, y, z) for x, y, z in ((8.6 - c, 221.6, 19.0), (21.4 + c, 221.6, 19.0), (8.6 - c, 221.6, 13.0), (21.4 + c, 221.6, 13.0), (8.2 - c, 234.0, 19.0), (21.8 + c, 234.0, 19.0), (8.2 - c, 234.0, 5.0), (21.8 + c, 234.0, 5.0))])
    return q

def ankle_tongue():
    """Side A ankle tongue: slides ANKLE_SLIDE mm down out of the shin's pocket (detent bump on top). Its lower end is a
    fork: two prongs carry the silver toe-up/down pin (along X) through the ankle block; face detents (a bump on each
    prong's inner face, dimples on the block's sides) click at -15, 0 and +15 deg."""
    x0, x1, ya, yb, z0, z1 = ANKLE_TONGUE
    Ay, Az = ANK_A
    blk = box(9.0, 21.0, 224.0, 248.0, 16.4, 32.0)                                             # fork: the notch between the prongs is just the room the block turns in, so no light shows over it
    t = rbox(x0, x1, ya, yb, z0, z1, 0.6) - union([rot_about(blk, (0.0, Ay, Az), 'x', a) for a in range(-16, 17, 2)])
    prongs = [union([box(xa, xb, 228.0, Ay + 1.0, z0, z1), cyl(((xa + xb) / 2, Ay, Az), 'x', 3.3, xb - xa, 40)]) for xa, xb in ((x0, 9.0), (21.0, x1))]
    t = union([t] + prongs)
    tp = union([q for q, _ in tongue_plate()]); tp = hull([v for v in np.asarray(tp.to_mesh().vert_properties)[:, :3]]); tp = tp ^ box(0.0, 30.0, 220.0, 227.0, 10.0, 22.5)
    tp = tp.translate([-15.0, 0.0, 0.0]).scale([1.05, 1.0, 1.0]).translate([15.0, 0.0, 0.0]); t = t - union([rot_about(tp.translate([0.0, dy_, dz_]), (0.0, Ay, Az), 'x', -a) for a in np.arange(-16.5, 16.6, 1.5) for dy_, dz_ in ((0.0, 0.0), (-0.4, 0.0), (-0.4, 0.35))])       # room for the instep's tongue when the toe points up
    sl = box(x0 - 1.0, x0 + 0.6, 205.0, 231.0, 0.0, 60.0) + box(x1 - 0.6, x1 + 1.0, 205.0, 231.0, 0.0, 60.0); dc = lambda r: cyl((15.0, *ANK_DISC), 'x', r, 40.0, 72)      # a round joint cover on either side of the ankle: the faces round it are cut back 0.6 mm
    t = t - (sl - dc(6.0)) - (sl ^ (dc(4.4) - dc(3.7))); ring = t ^ sl ^ dc(6.0) ^ (dc(6.0) - dc(4.0)); hub_ = t ^ sl ^ dc(4.0); t = t - ring - hub_
    P = [(t, DARK), (cyl((15.0, Ay, Az), 'x', 1.5, 17.0, 24), SILVER), (ring, GREY), (hub_, BLACK)] + ankle_steps() + [
         (M.sphere(0.55, 16).translate([15.0, ya + 4.0, z1 - 0.15]), GREY_D)]                     # slide detent bump
    for x in (8.85, 21.15):                                                                     # toe up/down detent bumps
        P.append((M.sphere(0.55, 16).translate([x, Ay, Az - FACE_DET['ank_x']]), GREY_D))
    return P

def ankle_block_solid(grow=0.0):
    """The ankle block's outline (grown by `grow` for the foot's cavity)."""
    g = grow; Bx, By = ANK_B
    return union([box(9.3 - g, 20.7 + g, 224.3 - g, 237.8 + g, 18.3 - g, 31.7 + g),
                  box(9.3 - g, 20.7 + g, 230.4 - g, 237.8 + g, 18.3 - g, 38.0 + g),
                  box(4.3 - g, 25.7 + g, 235.4 - g, 237.8 + g, 22.0 - g, 38.0 + g),
                  cyl((Bx, By, 28.15), 'z', 2.9 + g, 19.7 + 2 * g, 48)])

def ankle_block():
    """Side A ankle block (a gimbal): turns on the tongue's X pin (toe up / down, +-15 deg) and carries the foot on a Z pin
    (roll, +-ROLL deg). Face detents for the roll: bumps on its wing's back face, dimples in the foot's cavity wall."""
    Ay, Az = ANK_A; Bx, By = ANK_B
    b = union([rbox(9.3, 20.7, 224.3, 237.8, 18.3, 31.7, 0.5), rbox(9.3, 20.7, 230.4, 237.8, 18.3, 38.0, 0.5),
               rbox(4.3, 25.7, 235.4, 237.8, 22.0, 38.0, 0.5), cyl((Bx, By, 28.15), 'z', 2.9, 19.7, 48)])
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
    over toe up/down +-15 deg and roll +-ROLL deg."""
    Ay, Az = ANK_A; Bx, By = ANK_B
    x0, x1, ya, yb, z0, z1 = ANKLE_TONGUE
    g = SC
    prong = union([box(xa - g, xb + g, 221.0, Ay + 1.0 + g, z0 - g, z1 + g) for xa, xb in ((x0, 9.0), (21.0, x1))] +
                  [cyl((15.0, Ay, Az), 'x', 3.3 + g, x1 - x0 + 2 * g, 40)])
    sweep_x = union([rot_about(prong, (0, Ay, Az), 'x', a) for a in range(-15, 16, 3)])
    inner = union([sweep_x, ankle_block_solid(g)])
    return union([rot_about(inner, (Bx, By, 0), 'z', b) for b in range(-ROLL - 1, ROLL + 2, 3)])

def foot_joint_parts():
    """Fused to the foot: the roll pin (along Z, through the ankle block) and the roll detent dimples (returned as a cutter)."""
    Bx, By = ANK_B
    d = FACE_DET['ank_z']
    dims = dimple_ring([(Bx + sx * d * np.cos(np.radians(b)), By - sx * d * np.sin(np.radians(b)), 38.3) for sx in (-1, 1) for b in (-ROLL, 0, ROLL)], 0.8)
    return [(cyl((Bx, By, 27.7), 'z', 1.5, 25.4, 24), SILVER)], dims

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

FIN_S, FIN_U = 9.0, (0.5, 0.8660254)          # the helmet's fins slide this far up and back (depth, height), once the head stands
FIN_RIB = ((5.0, 5.4), (7.5, 9.73))           # the fin's rib in the truck: the two ends of its middle line (depth, height)
EAR = (11.4, 9.3)                             # the ear disc's centre (depth, height)

def fin_line(a, b, w, x0, x1, t0=0.0, t1=0.0):
    """A bar along the fins' slide direction, in the head's frame: from a to b (depth, height), t0 and t1 longer, w to either side, x0 to x1."""
    u = np.array(FIN_U); n = np.array([u[1], -u[0]]); a, b = np.array(a) - u * t0, np.array(b) + u * t1
    return hull([(x, *(p + n * k)) for x in (x0, x1) for p in (a, b) for k in (w, -w)])

def fin_slot(c=0.28):
    """The closed groove in the helmet's side the fin's rib runs in: a narrow mouth, wider behind."""
    a, b = FIN_RIB; e = c
    return fin_line(a, b, 0.75 + c, 7.0, 12.0, e, FIN_S + e) + fin_line(a, b, 1.45 + c, 6.5 - c, 7.5 + c, e, FIN_S + e) + union([M.sphere(0.6, 16).translate([6.5 - c, *(np.array(a) + np.array(FIN_U) * (1.2 + k))]) for k in (0.0, FIN_S)])

def fin():
    """Side A fin of the helmet, where it lies in the truck: a tall thin blade, thick along a ridge, behind the ear disc. It slides 9 mm up and back on a rib."""
    dn = lambda d, z: (d - FIN_S * FIN_U[0], z - FIN_S * FIN_U[1])                                    # drawn where it stands on the robot
    P = []; rim = [(6.9, 9.6), (6.3, 11.8), (7.9, 16.5), (10.6, 22.4), (15.9, 32.4), (16.9, 32.6), (17.2, 31.6), (17.3, 24.6), (15.7, 20.2), (12.6, 16.2), (9.2, 10.2), (8.3, 9.0)]; mid = [(8.0, 10.6), (10.0, 15.6), (13.4, 22.4), (16.4, 31.6)]
    xi = lambda z: 8.85 + max(z - 21.6, 0.0) * 0.215; xo = lambda z: 10.65 + max(z - 21.6, 0.0) * 0.19                                 # it leans outwards above the ear
    lo = [p for p in rim if p[1] < 21.0]; hi = [p for p in rim if p[1] > 19.0]
    def blade(R_, M_):
        return hull([(x, *dn(d, z)) for d, z in R_ for x in (xi(z) + 0.1, xi(z) + 0.65)] + [(xo(z), *dn(d, z)) for d, z in M_] + [(xi(z), *dn(d, z)) for d, z in M_])
    cut_ = [(10.4, 21.7), (16.1, 21.2)]
    q = rnd(blade(lo + cut_, mid[:2] + [(13.0, 21.4)]) + blade(hi + cut_, mid[2:] + [(13.0, 21.4)]), 0.12)
    P.append((q, GREEN))
    P.append((rnd(hull([(x, *dn(d, z)) for d, z in ((7.6, 10.8), (7.3, 12.0), (8.7, 15.6), (9.3, 15.9), (9.6, 14.4), (8.5, 11.2)) for x in (10.0, 10.72)]), 0.12), GREY_D))              # a dark inlay at its root
    a, b = FIN_RIB; P.append((fin_line(a, b, 0.75, 7.0, 9.1), GREY)); P.append((fin_line(a, b, 1.45, 6.5, 7.5), GREY)); P.append((M.sphere(0.45, 16).translate([6.54, *(np.array(a) + np.array(FIN_U) * 1.2)]), GREY))
    return P

def head_shape():
    """The robot's head (robot sheet: helmet), standing up, face to -Y, chin at Z = 0. It is built in depth: seen from above the face is a prow, its middle 4 mm ahead of its cheeks.
    A tall faceted green helmet; a raised crest with an amber lamp that rises from the point of the brow over the crown; a brow in a wide V over slanted pale blue eyes; a keeled light grey
    face plate with a mouth vent; dark cheek guards; orange ear discs on short hubs, with the fins' blades behind them; a light grey bar down the back."""
    P = []; SW = 0.56
    prow = lambda x, d=0.0: d + SW * max(abs(x) - 0.9, 0.0)                                          # the face's surface: Y at X, d deeper
    def both(pts): return [(sx * x, y, z) for sx in (1, -1) for x, y, z in pts]
    face = lambda pts, back, rr=0.15: rnd(hull([(x, prow(x, d), z) for x, d, z in pts] + [(x, prow(x, d) + back, z) for x, d, z in pts]), rr)
    def ring(z, w, yf, yb, cf=2.4, cb=3.0): return both([(w * 0.5, yf, z), (w, yf + cf, z), (w, yb - cb, z), (w * 0.52, yb, z)])
    # the shell: five octagon rings, a flared lower edge behind
    crown = rnd(hull(ring(23.6, 3.7, 6.4, 10.8, 1.4, 1.6) + ring(21.8, 5.9, 4.6, 12.1, 1.9, 2.4) + ring(18.6, 7.6, 3.3, 14.2) + ring(14.6, 8.3, 2.8, 16.0) + ring(9.4, 8.3, 4.2, 16.3)), 0.4)
    jaw = rnd(hull(ring(11.0, 8.2, 4.8, 15.9) + ring(5.6, 8.0, 4.4, 15.6) + ring(3.0, 7.4, 4.4, 15.0) + ring(1.4, 5.2, 4.2, 12.6, 1.6, 2.0)), 0.4)
    face_cut = union([hull([(sx * x, y, z) for x, z in ((0.0, 15.0), (7.3, 15.0), (7.8, 10.5), (6.4, 3.0), (2.9, -1.0), (0.0, -1.0)) for y in (-6.0, prow(x, 1.7))]) for sx in (1, -1)])
    cuts = [slot((sx * 3.7, 3.4, 20.6), (sx * 4.9, 14.6, 18.0), (sx * 0.8, 0.0, 0.6), 0.45, 0.9, 2.0) for sx in (1, -1)] + [slot((sx * 8.3, 6.0, 18.2), (sx * 8.3, 15.4, 15.2), (sx, 0.0, 0.2), 0.45, 0.8, 2.0) for sx in (1, -1)]        # panel lines
    P.append((grooves((crown + jaw) - face_cut, cuts), GREEN))
    P.append((union([hull([(sx * x, y, z) for x, z in ((0.0, 15.1), (7.1, 15.1), (7.6, 10.5), (6.2, 3.0), (2.8, 0.4), (0.0, 0.4)) for y in (prow(x, 1.35), 6.5)]) for sx in (1, -1)]), BLACK))                  # the dark behind the face
    # the face plate: a keel down the middle, one facet to each cheek, cut back below the eyes
    P.append((rnd(hull(both([(0.9, 0.5, 8.7), (5.3, prow(5.3, 0.35), 8.7), (5.0, prow(5.0, 0.1), 6.2), (2.5, 0.7, 1.6), (1.3, 0.15, 5.6)]) + both([(0.9, 3.6, 8.7), (5.3, 4.6, 8.7), (5.0, 4.6, 6.2), (2.5, 3.6, 1.6)])), 0.2), GREY_L))
    P.append((rnd(hull(both([(1.7, 0.02, 3.9), (1.9, 0.12, 2.4), (1.2, 0.05, 0.1), (1.7, 3.0, 4.1), (1.9, 3.0, 2.4), (1.2, 3.0, 0.0)])), 0.15), GREY_D))                                        # the mouth vent
    P += [(rbox(-1.05, 1.05, -0.0, 1.0, z, z + 0.55, 0.1), GREY) for z in (1.0, 2.0, 3.0)]
    # the crest: it climbs back from the brow over the crown
    line = [(0.55, 12.4), (1.3, 17.0), (2.7, 21.8), (4.9, 23.9), (7.6, 25.1), (9.9, 25.1), (10.9, 22.6), (13.8, 18.4)]
    P.append((rnd(hull(both([(2.5, y + 0.55, z) for y, z in line] + [(1.9, y, z) for y, z in line] + [(2.5, 8.0, 12.4), (2.5, 13.4, 16.0)])), 0.2), GREEN))
    f_ = lambda z, d=0.0: d + float(np.interp(z, [p[1] for p in line[:4]], [p[0] for p in line[:4]]))                                                       # its front face
    strip = lambda pts, d, t: hull([(sx * x, f_(z, d) + k, z) for sx in (1, -1) for x, z in pts for k in (0.0, t)])
    P.append((strip([(1.6, 12.6), (1.6, 17.0)], -0.06, 1.0) + strip([(1.6, 17.0), (1.6, 21.7)], -0.06, 1.0), BLACK))
    P.append((rnd(strip([(1.2, 17.3), (1.2, 21.3)], -0.42, 1.4), 0.12), AMB)); P.append((rnd(strip([(1.15, 14.6), (1.15, 16.7), (0.15, 12.7)], -0.38, 1.2), 0.1), GREY_L))
    P.append((rnd(hull(both([(1.5, 6.4, 25.0), (1.5, 9.8, 25.0), (1.2, 6.9, 25.45), (1.2, 9.4, 25.45), (1.5, 6.4, 24.0), (1.5, 9.8, 24.0)])), 0.12), GREY_D))                            # a dark ridge plate on its top
    Q = []
    # the brow: one half of a wide V, two facets, its lower edge 1 mm over the eye
    Q.append((rnd(hull([(x, prow(x, d), z) for x, d, z in ((-0.1, 0.02, 8.9), (3.6, -0.55, 11.4), (7.2, -0.7, 13.0), (7.6, -0.35, 14.1), (3.4, -0.3, 13.0), (-0.1, 0.1, 11.2))] + [(x, prow(x, 2.3), z) for x, z in ((-0.1, 9.0), (3.6, 11.5), (7.2, 13.1), (7.6, 14.2), (3.4, 13.1), (-0.1, 11.4))]), 0.12), GREEN))
    Q.append((rnd(hull([(x, prow(x, d), z) for x, d, z in ((1.4, 0.35, 12.1), (3.4, 0.0, 12.9), (7.5, 0.0, 14.1), (7.3, 0.7, 16.6), (3.6, 0.9, 16.4), (1.7, 0.75, 14.8))] + [(x, 6.6, z) for x, z in ((1.4, 12.1), (7.5, 14.1), (7.3, 16.6), (1.7, 15.0))]), 0.2), GREEN_D))                             # the forehead over it
    Q.append((face([(1.5, 0.75, 8.9), (4.6, 0.45, 9.3), (6.5, 0.25, 11.0), (6.4, 0.25, 11.9), (3.8, 0.35, 11.0), (1.5, 0.7, 9.8)], 1.6, 0.1), EYE))
    # cheek guard: its front edge frames the face, its side runs back to the ear
    Q.append((rnd(hull([(6.7, prow(6.7, -0.5), 12.2), (7.0, prow(7.0, -0.7), 7.6), (6.0, prow(6.0, -0.55), 3.2), (8.0, 4.4, 13.4), (8.45, 5.0, 12.2), (8.45, 4.8, 6.6), (7.2, 4.6, 2.6), (8.45, 8.4, 12.0), (8.4, 8.6, 6.0), (7.2, 8.2, 2.8), (6.4, 6.0, 12.0), (6.0, 6.0, 3.2)]), 0.2), GREY_D))
    Q.append((rnd(hull([(6.0, prow(6.0, -0.55), 3.4), (5.5, prow(5.5, -0.45), 5.0), (2.7, 0.75, 1.2), (3.0, 1.1, 0.2), (6.9, 5.0, 2.8), (6.8, 7.8, 2.6), (3.6, 5.6, 0.3), (2.6, 4.0, 1.6), (5.4, 6.0, 4.4)]), 0.2), GREY_D))       # jaw
    Q.append((face([(5.6, 0.02, 7.6), (6.5, -0.32, 9.0), (6.0, -0.4, 5.6), (4.6, 0.0, 3.5), (4.3, 0.3, 4.4)], 1.5, 0.12), GREY))                                                         # a lighter facet on its edge
    Q.append((rnd(hull([(7.4, 3.0, 12.9), (8.3, 3.8, 12.7), (8.75, 5.0, 14.2), (8.65, 5.2, 16.9), (7.8, 4.4, 17.6), (7.2, 3.4, 16.4), (7.0, 6.4, 13.0), (8.5, 6.6, 13.6), (8.4, 6.6, 17.0), (7.0, 6.6, 17.2)]), 0.2), AMB))              # the amber marker at the temple
    pts = lambda q: np.asarray(q.to_mesh().vert_properties)[:, :3]; swept = lambda c: union([M.batch_hull([q.translate([0.0, k * FIN_S * FIN_U[0], k * FIN_S * FIN_U[1]]) for k in (0, 1)]) for q, _ in fin()[:1] for q in [M.hull_points(np.vstack([pts(q) + d for d in np.array([(a, b, e) for a in (-c, c) for b in (-c, c) for e in (-c, c)])]))]])
    Q.append((M.batch_hull([fin_line(*FIN_RIB, 3.4, 5.6, 6.6, 1.8, FIN_S + 1.8), fin_line(*FIN_RIB, 2.1, 6.0, 8.55, 1.0, FIN_S + 1.0)]) ^ box(0.0, 9.0, 3.4, 17.0, 3.0, 30.0), DARK))                                                                          # the pad with the fin's groove
    # the ear: an orange disc on a short dark hub, clear of the fin behind it
    ey, ez = EAR
    Q.append((cyl((9.4, ey, ez), 'x', 1.6, 3.8, 48), DARK)); Q.append((revolve_x([(0.0, 11.02), (4.0, 11.02), (4.4, 11.4), (4.4, 12.1), (3.7, 12.95), (2.9, 12.95), (2.9, 12.3), (0.0, 12.3)], (0.0, ey, ez), 64), ORANGE))
    Q.append((cyl((12.3, ey, ez), 'x', 2.95, 0.5, 48), BLACK)); Q.append((rnd(cyl((12.4, ey, ez), 'x', 2.0, 1.1, 40), 0.25), ORANGE))
    Q.append((rnd(hull([(x, ey + rr * np.cos(t), ez + rr * np.sin(t)) for x, rr in ((7.0, 4.3), (9.6, 4.3), (11.1, 3.7)) for t in np.linspace(0, 2 * np.pi, 9)[:-1] + np.pi / 8]), 0.2) - swept(0.4), DARK))      # the dark cup the disc sits in, open where the fin runs
    P += both_sides(Q)
    # behind: a light grey bar in a raised frame, a neck guard with angled corners, a dark ribbed nape
    P.append((rnd(hull(both([(3.0, 13.6, 18.8), (2.6, 12.0, 21.4), (3.9, 16.6, 14.0), (3.7, 16.75, 9.0), (3.9, 13.0, 9.0), (3.0, 11.0, 20.0)])), 0.3), GREEN))
    P.append((rnd(hull(both([(1.7, 17.2, 9.8), (1.7, 17.2, 13.8), (1.6, 14.75, 18.6), (1.6, 13.8, 19.6), (1.7, 13.0, 18.6), (1.7, 13.0, 9.8)])), 0.2), GREY_L))
    P.append((rnd(hull(both([(8.3, 12.6, 2.7), (7.9, 13.2, 8.6), (5.2, 17.2, 2.7), (4.8, 17.0, 9.0), (8.2, 9.6, 2.9), (7.6, 10.0, 8.0)])), 0.25), GREEN))
    P.append((rnd(hull(both([(4.9, 15.9, 4.6), (4.2, 14.2, 1.4), (4.9, 11.0, 4.6), (4.2, 10.0, 1.4)])), 0.3), DARK))
    P += [(rbox(-3.3, 3.3, 12.0, 17.45, z, z + 0.7, 0.2), GREY_D) for z in (4.2, 5.7, 7.2)]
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
HEAD_UP = 4.0                                # the head is pulled this far up on its post on the robot
POST_R, FLANGE_R, HEAD_CLICKS = 2.6, 4.4, 30       # neck post, its captive flange inside the head, one click of the head (deg)

def hatch_bay(hd):
    """Cut from the roof hatch: 0.35 mm room over the stored head, and the round bay its ear discs turn in when the robot looks round (the open hatch stands behind the head)."""
    h = union([q for q, _ in hd]); near = union([h.translate([a, b, e]) for a in (-0.3, 0.3) for b in (-0.3, 0.0, 0.3) for e in (0.0, 0.35)])
    disc = head_stored([(cyl((0.0, HEAD_AX, 19.6), 'z', 15.4, 30.0, 128), DARK)])[0][0]; T = np.linalg.inv(kin.about((0.0, *HATCH0), (1, 0, 0), -180.0)) @ kin.about((0.0, *NECK0), (1, 0, 0), -90.0)
    return near + disc.transform(T[:3].tolist())

def fin_room(fn, c=0.35):
    """A pocket in the roof hatch's underside for the tip of a stored fin."""
    v = np.asarray(union([q for q, _ in fn]).to_mesh().vert_properties)[:, :3]; v = v[(v[:, 2] > 80.0)]
    return M.hull_points(np.vstack([v + d for d in np.array([(a, b, e) for a in (-c, c) for b in (-c, c) for e in (-3.0, c)])])) if len(v) else M()

def neck_post(c=0.0, up=0.0):
    """The post the head turns on, from the collar into the head: a coned flange holds the head on. With c and up: its bore in the head, long enough for the head to be pulled up on it."""
    prof = [(0.0, -2.8 - 4 * c - up), (POST_R + c, -2.8 - 4 * c - up), (POST_R + c, 7.0 - 0.4 * c - up), (FLANGE_R + c, 8.8 - 0.4 * c - up), (FLANGE_R + c, 10.6 + c), (0.0, 10.6 + c)]
    return revolve_x(prof, (0, 0, 0), 64).rotate([0, -90, 0]).translate([0.0, HEAD_AX, 0.0])

def head():
    sl = fin_slot(); sl = sl + sl.mirror([1, 0, 0]); P = [(q - neck_post(0.3, HEAD_UP) - sl, c) for q, c in head_shape()]
    ring = lambda r, h, step: [(r * np.sin(np.radians(a)), HEAD_AX + r * np.cos(np.radians(a)), h) for a in np.arange(0, 360, step)]
    dim = dimple_ring(ring(3.55, 10.9, HEAD_CLICKS)) + dimple_ring(ring(3.71, 7.69 - HEAD_UP, HEAD_CLICKS), 0.7)                      # the clicks of its turn: over the flange in the truck, under it on the robot
    snap = union([M.sphere(0.5, 16).translate(list(q)) for q in ring(4.78, 7.2, 90)])                                                   # the flange snaps past these when the head is pulled up
    return head_stored(keep([(q - dim, c) for q, c in P] + [(snap, DARK)]))

def collar():
    """The collar under the head, stored upright behind it: a plate with raised lapels, two arms to its hinge pins in the fairing,
    a stop tab and a click bump on each edge, a green gorget at the throat, and the post the head turns on."""
    ny, nz = NECK0; P = []
    plate = hull([(s * x, y, z) for s in (1, -1) for x, z in ((13.1, 72.0), (11.4, 70.0), (13.1, 84.0)) for y in (103.9, 105.5)] + [(s * x, 103.3, z) for s in (1, -1) for x, z in ((12.6, 72.4), (11.1, 70.6), (12.6, 84.0))])
    P.append((plate, DARK))
    P.append((rnd(hull([(s * x, y, z) for s in (1, -1) for x, y, z in ((5.6, 104.4, 70.35), (3.4, 104.4, 74.6), (5.0, 102.95, 70.9), (3.1, 102.95, 74.1))]), 0.25), GREY_D))          # gorget
    P.append((rnd(cyl((0.0, 102.7, HEAD_AT[1] + HEAD_AX), 'y', 4.3, 1.8, 56), 0.4), BLACK))                                                      # neck ring
    P += head_stored([(neck_post(), GREY)])
    bump = [M.sphere(0.55, 16).translate([s * 3.55, HEAD_AX, 10.45]) for s in (1, -1)] + [M.sphere(0.55, 16).translate([s * 3.42, HEAD_AX, 7.98]) for s in (1, -1)]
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
    well = xsweep(hd, ((0.0, 2.6), (2.6, 8.0), (8.0, 11.2), (11.2, 12.95)), 0.4) + xsweep(nk, ((0.0, 5.8), (5.8, 10.6), (10.6, PIT_X)), 0.4)
    well = well ^ box(-PIT_X, PIT_X, 0.0, 200.0, 0.0, 200.0)
    well = well + cyl((0.0, CHEST_Y, 70.3), 'z', 9.0, 1.8, 96)                                # opens the boss's socket below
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
    chest="upper cab: roof edges with the black bar of four amber lamps, the hinges of the two windshield halves. It turns 180 degrees with the nose hanging on it: its front carries the two chest halves. The louvred rack behind it, between the exhausts, is the robot's back: two orange frames with light grey bezels and dark louvres, and a light grey spine plate between them", spine='rear half of the raised middle of the hood, with the black vent field: a swing arm on a hinge at the foot of the windshield; it lowers the front half with the grille below the windows', chassis='torso base: the lift-and-turn post, and a wide web across the back of the cab that stands on a rib and two feet in the skirt', waist="skirt: a part of its own that joins the torso to the legs and carries the load between them. Dark waist block with the post's bore, the sockets for the torso's feet, both hip pins with their round covers, the bed of the back skirt, the light grey centre plate with its amber lamp in front, a second one behind, and dark stepped blocks beside the belly", fskirt_='front skirt: green flap whose upper half is a light grey facet, on a hinge hidden behind it; lifts with the thigh', ctip='green point of the centre plate with two orange bars: slides down out of it', shang_="side skirt hanger: dark plate that slides out on two captive flat bars and carries the side skirt's hinge near its top; hidden behind the skirt on the robot", sskirt_='side skirt: one long green slab beside the hip and the thigh, with a dark raised panel, a light grey strip and an amber marker; flares out', sblade_="side skirt's lower plate, slides down out of it",
    guard_="mudguard over both rear wheels with the truck's yellow corner cap: folds 72 degrees in beside the shin and stands off it at an angle as the flared calf armour on the robot",
    mirr_='side mirror on two arms: folds 90 degrees back against the side window, and stays there on the robot', slink_='shoulder link: hidden behind the front wheel; its shaft slides, turns and locks in the cab side', 
    sleeve_="lower section of the exhaust's heat shield: slides 20 mm up over the upper section, clear of the arm", fin_='long fin on the side of the helmet: lies low beside the head in the cab and slides 9 mm up and back on a rib', farm_='elbow guard and elbow: the orange panel behind the front wheel with its two points, the bodies of both silver tanks, a light grey collar behind the elbow, and the pin in the round dark elbow. In the truck it is the side under the door', fist_='fist in one piece, closed and empty: four fingers in a row and the thumb across them; slides 19 mm out of the end of the lower door',  cab="lower cab: cab floor and door bases; carries the shoulder shafts, the round boss the upper cab turns on, and under its floor the bar the waist latch closes over. Its front wall, under the hood in the truck, is the robot's lower back: dark stepped plates with a row of light grey vertebra plates down the middle", roof="roof hatch: the middle of the cab roof and fairing; opens 180 degrees back and lies behind the robot's head. Its front end, hidden against the light bar, is green: the robot's collar over the spine plate", neck='collar under the head: swings up out of the cab with it', head='the robot\'s head: stored face down in the cab under the roof hatch; turns on its post',
    hood='front half of the raised middle of the hood: carries the grille; folds flat against the rear half, out of sight behind the grille', grille="grille in one piece: a light grey frame with bevelled corners, seven broad slats and a small vent scoop in its cap. It narrows to the bottom: the robot's abs. The headlights slide on its back; its foot stands in a socket in the front of the skirt", door_='lower half of the cab door: turns 180 degrees under the elbow and is the inner half of the forearm, orange and light grey armour on all its hidden sides. The fist lies in it', lamp_='headlight block: light grey cap, a tall amber lamp and a narrow one below it in black, one solid piece. It slides 13 mm in behind the grille, so its two lamps stand close beside the abs', fender_='shoulder and upper arm in one: mudguard in one angular arch, the orange shoulder body hidden under the hood, a light grey eight-sided upper arm that narrows to the elbow, and the round dark elbow drum', crown_='top of the mudguard over the wheel: slides 17 mm in on two tongues, bares the wheel and closes the lower end of the orange shoulder; it carries the end of the hood\'s side piece beside the windshield', vent_='shoulder cap: stored in the empty engine bay; a swept orange housing with a raised plate, closed black louvres and a raised lip; slides 20 mm up out of the shoulder', shell_='silver face of the front tank: folds 180 degrees back on an upright hinge onto the rear tank; its hidden side is the light grey louvred armour plate on the outside of the forearm', wing_="shoulder plate: the hood's side piece with its long crease and small black intake, on a hidden post; lifts, turns 112 degrees outwards and drops back in, where a key locks it. It covers the whole front of the shoulder; its green trim band, hidden in the truck, runs along the lower edge of the shoulder", bump_='half of the front bumper: large bevelled corner, dark fog-lamp field, half of the number field and a tow hook; folds 180 degrees round, lies flat behind the shoulder and closes its back', fwh_='front wheel', warm_='wheel arm: a short link on two pins in the shoulder, hidden behind the front wheel; swings 90 degrees out to a click and carries the wheel to the outer upper side of the shoulder', wknk_='knuckle on two pins at the end of the wheel arm, with the axle the wheel turns on; keeps the wheel upright while the arm swings', fplate_='forearm plate: orange with a dark double line; lies in the underside of the door in the truck and slides 9 mm up over the hollow under the elbow', pipe_='exhaust pipe: plain polished pipe with a slanted top; sinks 18 mm into its heat shield on the robot', stack_='exhaust: upright perforated heat shield; slides up on the rail of its arm and stands beside the head', thigh_='thigh: curved silver shells round a dark ringed core, parted by long gaps; brass rams, hoses and a drum show between them; a round hip joint at the top and the toothed knee drum at the bottom; domed top on the abduction pin', rbody_="inner half of the green rear body = shin. In the truck its top is the flat dark deck with a long rail, between the rails a grey louvred plate, a ribbed channel and a square plate: the back of the robot's leg. Underneath, hidden in the truck, is the shin's front: a light grey V with a square panel, an amber lamp, silver ribs, a square lower plate and green facets on both sides", pod_='wheel pod: a plate with both rear wheels, the round housing of its pivot and the hinges of the mudguard; pulls out, turns 180 degrees and presses back in, so the wheels are at the back of the leg, outside the shin', rwh1_='first rear wheel', rwh2_='second rear wheel', tail_="half of the truck's rear face with a red tail lamp = the boot's body: dark grey, the instep with light grey blocks and an orange stripe; the rear face is its sole (on the ankle block)",
    pec_='half of the windshield, one solid block: a large dark window with a wiper in a thick orange frame with bevelled corners, a light grey brow plate with two bolts along its top (flat under the roof bar in the truck) and a dark chin. It swings 44 degrees on one slanted print-in-place hinge at the foot of the glass, so the raked window stands upright and its outer end goes 22 degrees back: one side of the V of the chest. Closed in the truck the two halves are flat', sarm_='exhaust arm: on a pin on the back of the upper cab, with the rail the heat shield slides on; swings 90 degrees in',
    bshelf_='back skirt bracket: lies in the truck\'s deck; swings 270 degrees up, back and down behind the hip. The arm on its back carries the back of the torso, its lower edge leans on the skirt', bskirt_='back skirt flap: green plate with a slanted amber lamp, hinged on the bracket; lifts when the thigh swings back', latch='waist latch: the light grey plate with the amber tongue on the skirt\'s back is a lever; pressed in, its hook holds the torso down on the skirt',
    hpawl_='hip pawl: spring finger in the skirt that clicks into the hip knuckle', hipj_='hip yoke: toothed hip knuckle, plate over the thigh, twist post', tcap_='twist carrier: turns under the hip plate, rocks on the thigh dome', kneeb_='knee block: the two drum caps on the knee pin and the yoke under them (lock key, pawl, rams); its tail slides in the shin', kpawl_='knee pawl: spring finger in the knee block', klock_='yellow knee lock key: push-push bar through the knee block, its tooth locks the knee at 0/30/60/90 deg', ankle_='ankle tongue with its fork and the light grey steps in front of it (slides out of the shin)', anklb_='ankle block with the grey tongue over the instep: gimbal between the ankle tongue and the foot', heel_="end of the truck's deck = the boot's heel block (slides back)", toe_="lower rear panel half = the boot's toe: two light grey blocks with black between them on a black sole, stored inside the foot (slides forward)", knee_='knee guard: two silver horns and a slot with a brass ram; slides up out of the slot behind the V and stands in front of the knee drum', cheek_="outer side of the boot: the truck's tail corner with the second red lamp and the mud flap, folds up on a hinge")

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
    m.side('fskirt_', 'waist', whole(soft(front_skirt()), 0.3), 'frame')
    m.side('shang_', 'waist', side_hanger(), 'frame')
    m.side('sskirt_', 'shang_', soft(side_skirt()), 'frame')
    m.side('sblade_', 'sskirt_', side_blade(), 'frame')
    m.add('ctip', 'waist', centre_tip(), 'frame')
    m.side('bshelf_', 'waist', back_shelf(), 'frame')
    m.side('bskirt_', 'bshelf_', back_flap(), 'frame')
    m.add('latch', 'waist', latch(), 'frame')

def stretch_x(q, xs, d):
    """Widen a solid by d: cut it at the plane x = xs, move the outer part out, and fill the gap with the cut's own section."""
    b = q.bounding_box()
    if b[3] <= xs: return q
    if b[0] >= xs: return q.translate([d, 0.0, 0.0])
    a, c = q.split_by_plane((-1.0, 0.0, 0.0), -xs)[0], q.split_by_plane((1.0, 0.0, 0.0), xs)[0]
    sec = q.transform([[0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [1.0, 0.0, 0.0, 0.0]]).slice(xs)
    parts_ = [a, c.translate([d, 0.0, 0.0])]
    if not sec.is_empty(): parts_.append(sec.extrude(d).translate([0.0, 0.0, xs]).transform([[0.0, 0.0, 1.0, 0.0], [1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]]))
    return union(parts_)

def widen_shin(shin):
    """The shin 4.8 mm wider, with the broad thigh's pocket in it. Returns it and the piece of the deck in front of DECK_TOP, which goes to the hip yoke."""
    shin = [(stretch_x(q, 25.9, DX), c) for q, c in shin]
    cap = [(q ^ box(TH_W[0], TH_W[1], 120.0, DECK_TOP - SC, 50.4, 70.0), c) for q, c in shin]
    bed = along_y([(x + DX - 1.25 if x < 60.0 else 70.0, z) for x, z in GUARD_BED], 120.0, 262.0)
    pocket = box(TH_W[0] - SC, TH_W[1] + SC, RB_Y0 - 1.0, 194.0, 14.65, 51.8) - bed
    cut_ = pocket + box(TH_W[0] - SC, TH_W[1] + SC, 100.0, DECK_TOP, 34.0, 70.0) + box(3.7, 26.7, 192.0, 222.3, 38.5, TH_Z[1] + SC)
    cut_ = cut_ + (box(TH_X[0] - SC, TH_W[1] + SC, 190.0, 211.3, 23.7, 51.8) - bed)
    cut_ = cut_ + union([box(x0, x1, 192.0, 212.3, 23.7, 41.3) for x0, x1 in ((3.4, 6.1), (23.9, 26.6))])
    cut_ = cut_ + union([M.sphere(0.95, 20).translate([KB_BUMP_X, y, THIGH_SLEEVE[5]]) for y in (KB_BUMP_Y, KB_BUMP_Y - THIGH_SLIDE)])
    cut_ = cut_ + box(0.1, 0.9, 176.2, 178.0, 47.9, 48.8)                   # (a crumb the pocket would leave on the inner wall)
    end = box(9.8, 20.2, DECK_TOP, 158.4, 51.8, 54.2)                       # the deck's front end is closed where the cut goes through its louvre
    bb = end.bounding_box()
    for q, _ in shin:                                                       # (only the pieces that reach it: a union of the whole shin takes gigabytes)
        o = q.bounding_box()
        if all(o[i] < bb[i + 3] and o[i + 3] > bb[i] for i in range(3)): end = end - q
    return keep([(q - cut_, c) for q, c in shin] + [(end, GREY_L)]), keep(cap)

def add_legs(m):
    global kz_
    kz_ = KNEE_AX[1]
    shin, pod = rear_body()
    shin, cap = widen_shin(shin)
    out_ = lambda P: [(q.translate([DX, 0.0, 0.0]), c) for q, c in P]
    m.side('hpawl_', 'waist', hip_pawl(), 'leg')
    cap = cap + [(box(8.0, 22.0, PLATE_Y[0] + 0.3, PLATE_Y[1] - 0.3, 48.0, 52.4), DARK)]          # the deck's front end stands on the hip plate
    m.side('hipj_', 'waist', soft(hip_yoke()) + cap, 'leg')
    m.side('tcap_', 'hipj_', soft(thigh_carrier()), 'leg')
    m.side('thigh_', 'tcap_', soft(thigh_body()), 'leg')
    m.side('kneeb_', 'thigh_', soft(knee_block()), 'leg')
    m.side('kpawl_', 'kneeb_', knee_pawl(), 'leg')
    m.side('klock_', 'kneeb_', knee_key(), 'leg')
    rel = union([box(x - 1.2, x + 1.2, 140.0, 151.2, 15.8, 17.0) for x in (6.0, 24.0)])         # clears the carrier's bolt heads
    trm = tongue_room(); m.side('rbody_', 'kneeb_', keep([(q - rel - trm, c) for q, c in shin]), 'rear')
    m.side('pod_', 'rbody_', out_([(s - box(40.52, 41.6, 190.0, 200.0, 42.0, 47.0) - box(33.0, 35.7, 168.0, 188.0, 41.5, 42.35) - (cyl((RWX, AXLES[1], WR), 'x', WR + 0.3, 24.0, 160) ^ box(34.0, 37.0, 190.0, 194.0, 34.0, 39.0)) - (cyl((RWX, AXLES[1], WR), 'x', WR + 0.3, 14.0, 160) ^ box(36.0, 46.0, 187.0, 196.0, 34.0, 40.0)), c) for s, c in pod]), 'rear')      # (0.28 mm behind the mudguard, over the pivot)
    m.side('guard_', 'pod_', out_(guard()), 'rear')
    m.side('rwh1_', 'pod_', out_(rear_wheel(1)), 'wheel')
    m.side('rwh2_', 'pod_', out_(rear_wheel(2)), 'wheel')
    m.side('knee_', 'rbody_', soft(knee_cap()), 'leg')
    m.side('ankle_', 'rbody_', soft(ankle_tongue()), 'leg')
    m.side('anklb_', 'ankle_', soft(ankle_block()), 'leg')
    clear = cyl((WX, AXLES[2], WR), 'x', WR + 1.0, 20.0, 128)                                   # the last wheel's clearance
    cav = foot_cavity()
    pin, dims = foot_joint_parts()
    body, toe, heel, side = foot(); tr = union([rot_about(tongue_room(0.4), (*ANK_B, 0), 'z', b) for b in (-ROLL, 0, ROLL)]).hull()
    m.side('tail_', 'anklb_', apart([(s - clear - cav - dims - tr, c) for s, c in body]) + pin, 'rear')
    m.side('toe_', 'tail_', apart([(s - clear, c) for s, c in toe]), 'rear')
    lip = rbox(29.0, TH_W[1] + 2.0, 230.0, 244.2, 51.6, 53.6, 0.5)           # the deck's end reaches out to the mudguard, which stands further out than it used to
    m.side('heel_', 'tail_', heel + [(lip - union([q for q, _ in heel]), GREEN)], 'rear')
    m.side('cheek_', 'tail_', [(stretch_x(s - clear - box(33.0, 47.0, 243.0, 251.0, 42.88, 46.0), 33.2, DX), c) for s, c in side], 'rear')      # (0.27 mm under the mudguard's corner)

SLV_Z, SLV_UP = (36.0, 62.4), 20.3                           # the lower section of the heat shield (Z in the truck); it slides this far up over the upper one

def sleeve_ribs(c=0.0):
    """The two ribs inside the lower section that run in grooves in the upper one's front and rear (c = 0: the ribs; else the grooves, grown by c along their whole way)."""
    x, y = STK_X, STK_Y; b = STK_B[1]; z0, z1 = SLV_Z[1] - 4.2, SLV_Z[1] - 2.0                     # (the grooves end below the upper one's top: the stop)
    return union([box(x - 3.6 - c, x - 2.4 + c, *sorted((y + s * (b - 1.2 - c), y + s * (b + 0.6 + 3 * c))), z0 - c, z1 + (SLV_UP + c if c else 0.0)) for s in (1, -1)])

def sleeve():
    """Side A: the lower section of the exhaust's heat shield, open towards the cab. In the truck it reaches down to the silver tanks; on the robot it lies over the upper section."""
    x, y = STK_X, STK_Y; a, b = STK_B; z0, z1 = SLV_Z; k = 1.5
    o = lambda d: [(x + s * (a + d - (k if j else 0.0)), y + t * (b + d - (0.0 if j else k))) for s, t, j in ((1, -1, 0), (1, -1, 1), (-1, -1, 1), (-1, -1, 0), (-1, 1, 0), (-1, 1, 1), (1, 1, 1), (1, 1, 0))]
    q = hull([(u, v, z) for u, v in o(1.35) for z in (z0, z1)]) - hull([(u, v, z) for u, v in o(0.3) for z in (z0 - 1.0, z1 + 1.0)]) - box(0.0, x - a + 0.4, 0.0, 200.0, 0.0, 200.0)
    holes = [cyl((x + a, y + dy, z), 'x', 0.62, 6.0, 12) for j, dy in enumerate((-3.0, -1.0, 1.0, 3.0)) for z in np.arange(z0 + 3.4 + (j % 2) * 1.1, z1 - 5.4, 2.2)] + [cyl((x + dx, y + s * b, z), 'y', 0.62, 5.0, 12) for s in (1, -1) for j, dx in enumerate((-2.0, 0.0, 2.0)) for z in np.arange(z0 + 3.4 + (j % 2) * 1.1, z1 - 5.4, 2.2)]
    return keep([(q - union(holes) - box(0.0, 90.0, 0.0, 200.0, z1 - 3.0, z1 - 1.0), SILVER), (q ^ box(0.0, 90.0, 0.0, 200.0, z1 - 3.0, z1 - 1.0), GREY_D), (sleeve_ribs() + union([M.sphere(0.5, 16).translate([x - 3.55, y + s * (b - 0.5), z1 - 2.2]) for s in (1, -1)]), SILVER)])

def hollows():
    """Closed hollows (nothing shows outside, no wall under 1.5 mm): they keep the weight of the torso down, so the robot doesn't lean back with its arms hanging."""
    tank2 = rbox(37.0, 41.5, 108.0, 132.0, 13.5, 29.0, 0.5)
    return {'chest': both_solid(rbox(16.5, 30.5, 76.5, 104.0, 63.0, 81.5, 0.8)) + rbox(-11.5, 11.5, 109.0, 131.0, 62.5, 71.5, 0.8), 'cab': rbox(-13.5, 13.5, 65.5, 94.0, 34.5, 58.0, 0.8), 'farm_A': tank2, 'farm_B': tank2.mirror([1, 0, 0])}

def add_strokes(m):
    # step 2: the robot
    m.stroke('Chest', 'mirrors: fold both side mirrors 90 degrees back, flat against the side windows', kin.rot_move('mirr_', (*MIR, 0), (0, 0, 1), 90.0))
    m.stroke('Stacks', f'exhausts: the lower section of each heat shield slides {SLV_UP:.0f} mm up over the upper one', kin.slide_move('sleeve_', (0, 0, SLV_UP)))
    m.stroke('Stacks', f'exhausts: each heat shield slides {PIPE_UP:.0f} mm up on its rail, clear of the arms, and over its pipe, which sinks {PIPE_IN:.0f} mm into it', kin.slide_move('stack_', (0, 0, PIPE_UP)), kin.slide_move('pipe_', (0, 0, -PIPE_IN)))
    m.stroke('Arms', f'arms: each side of the truck (fender with the hood\'s side piece, wheel, step, door and side panel) slides {SH_OUT + SH_TEL:.1f} mm out: {SH_OUT:.1f} on its shoulder shaft and {SH_TEL:.0f} along its shoulder pin',
             kin.slide_move('slink_', (SH_OUT, 0, 0)), kin.slide_move('fender_', (SH_TEL, 0, 0)))
    m.stroke('Chest', f'headlights: each block slides {LR_L:.0f} mm in and up on its slanting rail behind the grille; its lamps now stand close beside the grille, one above the other', kin.slide_move('lamp_', LAMP_SL))
    m.stroke('Stacks', 'exhausts: each one swings 90 degrees in on its arm and stands behind the cab, upright beside the head, like on the truck', kin.rot_move('sarm_', (*SARM, 0), (0, 0, 1), -90.0))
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
    m.stroke('Chest', f'windshield: its two halves swing {PEC_ANG:.0f} degrees on their slanted hinges at the foot of the glass. The raked windows stand upright and open out into a V, their outer ends back: the two sides of the chest', kin.rot_move('pec_', tuple(PEC_C), tuple(PEC_N), PEC_ANG))
    m.stroke('Legs', f'ankles: each ankle tongue slides {ANKLE_SLIDE:.0f} mm out of its shin, taking the foot (detents at both ends)',
             kin.slide_move('ankle_', (0, ANKLE_SLIDE, 0)))
    m.stroke('Legs', f'wheel pods: pull each plate with its two wheels and their mudguard {POD_OUT:.0f} mm out of the shin on its pivot', kin.slide_move('pod_', (POD_OUT, 0, 0)))
    m.stroke('Legs', 'wheel pods: turn each one 180 degrees, so the wheels come round to the back of the leg', kin.rot_move('pod_', (0, *POD_AT), (1, 0, 0), 180.0))
    m.stroke('Legs', f'pod lock: press each pod {POD_OUT:.0f} mm back in; its two pegs drop into the shin, so it can\'t turn', kin.slide_move('pod_', (-POD_OUT, 0, 0)))
    m.stroke('Legs', f'rear mudguards: fold each one {-GD_TURN:.0f} degrees on its two hinges, in beside the shin, where it stops at a click, standing off it as the flared calf armour', kin.rot_move('guard_', (GD_AX[0] + DX, 0, GD_AX[1]), (0, 1, 0), GD_TURN))
    m.stroke('Legs', f'toes: each toe (the lower rear panel) slides {TOE_SLIDE:.0f} mm forward out of the foot',
             kin.slide_move('toe_', (0, 0, -TOE_SLIDE)))
    m.stroke('Legs', f'heels: each heel (the end of the deck) slides {HEEL_SLIDE:.1f} mm back on a tongue (detents at both ends)',
             kin.slide_move('heel_', (0, 0, HEEL_SLIDE)))
    m.stroke('Legs', 'boots: the outer side of each boot (tail corner with the mud flap) folds 90 degrees up on its hinge and stands beside the ankle', kin.rot_move('cheek_', (*CH_AX, 0), (0, 0, 1), -90.0))
    m.stroke('Legs', f'knees: each knee guard slides {KN_UP:.0f} mm up from behind the V and stands between its arms, in front of the knee drum', kin.slide_move('knee_', (0, -KN_UP, 0)))
    m.stroke('Arms', 'arms: each side turns 90 degrees down on the shoulder joint: fender on top with the wheel behind it, forearm hanging', kin.rot_move('fender_', (24.0, *SHT), (1, 0, 0), -90.0))
    m.stroke('Arms', 'bumper: each half folds 180 degrees round and lies flat behind its shoulder', kin.rot_move('bump_', (31.0, *BUMP_H), (1, 0, 0), 180.0))
    m.stroke('Arms', f'shoulder tops: the vent housing slides {VUP:.0f} mm up out of each shoulder on its T rail', kin.slide_move('vent_', (0, -VUP, 0)))
    m.stroke('Arms', f'mudguards: the top of each slides {CR_IN:.0f} mm in on its tongue; the wheel is bare, and it is the lower end of the orange shoulder, in front of the upper arm', kin.slide_move('crown_', (-CR_IN, 0, 0)))
    # The front wheels stay in their arches on the robot (the user preferred that): no fold step swings the wheel arms.
    m.stroke('Arms', f'shoulder plates: lift each one (the hood\'s side piece) {WPOP:.1f} mm forward on its post, up out of its bed', kin.slide_move('wing_', (0, 0, WPOP)))
    m.stroke('Arms', f'shoulder plates: turn each one {-WSWING:.0f} degrees outwards: it covers the whole front of the shoulder, and its light grey band, hidden in the truck, falls towards the chest', kin.rot_move('wing_', (*WPIV, 0), (0, 0, 1), WSWING))
    m.stroke('Arms', f'plate lock: press each one {WPOP:.1f} mm back in; the key under it drops into the second of its two slots, so it can\'t turn', kin.slide_move('wing_', (0, 0, -WPOP)))
    m.stroke('Arms', 'elbow guards: the silver face of each front tank folds 180 degrees back on its upright hinge onto the rear tank. The orange elbow guard under it is bare; the hidden side of the face is the louvred grey plate on the outside of the forearm', kin.rot_move('shell_', (SHX, SHY, 0), (0, 0, 1), 180.0))
    m.stroke('Arms', 'forearms: each lower cab door turns 180 degrees on the hinge at its lower edge and lies beside the tank, under the elbow: the inner half of the forearm', kin.rot_move('door_', (34.0, *DOOR_H), (1, 0, 0), -180.0))
    m.stroke('Arms', f'forearm plates: slide the orange plate on the front of each forearm {FP_OUT:.0f} mm up over the hollow at the elbow', kin.slide_move('fplate_', (0, FP_OUT, 0)))
    m.stroke('Arms', f'fists: each fist slides {FIST_OUT:.0f} mm out of the end of the forearm', kin.slide_move('fist_', (0, -FIST_OUT, 0)))
    at = {q[0]: q for q in POSES}; mv = lambda k: kin.rot_move(at[k][2], at[k][3], at[k][4], at[k][5] * STANCE[k])
    m.stroke('Skirt', f'side skirts: flare out {FLARE:.0f} degrees, clear of the thighs (their lower plates stay in: the thighs show)', kin.rot_move('sskirt_', (SSH[0], 0, SSH[1]), (0, 1, 0), -FLARE))
    m.stroke('Skirt', f'centre plate: its green tip slides {CTIP:.0f} mm down', kin.slide_move('ctip', (0, 0, -CTIP), sides=False))
    m.stroke('Arms', (f"arms: swing each one {STANCE['arm']} degrees forward and bend its" if STANCE['arm'] else 'arms: bend each') + f" elbow {STANCE['elbow']} degrees, clear of the legs", mv('arm'), mv('elbow'))
    m.stroke('Legs', f"stance: swing each leg {STANCE['abd']} degrees to the side and roll its foot {STANCE['ank_z']} degrees in, one click each: the robot stands with its feet apart, soles flat", mv('abd'), mv('ank_z'))
    m.stroke('Head', 'roof: the middle of the cab roof and fairing opens 180 degrees back on its hinge; it is the top of the backpack',
             kin.rot_move('roof', (0, *HATCH), (1, 0, 0), -180.0, sides=False))
    m.stroke('Head', 'head: it swings 90 degrees up out of the cab with its collar, until the collar clicks level across the opening', kin.rot_move('neck', (0, *NECK), (1, 0, 0), -90.0, sides=False))
    m.stroke('Head', f'head: it is pulled {HEAD_UP:.0f} mm up on its neck post, until it clicks', kin.slide_move('head', (0.0, -HEAD_UP, 0.0), sides=False))
    m.stroke('Head', f'head: the two fins of the helmet slide {FIN_S:.0f} mm up and back out of its sides', kin.slide_move('fin_', (0.0, -FIN_S * FIN_U[1], FIN_S * FIN_U[0])))

# places where two cuts leave a skin or a sliver that is too thin to print (under 0.42 mm): part: boxes (truck, side A; the middle parts get them on both sides). They are taken away, so that the model shows what a printer makes.
SKINS = {
    'waist': [(9.4, 12.2, 124.2, 129.6, 40.0, 48.3), (5.0, 5.8, 138.0, 140.7, 31.5, 44.2), (11.7, 18.2, 129.0, 130.0, 38.3, 39.6, 0.5)],
    'cab': [(21.6, 28.6, 101.0, 109.0, 56.2, 56.7), (27.0, 30.6, 58.0, 60.2, 32.8, 34.0)],
    'chest': [(-0.1, 8.4, 80.5, 86.6, 67.9, 69.3), (13.2, 14.6, 95.7, 109.6, 88.6, 91.3), (4.6, 7.8, 57.3, 58.6, 58.7, 60.6), (-0.1, 2.6, 65.2, 66.6, 61.9, 62.9), (3.8, 7.6, 73.4, 74.4, 78.0, 79.0), (18.0, 18.8, 57.3, 58.4, 54.3, 56.2)],
    'spine': [(-0.1, 3.0, 30.5, 38.0, 56.8, 57.8)], 'hood': [(7.6, 16.4, 8.0, 10.6, 55.8, 59.4), (14.4, 17.7, 6.3, 10.6, 54.0, 56.4)],
    'pec_': [(1.9, 7.5, 50.7, 55.9, 59.3, 70.0), (14.5, 17.4, 51.8, 53.3, 58.2, 59.6), (8.0, 23.0, 56.0, 57.5, 60.9, 63.1, 0.56)], 'lamp_': [(30.5, 32.0, 2.5, 3.5, 34.6, 36.1), (18.9, 20.8, 2.5, 3.6, 40.4, 42.2), (45.6, 47.5, 6.2, 8.0, 42.8, 43.3)],
    'fender_': [(16.8, 36.2, 32.6, 34.8, 42.0, 47.0), (31.7, 47.8, 34.0, 37.0, 39.0, 40.5), (8.2, 15.4, 20.5, 21.7, 20.8, 22.1), (28.1, 31.0, 40.9, 42.4, 9.2, 10.4), (28.1, 31.0, 53.6, 55.2, 9.2, 10.2, 0.6), (15.8, 24.2, 35.4, 37.4, 20.2, 21.6, 0.62), (34.3, 36.0, 9.6, 11.1, 27.4, 28.4, 0.5), (0.7, 1.8, 44.0, 46.2, 11.4, 12.3, 0.5)],
    'crown_': [(48.0, 49.3, 68.0, 71.0, 28.9, 32.2)], 'bshelf_': [(12.5, 15.8, 134.3, 135.3, 54.1, 55.3)], 'farm_': [(39.4, 40.5, 95.7, 102.9, 29.1, 36.1), (42.8, 47.2, 78.6, 80.1, 20.0, 23.3), (37.8, 38.9, 81.2, 84.0, 31.9, 32.9, 0.5), (37.8, 38.9, 121.6, 124.0, 31.3, 32.3, 0.5)],
    'door_': [(33.3, 34.5, 87.6, 97.0, 40.2, 47.6), (15.9, 18.7, 75.3, 80.3, 33.4, 36.0), (16.2, 17.3, 85.8, 87.4, 33.8, 35.9), (31.7, 34.4, 74.4, 76.7, 33.4, 39.8)],
    'stack_': [(39.8, 48.3, 122.9, 128.5, 82.0, 83.7), (40.1, 45.8, 118.8, 120.9, 57.4, 80.4), (40.1, 45.8, 130.4, 132.6, 57.4, 80.4)],
    'rbody_': [(28.2, 29.5, 138.7, 141.7, 21.7, 25.6), (1.0, 1.9, 203.2, 207.7, 48.3, 50.3)], 'guard_': [(30.6, 31.6, 234.3, 249.2, 53.7, 55.4)], 'ankle_': [(8.8, 21.2, 223.3, 224.4, 31.0, 32.3)],
    'tail_': [(7.9, 9.4, 230.1, 231.2, 32.7, 38.7), (20.6, 22.1, 230.1, 231.2, 32.7, 38.7), (24.2, 26.4, 233.1, 240.4, 21.5, 38.7), (29.6, 31.1, 249.2, 250.2, 28.7, 38.9), (7.9, 23.0, 234.7, 236.7, 4.5, 5.4)],
    'cheek_': [(32.2, 40.2, 249.1, 250.2, 23.8, 29.7), (32.2, 33.4, 249.1, 250.2, 37.7, 42.7)]}
AROUND = [np.array((a, b, c), float) / np.sqrt(a * a + b * b + c * c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) != (0, 0, 0)]
def thin_bits(q, b, t=0.42):
    """What of the solid q inside the box b is thinner than t."""
    q = q ^ box(b[0] - 1.0, b[1] + 1.0, b[2] - 1.0, b[3] + 1.0, b[4] - 1.0, b[5] + 1.0); q.num_tri()
    e = M.batch_boolean([q] + [q.translate((d * t / 2).tolist()) for d in AROUND], OpType.Intersect); e.num_tri(); o = M.batch_boolean([e] + [e.translate((d * (t / 2 + 0.03)).tolist()) for d in AROUND], OpType.Add)
    o.num_tri(); r = (q - o) ^ box(*b[:6]); r.num_tri(); return r

def trim_skins(m):
    for n, B in SKINS.items():
        for p, s in ([(m.parts[n + 'A'], 1), (m.parts[n + 'B'], -1)] if n.endswith('_') else [(m.parts[n], 0)]):
            B_ = [b if s >= 0 else (-b[1], -b[0], *b[2:]) for b in B] + ([(-b[1], -b[0], *b[2:]) for b in B] if s == 0 else [])
            p.solid.num_tri(); cut = union([thin_bits(p.solid, b, *b[6:]) for b in B_]); rest = p.solid - cut; loose = [d for d in rest.decompose() if d.volume() < 1.0]; cut = union([cut] + [box(b[0] - 0.02, b[3] + 0.02, b[1] - 0.02, b[4] + 0.02, b[2] - 0.02, b[5] + 0.02) for b in (d.bounding_box() for d in loose)]) if loose else cut      # (and what hangs on nothing then, taken as boxes: stacked specks would choke the cut)
            p.pieces = keep([(q - cut, c) for q, c in p.pieces]); p.solid = p.solid - cut; p.solid.num_tri()

def no_specks(q):
    """The solid without the empty shells (under 0.001 mm3) that two touching faces can leave inside it. Real loose bits stay, so that the checks find them."""
    D = q.decompose()
    return q if len(D) == 1 else union([d for d in D if abs(d.volume()) > 1e-3])

def build():
    m = kin.Model('H: Rover Mk II truck (step 1)')
    sc = shoulder_cut(1) + shoulder_cut(-1)
    m.add('waist', None, soft(waist()) + waist_deck() + belly_pipes(), 'frame')
    add_skirt(m)
    m.add('chassis', 'waist', soft(chassis()), 'frame')
    body = [(q - skirt_room(), c) for q, c in cab_grow(soft(cab()))]; fair = cab_grow(soft(fairing())); ub = union([q for q, _ in body])
    hatchp = sunk(body, True) + keep([(q - ub.translate([0.0, 0.0, SINK]), c) for q, c in fair]); full = body + keep([(q - ub, c) for q, c in sunk(fair)])
    dz = door_zone(0.25); dz = dz + dz.mirror([1, 0, 0])
    m.parts['chassis'] = kin.Part('chassis', 'waist', keep([(q - dz, c) for q, c in m.parts['chassis'].pieces]), 'frame')
    low, high = box(-60.0, 60.0, 0.0, 200.0, 0.0, SPLIT[0]), box(-60.0, 60.0, 0.0, 200.0, SPLIT[1], 150.0) + ring_step(True) - ring_ribs(0.3)
    lowcut = sc + dz + box(-40.0, 40.0, 40.0, 55.05, 30.0, 66.0) + cab_front_cut() + both_solid(box(15.0, 40.0, 101.0, 118.0, 28.0, 55.8))      # (nothing thin is left behind the doors)
    back = box(-33.2, 33.2, 94.8, 120.0, 0.0, 70.0) + box(-40.0, 40.0, 40.0, 56.7, 30.0, 48.6)                                             # its back wall, inside the deck, is dark: on the robot it shows above the waist
    dk = box(-30.6, 30.6, 97.0, 114.0, 33.0, 62.0)                                                 # round the hollow for the folded nose the lower cab is dark
    cabp = [((q ^ low) - lowcut - back, c) for q, c in inner_dark(full)] + [((q ^ low ^ back) - lowcut, DARK) for q, c in full] + [(q - sc, c) for q, c in cab_front() + cab_front_slats()]
    side = box(-36.0, 36.0, 56.6, 75.5, 30.0, 48.6) + box(-31.4, 31.4, 57.0, 75.5, 48.0, 60.4) + box(-31.4, 31.4, 75.0, 115.0, 30.0, 60.2) + box(-36.0, 36.0, 72.6, 75.5, 30.0, 60.0) + box(-31.6, 31.6, 54.0, 57.2, 52.8, 60.4); cabp = [(q - side, c) for q, c in cabp] + [(q ^ side, DARK if c != SILVER else c) for q, c in cabp]           # behind the shoulders it is dark: on the robot it is the recess beside the narrow belly
    cabp.append((rnd(hull([(s * x, y, z) for s in (1,) for x, y, z in ((14.9, 72.4, 33.6), (31.4, 72.4, 33.6), (31.4, 74.3, 33.6), (14.9, 74.3, 33.6), (14.9, 72.4, 31.0), (30.4, 72.4, 31.0), (30.4, 74.3, 31.0), (14.9, 74.3, 31.0))]), 0.3), DARK)); cabp.append((cabp[-1][0].mirror([1, 0, 0]), DARK))
    strut, pocket = belly_struts(); cabp = keep([(q - pocket - strut, c) for q, c in cabp] + [(union([q for q, _ in cabp]) ^ strut, GREY_D)])
    slot_ = box(-10.0, 10.0, 94.65, 99.3, 5.0, 45.2) + box(5.3, 10.0, 94.1, 101.6, 5.0, 45.2) + box(-10.0, -5.3, 94.1, 101.6, 5.0, 45.2)      # the slot the waist's plumbing leaves the cab by
    cabp = keep([(q - ring_step(False), c) for q, c in cabp]); foot = union([q for q, _ in cabp]) ^ box(-60.0, 60.0, 0.0, 200.0, SPLIT[0] - 0.6, SPLIT[0])
    ribs = ring_ribs() ^ M.extrude(foot.project(), 80.0)
    m.add('cab', 'chassis', _dark_in(dk, cabp) + [(ribs, DARK), (px(-5.0, 5.0, [(73.0, 33.5), (73.0, 30.3), (87.0, 30.3), (89.0, 32.6), (89.3, 33.5)]), DARK)] + chest_boss() + [(latch_bar(), GREY)], 'cab')
    hd, nk, fn = head(), collar(), head_stored(keep(fin())); well = sunk(head_well(hd + both_sides(fn), nk)); tips = union([fin_room(fn), fin_room(fn).mirror([1, 0, 0]), hatch_bay(hd)]); hatch = sunk([(q - tips, c) for q, c in roof_hatch(inner_dark(hatchp))]); hd, nk, fn = sunk(hd), sunk(nk), sunk(fn)
    room = chest_room() + cyl((0.0, *NOSE), 'x', KN_R + 0.35, 2 * ARM_X + 0.6, 48) + well; front = pec_room()
    full = inner_dark(full)
    hol = box(-31.0, 31.0, 50.0, 74.4, SPLIT[1], 79.4) + box(-40.0, 40.0, 50.0, 75.0, 50.0, SPLIT[1] + 0.1) + both_solid(box(15.2, 30.6, 73.4, 110.9, SPLIT[1], 81.9))                                              # behind the windows, and along their foot, the upper cab is black
    hz_ = sunk(hatch_zone(0.3)); chestp = [((q ^ high) - room - front, c) for q, c in well_lining(full) + chest_trim() + cab_housing()] + [((q ^ high) - room, c) for q, c in nose_lugs() + [(pec_rib(), ORANGE)]]
    hv = np.vstack([np.asarray(q.to_mesh().vert_properties)[:, :3] for q, _ in pec_header()])
    hyz = CS.batch_hull([CS.circle(0.45, 8).translate((float(y), float(z))) for y, z in np.unique(np.round(hv[:, 1:], 1), axis=0)]).simplify(0.08).to_polygons()[0]              # a plain prism round a header half
    grown = hull([(float(x), float(y), float(z)) for x in (-0.15, hv[:, 0].max() + 0.35) for y, z in hyz])
    pc = pec(); hroom = pec_swept(grown, 0.0, 1.0); hroom = hroom + hroom.mirror([1.0, 0.0, 0.0])                   # the way of the two travelling halves of the roof header
    half = (box(0.0, 30.0, 45.0, PEC_BACK + 0.6, 55.0, 90.0) - pec_split()).translate([-0.3, 0.0, 0.0])              # as much of a half as comes near the middle
    path = pec_swept(half, 0.0, 1.0); path = path + path.mirror([1.0, 0.0, 0.0])
    hroom = M(hroom.to_mesh()); path = M(path.to_mesh())                                                             # (worked out once, not again for every piece)
    hb = hroom.bounding_box(); near_ = lambda b: all(b[i] < hb[i + 3] and hb[i] < b[i + 3] for i in range(3))
    chestp = keep([(M((q - hroom).to_mesh()) if near_(q.bounding_box()) else q, c) for q, c in chestp]) + keep([(q - path - hroom - chest_room(), c) for q, c in split_gear()])
    m.add('chest', 'cab', _dark_in(hol, chestp) + both_sides(pec_mount()) + both_sides(air_tank()) + both_sides(stack_bracket()) + back_rack() + both_sides([(rbox(29.2, 35.8, 105.2, 118.4, 56.3, 62.0, 0.5), DARK)] + mirror_mount()), 'chest')
    m.side('mirr_', 'chest', mirror(), 'chest')
    rim_ = union([q for q, _ in pc]) ^ box(34.4, 40.0, 69.3, 72.0, 59.6, 73.0); m.side('pec_', 'chest', pc + [(rim_.translate([0.2, 0.0, 0.0]), BLACK)], 'chest')      # (its rear rim, a little thicker)
    m.add('roof', 'chest', keep([(q - hroom, c) for q, c in hatch]), 'chest')
    m.add('neck', 'chest', nk, 'chest')
    m.add('head', 'neck', hd, 'chest')
    m.side('fin_', 'head', fn, 'chest')
    m.add('spine', 'chest', spine(), 'hood')
    nc = nose_cuts(); m.add('hood', 'spine', keep([(q - nc, c) for q, c in nose_centre()]) + [(both_solid(cyl((8.65, *GRL), 'x', 0.75, 6.7, 40)), SILVER)], 'hood')
    m.add('grille', 'hood', keep([(q - knuckle_room() - cyl((0.0, *GRL), 'x', 1.0, 24.5, 40), c) for q, c in soft(grille())]) + [((grille_lug() + both_solid(M.sphere(0.4, 16).translate([H3_G[0] + 0.1, GRL[0], GRL[1] + 1.35]))) - cyl((0.0, *GRL), 'x', 1.0, 40.0, 40), SILVER)] + grille_wings(), 'grille')
    m.side('slink_', 'cab', [(q - warm_bar(0.3) - pin_flange(0.3) - cyl((*WKNUCK, 28.8), 'z', 2.6, 2.4, 48), c) for q, c in shoulder_link()], 'arm')      # notched where the wheel arm and the pin's flange lie against it
    door = door_armour(full)
    near = seam([q for q, _ in keep(cabp) + chest_boss() + keep(chestp) + door]) + box(30.0, 34.6, 73.0, 75.6, 33.9, 37.4) + box(29.9, 33.0, 74.9, 77.2, 32.6, 34.2) + box(33.0, 34.3, 73.0, 91.0, 33.2, 51.5) + \
        box(30.0, 34.3, 55.6, 58.5, 44.05, 46.0)       # 0.25 mm seam all round: the fender is a moving part
    swing = wheel_room()
    bay = box(42.0, 45.1, 25.2, 26.15, 23.0, 29.0)          # where the arm's slot cuts the arch liner: blacked in again behind the tyre
    fp = [(q - swing, c) for q, c in keep([(q - near, c) for q, c in shoulder()]) + arm_pins() + [(pin_flange(), BLACK)]]
    fp = [p for q, c in fp for p in ([(q - bay, c), (q ^ bay, BLACK)] if c == ORANGE else [(q, c)])]
    m.side('fender_', 'slink_', keep(fp), 'fender')
    m.side('warm_', 'fender_', wheel_arm(), 'arm')
    m.side('wknk_', 'warm_', wheel_knuckle(), 'arm')
    m.side('wing_', 'fender_', keep([(q - near, c) for q, c in wing_plate()]), 'fender')
    m.side('crown_', 'fender_', keep([(q - near, c) for q, c in crown()]), 'fender')
    m.side('vent_', 'fender_', vent(), 'fender')
    m.side('bump_', 'fender_', bumper_fold(), 'fender')
    m.side('lamp_', 'grille', headlight(), 'lamp')
    ton = lambda c: box(-1.2 - c, 2.0 - 5 * c, 3.9 - 3 * c, 5.2 + 3 * c, 8.9 - 3 * c, 27.6 + 3 * c)                 # side A's half of the bumper has a tongue that reaches behind side B's: no light through the seam
    for n, f in (('bump_A', lambda P: P + [(ton(0.0), BLACK)]), ('bump_B', lambda P: [(q - ton(0.3), c) for q, c in P])):
        p = m.parts[n]; m.parts[n] = kin.Part(p.name, p.parent, keep(f(p.pieces)), p.role)
    m.side('fwh_', 'wknk_', front_wheel(), 'wheel')
    rest = seam([q for q, _ in turned(door)], (30.0, 40.0, 90.0, 135.0, 4.0, 40.0), (0.3, 0.3, 0.3))
    m.side('farm_', 'fender_', keep([(q - near - rest, c) for q, c in elbow_guard()]), 'arm')
    m.side('shell_', 'farm_', tank_face(), 'arm')
    m.side('door_', 'farm_', door, 'arm')
    m.side('fplate_', 'door_', forearm_plate(), 'arm')
    m.side('fist_', 'door_', fist(), 'arm')
    m.side('sarm_', 'chest', stack_arm(), 'stack')
    m.side('stack_', 'sarm_', stacks(), 'stack')
    m.side('pipe_', 'stack_', stack_pipe(), 'stack')
    m.side('sleeve_', 'stack_', sleeve(), 'stack')
    add_legs(m)
    rid = lambda c: box(-1.3 - c, 1.0, 150.0 - c, 224.0 + c, 34.0 - c, 35.6 + c)                 # and side A's shin a ridge that lies in a groove of side B's
    for n, f in (('rbody_A', lambda P: P + [(rid(0.0), DARK)]), ('rbody_B', lambda P: [(q - rid(0.3), c) for q, c in P])):
        p = m.parts[n]; m.parts[n] = kin.Part(p.name, p.parent, keep(f(p.pieces)), p.role)
    add_strokes(m)
    five = (0.0, 0.25, 0.5, 0.75, 1.0); last = (0.6, 0.7, 0.8, 0.9, 1.0)                    # what the folding nose needs of the parts round it
    carve(m, 'chest', ['spine'], 'chest: the whole nose', five); carve(m, 'chest', ['spine', 'hood', 'grille'], 'nose: the rear half', (0.0, 0.2, 0.4) + last)
    carve(m, 'cab', ['spine'], 'chest: the whole nose', five); carve(m, 'cab', ['spine', 'hood', 'grille'], 'nose: the rear half', last); carve(m, 'waist', ['grille'], 'nose: the rear half', (0.8, 0.85, 0.9, 0.95, 1.0), 0.25)
    carve(m, 'chest', ['sleeve_A', 'sleeve_B'], 'exhausts: each one swings', (0.7, 0.8, 0.9, 1.0), 0.25)
    for s, o in ('AB', 'BA'): carve(m, 'pec_' + s, ['wing_' + o], 'shoulder plates: turn', (0.2, 0.28, 0.36, 0.44, 0.52, 0.6), 0.3)      # (the chest has turned: the other side's plate passes this window)
    rise = union([pec_lugs(0.35), pec_rod(1.4, -7.0, 7.0)]); ring = union([rise.transform(kin.about((0.0, CHEST_Y, 0.0), (0, 0, 1), a)[:3].tolist()) for a in np.arange(0.0, 360.0, 2.0)])
    ring = (ring + ring.mirror([1, 0, 0])) ^ box(-60.0, 60.0, 0.0, 200.0, 50.0, SPLIT[0] + 1.2)      # the window hinges' lugs reach down: a groove for them in the lower cab's top as the chest turns
    ring = ring + both_solid(box(14.0, 24.0, 104.0, 110.0, 56.0, 58.0))                                      # (no thin skin left over the groove)
    p = m.parts['cab']; m.parts['cab'] = kin.Part(p.name, p.parent, whole([(q - ring, c) for q, c in p.pieces]), p.role)
    for s in 'AB': carve(m, 'pec_' + s, ['hood'], 'nose: the rear half', (0.75, 0.8, 0.85, 0.9, 0.95, 1.0), 0.25, box(-15.3, 15.3, 0.0, 200.0, 0.0, 200.0))
    for s in 'AB': carve(m, 'pec_' + s, ['hood'], 'windshield: its two halves', (0.96, 1.0), 0.2, box(-15.3, 15.3, 0.0, 200.0, 0.0, 200.0))
    p = m.parts['chest']; m.parts['chest'] = kin.Part(p.name, p.parent, _dark_in(box(-5.5, 5.5, 30.0, 70.0, 40.0, 72.0), whole([((M((q - hroom).to_mesh()) if near_(q.bounding_box()) else q) - both_solid(box(26.4, 32.2, 71.7, 73.1, 64.2, 69.0)), c) for q, c in p.pieces]), DARK), p.role)
    p = m.parts['cab']; m.parts['cab'] = kin.Part(p.name, p.parent, whole([(q - slot_ - box(-29.4, 29.4, 109.0, 114.0, 36.0, 62.0) - (box(-40.0, 40.0, 40.0, 60.4, 51.0, 56.0) - cyl((0.0, CHEST_Y, 53.5), 'z', 42.9, 7.0, 160)), c) for q, c in p.pieces]), p.role)      # nothing thin left of its rear wall behind the folded nose; its front corners rounded for the windows, which turn past them
    p = m.parts['chassis']; m.parts['chassis'] = kin.Part(p.name, p.parent, whole([(q - box(-11.0, 11.0, 109.2, 114.9, 32.9, 34.5), c) for q, c in p.pieces]), p.role)      # (the nose swings past here)
    for n, h in hollows().items(): p = m.parts[n]; m.parts[n] = kin.Part(p.name, p.parent, [(q - h, c) for q, c in p.pieces], p.role)
    # seen on the truck between hood, windshield and door, and (almost) never on the robot: those faces are orange like the bonnet, not dark holes
    for n, reg in (('cab', box(-35.0, 35.0, 40.0, 62.0, 48.0, 61.0) + both_solid(box(31.0, 37.5, 40.0, 76.0, 48.0, 61.0))), ('chest', both_solid(box(29.0, 37.5, 55.0, 76.0, 54.0, 80.0)))):
        p = m.parts[n]; m.parts[n] = kin.Part(p.name, p.parent, keep([x for q, c in p.pieces for x in ([(q - reg, c), (q ^ reg, ORANGE)] if c in (DARK, BLACK) else [(q, c)])]), p.role)
    for p in m.parts.values(): p.solid = p.solid.as_original(); p.pieces = no_twins(p.pieces)
    trim_skins(m)
    for p in m.parts.values(): p.solid = no_specks(p.solid).as_original()
    m.poses = POSES
    return m

# posable joints in robot mode: (key, label, part, point, axis, sign, lo, hi, clicks). A value v turns the part by sign * v
# degrees about the axis through the point (in its parent's frame); side B mirrors side A.
POSES = [
    ('hip', 'Hip swing (forward +)', 'hipj_', (12.0, HIP[0], HIP[1]), (1, 0, 0), -1, -45, 45, 15),
    ('twist', 'Thigh twist (toe out +)', 'tcap_', (TWIST_AX[0], CARRIER_Y0, TWIST_AX[1]), (0, 1, 0), -1, -30, 30, 15),
    ('abd', 'Leg out to the side', 'thigh_', (ABD_PIV[0], ABD_PIV[1], 35.5), (0, 0, 1), -1, 0, ABD_CLICKS[-1], ABD_CLICKS[1]),
    ('knee', 'Knee bend', 'kneeb_', (15.0, KNEE_AX[0], KNEE_AX[1]), (1, 0, 0), 1, 0, 90, 15),
    ('ank_x', 'Ankle: toe up +', 'anklb_', (15.0, ANK_A[0], ANK_A[1]), (1, 0, 0), -1, -15, 15, 15),
    ('ank_z', 'Ankle roll (+ keeps the sole flat with the leg out)', 'tail_', (ANK_B[0], ANK_B[1], 28.0), (0, 0, 1), 1, -ROLL, ROLL, ROLL),
    ('fskirt', 'Front skirt lifts with the thigh', 'fskirt_', (19.4, *SKH), (1, 0, 0), -1, 0, 80, 5),
    ('bskirt', 'Back skirt lifts with the thigh', 'bskirt_', (19.0, *BFH), (1, 0, 0), 1, 0, 60, 5),
    ('sskirt', 'Side skirt swings out with the thigh', 'sskirt_', (SSH[0], 120.0, SSH[1]), (0, 1, 0), -1, 0, 10, 5),
    ('arm', 'Arm swing (forward +)', 'fender_', (24.0, *SHT), (1, 0, 0), 1, 0, 90, 15),
    ('elbow', 'Elbow bend', 'farm_', (26.0, *ELB), (1, 0, 0), 1, 0, 90, 15),
    ('head', 'Head turns (left +)', 'head', (0.0, 0.0, HEAD_AT[1] + HEAD_AX - SINK), (0, 1, 0), -1, -60, 60, HEAD_CLICKS)]

# named poses (values on the clicks): {key: (side A, side B)}; checked by pose_check_h.py, offered in the viewer
PRESETS = {      # every preset sits on lock positions (hip -45/0/45, knee 0/30/60/90), so the toy holds it; the arms are swung clear of the legs
    'Wide stance': {'abd': (22, 22), 'ank_z': (11, 11), 'twist': (15, 15), 'arm': (45, 45), 'elbow': (30, 30)},
    'Lunge': {'abd': (11, 0), 'twist': (0, 0), 'sskirt': (10, 0), 'ank_z': (11, 0), 'hip': (45, 0), 'knee': (90, 0), 'ank_x': (0, -15), 'arm': (60, 45), 'elbow': (0, 30)},
    'Kneel': {'abd': (11, 0), 'twist': (0, 0), 'sskirt': (10, 0), 'ank_z': (11, 0), 'hip': (45, 0), 'knee': (90, 0), 'ank_x': (15, 0), 'arm': (60, 30), 'elbow': (0, 60)},
    'Deep crouch': {'abd': (11, 11), 'twist': (0, 0), 'sskirt': (10, 10), 'ank_z': (11, 11), 'hip': (45, 45), 'knee': (90, 90), 'ank_x': (15, 15), 'arm': (75, 75)},
    'Kick': {'abd': (0, 0), 'twist': (0, 0), 'ank_z': (0, 0), 'hip': (45, 0), 'knee': (0, 0), 'ank_x': (-15, 0), 'arm': (60, 45), 'elbow': (0, 30)},
    'Legs straight': {'abd': (0, 0), 'twist': (0, 0), 'ank_z': (0, 0), 'arm': (0, 0)},
    'Arms forward': {'arm': (90, 90)},
    'Guard': {'arm': (30, 60), 'elbow': (60, 30), 'head': (30, 30)}}

SKIRT_LIFT = ((0, 15, 30, 45), (0, 0, 5, 35))      # hip forward (deg) -> front skirt lift (deg)

BACK_LIFT = ((0, 15, 30, 45), (0, 20, 45, 60))       # hip back (deg) -> back skirt lift (deg)

TWIST_LIFT = ((0, 15, 30), (0, 0, 5))               # thigh twist toe-out (deg) -> side skirt pushed out (deg)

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
