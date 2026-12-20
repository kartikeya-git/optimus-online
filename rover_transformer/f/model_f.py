"""Model F: the reference toy truck first, transformed the way video 2 does it, then restyled to read as Rover Mk II.

Every part is authored where it sits in TRUCK mode (geom.py frame). The strokes run truck -> robot:
the nose halves slide out, the arms slide out of the cab sides and their upper arms telescope shut, the tandem
wheels pivot, the forearms swing down off the cab corners, the legs split, the stacks telescope, the toy is turned
over, the feet unfold, the grille swings onto the chest, the hood panel slides into the cab, the head pops up, the
robot stands up and the nose halves close in and drop over the upper arms as the shoulders (truck orientation kept,
as on the video 2 toy: bumper hooks up, wheel outboard, hood at the back).

    python model_f.py        prints the collision report
"""
import numpy as np
from geom import (M, box, cyl, rod, rprism, about, xform, hull, bev, arch, px, py, pz, union, cut, ribs, wheel, R2T,
                  RED, RED_D, BLUE, NAVY, SILVER, CHROME, GOLD, GREY_L, GREY, GREY_D, DARK, BLACK, GLASS,
                  AMBER, YELLOW, LAMP_R, CYAN, CLEAR, WHITE, GOLD_D)
import kin
from kin import move

# ------------------------------------------------------------------ key dimensions (truck frame, mm)
HOOD_Y0, HOOD_Y1 = 13.0, 104.0          # hood front / windshield base
FW = (62.5, 73.0, 29.0)                 # front wheel centre (side A)
FR, FWID = 29.0, 25.0
# Rover Mk II legs, swapped in exactly (rover_parts.py): kit mm -> truck frame, lying face down in the rear chassis
POD_PIN = ((70.0, 100.0, 60.0), (2.0, 100.0, 60.0))   # shoulder pin of the nose half (side A): from inside the fender to the chest
LEG_S = 1.15                            # uniform scale of the kit legs (hip-to-sole 139 -> 160 mm, fits the rear chassis)
LEG_HIP_Y, LEG_ZC = 208.0, 66.0         # kit hip axle -> truck Y; kit z = 0 plane -> truck Z
KIT_HIP = 139.0                         # kit hip axle height
SOLE = LEG_HIP_Y + KIT_HIP * LEG_S      # robot sole plane (truck Y)
WHEEL_S = 1.22                          # shin wheels scaled up on their own centres (r 19.7 -> 24 mm, front wheels are 29)
WHEEL_OFF = {'whl1_': (9.0, 6.0), 'whl2_': (9.0, -2.0)}   # kit mm: out along the axle, along the shin (spread so the
                                                          # bigger tyres clear each other and the greave)
WHEEL_IN = {'whl1_': 4.0, 'whl2_': -0.5}    # truck -> robot: after the flip the wheel slides this far along its axle (tandem lines up in truck mode)
WHEEL_FLIP = {'whl1_': -180.0, 'whl2_': -180.0}
# hip slide: each leg rides on its hip axle (kit hip axis, truck Y 208 Z 66, along X). Truck mode: legs slid LEG_JOIN
# inward into the pelvis (the M-skirt housing) so the two legs meet; robot mode: the kit pose.
LEG_JOIN = 7.0
HIP_Y, HIP_Z = 208.0, 66.0
HIP_AXLE_R, HIP_BORE_R, HIP_HEAD_R = 2.2, 2.8, 3.6
PEL_XA, PEL_SX, PEL_SY, PEL_SZ, PEL_ZC = 14.0, 1.28, 1.12, 1.25, 4.0   # pelvis (M skirt) growth, kit mm: wings widen beyond |x|=14
                                                                      # (centre block stays clear of the thighs), taller down
                                                                      # from the top edge, deeper about z=4
def pelvis_warp(v):
    v = np.array(v, float)
    ax = np.abs(v[:, 0])
    v[:, 0] = np.sign(v[:, 0]) * np.where(ax <= PEL_XA, ax, PEL_XA + (ax - PEL_XA) * PEL_SX)
    v[:, 1] = 158.7 - (158.7 - v[:, 1]) * PEL_SY
    v[:, 2] = PEL_ZC + (v[:, 2] - PEL_ZC) * PEL_SZ
    return v

POD_OUT, POD_FWD = 28.0, 6.0           # nose halves slide out of the nose (and 6 forward)
POD_IN, POD_DROP = 6.0, 37.0            # robot mode: shoulders close in, then drop over the upper arms
CLAV_OUT = 11.0                         # arms slide out of the cab sides
ELB_UP = 28.0                           # upper arm telescopes shut (suitcase-handle slider)
ELBOW = (51.0, 178.0, 34.0)             # side A, truck pose (before the telescope closes)
GLINK_P = (0.0, 87.5, 26.0)             # grille link pivot on the chest (robot grille sits right under the chin)
GLINK_E = (0.0, 28.0, 26.0)             # link to grille hinge
STACK_DROP = 35.4                       # upper stack tubes telescope into the lower ones
STRIP_SLIDE = 45.0
WING_X0, WING_X1, WING_Y0 = 38.0, 64.0, 26.0   # raised fender panel on the hood half (side A, pod frame)
HELMET_SHIFT = (0.0, -41.75, -19.0)       # kit helmet (leg scale) moved so its neck pivot sits on our neck post
HEAD_UP = 6.0                           # head pops up out of the chest (robot up = -Y in the torso frame)
FLIP_PIV = (0.0, 183.0, 60.0)
STAND_PIV = (0.0, 32.0, 32.0)

def hood_top(x, y):
    """Top surface of the nose: centre panel flat across, crease at x 58, fender tops falling to the edge."""
    x = abs(x)
    if x <= 31: z = 81.0
    elif x <= 58: z = 81.0 - (x - 31) * 3 / 27
    else: z = 78.0 - (x - 58) * 5 / 20
    return z + (y - 12) * 7 / 92

def mesh_z(x0, x1, y0, y1, zf, zb, pitch=1.7, depth=0.55, k=0.6):
    """Plate facing -Z (front face at zf) with a chiselled square mesh: crossing grooves cut into the face."""
    g = [box(x, x + 0.55, y0 + 1.0, y1 - 1.0, zf - 1, zf + depth) for x in np.arange(x0 + 1.4, x1 - 1.2, pitch)]
    g += [box(x0 + 1.0, x1 - 1.0, y, y + 0.55, zf - 1, zf + depth) for y in np.arange(y0 + 1.4, y1 - 1.2, pitch)]
    return cut(bev(x0, x1, y0, y1, zf, zb, k=k), union(g))

def bolt(c, axis, r=0.9, h=0.8):
    return cyl(c, axis, r, h, 8)

# ================================================================== truck-visible + robot parts
def torso_pieces():
    P = []
    chest = bev(-40, 40, 95, 150, 22, 70, k=3)
    waist = bev(-28, 28, 148, 178, 26, 64, k=2)
    waist = union([waist, bev(-24, 24, 176, 187, 30, 62, k=2)])          # down to the Rover pelvis (rover_parts, 03_Pelvis)
    slots = union([box(14, 40.6, 103.5, 120.5, 27.5, 44.5), box(-40.6, -14, 103.5, 120.5, 27.5, 44.5)])
    recess = box(-17, 17, GLINK_P[1] - 5.5, 2 * GLINK_P[1] - GLINK_E[1] + 12, 17.5, 31.5)   # grille links + lugs lie here in robot mode
    neck_bore = union([cyl((0, 98.5, 47), 'y', 6.3, 25, 32), cyl((0, 102.5, 47), 'y', 7.8, 17, 32)])
    P.append((cut(chest, slots, recess, neck_bore), RED))                              # red chest round the grille (reference)
    P.append((cut(waist, recess), GREY_D))
    # link pivot lugs (P) on the chest top edge
    for x0, x1 in ((3, 7), (12, 16), (-7, -3), (-16, -12)):
        P.append((bev(x0, x1, GLINK_P[1] - 5.5, 97, 22.3, 30, k=0.8), RED))       # red: reads as chest under the chin
    P.append((cyl(GLINK_P, 'x', 1.8, 33, 12), SILVER))
    # robot chest: red side panels with amber lamps (truck underside)
    for s in (1, -1):
        P.append((bev(*sorted((s * 32, s * 41.5)), 97, 143, 14, 23, k=1.6), RED))
        P.append((bev(*sorted((s * 34, s * 39.5)), 100, 113, 13.0, 14.6, k=0.4), AMBER))
        P.append((bev(*sorted((s * 34, s * 39.5)), 130, 139, 13.6, 14.6, k=0.3), DARK))
    P.append((cut(bev(-9.5, 9.5, 92.4, 98.5, 36, 58, k=1.2), neck_bore), GREY))   # neck collar
    # Rover Mk II chest flanks: angular plates that sweep up and out to the shoulders beside the grille
    # (truck underside behind the front wheels, so they never show in truck mode)
    back = [(31.8, 100), (46.2, 95.5), (46.2, 119), (37, 137), (31.8, 137)]
    face = [(34, 102.6), (44, 99.0), (44, 118), (36.4, 133.4), (34, 133.4)]
    for s in (1, -1):
        P.append((hull([(s * x, y, z) for x, y in back for z in (15.5, 21.5)] + [(s * x, y, 11.0) for x, y in face]), RED))
        P.append((hull([(s * x, y, z) for x, y in ((31.8, 99.4), (46.2, 94.9), (46.2, 98.6), (31.8, 103.1)) for z in (11.8, 17.5)]), GREY_L))
        # silver lamp housing with two stacked gold lamps beside the grille (robot front reference)
        hs = cut(bev(*sorted((s * 33.2, s * 44.4)), 101.6, 119.2, 9.2, 12.0, k=1.0),
                 *[cyl((s * 38.8, y, 9.0), 'z', 3.5, 1.6, 20) for y in (106.0, 114.4)])
        P.append((hs, SILVER))
        for y in (106.0, 114.4):
            P.append((cyl((s * 38.8, y, 9.9), 'z', 3.5, 0.6, 20), GOLD_D))
            P.append((M.sphere(3.0, 18).scale([1, 1, 0.45]).translate([s * 38.8, y, 9.9]), GOLD))
        P += [(bolt((s * x, y, 9.0), 'z', 0.6, 0.6), GREY_D) for x in (34.4, 43.2) for y in (102.8, 118.0)]
        for y0 in (121.4, 125.2, 129.0):                                                    # three black stripes
            xo = 43.6 - (y0 - 118) * 0.5
            P.append((hull([(s * x, y, z) for x in (34.2, xo) for y in (y0, y0 + 2.0) for z in (10.4, 11.4)]), BLACK))
    # abdomen (robot front of the waist): grey ribbed plates under the grille, as on the reference
    for s_ in (1, -1):
        ab = cut(bev(*sorted((s_ * 12.6, s_ * 28)), 160.5, 182, 19.5, 27, k=1.4),
                 *[box(*sorted((s_ * 12, s_ * 29)), y, y + 0.9, 19, 20.2) for y in (166.0, 171.0, 176.0)])
        P.append((ab, GREY))
        P.append((cyl((s_ * 24.5, 163.4, 19.4), 'z', 1.0, 0.8, 8), GREY_D))
    sp = cut(bev(-12, 12, 160.5, 182, 20.4, 27, k=1.2), *[box(-13, 13, y, y + 0.9, 20, 21.2) for y in (167.5, 174.5)])
    P.append((sp, GREY_L))                                                                 # centre spine
    P += [(bolt((x, 164.0, 20.2), 'z', 0.9, 0.8), GREY_D) for x in (-7, 7)]
    P.append((bev(-4, 4, 177.6, 181.4, 19.8, 20.6, k=0.3), GREY_D))
    # butt plate: the short deck between the cab and the legs in truck mode
    butt = bev(-42, 42, 159, 185, 66, 90, k=2)
    butt = cut(butt, box(-38, 38, 163, 182, 89.2, 91))
    P.append((butt, BLUE))
    P += [(r, BLUE) for r in ribs('z', 88.4, 89.6, -38, 38, 164, 181, n=4, along='v', k=0.3)]
    return P

def head_pieces():
    """Rover-style helmet, authored standing (x right, -y front, z up) and laid face down at the neck."""
    H = []
    sec = lambda z, xw, yf, yb, c=2.5: [(sx * xw, yf + c, z) for sx in (1, -1)] + [(sx * (xw - c), yf, z) for sx in (1, -1)] + \
                                        [(sx * xw, yb - c, z) for sx in (1, -1)] + [(sx * (xw - c), yb, z) for sx in (1, -1)]
    helmet = hull(sec(3.5, 14.5, -11, 16) + sec(21, 15.8, -13.5, 17.5) + sec(29, 14, -11, 15, 3) + sec(34, 10, -6, 10, 3))
    helmet = cut(helmet, box(-10.2, 10.2, -20, -5, 1, 23.5))
    H.append((helmet, BLUE))
    H.append((cyl((0, 1, -5.5), 'z', 5.5, 19, 24), GREY))                              # neck post (pops up HEAD_UP)
    H.append((cyl((0, 1, -14), 'z', 7.0, 2, 24), GREY_D))                              # stop collar, captive in the chest
    face = bev(-9.2, 9.2, -15.5, -6, 2.5, 17.5, k=2)
    face = cut(face, box(-5.5, 5.5, -16, -15, 6.5, 7.3), box(-5.5, 5.5, -16, -15, 9.3, 10.1), box(-4, 4, -16, -14.5, 12.1, 12.9),
               box(-6.2, 6.2, -16, -14.7, 4.0, 5.4))                                  # chin vent
    H.append((face, SILVER))
    H.append((bev(-10.4, 10.4, -14.6, -8, 17.4, 21.6, k=0.8), DARK))                    # eye band
    for sx in (1, -1):                                                                  # yellow eyes (reference)
        H.append((hull([(sx * 1.6, -15.2, 18.4), (sx * 8.8, -15.2, 18.4), (sx * 9.4, -15.2, 20.9), (sx * 2.4, -15.2, 20.9),
                        (sx * 1.6, -12, 18.4), (sx * 8.8, -12, 18.4), (sx * 9.4, -12, 20.9), (sx * 2.4, -12, 20.9)]), YELLOW))
    H.append((bev(-11.2, 11.2, -15.2, -8, 21.4, 24.8, k=1.2), BLUE))                    # brow
    H.append((hull([(sx * 2.6, -15.6, 22) for sx in (1, -1)] + [(sx * 2.6, -13, 31.5) for sx in (1, -1)] +
                   [(sx * 2.0, 7, 34.6) for sx in (1, -1)] + [(sx * 2.0, -4, 36.2) for sx in (1, -1)]), BLUE))   # crest
    H.append((hull([(sx * 1.1, -16.0, 22.4) for sx in (1, -1)] + [(sx * 1.1, -13.4, 31.8) for sx in (1, -1)] +
                   [(sx * 1.1, -15.0, 22.4) for sx in (1, -1)] + [(sx * 1.1, -12.4, 31.8) for sx in (1, -1)]), GOLD))   # crest stripe
    for s in (1, -1):
        ant = hull([(s * 13.2, -3, 21), (s * 16.4, -3, 21), (s * 13.2, 5, 21), (s * 16.4, 5, 21),
                    (s * 15.4, 1.5, 46), (s * 16.8, 1.5, 46), (s * 15.4, 5.5, 45), (s * 16.8, 5.5, 45)])
        H.append((ant, BLUE))
        H.append((bev(*sorted((s * 10, s * 15.2)), -13, -3, 3, 15, k=1.2), BLUE))       # cheek guards
        H.append((cyl((s * 16.0, 2, 12.5), 'x', 4.0, 2.6, 16), BLUE))                   # ear discs
        H.append((cyl((s * 17.1, 2, 12.5), 'x', 2.2, 0.8, 16), SILVER))
    return [(R2T(s, 0, 95, 46), c) for s, c in H]

def kit_helmet(m):
    """Swap: the Rover Mk II helmet (kit 02_Helmet, leg scale 1.15, kit colours) on our captive neck post. Its neck pivot
    sits where the old sculpted helmet's base was, so the pop-up and the chest cavity work as before."""
    from rover_parts import RoverPart
    rp = RoverPart('02_Helmet', move(HELMET_SHIFT) @ leg_place())
    post = [(R2T(cyl((0, 1, -5.5), 'z', 5.5, 19, 24), 0, 95, 46), GREY),       # neck post (pops up HEAD_UP)
            (R2T(cyl((0, 1, -14), 'z', 7.0, 2, 24), 0, 95, 46), GREY_D)]       # stop collar, captive in the chest
    m.add('head', 'torso', [(rp.solid, BLUE)], 'head')
    m.parts['head'].display = rp.display
    add_pieces(m, 'head', post)

def kit_shoulder_wheels(m):
    """Swap: the Rover Mk II shoulder wheels (kit 10_ShoulderWheel A/B, kit colours) as the truck's front wheels, scaled
    uniformly to our front-wheel radius (FR) and set on our axle (FW, along X, outer face out). Robot mode: on the outer
    face of each shoulder, as on the Rover."""
    from rover_parts import RoverPart, tyre_axis
    for sd, s in (('A', 1), ('B', -1)):
        key = '10_ShoulderWheel_' + sd
        c, a, r = tyre_axis(key)
        k = FR / r
        tgt = np.array([s, 0.0, 0.0])
        a = a * np.sign(a[0]) * s                                        # outer face direction of this side's wheel
        v = np.cross(a, tgt); cth = float(a @ tgt)
        V = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        Rm = np.eye(3) + V + V @ V / (1 + cth)                            # rotation taking the kit axle onto X
        T = np.eye(4); T[:3, :3] = k * Rm; T[:3, 3] = np.array(FW) * [s, 1, 1] - k * Rm @ c
        rp = RoverPart(key, T, tyre=True)
        p = m.parts['pod_' + sd]
        new = kin.Part(p.name, p.parent, [(rp.solid, DARK)], p.role); new.display = rp.display
        m.parts['pod_' + sd] = new
        add_pieces(m, 'pod_' + sd, p.pieces)

def cab_pieces():
    P = []
    outer = rprism('x', -46, 46, [(104, 52), (157, 52), (157, 111), (113, 111), (104, 89)], 5.5, n=7)   # rounded cab body
    inner = px(-43, 43, [(107, 47), (154, 47), (154, 108), (114.6, 108), (107, 91.5)])
    slot = box(-31.6, 31.6, 101, 109, 73.4, 90.4)
    seams = [box(s * 45.3 - 0.8, s * 45.3 + 0.8, y, y + 0.8, 55, 109) for s in (1, -1) for y in (113.5, 150.5)]

    neck_notch = box(-7.5, 7.5, 103, 108, 50, 54)                                    # head neck post travel
    shell = cut(outer, inner, slot, neck_notch, *seams)
    P.append((shell, RED))
    P.append((rprism('x', -44, 44, [(112, 110.4), (157, 110.4), (157, 116), (114.5, 116)], 4.5, n=6), RED))   # rounded roof cap
    # cab back = robot backpack: rows of raised red panels with recessed detail (truck shows the top two rows)
    cols = ((-44.2, -15.6), (-14.4, 14.4), (15.6, 44.2))
    rows = ((55.5, 71.6), (72.8, 89.2), (90.6, 99.8), (101.0, 110.0))
    for r, (z0, z1) in enumerate(rows):
        for c, (x0, x1) in enumerate(cols):
            P.append((bev(x0, x1, 156.4, 158.8, z0, z1, k=1.0), RED))
            w, h = x1 - x0, z1 - z0
            if (r + c) % 2 == 0:
                P.append((bev(x0 + 3, x0 + w * 0.62, 158.2, 159.0, z0 + 2.2, z1 - 2.2, k=0.4), RED_D))
                P.append((bev(x0 + w * 0.7, x1 - 3, 158.2, 159.0, z0 + h * 0.55, z1 - 2.2, k=0.3), DARK))
            else:
                P.append((bev(x0 + 3, x1 - 3, 158.2, 159.0, z0 + 2.2, z0 + h * 0.45, k=0.4), RED_D))
                P.append((bev(x0 + w * 0.35, x1 - 3, 158.2, 159.0, z0 + h * 0.6, z1 - 2.2, k=0.3), RED_D))
    for s in (1, -1):
        a, b = sorted((s * 2.6, s * 40.5))
        n = np.array([-22, 9.0]) / np.hypot(22, 9)
        q0, q1 = np.array([104.6, 90.4]), np.array([112.4, 109.4])
        P.append((px(a, b, [tuple(q0), tuple(q1), tuple(q1 + 0.7 * n), tuple(q0 + 0.7 * n)]), GLASS))   # windshield
        x0, x1 = sorted((s * 45.7, s * 46.6))
        P.append((px(x0, x1, [(112.0, 89.5), (148.4, 89.5), (148.4, 108.0), (119.6, 108.0)]), GLASS))   # raked door window
        x0, x1 = sorted((s * 45.8, s * 46.8))
        P.append((bev(x0, x1, 126, 141, 67, 80, k=0.5), SILVER))                       # door badge
        x0, x1 = sorted((s * 46.5, s * 47.1))
        P.append((bev(x0, x1, 129.5, 137.5, 69.5, 77.5, k=0.3), RED))
        x0, x1 = sorted((s * 45.9, s * 47.3))
        P.append((bev(x0, x1, 140, 146, 85.5, 87.5, k=0.3), SILVER))                   # handle
    # windshield frame: centre post, A-pillars and header, standing proud of the glass
    n = np.array([-22, 9.0]) / np.hypot(22, 9)
    q0, q1 = np.array([104.2, 89.4]), np.array([112.6, 110.0])
    def frame_bar(xa, xb, qa, qb, out=1.6):
        pts = []
        for q in (qa, qb):
            for o in (0.0, out):
                y, z = q + o * n
                pts += [(xa, y, z), (xb, y, z)]
        return hull(pts)
    P.append((frame_bar(-2.8, 2.8, q0, q1), RED))                                      # centre post
    for s in (1, -1):
        a, b = sorted((s * 40.2, s * 45.6))
        P.append((frame_bar(a, b, q0, q1, 1.2), RED))                                  # A-pillars
    P.append((frame_bar(-45.6, 45.6, q1 - 2.6 * (q1 - q0) / np.linalg.norm(q1 - q0), q1, 1.3), RED))   # header
    P.append((frame_bar(-45.6, 45.6, q0, q0 + 1.8 * (q1 - q0) / np.linalg.norm(q1 - q0), 1.0), DARK))  # wiper cowl
    for s in (1, -1):
        x0, x1 = sorted((s * 46.0, s * 46.5))
        P.append((box(x0, x1, 110.8, 111.6, 58, 108), DARK))                              # door outline
        P.append((box(x0, x1, 149.2, 150.0, 58, 108), DARK))
        P.append((box(x0, x1, 110.8, 150.0, 58, 58.8), DARK))
        x0, x1 = sorted((s * 45.2, s * 46.6))
        P.append((bev(x0, x1, 116, 156, 109.6, 110.6, k=0.3), DARK))                      # roof drip rail
    # roof lamp bar with four amber domes, centre housing and the blue beacon
    P.append((bev(-34, 34, 108.5, 118, 114.5, 119.6, k=1.2), RED))
    for x in (-29, -20.5, 20.5, 29):
        P.append((M.sphere(3.7, 18).scale([1, 1, 0.85]).translate([x, 111.6, 119.8]), YELLOW))
    ch = cut(bev(-13, 13, 108, 124, 114.5, 123, k=1.5), box(-10, 10, 107, 109.6, 116, 121.2))
    P.append((ch, RED))
    P += [(r, SILVER) for r in ribs('y', 108.4, 109.6, -10, 10, 116, 121.2, n=3, along='v', k=0.25)]
    P.append((bev(-8.5, 8.5, 110, 122, 122.6, 124.4, k=0.8), BLUE))
    P.append((cyl((0, 116, 127.4), 'z', 5.0, 6.4, 20), BLUE))
    P.append((cyl((0, 116, 131.0), 'z', 3.6, 1.0, 20), NAVY))
    # gold box with the emblem at the roof rear
    P.append((bev(-14, 14, 132, 152, 115.6, 119.6, k=1.2), GOLD))
    P.append((bev(-6, 6, 136, 148, 119.3, 120.4, k=0.4), RED))
    return P

def strip_pieces():
    """Centre hood panel (raised centre, Autobot emblem). Slides 45 mm into the cab for robot mode."""
    P = []
    def sec(x, bump):
        t0, t1 = hood_top(0, 24) + bump, hood_top(0, 104) + bump
        return [(x, 24, t0 - 7), (x, 104, t1 - 8.4), (x, 104, t1), (x, 26.5, t0), (x, 24, t0 - 1.8)]
    strip = hull(sec(-31, 0) + sec(-14, 1.6) + sec(14, 1.6) + sec(31, 0))
    P.append((strip, RED))
    def on_top(poly, lift, th=0.7):
        pts = []
        for x, y in poly:
            z = hood_top(0, y) + 1.6 + lift
            pts += [(x, y, z), (x, y, z - th - 1.0)]
        return hull(pts)
    for s_ in (1, -1):
        P.append((on_top([(s_ * 0.0, 29.2), (s_ * 31, 24.6), (s_ * 31, 27.4), (s_ * 0.0, 32.2)], 0.5, th=0.5), CHROME))   # grille surround V
    P.append((on_top([(-11, 35), (-11, 43), (-6, 49), (6, 49), (11, 43), (11, 35), (6, 32), (-6, 32)], 0.7), WHITE))
    P.append((on_top([(-7, 36), (-7, 42), (-3.5, 46), (3.5, 46), (7, 42), (7, 36), (3, 34), (-3, 34)], 1.2), RED))
    P.append((on_top([(-5, 40.6), (5, 40.6), (5, 42.2), (-5, 42.2)], 1.6), WHITE))
    for s in (1, -1):
        a, b = sorted((s * 24, s * 29))
        P.append((on_top([(a, 52), (b, 52), (b, 96), (a, 96)], 0.4, th=0.4), DARK))   # intake slots
    return P

def grille_pieces():
    P = []
    outer = [(-31, 40), (31, 40), (31, 73), (24, 81), (-24, 81), (-31, 73)]
    hole = [(-24.5, 44.6), (24.5, 44.6), (24.5, 69.5), (20.5, 74.6), (-20.5, 74.6), (-24.5, 69.5)]
    frame = cut(py(7, 20, outer, k=1.5), py(6, 17.2, hole))
    P.append((frame, CHROME))
    for z in (46.4, 50.0, 53.6, 57.2, 60.8):                                                # five rounded bars
        P.append((bev(-24.4, 24.4, 10.4, 16.8, z, z + 2.6, k=0.9), CHROME))
    P.append((bev(-24.5, 24.5, 16.6, 24, 44, 75, k=0.5), BLACK))
    P.append((bev(-30, 30, 19.5, 23.8, 14, 80, k=1), DARK))                                 # back plate
    for s_ in (1, -1):
        P.append((cyl((s_ * 9, 11.5, 69.8), 'y', 2.7, 9, 18), CHROME))                     # the two knobs
        P.append((cyl((s_ * 9, 15.4, 69.8), 'y', 3.6, 2.0, 18), GREY_D))
    P.append((bev(-6.5, 6.5, 5.6, 9, 37.5, 45.5, k=0.8), CHROME))                          # bottom tab with two bolts
    for x in (-2.8, 2.8):
        P.append((cyl((x, 5.3, 41.5), 'y', 1.3, 0.9, 10), SILVER))
    # bumper centre: silver push-bar box with the tow recess and two hooks, round lower bar on two posts
    bc = cut(bev(-30.5, 30.5, 2, 20, 21, 40, k=1.6), box(-15, 15, 1, 8, 24.5, 36.5))
    P.append((bc, SILVER))
    P.append((box(-15, 15, 7, 8.4, 24.5, 36.5), BLACK))
    for s_ in (1, -1):
        P.append((hull([(s_ * 3.5, 3.2, 29.5), (s_ * 9.5, 3.2, 29.5), (s_ * 3.5, 7.5, 29.5), (s_ * 9.5, 7.5, 29.5),
                        (s_ * 4.5, 3.6, 33), (s_ * 8.5, 3.6, 33), (s_ * 4.5, 7.5, 33), (s_ * 8.5, 7.5, 33)]), CHROME))   # tow hooks
        P.append((cyl((s_ * 22.5, 1.6, 30.5), 'y', 3.2, 1.4, 16), CHROME))                 # bolt bosses
        P.append((cyl((s_ * 22.5, 1.0, 30.5), 'y', 1.4, 0.6, 10), DARK))
        P.append((bev(*sorted((s_ * 23, s_ * 28.5)), 3.5, 10.5, 10, 22, k=0.8), SILVER))  # lower posts
    P.append((rod((-28.5, 7, 12.4), (28.5, 7, 12.4), 3.3, 20), CHROME))                    # round lower bar
    P.append((bev(-4, 4, 1.4, 4, 37.6, 40.6, k=0.5), SILVER))
    for x0, x1 in ((3, 7), (12, 16), (-7, -3), (-16, -12)):                                 # hinge lugs (E)
        P.append((bev(x0, x1, 21, 31.5, 21.5, 30.5, k=0.8), DARK))
    return P

def glink_pieces():
    P = []
    for s in (1, -1):
        a, b = sorted((s * 7.6, s * 11.4))
        bar = M.batch_hull([cyl(((a + b) / 2, GLINK_E[1], 26), 'x', 3.0, b - a, 16), cyl(((a + b) / 2, GLINK_P[1], 26), 'x', 3.0, b - a, 16)])
        P.append((cut(bar, cyl(GLINK_P, 'x', 2.1, 40, 12)), RED_D))
    return P

def pod_pieces(wheel_on=True):
    """Side A nose half: hood half, fender with its wheel, headlamp box and bumper half. The shoulder in robot mode."""
    P = []
    def top_pts(x, ys, drop=0.0):
        return [(x, y, hood_top(x, y) - drop) for y in ys]
    # hood half (crowned, chamfered front lip)
    pts = []
    for x in (31, 44, 58):
        pts += [(x, HOOD_Y0, hood_top(x, HOOD_Y0) - 3), (x, HOOD_Y0 + 2.5, hood_top(x, HOOD_Y0 + 2.5)), (x, HOOD_Y1, hood_top(x, HOOD_Y1)),
                (x, HOOD_Y1, hood_top(x, HOOD_Y1) - 8), (x, HOOD_Y0, hood_top(x, HOOD_Y0) - 8)]
    hood = hull(pts)
    # front face below the hood lip
    face = hull([(x, y, z) for x in (31, 60) for y in (17, 21) for z in (40, hood_top(x, 17) - 1)])
    # fender block with rounded outer top edge, minus the wheel arch
    fpts = []
    for y, xo, dz in ((HOOD_Y0 + 1, 73.0, 2.5), (21, 78.5, 0.0), (HOOD_Y1, 78.5, 0.0)):
        rr = 10.0 if xo > 75 else 6.5                                   # rounded fender shoulder (true arc)
        top = hood_top(68, y) - dz
        fpts += [(58, y, hood_top(58, y) - dz)]
        fpts += [(xo - rr + rr * np.sin(t), y, top - rr + rr * np.cos(t)) for t in np.linspace(0, np.pi / 2, 7)]
        fpts += [(xo, y, 26), (58, y, 26)]
    fender = hull(fpts)
    fender = cut(fender, cyl((70, FW[1], FW[2]), 'x', 33.6, 22, 64))
    inner = box(31, 34.5, 21, 93, 40, hood_top(31, 21) - 7.5)
    body = union([hood, face, fender])
    P.append((body, RED))
    P.append((inner, RED_D))
    # lower fascia under the headlamp (truck) = front face of the shoulder (robot): slots and sockets as on the toy
    P.append((bev(31, 48, 22, 94, 10, 27, k=2.0), RED))
    P += [(bev(34, 45, y, y + 2.2, 9.4, 10.4, k=0.3), DARK) for y in (34, 40, 46)]
    P += [(cyl((39.5, y, 9.9), 'z', 2.4, 1.0, 16), DARK) for y in (60, 72)]
    P.append((bev(33, 46, 80, 93, 9.6, 10.6, k=0.6), RED_D))
    P.append((arch('x', 74, 80, FW[1], FW[2], 33.5, 37.8, deg0=-10, deg1=190, n=16, k=1.0), RED))   # fender flare
    P.append((arch('x', 48.5, 74, FW[1], FW[2], 31.2, 33.7, deg0=-5, deg1=185, n=16, k=0.4), DARK))  # wheel-well liner
    # chrome hood trim (rear part; the front part is on the raised fender panel)
    tp = []
    for x, y in ((47.0, 66), (51.0, 66), (54.5, 99), (60.5, 99)):
        tp += [(x, y, hood_top(x, y) + 1.2), (x, y, hood_top(x, y) - 1.5)]
    P.append((hull(tp), CHROME))
    # headlamp box: silver frame, red lens with two bars, slatted outer section
    hl = cut(bev(39, 64, 15, 32, 45, 64, k=1.0), box(41, 57.6, 14, 18, 47, 62), box(58.6, 62.4, 14, 17.6, 47, 62))
    P.append((hl, SILVER))
    P.append((box(41, 57.6, 17, 18.3, 47, 62), LAMP_R))
    P += [(cyl((x, 16.6, 54.5), 'z', 1.25, 15, 12), CHROME) for x in (46.3, 52.2)]
    P.append((bev(38.4, 64.6, 13.2, 22, 61.8, 65.6, k=1.0), CHROME))                    # protruding lamp brows
    P.append((bev(38.4, 64.6, 13.2, 22, 43.4, 47.2, k=1.0), CHROME))
    P += [(r, SILVER) for r in ribs('y', 15.4, 17.7, 58.6, 62.4, 47.4, 61.6, n=5, along='v', k=0.2)]
    P.append((box(58.6, 62.4, 17.4, 17.8, 47, 62), DARK))
    # bumper half: bar, post, end plate, two tow pins
    P.append((cyl((46, 9.5, 31), 'x', 5.0, 29.4, 24), SILVER))                          # round bumper tube
    P.append((cyl((40.5, 9.5, 31), 'x', 5.8, 3.0, 24), CHROME))                          # tube collar
    endp = [(56, 21), (69, 19), (74.5, 24), (74.5, 40), (69, 44.5), (56, 44.5), (53, 41), (53, 24)]
    P.append((py(2.5, 18, endp, k=1.8), SILVER))                                         # angular end block
    P.append((py(1.6, 3.0, [(57.5, 25), (68, 23.5), (71.5, 27), (71.5, 37.5), (68, 40.5), (57.5, 40.5)], k=0.5), CHROME))
    P.append((cyl((62.5, 1.9, 32.5), 'y', 1.6, 1.0, 12), DARK))
    # chunky C tow hook on the bumper end (the hook on the shoulder top in robot mode, as on the reference)
    P.append((arch('z', 26.0, 37.5, 78.4, 10.0, 2.6, 5.8, deg0=-95, deg1=125, n=12, k=0.8), CHROME))
    P.append((bev(73.8, 78.8, 12.6, 15.8, 26.0, 37.5, k=0.8), CHROME))                  # hook shank
    P.append((cyl((79.4, 10.0, 31.75), 'z', 1.2, 11.5, 12), GREY_D))                    # hook pin
    P += [(bolt((74.6, y, z), 'y', 0.8, 0.8), GREY_D) for y in (2.2,) for z in (27, 38)]
    # chiselling: bumper tube grooves and end-block bolts
    P += [(cut(cyl((x, 9.5, 31), 'x', 5.3, 1.0, 24), cyl((x, 9.5, 31), 'x', 4.6, 2, 24)), GREY_D) for x in (35.0, 51.5)]
    P.append((bev(57, 72, 12, 22, 19.5, 26, k=1.0), SILVER))                             # lower step behind the block
    P += [(bev(78.2, 78.9, y, y + 1.8, 64, 70, k=0.3), DARK) for y in (87.5, 91.2, 94.9, 98.6)]   # hood side louvres
    P.append((hull([(x, y, hood_top(x, y) + dz) for x in (57.4, 58.4) for y in (24, 102) for dz in (-0.6, 0.35)]), DARK))   # hood/fender seam
    if wheel_on:
        P += wheel(FW, FR, FWID)
    return P

def wing_plane(x, y, lift=1.0):
    """Plane on the fender top under the wing plate: the chord of the crowned hood from WING_X0 to WING_X1."""
    z0, z1 = hood_top(WING_X0, 12), hood_top(WING_X1, 12)
    return z0 + (z1 - z0) * (x - WING_X0) / (WING_X1 - WING_X0) + (y - 12) * 7 / 92 + lift

def wing_hinge():
    a = np.array([WING_X0, WING_Y0, wing_plane(WING_X0, WING_Y0)])
    b = np.array([WING_X1, WING_Y0, wing_plane(WING_X1, WING_Y0)])
    d = (b - a) / np.linalg.norm(b - a)
    return tuple(a), tuple(d)

def wing_pieces():
    """Raised fender panel with its silver chevrons on the hood half. Rigid with the nose half: in robot mode it is on
    the back of the shoulder, where the toy shows its chevron trims."""
    P = []
    outline = [(WING_X0, WING_Y0), (WING_X1, WING_Y0), (WING_X1, 66), (56, 61), (WING_X0, 46)]
    def slab(poly, lo, hi, inset=0.0):
        c = np.mean(poly, 0); pts = []
        for x, y in poly:
            for t in (lo, hi):
                k = inset if t == hi else 0.0
                xx, yy = np.array([x, y]) + (c - np.array([x, y])) * (k / max(1e-6, np.linalg.norm(c - np.array([x, y]))))
                pts.append((xx, yy, wing_plane(xx, yy, t)))
        return hull(pts)
    P.append((slab(outline, 1.0, 3.6, inset=1.2), RED))
    P.append((slab([(41, 29), (60.5, 29), (60.5, 31.5), (41, 31.5)], 3.4, 4.2), GREY_L))           # front edge band
    for off in (0.0, 5.5):                                                                      # silver chevrons
        P.append((slab([(42 + off * 0.4, 36 + off), (46 + off * 0.4, 36 + off), (62, 58.5 + off * 0.2), (62, 62 + off * 0.2)][:4], 3.4, 4.3), CHROME))
    P.append((slab([(58.5, 33), (62, 33), (62, 50), (58.5, 48)], 3.4, 4.1), DARK))                  # vent slot
    return P

def clav_pieces():
    """Shoulder bar: slides 11 mm out of the torso slot; in robot mode it is the joint between chest and shoulder."""
    return [(bev(14, 44.4, 104.5, 119.5, 28, 44, k=1.5), GREY_D)]

RAILS = ((48.5, 37.0), (53.5, 37.0))     # upper-arm telescope rails (X, Z)

def uarm_pieces():
    """Upper arm, fixed half: shoulder block with the two rail bores and the red outer cover (the truck's step).
    The rails and the elbow carriage slide up through it (suitcase handle)."""
    P = []
    blk = cut(bev(44.5, 57.5, 104, 117, 28.5, 43.5, k=2.0), *[cyl((x, 110, z), 'y', 2.1, 20, 16) for x, z in RAILS])
    P.append((blk, BLUE))                                                               # blue behind the cab (truck reference)
    P.append((cut(bev(45.5, 56.5, 103.4, 104.4, 30, 42, k=0.4), *[cyl((x, 104, z), 'y', 2.1, 4, 16) for x, z in RAILS]), GREY))   # bore collar
    P.append((bev(57.6, 59.4, 104, 148, 28.5, 41.5, k=0.6), RED))                        # outer cover / step
    P.append((bev(59.0, 59.4, 128.5, 145, 30.5, 39.5, k=0.3), DARK))                     # step tread
    P += [(bev(59.2, 59.6, y, y + 1.4, 31, 39, k=0.2), CHROME) for y in (129.5, 133.5, 137.5, 141.5)]
    return P

def elb_pieces():
    """Upper arm, sliding half: two rails, the red sleeve and the elbow clevis. Slides 30 mm up the block in robot
    mode (flex-finger latch at both ends), so the elbow sits just under the shoulder like the toy's."""
    P = []
    P += [(cyl((x, 127, z), 'y', 1.8, 46, 16), SILVER) for x, z in RAILS]                 # rails Y 104..150
    P.append((bev(44.6, 57.3, 148.4, 166, 28.5, 43.5, k=2.2), RED))                      # red sleeve (bicep)
    P.append((bev(46, 56, 147.2, 148.6, 30, 42, k=0.4), GREY_D))                         # latch collar
    P.append((bev(44.2, 47, 158, 184.5, 27.5, 40.5, k=1.0), GREY_D))                     # elbow clevis ears
    P.append((bev(55, 57.2, 158, 184.5, 27.5, 40.5, k=1.0), GREY_D))
    P.append((cyl(ELBOW, 'x', 2.5, 13.4, 14), SILVER))
    return P

def farm_pieces(fist=True):
    """Forearm authored in robot pose (pointing +Y from the elbow), then folded up 90 deg for the truck.
    Wide blue gauntlet, red cuff (Rover Mk II); fist=False leaves the fist off (the kit fist goes on instead)."""
    P = []
    P.append((cut(bev(47.4, 54.6, 170, 190, 27, 41, k=1.0), cyl(ELBOW, 'x', 2.9, 9, 14)), GREY_D))      # elbow knuckle
    blk = cut(bev(42.6, 66.8, 188, 222, 20, 51, k=2.5), box(46.5, 64.5, 193.6, 218.8, 19, 29.2))       # pocket: sliding plate
    P.append((blk, BLUE))
    P.append((bev(59.8, 66.8, 168, 190, 20, 50, k=2.0), BLUE))                             # outer elbow guard
    P.append((bev(46.5, 47.2, 193.6, 218.8, 20, 28.6, k=0.2), DARK))                      # slide rails (printed guides)
    P.append((bev(63.8, 64.5, 193.6, 218.8, 20, 28.6, k=0.2), DARK))
    P.append((bev(42.2, 66.8, 188.6, 193.4, 19.4, 51.4, k=1.4), RED))                     # red cuff band
    P.append((bev(52, 59, 189.6, 192.6, 18.8, 19.6, k=0.3), AMBER))
    P.append((bev(42.0, 42.6, 199, 208, 25, 46, k=0.2), DARK))                            # inner panel line
    P.append((bev(42.6, 46.5, 216.5, 217.5, 20.6, 50, k=0.2), DARK))
    P.append((bev(66.8, 67.0, 199, 216, 34, 46, k=0.1), DARK))
    P.append((bev(44.5, 65.5, 221.5, 224, 21, 49, k=0.6), DARK))                          # wrist ring
    if fist:
        fist = cut(bev(45.5, 65.5, 223, 241.5, 20.5, 47.5, k=3.0), cyl((55.5, 232.5, 34), 'z', 3.8, 30, 20),
                   *[box(45, 66, y, y + 0.9, 20, 22.4) for y in (228.5, 232.5, 236.5)])
        P.append((fist, GREY))
        P.append((cyl((55.5, 232.5, 20.3), 'z', 5.0, 0.8, 20) - cyl((55.5, 232.5, 20.3), 'z', 3.8, 2, 20), GREY_D))
        P.append((bev(43.6, 46.0, 226, 237, 28, 41, k=0.9), GREY))                        # thumb
    T = about(ELBOW, (1, 0, 0), 90)
    return [(xform(s_, T), c) for s_, c in P]

FIST_AT = (55.5, 223.0, 34.0)       # our wrist (forearm frame before the fold): fist centre in X and Z, top face in Y

def kit_fists(m):
    """Swap: the Rover Mk II fists (kit 06_Fist A/B, leg scale, kit colours) on the forearms. Placed in the kit's own
    robot orientation (the forearm is authored in that frame) with the fist top on our wrist ring, then folded with the
    forearm. Truck mode: the block at the top of each forearm, beside the stacks, as before."""
    from rover_parts import RoverPart
    TP = leg_place(); fold = about(ELBOW, (1, 0, 0), 90)
    probe = RoverPart('06_Fist_A', TP).solid.bounding_box()
    c = np.array([(probe[0] + probe[3]) / 2, probe[1], (probe[2] + probe[5]) / 2])
    sh = np.array(FIST_AT) - c
    for sd, s in (('A', 1), ('B', -1)):
        rp = RoverPart('06_Fist_' + sd, fold @ move(tuple(sh * [s, 1, 1])) @ TP)
        f = m.parts['farm_' + sd]
        new = kin.Part(f.name, f.parent, [(rp.solid, GREY)], f.role); new.display = rp.display
        m.parts['farm_' + sd] = new
        add_pieces(m, 'farm_' + sd, f.pieces)

def fplate_pieces():
    """Sliding front plate (suitcase-handle slider with a detent). Retracted it sits in the gauntlet's pocket; in robot
    mode it slides 6 mm out of the front and carries the light plate with the yellow disc, as on the toy."""
    P = []
    P.append((bev(47.4, 63.6, 194, 218.4, 19.6, 27.6, k=1.0), BLUE))
    P.append((bev(47.4, 63.6, 194, 218.4, 18.6, 21.0, k=1.2), BLUE))                         # blue face
    P.append((bev(49.5, 61.5, 196.5, 207.5, 17.8, 18.8, k=0.5), GREY_L))                  # light plate
    P.append((cyl((55.5, 202, 17.5), 'z', 3.8, 1.4, 22), GOLD))                            # yellow disc
    P.append((bev(53.0, 58.0, 201.4, 202.6, 16.6, 17.0, k=0.1), DARK))                     # screw slot
    P.append((bev(52, 59, 211, 216, 17.8, 18.8, k=0.3), AMBER))                            # amber light
    P.append((bev(48.4, 50.0, 197.5, 218.4, 27.6, 28.8, k=0.3), GREY_D))                   # detent bumps
    P.append((bev(61.0, 62.6, 197.5, 218.4, 27.6, 28.8, k=0.3), GREY_D))
    T = about(ELBOW, (1, 0, 0), 90)
    return [(xform(s_, T), c) for s_, c in P]

STK_X = 74.3
STK = ((171.0, 5.4, 4.2, 131.0), (183.0, 5.0, 3.8, 123.0))    # (Y, lower tube r, upper tube r, top Z)

def stack_pieces():
    """Twin clear exhaust stacks, lower half: bracket on the gauntlet's outer face, thick lower tubes (bored for
    the upper tubes), heat-shield sleeves and chrome rings. Truck pose."""
    P = []
    X = STK_X
    bores = [cyl((X, y, 77), 'z', ri + 0.3, 42, 24) for y, ro, ri, _ in STK]
    P.append((cut(bev(67.6, 81.3, 163, 191, 50, 60, k=1.2), *[box(80.3, 82.3, y, y + 1.6, 52, 58) for y in (165.5, 169.5, 185, 189)], *bores), BLUE))
    P.append((bev(67.6, 81.3, 162.2, 165.0, 59, 93, k=0.8), BLUE))                        # backing plate (blue panel behind the stacks)
    P += [(bev(69.5, 79.4, 161.6, 162.3, z, z + 1.2, k=0.2), DARK) for z in (66, 74, 82)]
    P.append((bev(80.6, 81.3, 163, 191, 50.8, 59.2, k=0.2), GREY_D))
    clamp = cut(bev(X - 2.2, X + 2.2, 168, 186, 86, 90, k=0.6), *bores)
    P.append((clamp, CHROME))                                                            # tube clamp
    for y, ro, ri, top in STK:
        P.append((cut(cyl((X, y, 75), 'z', ro, 42, 24), cyl((X, y, 77), 'z', ri + 0.3, 42, 24)), CLEAR))   # lower tube Z 54..96
        P.append((cut(cyl((X, y, 62), 'z', ro + 0.8, 5, 24), *bores), CLEAR))
        sl = cut(cyl((X, y, 84), 'z', ro + 0.5, 18, 24), cyl((X, y, 84), 'z', ri + 0.3, 20, 24))   # heat-shield sleeve
        mg = [cut(cyl((X, y, z), 'z', ro + 0.8, 0.5, 24), cyl((X, y, z), 'z', ro + 0.05, 1, 24)) for z in np.arange(76.4, 92.2, 1.6)]
        mg += [xform(box(X + ro - 0.4, X + ro + 1.2, y - 0.25, y + 0.25, 75.6, 92.4), about((X, y, 0), (0, 0, 1), a)) for a in range(0, 360, 15)]
        P.append((cut(sl, union(mg)), SILVER))                                                       # chiselled mesh shield
        for z in (72, 95.2):
            P.append((cut(cyl((X, y, z), 'z', ro + 0.6, 2.4, 24), cyl((X, y, z), 'z', ri + 0.3, 3, 24)), CHROME))
        P.append((cut(cyl((X, y, 75.2), 'z', ro + 1.0, 1.6, 24), cyl((X, y, 75.2), 'z', ri + 0.3, 2, 24)), CHROME))
    return P

def stack_top_pieces():
    """Upper stack tubes with the slanted caps: slide 35 mm down into the lower tubes (telescoping, detent ring)."""
    P = []
    X = STK_X
    for y, ro, ri, top in STK:
        t = cyl((X, y, (92 + top) / 2), 'z', ri, top - 92, 24)
        cap = xform(box(X - 12, X + 12, y - 8, y + 8, top, top + 12), about((X, y, top), (1, 0, 0), -25))
        P.append((t - cap, CLEAR))
        P.append((cyl((X, y, top - 9), 'z', ri + 0.2, 1.4, 24), CHROME))                   # top band
    return P

def leg_place():
    """Kit mm -> truck frame for the legs: robot up = -Y, robot front = -Z (180 deg about X), uniform scale."""
    k = LEG_S
    return np.array([[k, 0, 0, 0], [0, -k, 0, LEG_HIP_Y + KIT_HIP * k], [0, 0, -k, LEG_ZC], [0, 0, 0, 1.0]])

def wheel_kit(key, wn):
    """Kit-frame scale-and-shift for one shin wheel (side A): scaled WHEEL_S on its centre, moved out along its axle
    and along the shin by WHEEL_OFF."""
    from rover_parts import tyre_axis
    c, a, r = tyre_axis(key + '_A')
    off, dy = WHEEL_OFF[wn]
    return move(tuple(c + off * a + np.array([0, dy, 0]))) @ np.diag([WHEEL_S] * 3 + [1.0]) @ move(tuple(-c)), c + off * a + np.array([0, dy, 0]), a, r * WHEEL_S

def wheel_moves(key, wn):
    """Truck -> robot for one shin wheel, two moves. (1) Flip 180 deg on a swing arm whose hinge is set half the camber
    (4.25 deg) off square: one flip lifts the wheel off the road to beside the shin AND turns the axle from square
    (truck) to the kit's 8.5 deg lean (robot). (2) Slide in along the leaning axle into the well. The robot pose is
    the kit pose (scaled wheel); the truck pose has the axle on X and the tyre on the ground, directly below."""
    TP = leg_place()
    Sk, c, a, r = wheel_kit(key, wn)
    cr = TP[:3, :3] @ c + TP[:3, 3]; ar = TP[:3, :3] @ a; ar = ar / np.linalg.norm(ar); rs = LEG_S * r
    d_in = WHEEL_IN[wn]
    c2 = cr + d_in * ar
    p = c2 - np.array([0, 0, c2[2] - rs])
    u = np.array([1.0, 0, 0]) + ar; u = u / np.linalg.norm(u)
    q = (p + c2) / 2; th = WHEEL_FLIP[wn]
    hinge = np.degrees(np.arccos(abs(u[0])))
    v = -d_in * ar
    T = move(v) @ about(q, u, th)
    hub = (np.linalg.inv(T) @ TP @ np.r_[c, 1.0])[:3]            # tyre centre in the authored (truck) pose
    return dict(q=q, u=u, th=th, v=v, T=T, Sk=Sk, r=rs, key=key, hinge=hinge, lift=c2[2] - rs, hub=hub)

WHEELS = {}

def rover_legs():
    """{name: (parent, RoverPart, role)} for thighs, greaves (shins), boots and the two shin wheels, sides A and B."""
    from rover_parts import RoverPart
    TP = leg_place(); F = np.diag([-1.0, 1, 1, 1]); out = {}
    out['pelvis'] = ('torso', RoverPart('03_Pelvis', TP, warp=pelvis_warp), 'torso')
    for sd in 'AB':
        out['thigh_' + sd] = ('torso', RoverPart('07_Thigh_' + sd, TP), 'leg')
        out['shin_' + sd] = ('thigh_' + sd, RoverPart('08_Greave_' + sd, TP), 'leg')
        out['foot_' + sd] = ('shin_' + sd, RoverPart('09_Boot_' + sd, TP), 'leg')           # rigid on the greave: never detaches
    for wn, key in (('whl1_', '11_UpperWheel'), ('whl2_', '12_LowerWheel')):
        if wn not in WHEELS:
            WHEELS[wn] = wheel_moves(key, wn)
        W = WHEELS[wn]; Ti = np.linalg.inv(W['T'])
        out[wn + 'A'] = ('shin_A', RoverPart(key + '_A', Ti @ TP @ W['Sk'], tyre=True), 'wheel')
        out[wn + 'B'] = ('shin_B', RoverPart(key + '_B', F @ Ti @ F @ TP @ F @ W['Sk'] @ F, tyre=True), 'wheel')
    return out

def grown(solid, d=0.5):
    """Solid grown by about d in every direction (union of six shifted copies): cutting with it leaves a print gap."""
    return union([solid] + [solid.translate(list(v)) for v in
                            [(d, 0, 0), (-d, 0, 0), (0, d, 0), (0, -d, 0), (0, 0, d), (0, 0, -d)]])

def thigh_armour(fit):
    """Blue thigh armour (video 2 toy), rigid on the Rover thigh. Truck mode: the deck side beside the pelvis, with the
    gold /// panel behind the cab, plus a deck strip over the thigh top. Robot mode: a broad outer thigh plate.
    `fit` = kit solids it must hug (cut with a 0.5 mm gap)."""
    P = []
    side = px(36, 54, [(198, 50), (198, 86), (204, 92.5), (246, 92.5), (250, 88.5), (250, 50), (246, 46), (202, 46)], k=1.6)
    top = px(LEG_JOIN + 0.5, 38, [(229, 82.6), (229, 89), (232.5, 92.5), (246, 92.5), (250, 88.5), (250, 82.6)], k=1.0)   # meets the other leg's in truck mode
    shell = cut(union([side, top]), grown(fit))
    panel = box(53.2, 55, 206, 242, 55, 84)                                            # recessed gold-stripe panel
    pockets = [box(40, 51, y, y + 12, 91.4, 94) for y in (208, 226)]                   # square deck pockets (video)
    grooves = [box(36, 55, y, y + 0.9, 91.8, 94) for y in (221.5, 239.5)]
    P.append((cut(shell, panel, *pockets, *grooves), BLUE))
    for k in range(3):                                                                 # gold ///
        y = 209 + k * 10
        P.append((hull([(x, yy, z) for x in (53.2, 54.0) for yy, z in ((y, 57), (y + 4, 57), (y + 13, 82), (y + 9, 82))]), GOLD))
    P.append((bev(53.4, 54.0, 206.6, 241.4, 55.6, 56.6, k=0.2), NAVY))
    P += [(bolt((53.6, y, z), 'x', 0.8, 0.8), GREY_D) for y in (203, 245) for z in (52, 86)]
    return P

def calf_armour(fit):
    """Blue calf plate (video 2 toy deck), rigid on the Rover greave: truck deck over the calf, robot calf armour."""
    P = []
    plate = px(LEG_JOIN + 0.5, 57, [(252, 84), (252, 92.5), (255.5, 96), (333, 96), (337, 92.5), (337, 84)], k=1.4)   # meets the other leg's in truck mode
    plate = cut(plate, grown(fit))
    pockets = [box(x - 7, x + 7, y, y + 13, 94.6, 97) for x in (17, 32, 47) for y in (262, 282, 302)]
    rib = [box(18, 57, 322.5, 323.4, 95, 97)]
    P.append((cut(plate, *pockets, *rib), BLUE))
    P += [(bolt((x, y, 95.6), 'z', 0.9, 0.8), GREY_D) for x in (22, 53) for y in (258, 328)]
    P.append((bev(24, 51, 326, 331, 95.4, 96.6, k=0.4), GOLD))                          # gold tail strip
    return P

def hip_skirt(fit):
    """Blue hip skirt (the video's M skirt, outer wings): truck mode, the deck side under the thigh armour from the stack
    block back to the first wheel, down to the bumper line; robot mode, a hip guard in front of the upper thigh. Rigid on the
    torso, cut to hug the pelvis, thigh and greave."""
    P = []
    side = px(26, 62, [(189, 12), (189, 47), (247, 47), (247, 28), (240, 17), (202, 10)], k=2.0)
    side = cut(side, grown(fit))
    panel = box(61.0, 63, 196, 238, 20, 40)                                              # recessed panel
    grooves = [box(55, 63, y, y + 0.9, 12, 46) for y in (203, 222, 238)]
    P.append((cut(side, panel, *grooves), BLUE))
    for k in range(3):                                                                 # gold ///
        y = 201 + k * 10
        P.append((hull([(x, yy, z) for x in (60.6, 61.4) for yy, z in ((y, 22), (y + 4, 22), (y + 11, 38), (y + 7, 38))]), GOLD))
    P += [(bolt((61.6, y, z), 'x', 0.8, 0.8), GREY_D) for y in (194, 242) for z in (15, 42)]
    return P

def calf_cover(fit, sweep):
    """Blue cover over the dark greave outer face above the wheel arms (truck: the deck side over the rear wheels;
    robot: calf side armour behind the wheel wells). Hugs the greave, clear of the arm sweep."""
    P = []
    plate = px(50, 69, [(255, 59), (255, 85), (259, 88.5), (332, 88.5), (336, 85), (336, 59), (332, 56), (259, 56)], k=1.5)
    plate = cut(plate, grown(fit), sweep)
    pockets = [box(60, 70, y, y + 14, 66, 80) for y in (264, 284, 304)]
    P.append((cut(plate, *pockets), BLUE))
    P += [(bolt((68.6, y, z), 'x', 0.8, 0.8), GREY_D) for y in (259, 332) for z in (62, 84)]
    return P

def tail_pieces():
    """Rear of the truck, on the flat boot heel: gold radiator grille and red tail lamps (robot mode: heel plate)."""
    P = [(box(38, 69, 367.9, 370.4, 54, 90), GOLD_D)]
    for k in range(6):
        P.append((box(39, 68, 370.2, 371.0, 56 + k * 5.6, 58.6 + k * 5.6), GOLD))
    for x in (38, 58):
        P.append((box(x, x + 11, 367.9, 370.4, 28, 40), RED_D))
        P.append((box(x + 1.2, x + 9.8, 370.2, 371.0, 29.2, 38.8), RED))
    return P

def _ring(c, u, e, w, r, lev, n=24):
    return [tuple(np.asarray(c) + u * lv + r * (np.cos(t) * e + np.sin(t) * w)) for lv in lev for t in np.linspace(0, 2 * np.pi, n, endpoint=False)]

def _rod(c, u, r, l0, l1, n=24):
    """Cylinder about the line c + u*l, from level l0 to l1."""
    return rod(tuple(np.asarray(c) + u * l0), tuple(np.asarray(c) + u * l1), r, n)

def _verts(solid):
    return solid.to_mesh().vert_properties[:, :3]

PLATE_T, PLATE_GAP, STUD_R, BORE_R = 4.0, 0.4, 3.0, 3.5
AXLE_R = 2.6

def _first_hit(solid, origin, direction):
    """Distance along `direction` from `origin` to the first surface of `solid` (None if it misses)."""
    import trimesh
    ms = solid.to_mesh(); t = trimesh.Trimesh(ms.vert_properties[:, :3], ms.tri_verts, process=False)
    loc, _, _ = t.ray.intersects_location([origin], [direction])
    if not len(loc):
        return None
    return float(np.min((loc - origin) @ direction))

def wheel_link(wn, wheel_solid, shin_solid):
    """Swing arm of one shin wheel (side A, truck pose). The ARM is its own part on the greave: a blue plate between
    tyre and greave, from the hinge pin to an axle stub that carries the wheel. The wheel (a child of the arm) slides
    along that stub. The PIN is a stud on the greave with a mushroom head in a counterbore in the plate; the hinge axis is
    the flip axis, so the plate stays on its stud through the whole flip. Returns the arm, the stud, the bored wheel and
    the volume the plate sweeps (pocketed out of the greave)."""
    W = WHEELS[wn]; q, u, h = W['q'], W['u'], W['hub']
    d_in = WHEEL_IN[wn]
    f = q + ((h - q) @ u) * u; rho = np.linalg.norm(f - h); e = (f - h) / rho; w = np.cross(u, e)
    wv = _verts(wheel_solid)
    s_in = ((wv - h) @ u).min() - max(d_in, 0.0)                          # innermost the wheel face ever gets
    sb = s_in - PLATE_GAP; sa = sb - PLATE_T
    hit_out = _first_hit(wheel_solid, h + u * 60.0, -u)                      # hub cap, from outside
    s_cap = 60.0 - hit_out if hit_out is not None else ((wv - h) @ u).max()
    plate = hull(_ring(h, u, e, w, 7.0, (sa, sb)) + _ring(f, u, e, w, 5.6, (sa, sb)))
    plate = cut(plate, _rod(f, u, BORE_R, sa - 1, sb + 1), _rod(f, u, 5.5, sb - 2.2, sb + 1))
    tip = s_cap - 3.6 - max(d_in, 0.0)                                       # stub tip (truck pose), clear of the cap
    stub = _rod(h, u, AXLE_R, sb - 1.0, tip - 1.6)
    head = _rod(h, u, 3.9, tip - 1.6, tip)
    arm = union([plate, stub, head, _rod(h, u, 7.4, sa, sb)])
    bore = union([_rod(h, u, AXLE_R + 0.5, sb - 0.5, tip + 0.8 + max(d_in, 0.0) + 0.4),
                  _rod(h, u, 4.4, tip - 1.6 - 0.6 - min(d_in, 0.0), tip + 0.8 + max(d_in, 0.0) + 0.4)])
    wheel = cut(wheel_solid, bore)
    # stud on the greave: shaft from inside the greave out to the counterbore, mushroom head in it
    pv = _verts(shin_solid)
    d = pv - f; perp = d - np.outer(d @ u, u); near = np.linalg.norm(perp, axis=1) < 6.0
    lev0 = ((pv[near] - f) @ u).max() if near.any() else sa - 6.0
    stud = union([_rod(f, u, STUD_R, min(lev0, sa) - 5.0, sb - 0.2), _rod(f, u, 4.8, sb - 2.0, sb - 0.2)])
    # volume swept by the plate over the whole flip (hull of consecutive copies), grown for clearance
    pvv = _verts(plate); poly = []
    ang = np.linspace(0, W['th'], 19)
    for a0, a1 in zip(ang[:-1], ang[1:]):
        T0, T1 = about(tuple(q), tuple(u), a0), about(tuple(q), tuple(u), a1)
        poly.append(hull(np.vstack([pvv @ T0[:3, :3].T + T0[:3, 3], pvv @ T1[:3, :3].T + T1[:3, 3]])))
    sweep = grown(union(poly), 0.8)
    return dict(arm=arm, stud=stud, wheel=wheel, sweep=sweep, f=f, rho=rho, sa=sa, sb=sb, tip=tip, s_cap=s_cap)

def add_pieces(m, name, extra):
    """Append (solid, colour) pieces to an existing part, keeping the kit's painted surfaces and adding the new ones."""
    p = m.parts[name]; disp = getattr(p, 'display', None)
    new = kin.Part(name, p.parent, list(p.pieces) + list(extra), p.role)
    if disp:
        disp = list(disp)
        for sol, col in extra:
            ms = sol.to_mesh(); disp.append((np.asarray(ms.vert_properties[:, :3], float), np.asarray(ms.tri_verts), col))
    new.display = disp
    m.parts[name] = new

def attach_wheels(m):
    """Swing arms for the four shin wheels: the greave is pocketed where the plate sweeps, then the stud goes on; the arm is
    a new part between greave and wheel; the wheel gets its axle bore."""
    for wn in ('whl1_', 'whl2_'):
        L = wheel_link(wn, m.parts[wn + 'A'].solid, m.parts['shin_A'].solid)
        an = wn.replace('whl', 'arm')
        for sd, mir in (('A', lambda x: x), ('B', kin.mx)):
            sh = m.parts['shin_' + sd]
            pieces = [(cut(s_, mir(L['sweep'])), c) for s_, c in sh.pieces]
            new = kin.Part(sh.name, sh.parent, [(s_, c) for s_, c in pieces if s_.volume() > 1e-3], sh.role)
            new.display = getattr(sh, 'display', None); m.parts['shin_' + sd] = new
            add_pieces(m, 'shin_' + sd, [(mir(L['stud']), GREY_D)])
            m.add(an + sd, 'shin_' + sd, [(mir(L['arm']), BLUE)], 'leg')
            wp = m.parts[wn + sd]
            nw = kin.Part(wp.name, an + sd, [(mir(L['wheel']), BLUE)], wp.role); nw.display = getattr(wp, 'display', None)
            m.parts[wn + sd] = nw
        LINKS[wn] = L

LINKS = {}

# ================================================================== model
def build(cavities=True):
    m = kin.Model('F: reference truck -> Rover Mk II')
    m.add('torso', None, torso_pieces(), 'torso')
    kit_helmet(m)
    m.add('cab', 'torso', cab_pieces(), 'cab')
    m.add('strip', 'cab', strip_pieces(), 'hood')
    m.add('glink', 'torso', glink_pieces(), 'link')
    m.add('grille', 'glink', grille_pieces(), 'grille')
    m.side('pod_', 'torso', pod_pieces(wheel_on=False), 'pod')
    kit_shoulder_wheels(m)
    m.side('wing_', 'pod_', wing_pieces(), 'pod')
    # shoulder pin: a Ø6.4 rod fixed in each nose half, running inward through a bore in the chest. It keeps the half on the
    # body through the 28 mm slide and, in robot mode, rides in the vertical slot (cut from its swept path) while the half drops.
    m.side('pbar_', 'pod_', [(rod(POD_PIN[0], POD_PIN[1], 3.2, 20), GREY_D)], 'pod')
    m.side('clav_', 'torso', clav_pieces(), 'arm')
    m.side('uarm_', 'clav_', uarm_pieces(), 'arm')
    m.side('elb_', 'uarm_', elb_pieces(), 'arm')
    m.side('farm_', 'elb_', farm_pieces(fist=False), 'arm')
    kit_fists(m)
    m.side('fplate_', 'farm_', fplate_pieces(), 'arm')
    m.side('stack_', 'farm_', stack_pieces(), 'stack')
    m.side('stk2_', 'stack_', stack_top_pieces(), 'stack')
    for name, (parent, rp_, role) in rover_legs().items():
        m.add(name, parent, [(rp_.solid, BLUE)], role)
        m.parts[name].display = rp_.display
    fit_t = union([m.parts[n].solid for n in ('pelvis', 'thigh_A', 'shin_A')])
    m.side('tarm_', 'thigh_', thigh_armour(fit_t), 'leg')
    m.side('carm_', 'shin_', calf_armour(union([m.parts['shin_A'].solid, m.parts['thigh_A'].solid])), 'leg')

    m.side('hskirt_', 'thigh_', hip_skirt(union([m.parts[n].solid for n in ('pelvis', 'thigh_A', 'shin_A', 'tarm_A')])), 'leg')
    m.side('tail_', 'foot_', tail_pieces(), 'leg')

    attach_wheels(m)
    m.side('ccov_', 'shin_', calf_cover(union([m.parts['shin_A'].solid, m.parts['carm_A'].solid]),
                                        union([LINKS['whl1_']['sweep'], LINKS['whl2_']['sweep']])), 'leg')
    hip_axles(m)
    R, S = kin.rot_move, kin.slide_move
    X, Z = (1, 0, 0), (0, 0, 1)
    m.initial = [S('thigh_', (-LEG_JOIN, 0, 0))]            # truck mode: the legs are slid together
    m.stroke('Shoulders', 'nose halves slide out of the nose', S('pod_', (POD_OUT, -POD_FWD, 0)))
    m.stroke('Arms', 'arms slide out of the cab sides', S('clav_', (CLAV_OUT, 0, 0)))
    m.stroke('Arms', 'upper arms telescope shut (suitcase-handle slider, latches)', S('elb_', (0, -ELB_UP, 0)))
    W1, W2 = WHEELS['whl1_'], WHEELS['whl2_']
    m.stroke('Legs', 'shin wheels flip up on their swing arms: square on the road, leaning 8.5° beside the shins',
             R('arm1_', W1['q'], W1['u'], W1['th']), R('arm2_', W2['q'], W2['u'], W2['th']))
    m.stroke('Legs', 'shin wheels slide in along their arm axles into the wells (latch)',
             S('whl1_', (-WHEEL_IN['whl1_'], 0, 0)), S('whl2_', (-WHEEL_IN['whl2_'], 0, 0)))
    m.stroke('Arms', 'forearms swing down off the cab corners (elbows straighten)', R('farm_', ELBOW, X, -90))
    m.stroke('Arms', 'stacks telescope shut', S('stk2_', (0, 0, -STACK_DROP)))
    m.stroke('Arms', 'gauntlet front plates slide out 6 mm (detent)', S('fplate_', (0, 6, 0)))
    m.stroke('Flip', 'turn it over: the underside is the robot front', R('torso', FLIP_PIV, X, 180))
    m.stroke('Legs', 'legs slide apart on their hip axles, out of the skirt housing (detent)', S('thigh_', (LEG_JOIN, 0, 0)))
    m.stroke('Chest', 'grille swings out and over onto the chest', R('glink', GLINK_P, X, 180), R('grille', GLINK_E, X, -90))
    m.stroke('Back', 'hood centre panel slides into the cab', S('strip', (0, STRIP_SLIDE, 0)))
    m.stroke('Head', 'head pops up out of the chest', S('head', (0, -HEAD_UP, 0)))
    m.stroke('Stand', 'stand up', R('torso', STAND_PIV, X, 90))
    m.stroke('Shoulders', 'shoulders close in beside the head', S('pod_', (-POD_IN, 0, 0)))
    m.stroke('Shoulders', 'shoulders drop over the upper arms: robot mode', S('pod_', (0, POD_DROP, 0)))
    if cavities:
        for sd in 'AB':
            carve(m, 'pod_' + sd, [n + sd for n in ('clav_', 'uarm_', 'elb_', 'farm_', 'fplate_', 'stack_', 'stk2_')])
        for sd in 'AB':
            carve(m, 'hskirt_' + sd, [n + sd for n in ('farm_', 'fplate_', 'arm1_')])
            carve(m, 'ccov_' + sd, [n + sd for n in ('arm1_', 'arm2_', 'whl1_', 'whl2_')])
        for tgt in ('torso', 'cab'):
            carve(m, tgt, ['pbar_A', 'pbar_B'], clear=0.6)
        for sd in 'AB':
            carve(m, 'tarm_' + sd, ['hax_' + sd], clear=0.6)
        carve_exact(m, 'pelvis', m.subtree('thigh_A'), clear=0.4, mirror=True)
    return m

def hip_axles(m):
    """Hip axle per side: fixed in the pelvis centre block, through the thigh's hip bore (opened to HIP_BORE_R), with a
    mushroom head outboard of the thigh tongue. The thigh slides LEG_JOIN inward along it (truck mode, legs joined, the
    tongue inside the pelvis pocket) and rotates on it (robot-mode hip). The head is the outward stop at the kit pose."""
    import trimesh
    th = m.parts['thigh_A']
    v = _verts(th.solid); d = np.hypot(v[:, 1] - HIP_Y, v[:, 2] - HIP_Z)
    x_out = v[d < HIP_HEAD_R + 0.8, 0].max()                    # outer face of the tongue round the axle
    h0, h1 = x_out + 0.6, x_out + 2.4
    for sd, mir in (('A', lambda x: x), ('B', kin.mx)):
        t_ = m.parts['thigh_' + sd]
        bore = mir(rod((0.0, HIP_Y, HIP_Z), (60.0, HIP_Y, HIP_Z), HIP_BORE_R, 24))
        new = kin.Part(t_.name, t_.parent, [(cut(s_, bore), c) for s_, c in t_.pieces], t_.role)
        new.display = getattr(t_, 'display', None); m.parts['thigh_' + sd] = new
    m.side('hax_', 'pelvis', [(rod((0.6, HIP_Y, HIP_Z), (h0 + 0.2, HIP_Y, HIP_Z), HIP_AXLE_R, 24), GREY_D),
                              (rod((h0, HIP_Y, HIP_Z), (h1, HIP_Y, HIP_Z), HIP_HEAD_R, 24), GREY_D)], 'leg')

def inside(solid, pts, e=0.02):
    """Which points lie inside a manifold solid: tiny cubes at the points are intersected with it and the survivors found
    (cheap and memory-light, unlike ray tests on a big mesh)."""
    import manifold3d as m3d
    from scipy.spatial import cKDTree
    pts = np.asarray(pts, float)
    if not len(pts):
        return np.zeros(0, bool)
    cube = M.cube([e, e, e], True)
    hit = M.batch_boolean([cube.translate(list(p)) for p in pts], m3d.OpType.Add) ^ solid
    if hit.volume() <= 0:
        return np.zeros(len(pts), bool)
    hv = hit.to_mesh().vert_properties[:, :3]
    return cKDTree(hv).query(pts)[0] < e

def patch_display(old_solid, new_part, disp, pocket):
    """Kit display surfaces after a cut: drop the triangles inside the pocket and add the new walls (faces of the cut
    solid that lie on the pocket boundary), so the viewer shows the cut."""
    out = []
    for vv, ff, col in disp:
        vv = np.asarray(vv, float); ff = np.asarray(ff)
        out.append((vv, ff[~inside(pocket, vv[ff].mean(1))], col))
    nm = new_part.solid.to_mesh(); nv, nf = nm.vert_properties[:, :3], nm.tri_verts
    wall = inside(grown(pocket, 0.05), nv[nf].mean(1))
    if wall.any():
        out.append((nv, nf[wall], GREY_D))
    new_part.display = out

def carve_exact(m, target, movers, clear=0.4, step=1.0, mirror=False):
    """Like carve(), but with the movers' real shapes: each mover solid, clipped to the region where it can meet the
    target and grown by `clear`, is placed in the target's frame at samples no more than `step` mm apart through every
    stroke in which it moves relative to the target, and the union is cut out (mirror=True: movers are side A only and
    the pocket is mirrored for side B). Kit display surfaces are patched too: triangles inside the pocket are dropped and
    the pocket walls are added, so the viewer shows the cut."""
    import manifold3d as m3d, trimesh
    from scipy.spatial import cKDTree
    poses = kin.run(m); ch = m.children()
    tb = m.parts[target].solid.bounding_box(); tlo, thi = np.array(tb[:3]) - 1, np.array(tb[3:]) + 1
    tc = np.array([[x, y, z] for x in (tlo[0], thi[0]) for y in (tlo[1], thi[1]) for z in (tlo[2], thi[2])])
    pockets = []
    for n in movers:
        sv = _verts(m.parts[n].solid)
        for k, (_, _, mv) in enumerate(m.strokes):
            rel = lambda P: np.linalg.inv(P[target]) @ P[n]
            r0, r1 = rel(poses[k]), rel(poses[k + 1])
            if np.allclose(r0, r1, atol=1e-6):
                continue
            a_ = sv @ r0[:3, :3].T + r0[:3, 3]; b_ = sv @ r1[:3, :3].T + r1[:3, 3]
            N = max(2, int(np.ceil(np.abs(b_ - a_).max() / step)))
            Ts = [np.linalg.inv(P[target]) @ P[n] for P in (kin.apply(m, poses[k], mv, t, ch) for t in np.linspace(0, 1, N + 1))]
            W = np.vstack([sv @ T[:3, :3].T + T[:3, 3] for T in Ts])          # swept box over every sample
            if np.any(W.min(0) > thi) or np.any(W.max(0) < tlo):
                continue
            # target box in the mover's frame over the stroke -> clip the mover to it before growing
            q = np.vstack([tc @ np.linalg.inv(T)[:3, :3].T + np.linalg.inv(T)[:3, 3] for T in Ts])
            lo, hi = q.min(0) - 2, q.max(0) + 2
            clip = m.parts[n].solid ^ box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])
            if clip.volume() < 1e-3:
                continue
            g = grown(clip, clear); tgt = m.parts[target].solid
            hits = []
            for T in Ts:                                           # keep only the samples that really cut the target
                c = g.transform(T[:3, :].tolist())
                if (c ^ tgt).volume() > 1e-3:
                    hits.append(c)
            if hits:
                pockets.append(M.batch_boolean(hits, m3d.OpType.Add))
    if not pockets:
        return
    pocket = M.batch_boolean(pockets, m3d.OpType.Add)
    if mirror:
        pocket = pocket + kin.mx(pocket)
    p = m.parts[target]; old = p.solid
    pieces = [(s_ - pocket, c) for s_, c in p.pieces]
    pieces = [(s_, c) for s_, c in pieces if s_.volume() > 1e-3]
    new = kin.Part(target, p.parent, pieces, p.role)
    disp = getattr(p, 'display', None)
    if disp:
        patch_display(old, new, disp, pocket)
    m.parts[target] = new

def carve(m, target, movers, clear=0.8, samples=8):
    """Hollow `target` wherever the movers pass through it during the strokes: every mover piece's bounding box,
    grown by `clear`, is swept between samples in the target's own frame (hull of consecutive positions) and the
    union is subtracted. This is the pocket the shoulder needs inside the fender. Rebuilds the target part."""
    import manifold3d as m3d
    poses = kin.run(m)
    ch = m.children()
    tb = m.parts[target].solid.bounding_box(); tlo, thi = np.array(tb[:3]) - 2, np.array(tb[3:]) + 2
    corners = []
    for n in movers:
        for s_, _ in m.parts[n].pieces:
            b = s_.bounding_box(); lo, hi = np.array(b[:3]) - clear, np.array(b[3:]) + clear
            corners.append((n, np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])))
    hulls = []
    for k, (_, _, mv) in enumerate(m.strokes):
        prev = None
        for t in np.linspace(0, 1, samples + 1):
            P = kin.apply(m, poses[k], mv, t, ch)
            Ti = np.linalg.inv(P[target])
            cur = []
            for n, c in corners:
                T = Ti @ P[n]; cur.append(c @ T[:3, :3].T + T[:3, 3])
            if prev is not None:
                for a, b in zip(prev, cur):
                    pts = np.vstack([a, b])
                    if np.all(pts.max(0) > tlo) and np.all(pts.min(0) < thi) and np.ptp(pts - np.vstack([a, a]), axis=0).max() >= 0:
                        hulls.append(hull(pts))
            prev = cur
    if not hulls:
        return
    pocket = M.batch_boolean(hulls, m3d.OpType.Add)
    p = m.parts[target]
    pieces = [(s_ - pocket, c) for s_, c in p.pieces]
    pieces = [(s_, c) for s_, c in pieces if s_.volume() > 1e-3]
    new = kin.Part(target, p.parent, pieces, p.role)
    if getattr(p, 'display', None):
        patch_display(p.solid, new, p.display, pocket)
    m.parts[target] = new

if __name__ == '__main__':
    import time
    t0 = time.time(); m = build(); print('built', len(m.parts), 'parts', f'{time.time() - t0:.1f}s')
    poses = kin.run(m)
    pairs = kin.rigid_pairs(m, poses)
    print('truck overlaps', {k: round(v) for k, v in kin.overlaps(m, poses[0], pairs, 2).items()})
    print('robot overlaps', {k: round(v) for k, v in kin.overlaps(m, poses[-1], pairs, 2).items()})
    for k, l, w in kin.sweep(m, poses, samples=6, tol=2):
        print(k + 1, l, {a: round(v) for a, v in w.items()} if w else 'clear')
