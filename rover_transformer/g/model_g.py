"""Model G (Rover Mk II sheets): model F's transformation, repainted and restyled to the Rover Mk II robot and truck sheets.

Model F: the reference toy truck first, transformed the way video 2 does it, then restyled to read as Rover Mk II.

Every part is authored where it sits in TRUCK mode (geom.py frame). The strokes run truck -> robot:
the nose halves slide out, the arms slide out of the cab sides and their upper arms telescope shut, the tandem
wheels pivot, the forearms swing down off the cab corners, the legs split, the stacks telescope, the toy is turned
over, the feet unfold, the grille swings onto the chest, the hood panel slides into the cab, the head pops up, the
robot stands up and the nose halves close in and drop over the upper arms as the shoulders (truck orientation kept,
as on the video 2 toy: bumper hooks up, wheel outboard, hood at the back).

    python model_f.py        prints the collision report
"""
import os
import sys
from pathlib import Path
sys.path[:0] = [str(Path(__file__).resolve().parent.parent / 'f')]
import numpy as np
from geom import (M, box, cyl, rod, rprism, about, xform, hull, bev, arch, px, py, pz, union, cut, ribs, wheel, R2T,
                  SILVER, CHROME, GREY_L, GREY, GREY_D, DARK, BLACK, GLASS, AMBER, YELLOW, LAMP_R, CYAN, WHITE)
import rover_parts as RP
# Rover Mk II paint (robot and truck sheets): orange cab / pauldrons / forearm armour, dark green rear body / shins /
# helmet, light grey frames, black glass and joints, chrome, yellow chevrons, amber lamps
ORANGE = (0.925, 0.447, 0.176)
ORANGE_D = (0.66, 0.29, 0.11)
GREEN = (0.125, 0.31, 0.245)
GREEN_D = (0.06, 0.18, 0.145)
YELLOW_D = (0.72, 0.55, 0.10)
RP._MAP.update(O=ORANGE, G=GREEN, B=GREEN_D, J=ORANGE_D)
GLASS_K = (0.05, 0.06, 0.075)          # the sheets' glossy black glass (windshield, chest)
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
    recess = box(-17, 17, GLINK_P[1] - 5.5, 2 * GLINK_P[1] - GLINK_E[1] + 12, 17.5, 31.5)   # grille links + lugs lie here in robot mode
    neck_bore = union([cyl((0, 98.5, 47), 'y', 6.3, 25, 32), cyl((0, 102.5, 47), 'y', 7.8, 17, 32)])
    P.append((cut(chest, recess, neck_bore), GLASS_K))                             # black windshield chest round the grille (robot sheet)
    P.append((cut(waist, recess), GREY_D))
    # link pivot lugs (P) on the chest top edge
    for x0, x1 in ((3, 7), (12, 16), (-7, -3), (-16, -12)):
        P.append((bev(x0, x1, GLINK_P[1] - 5.5, 97, 22.3, 30, k=0.8), ORANGE))       # red: reads as chest under the chin
    P.append((cyl(GLINK_P, 'x', 1.8, 33, 12), SILVER))
    # robot chest: red side panels with amber lamps (truck underside)
    for s in (1, -1):
        P.append((bev(*sorted((s * 32, s * 41.5)), 97, 143, 14, 23, k=1.6), BLACK))
    P.append((cut(bev(-9.5, 9.5, 92.4, 98.5, 36, 58, k=1.2), neck_bore), GREY))   # neck collar
    # Rover Mk II chest flanks: angular plates that sweep up and out to the shoulders beside the grille
    # (truck underside behind the front wheels, so they never show in truck mode)
    back = [(31.8, 100), (46.2, 95.5), (46.2, 119), (37, 137), (31.8, 137)]
    face = [(34, 102.6), (44, 99.0), (44, 118), (36.4, 133.4), (34, 133.4)]
    for s in (1, -1):
        P.append((hull([(s * x, y, z) for x, y in back for z in (15.5, 21.5)] + [(s * x, y, 11.0) for x, y in face]), GLASS_K))
        P.append((hull([(s * x, y, z) for x, y in ((31.8, 99.4), (46.2, 94.9), (46.2, 98.6), (31.8, 103.1)) for z in (11.8, 17.5)]), GREY_L))
        # slanted amber light bar along the bottom of each windshield flank (robot sheet), in a black bezel
        def bar(xa, xb, ya, yb, t, z0):
            return hull([(s * x, y, z) for (x, y) in ((xa, ya), (xb, yb), (xb, yb + t), (xa, ya + t)) for z in (z0, z0 + 1.2)])
        P.append((bar(33.4, 43.8, 121.0, 114.2, 5.6, 10.6), BLACK))
        P.append((bar(34.2, 43.0, 122.0, 116.2, 3.2, 10.0), AMBER))
        P.append((bar(34.2, 41.0, 127.6, 123.0, 1.4, 10.0), AMBER))
        P += [(bolt((s * x, y, 10.6), 'z', 0.6, 0.6), GREY_D) for x in (34.4, 43.2) for y in (102.8,)]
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
    P.append((butt, GREEN))
    P += [(r, GREEN) for r in ribs('z', 88.4, 89.6, -38, 38, 164, 181, n=4, along='v', k=0.3)]
    return P

def head_pieces():
    """Rover-style helmet, authored standing (x right, -y front, z up) and laid face down at the neck."""
    H = []
    sec = lambda z, xw, yf, yb, c=2.5: [(sx * xw, yf + c, z) for sx in (1, -1)] + [(sx * (xw - c), yf, z) for sx in (1, -1)] + \
                                        [(sx * xw, yb - c, z) for sx in (1, -1)] + [(sx * (xw - c), yb, z) for sx in (1, -1)]
    helmet = hull(sec(3.5, 14.5, -11, 16) + sec(21, 15.8, -13.5, 17.5) + sec(29, 14, -11, 15, 3) + sec(34, 10, -6, 10, 3))
    helmet = cut(helmet, box(-10.2, 10.2, -20, -5, 1, 23.5))
    H.append((helmet, GREEN))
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
    H.append((bev(-11.2, 11.2, -15.2, -8, 21.4, 24.8, k=1.2), GREEN))                    # brow
    H.append((hull([(sx * 2.6, -15.6, 22) for sx in (1, -1)] + [(sx * 2.6, -13, 31.5) for sx in (1, -1)] +
                   [(sx * 2.0, 7, 34.6) for sx in (1, -1)] + [(sx * 2.0, -4, 36.2) for sx in (1, -1)]), GREEN))   # crest
    H.append((hull([(sx * 1.1, -16.0, 22.4) for sx in (1, -1)] + [(sx * 1.1, -13.4, 31.8) for sx in (1, -1)] +
                   [(sx * 1.1, -15.0, 22.4) for sx in (1, -1)] + [(sx * 1.1, -12.4, 31.8) for sx in (1, -1)]), YELLOW))   # crest stripe
    for s in (1, -1):
        ant = hull([(s * 13.2, -3, 21), (s * 16.4, -3, 21), (s * 13.2, 5, 21), (s * 16.4, 5, 21),
                    (s * 15.4, 1.5, 46), (s * 16.8, 1.5, 46), (s * 15.4, 5.5, 45), (s * 16.8, 5.5, 45)])
        H.append((ant, GREEN))
        H.append((bev(*sorted((s * 10, s * 15.2)), -13, -3, 3, 15, k=1.2), GREEN))       # cheek guards
        H.append((cyl((s * 16.0, 2, 12.5), 'x', 4.0, 2.6, 16), GREEN))                   # ear discs
        H.append((cyl((s * 17.1, 2, 12.5), 'x', 2.2, 0.8, 16), SILVER))
    return [(R2T(s, 0, 95, 46), c) for s, c in H]

def kit_helmet(m):
    """Swap: the Rover Mk II helmet (kit 02_Helmet, leg scale 1.15, kit colours) on our captive neck post. Its neck pivot
    sits where the old sculpted helmet's base was, so the pop-up and the chest cavity work as before."""
    from rover_parts import RoverPart
    rp = RoverPart('02_Helmet', move(HELMET_SHIFT) @ leg_place())
    post = [(R2T(cyl((0, 1, -5.5), 'z', 5.5, 19, 24), 0, 95, 46), GREY),       # neck post (pops up HEAD_UP)
            (R2T(cyl((0, 1, -14), 'z', 7.0, 2, 24), 0, 95, 46), GREY_D)]       # stop collar, captive in the chest
    m.add('head', 'torso', [(rp.solid, GREEN)], 'head')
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

SHO_K = 1.15                                   # kit 04_UpperArm (pauldron + upper arm), leg/helmet/fist scale
SHO_O = (31.0 - 33.0 * SHO_K, 35.6, 4.0)       # truck: inner face on the grille side, wings forward, crown at hood height
FWR = 19.2                                     # kit shoulder wheel at kit scale: only that fits its seat
FWL_SLIDE = 5.5                                # truck: the wheel arm sits slid out on its pin by this much (clears the fork)
FWH = (82.8967, 43.6532, 19.2)                 # truck front wheel: on the road right under its seat on the pauldron
                                               # (seat = flip of this point about the arm pin once slid back FWL_SLIDE)
HP_Y0, HP_Y1, HP_T = 63.9, 102.0, 3.2          # hood plate behind the pauldron: Y span, thickness
SP_X0, SP_X1 = 83.0, 86.4                      # fender door and arch skirt (side band of the nose)
SP_DROP = 10.4                                 # fender top edge below the hood line at its outer edge
SP_AX = (83.0, 64.6)                           # fender door hinge (X, Y), vertical, at the back corner of the pauldron
SP_ZB = 12.0                                   # fender door bottom (truck step line)
SK_Y0, SK_Y1, SK_ZT = 24.0, 64.2, 64.5         # arch skirt over the front wheel: Y span, top
SK_AX = (87.6, 64.4)                           # skirt hinge (X, Y), vertical, on the door's front edge, outboard
FWL_OUT = 10.0                                 # wheel arm slides a further 10 mm out to flip clear of the pauldron

def sho_T(sd='A'):
    """Kit 04_UpperArm placement in truck mode: kit front -> truck front, kit up -> truck up (the robot's arm raised
    straight forward on the shoulder joint, since the robot lies face down in truck mode)."""
    k = SHO_K; ox, oy, oz = SHO_O
    T = np.array([[k, 0, 0, ox], [0, 0, -k, oy], [0, k, 0, oz - 155 * k], [0, 0, 0, 1.0]])
    if sd == 'B':
        F = np.diag([-1.0, 1, 1, 1]); T = F @ T @ F
    return T

def hood_plate_pieces():
    """Rear half of the nose half's hood (truck): a crowned 3.2 mm plate with the rounded fender shoulder, chrome trim
    and the hood/fender seam. Folds down flat onto the back of the pauldron in robot mode."""
    P = []
    xs = [31.6, 45.0, 58.0, 70.0, 78.0, 82.0, 84.8, 86.4]
    drop = {82.0: 0.9, 84.8: 3.2, 86.4: 7.6}
    pts = []
    for y in (HP_Y0, HP_Y1):
        for x in xs:
            zt = hood_top(min(x, 78.0), y) - drop.get(x, 0.0) - (78.0 - 73.0) / 20 * max(0, min(x, 82) - 78)
            dz = HP_T if x < 84 else 2.4
            pts += [(x, y, zt), (x - (1.2 if x > 84 else 0), y, zt - dz)]
    P.append((hull(pts), ORANGE))
    tp = []
    for x, y in ((47.0, 66), (51.0, 66), (54.5, 99), (60.5, 99)):
        tp += [(x, y, hood_top(x, y) + 1.2), (x, y, hood_top(x, y) - 1.5)]
    P.append((hull(tp), CHROME))
    P.append((hull([(x, y, hood_top(x, y) + dz) for x in (57.4, 58.4) for y in (HP_Y0 + 1, HP_Y1 - 1) for dz in (-0.6, 0.35)]), DARK))
    hy, hz = HP_HINGE
    arm = hull([(x, y, z) for x in (34.0, 40.4) for y, z in ((hy - 1.6, hz - 1.6), (hy + 1.6, hz - 1.6), (hy + 3.5, hz + 2.0),
                                                              (hy, hood_top(34, hy) - HP_T + 0.5), (hy + 6.0, hood_top(34, hy + 6) - HP_T + 0.5))])
    P.append((cut(arm, cyl((37.2, hy, hz), 'x', 1.4, 9, 16)), GREY_D))                        # hinge arm (knuckle)
    P.append((cyl((37.0, hy, hz), 'x', 1.1, 10.4, 14), SILVER))                               # hinge pin through the cheeks
    return P

def _fender_top(y):
    return hood_top(78.0, y) - 1.25 - SP_DROP - 0.4

def side_plate_pieces():
    """Fender door (truck): the nose side from the back of the pauldron to the cab, down to the step line, with the
    hood-side louvres. Hinged on a vertical pin at the pauldron's back corner: in robot mode it swings 90 deg in, flat
    across the back of the pauldron (the arch skirt folded on its outside), under the hood plate."""
    P = []
    y0, y1 = SP_AX[1], HP_Y1
    band = px(SP_X0, SP_X1, [(y0, SP_ZB), (y0, _fender_top(y0)), (y1, _fender_top(y1)), (y1, SP_ZB)], k=0.6)
    P.append((band, ORANGE))
    zt1 = _fender_top(y1)
    P += [(bev(SP_X1 - 0.3, SP_X1 + 0.4, y, y + 1.8, zt1 - 9.5, zt1 - 3.5, k=0.3), DARK) for y in (84.0, 88.0, 92.0, 96.0)]
    P.append((bev(SP_X1 - 0.3, SP_X1 + 0.3, y0 + 1.5, y1 - 1.5, 29.6, 30.4, k=0.1), DARK))      # panel line (skirt bottom)
    P.append((bev(SP_X1 - 0.4, SP_X1 + 0.9, y0 + 1.0, y1 - 1.0, SP_ZB + 1.2, SP_ZB + 4.2, k=0.5), ORANGE))   # rocker bead
    hx, hy = SP_AX                                                                                 # door hinge barrel
    P.append((cut(union([cyl((hx, hy, 53.5), 'z', 2.0, 4.6, 20), bev(hx, hx + 2.4, hy, hy + 3.0, 53.5, 58.1, k=0.3)]),
                  cyl((hx, hy, 53.0), 'z', 1.35, 6, 16)), GREY_D))
    sx, sy = SK_AX                                                                                 # skirt hinge: barrel + pin
    P.append((union([cyl((sx, sy, 38.4), 'z', 1.8, 5.6, 20), bev(SP_X1 - 0.8, sx, sy + 0.2, sy + 2.8, 38.4, 44.0, k=0.3)]), GREY_D))
    P.append((cyl((sx, sy, 32.2), 'z', 0.9, 11.8, 14), SILVER))
    clr = cyl((sx, sy, 31.9), 'z', 2.25, 6.5, 20)                                                  # skirt barrel swings here
    return [(s_ if c == SILVER else cut(s_, clr), c) for s_, c in P]

def skirt_pieces():
    """Arch skirt (truck): the fender over the front wheel, beside the pauldron, with a flared arch. Hinged on the
    door's front edge; folds 180 deg back onto the door's outer face before the wheel flips up."""
    P = []
    W = np.array(FWH); r0 = FWR + 1.6
    sk = px(SP_X0, SP_X1, [(SK_Y0, 30.0), (SK_Y0, SK_ZT), (SK_Y1, SK_ZT), (SK_Y1, 30.0)], k=0.6)
    P.append((cut(sk, cyl((80.0, W[1], W[2]), 'x', r0, 20, 64)), ORANGE))
    fl = arch('x', SP_X1 - 1.0, SP_X1 + 2.0, W[1], W[2], r0, r0 + 3.0, deg0=20, deg1=160, n=18, k=0.8)
    P.append((fl ^ box(70, 95, SK_Y0, SK_Y1, 0, 90), ORANGE))
    P.append((bev(SP_X1 - 0.3, SP_X1 + 0.3, SK_Y0 + 1.5, SK_Y1 - 1.0, SK_ZT - 4.4, SK_ZT - 3.6, k=0.1), DARK))   # seam
    sx, sy = SK_AX
    P.append((cut(union([cyl((sx, sy, 32.4), 'z', 1.8, 5.6, 20), bev(SP_X1 - 0.8, sx, sy - 2.8, sy - 0.2, 32.4, 38.0, k=0.3)]),
                  cyl((sx, sy, 32.0), 'z', 1.25, 7, 16)), GREY_D))
    clr = [cyl((SP_AX[0], SP_AX[1], 52.6), 'z', 2.45, 14, 20), box(80.0, 85.4, 61.4, 70.0, 58.0, 70.0),  # door hinge
           cyl((sx, sy, 37.95), 'z', 2.25, 6.6, 20), cyl((sx, sy, 26.0), 'z', 1.3, 20, 14)]       # door's skirt barrel, pin
    return [(cut(s_, *clr), c) for s_, c in P]

def kit_front_wheels(m, parent):
    """Kit 10_ShoulderWheel A/B at r 24 (the rear-wheel size) on the truck front axle FWH, axle along X, outer face out."""
    from rover_parts import RoverPart, tyre_axis
    for sd, s in (('A', 1), ('B', -1)):
        key = '10_ShoulderWheel_' + sd
        c, a, r = tyre_axis(key)
        k = FWR / r
        tgt = np.array([s, 0.0, 0.0])
        a = a * np.sign(a[0]) * s
        v = np.cross(a, tgt); cth = float(a @ tgt)
        V = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        Rm = np.eye(3) + V + V @ V / (1 + cth)
        T = np.eye(4); T[:3, :3] = k * Rm; T[:3, 3] = np.array(FWH) * [s, 1, 1] - k * Rm @ c
        rp = RoverPart(key, T, tyre=True)
        m.add('fwh_' + sd, parent + sd, [(rp.solid, DARK)], 'pod'); m.parts['fwh_' + sd].display = rp.display

PIV_T = (31.0, 35.6, 4.0 + 39.0 * 1.15)        # kit shoulder axle (33, 194, 0) in truck mode, side A
SHO_OUT = 17.2                                  # shoulders slide out along their axles, clear of the grille
SHO_DROP, ST1 = 62.4, 37.0                      # robot: shoulders drop down the chest sides (two-stage slider)
HP_HINGE = (75.2, 65.0)                         # hood plate hinge (Y, Z) along X, on the cheeks behind the pauldron

def stage_pieces():
    """Stage 1 of the shoulder slider: a tube riding in a channel in the chest."""
    return [(bev(16.4, 25.4, 72.0, 110.0, 55.0, 67.7, k=1.2), GREY)]

def stage2_pieces():
    """Stage 2: the bar in the stage-1 tube, with the shoulder axle across its front end (the pauldron slides out
    along the axle and turns on it) and a stop head inside the pauldron."""
    py_, pz_ = PIV_T[1], PIV_T[2]
    return [(bev(17.9, 23.9, py_ - 4.0, 82.6, 56.5, 66.2, k=1.0), GREY_D),
            (bev(17.9, 23.9, py_ - 4.0, py_ + 4.0, 44.6, 58.0, k=1.0), GREY_D),          # lug down to the axle
            (rod((17.9, py_, pz_), (60.0, py_, pz_), 3.0, 24), SILVER),
            (rod((60.0, py_, pz_), (62.4, py_, pz_), 4.2, 24), GREY_D)]

def fwl_axis():
    """Front wheel flip: 180 deg about the bisector of the kit axle (tilted 14 deg) and X, through the midpoint of the
    kit wheel seat and the truck axle, so the wheel lands square on the road and back on its kit seat."""
    from rover_parts import tyre_axis
    c, a, r = tyre_axis('10_ShoulderWheel_A')
    T = sho_T('A')
    ck = T[:3, :3] @ c + T[:3, 3]
    ak = T[:3, :3] @ a; ak = ak / np.linalg.norm(ak); ak = ak * np.sign(ak[0])
    n = ak + np.array([1.0, 0, 0]); n = n / np.linalg.norm(n)
    return (ck + np.array(FWH)) / 2, n, ck

def fwl_pieces():
    """Swing arm of the front wheel (truck pose, slid out FWL_SLIDE on its pin): a link plate between the wheel and the
    elbow fork, from the hub boss on the wheel axle up to the pin, which runs along the flip axis into the kit bicep."""
    mid, n, ck = fwl_axis()
    W = np.array(FWH); x0, x1 = W[0] - 11.9, W[0] - 8.4                 # plate between the fork (X 70.6) and the tyre
    t = (x0 + x1) / 2 - mid[0]; pv = mid + n * (t / n[0])               # pin axis where it crosses the plate
    plate = hull([(x, W[1] + 4.6 * np.cos(a), z + 4.6 * np.sin(a)) for x in (x0, x1)
                  for z in (W[2], pv[2]) for a in np.linspace(0, 2 * np.pi, 16, endpoint=False)])
    return [(plate, GREY_D),
            (rod((x1 - 0.5, W[1], W[2]), (W[0] - 5.0, W[1], W[2]), 3.6, 20), GREY_D),          # hub boss into the wheel
            (rod(tuple(pv + n * 1.0), tuple(pv - n * 26.0), 1.75, 20), SILVER)]              # pin, in a bore along the bicep


def _disp_mesh(rp):
    import trimesh
    V, F, off = [], [], 0
    for v, f, c in rp.display:
        V.append(np.asarray(v, float)); F.append(np.asarray(f) + off); off += len(v)
    return trimesh.Trimesh(np.vstack(V), np.vstack(F), process=False)

def surf_strip(t, corners, axis, start, proud=0.8, depth=1.2, n=4):
    """Thin plate laid on a kit part's painted surface: `corners` (4 points, 2D, in the plane across `axis`) are cast as
    rays along +axis from `start`; the plate runs from `proud` mm in front of the hit surface to `depth` mm into it
    (sampled n x 2 along the strip so it follows the curve)."""
    i = 'xyz'.index(axis); j = [k for k in range(3) if k != i]
    c = np.asarray(corners, float); pts2 = []
    for a in np.linspace(0, 1, n):
        lo = c[0] + (c[1] - c[0]) * a; hi = c[3] + (c[2] - c[3]) * a
        pts2 += [lo, hi]
    org = np.zeros((len(pts2), 3)); org[:, j[0]] = [p[0] for p in pts2]; org[:, j[1]] = [p[1] for p in pts2]; org[:, i] = start
    d = np.zeros_like(org); d[:, i] = 1.0
    loc, ir, _ = t.ray.intersects_location(org, d, multiple_hits=False)
    hit = np.full(len(org), np.nan); hit[ir] = loc[:, i]
    assert not np.isnan(hit).any(), ('strip misses the surface', corners)
    out = []
    for p_, h in zip(org, hit):
        for dd in (-proud, depth):
            q = p_.copy(); q[i] = h + dd; out.append(tuple(q))
    return hull(out)

KIT_SHO = {}

def kit_shoulders(m):
    """Swap: the Rover Mk II shoulders (kit 04_UpperArm A/B: winged pauldron + upper arm, one part, kit colours) as the
    nose halves: in truck mode the pauldron wings stand beside the grille, the hood and fender plates fold out behind."""
    from rover_parts import RoverPart
    for sd in 'AB':
        rp = RoverPart('04_UpperArm_' + sd, sho_T(sd))
        m.add('sho_' + sd, 'torso', [(rp.solid, ORANGE)], 'pod'); m.parts['sho_' + sd].display = rp.display
        if sd == 'A':
            t = _disp_mesh(rp)
            # slanted light bar on each pauldron front, in a black bezel: the truck headlight beside the grille (truck sheet)
            # and the pauldron light of the robot sheet (the pauldron front is the robot front once the arm swings down)
            lamps = [(surf_strip(t, [(39.0, 60.4), (64.0, 65.8), (64.0, 70.0), (39.0, 64.6)], 'y', -60.0, 0.5, 1.4), BLACK),
                     (surf_strip(t, [(40.4, 61.6), (62.6, 66.4), (62.6, 68.8), (40.4, 64.0)], 'y', -60.0, 1.0, 1.4), AMBER)]
    KIT_SHO['A'] = m.parts['sho_A'].solid
    # bumper end on the front of each upper arm (truck: the silver bumper runs on past the grille under the wing, with an
    # amber fog lamp, hiding the bicep and elbow fork; robot: a silver plate on the front of the upper arm). Cut to hug the
    # kit part with a 0.5 mm print gap.
    fit = grown(KIT_SHO['A'], 0.5)
    be = cut(bev(33.0, 64.0, 13.0, 30.0, 21.0, 36.4, k=1.6), fit)
    lamps += [(be, SILVER),
              (cut(bev(34.0, 63.0, 12.4, 16.0, 21.2, 25.6, k=0.8), fit), BLACK),                   # black lower valance
              (bev(45.0, 58.0, 12.2, 14.0, 29.0, 33.6, k=0.5), BLACK),
              (bev(46.0, 57.0, 11.8, 13.4, 29.8, 32.8, k=0.4), AMBER)]                           # fog lamp
    add_pieces(m, 'sho_A', lamps)
    add_pieces(m, 'sho_B', [(kin.mx(s_), c) for s_, c in lamps])
    for sd in 'AB':
        m.parts['sho_' + sd].parent = 'sst2_' + sd
    mid, n, ck = fwl_axis()
    hy, hz = HP_HINGE
    ax, ay = SP_AX
    brk = [(bev(31.6, 84.0, 62.0, 64.0, 58.5, 65.6, k=0.6), GREY_D),                              # hood-plate hinge block
           (bev(31.6, 33.6, 63.0, hy + 3.0, hz - 3.4, hz + 3.0, k=0.6), GREY_D),                  # hinge cheeks
           (bev(40.8, 42.0, 63.0, hy + 3.0, hz - 3.4, hz + 3.0, k=0.3), GREY_D),
           (union([cyl((ax, ay, 58.5), 'z', 2.0, 7.1, 20), bev(78.0, ax, 61.0, ay + 0.6, 58.5, 65.6, k=0.4)]), GREY_D),  # door hinge
           (cyl((ax, ay, 53.0), 'z', 1.0, 12.6, 14), SILVER)]                                       # door pin
    add_pieces(m, 'sho_A', brk)
    add_pieces(m, 'sho_B', [(kin.mx(s_), c) for s_, c in brk])
    m.side('hpl_', 'sho_', hood_plate_pieces(), 'pod')
    m.side('spl_', 'sho_', side_plate_pieces(), 'pod')
    m.side('skt_', 'spl_', skirt_pieces(), 'pod')
    m.side('fwl_', 'sho_', fwl_pieces(), 'pod')
    kit_front_wheels(m, 'fwl_')

def cab_pieces():
    P = []
    outer = rprism('x', -46, 46, [(104, 52), (157, 52), (157, 111), (113, 111), (104, 89)], 5.5, n=7)   # rounded cab body
    inner = px(-43, 43, [(107, 47), (154, 47), (154, 108), (114.6, 108), (107, 91.5)])
    slot = box(-31.6, 31.6, 101, 109, 73.4, 90.4)
    seams = [box(s * 45.3 - 0.8, s * 45.3 + 0.8, y, y + 0.8, 55, 109) for s in (1, -1) for y in (113.5, 150.5)]

    neck_notch = box(-7.5, 7.5, 103, 108, 50, 54)                                    # head neck post travel
    shell = cut(outer, inner, slot, neck_notch, *seams)
    P.append((shell, ORANGE))
    P.append((rprism('x', -44, 44, [(112, 110.4), (157, 110.4), (157, 116), (114.5, 116)], 4.5, n=6), BLACK))    # black roof cap (truck sheet top view; robot back)
    # cab back = robot backpack: rows of raised red panels with recessed detail (truck shows the top two rows)
    cols = ((-44.2, -15.6), (-14.4, 14.4), (15.6, 44.2))
    rows = ((55.5, 71.6), (72.8, 89.2), (90.6, 99.8), (101.0, 110.0))
    for r, (z0, z1) in enumerate(rows):
        for c, (x0, x1) in enumerate(cols):
            P.append((bev(x0, x1, 156.4, 158.8, z0, z1, k=1.0), ORANGE))
            w, h = x1 - x0, z1 - z0
            if (r + c) % 2 == 0:
                P.append((bev(x0 + 3, x0 + w * 0.62, 158.2, 159.0, z0 + 2.2, z1 - 2.2, k=0.4), ORANGE_D))
                P.append((bev(x0 + w * 0.7, x1 - 3, 158.2, 159.0, z0 + h * 0.55, z1 - 2.2, k=0.3), DARK))
            else:
                P.append((bev(x0 + 3, x1 - 3, 158.2, 159.0, z0 + 2.2, z0 + h * 0.45, k=0.4), ORANGE_D))
                P.append((bev(x0 + w * 0.35, x1 - 3, 158.2, 159.0, z0 + h * 0.6, z1 - 2.2, k=0.3), ORANGE_D))
    for s in (1, -1):
        a, b = sorted((s * 2.6, s * 40.5))
        n = np.array([-22, 9.0]) / np.hypot(22, 9)
        q0, q1 = np.array([104.6, 90.4]), np.array([112.4, 109.4])
        P.append((px(a, b, [tuple(q0), tuple(q1), tuple(q1 + 0.7 * n), tuple(q0 + 0.7 * n)]), GLASS_K))   # windshield
        x0, x1 = sorted((s * 45.7, s * 46.6))
        P.append((px(x0, x1, [(112.0, 89.5), (148.4, 89.5), (148.4, 108.0), (119.6, 108.0)]), GLASS_K))   # raked door window
        x0, x1 = sorted((s * 45.8, s * 46.6))
        P.append((bev(x0, x1, 112.0, 149.0, 59.6, 66.0, k=0.4), BLACK))                # black lower door band (truck sheet)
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
    P.append((frame_bar(-2.8, 2.8, q0, q1), ORANGE))                                      # centre post
    for s in (1, -1):
        a, b = sorted((s * 40.2, s * 45.6))
        P.append((frame_bar(a, b, q0, q1, 1.2), ORANGE))                                  # A-pillars
    P.append((frame_bar(-45.6, 45.6, q1 - 2.6 * (q1 - q0) / np.linalg.norm(q1 - q0), q1, 1.3), ORANGE))   # header
    P.append((frame_bar(-45.6, 45.6, q0, q0 + 1.8 * (q1 - q0) / np.linalg.norm(q1 - q0), 1.0), DARK))  # wiper cowl
    for s in (1, -1):
        x0, x1 = sorted((s * 46.0, s * 46.5))
        P.append((box(x0, x1, 110.8, 111.6, 58, 108), DARK))                              # door outline
        P.append((box(x0, x1, 149.2, 150.0, 58, 108), DARK))
        P.append((box(x0, x1, 110.8, 150.0, 58, 58.8), DARK))
        x0, x1 = sorted((s * 45.2, s * 46.6))
        P.append((bev(x0, x1, 116, 156, 109.6, 110.6, k=0.3), DARK))                      # roof drip rail
    # roof lamp bar with four amber domes, centre housing and the blue beacon
    P.append((bev(-40, 40, 108.0, 126, 114.5, 120.6, k=1.6), BLACK))                       # black roof fairing
    for x in (-27, -9, 9, 27):                                                             # roof light bar (truck sheet)
        P.append((bev(x - 6.4, x + 6.4, 107.4, 110.0, 115.6, 119.8, k=0.8), AMBER))
        P.append((bev(x - 5.6, x + 5.6, 106.8, 108.0, 116.4, 119.0, k=0.4), YELLOW))
    P.append((bev(-30, 30, 128, 154, 115.0, 118.6, k=1.4), BLACK))                         # black roof panel
    P += [(bev(-27, 27, y, y + 1.0, 118.2, 118.9, k=0.2), DARK) for y in (134.0, 141.0, 148.0)]
    return P

def strip_pieces():
    """Centre hood panel (raised centre, Autobot emblem). Slides 45 mm into the cab for robot mode."""
    P = []
    def sec(x, bump):
        t0, t1 = hood_top(0, 24) + bump, hood_top(0, 104) + bump
        return [(x, 24, t0 - 7), (x, 104, t1 - 8.4), (x, 104, t1), (x, 26.5, t0), (x, 24, t0 - 1.8)]
    strip = hull(sec(-31, 0) + sec(-14, 1.6) + sec(14, 1.6) + sec(31, 0))
    P.append((strip, ORANGE))
    def on_top(poly, lift, th=0.7):
        pts = []
        for x, y in poly:
            z = hood_top(0, y) + 1.6 + lift
            pts += [(x, y, z), (x, y, z - th - 1.0)]
        return hull(pts)
    for s_ in (1, -1):
        P.append((on_top([(s_ * 0.0, 29.2), (s_ * 31, 24.6), (s_ * 31, 27.4), (s_ * 0.0, 32.2)], 0.5, th=0.5), CHROME))   # grille surround V
    P.append((on_top([(-13, 36), (13, 36), (15, 100), (-15, 100)], 0.25, th=0.5), BLACK))       # black centre stripe
    for s in (1, -1):
        P.append((on_top([(s * 13.5, 36), (s * 15.0, 36), (s * 16.5, 100), (s * 15.4, 100)], 0.3, th=0.4), ORANGE_D))
    for s in (1, -1):
        a, b = sorted((s * 24, s * 29))
        P.append((on_top([(a, 52), (b, 52), (b, 96), (a, 96)], 0.4, th=0.4), DARK))   # intake slots
    return P

def grille_pieces():
    P = []
    outer = [(-28, 40), (28, 40), (31, 73), (25, 81), (-25, 81), (-31, 73)]
    hole = [(-22.5, 44.6), (22.5, 44.6), (25.2, 70.5), (21.0, 75.6), (-21.0, 75.6), (-25.2, 70.5)]
    frame = cut(py(7, 20, outer, k=1.5), py(6, 17.2, hole))
    P.append((frame, CHROME))
    for z in (46.0, 50.0, 54.0, 58.0, 62.0, 66.0, 70.0):                                    # seven rounded bars
        w = 22.4 + (z + 1.3 - 44.6) * 2.7 / 25.9
        P.append((bev(-w, w, 10.4, 16.8, z, z + 2.4, k=0.9), CHROME))
    P.append((bev(-1.4, 1.4, 10.0, 16.8, 45.0, 75.0, k=0.5), SILVER))                       # centre post
    P.append((bev(-24.5, 24.5, 16.6, 24, 44, 75, k=0.5), BLACK))
    P.append((bev(-30, 30, 19.5, 23.8, 14, 80, k=1), DARK))                                 # back plate
    P.append((bev(-6.5, 6.5, 5.6, 9, 37.5, 45.5, k=0.8), CHROME))                          # bottom tab with two bolts
    for x in (-2.8, 2.8):
        P.append((cyl((x, 5.3, 41.5), 'y', 1.3, 0.9, 10), SILVER))
    # bumper centre: silver push-bar box with the tow recess and two hooks, round lower bar on two posts
    bc = cut(bev(-30.5, 30.5, 2, 20, 21, 40, k=1.6), *[box(*sorted((s_ * 18.5, s_ * 28.5)), 1, 4, 31.0, 36.6) for s_ in (1, -1)])
    P.append((bc, SILVER))
    P.append((bev(-29.5, 29.5, 1.2, 6, 21.4, 29.4, k=0.8), BLACK))                         # black lower valance
    for s_ in (1, -1):                                                                     # amber fog lamps (truck sheet)
        P.append((box(*sorted((s_ * 18.5, s_ * 28.5)), 3.4, 4.4, 31.0, 36.6), BLACK))
        P.append((bev(*sorted((s_ * 19.4, s_ * 27.6)), 2.8, 4.0, 31.8, 35.8, k=0.4), AMBER))
        P.append((arch('x', s_ * 12 - 1.4, s_ * 12 + 1.4, 1.6, 24.0, 2.0, 3.8, deg0=180, deg1=360, n=10, k=0.4), SILVER))   # tow shackles
        P.append((cyl((s_ * 12, 1.6, 25.2), 'x', 1.0, 6.0, 10), GREY_D))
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
        P.append((cut(bar, cyl(GLINK_P, 'x', 2.1, 40, 12)), ORANGE_D))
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
    P.append((body, ORANGE))
    P.append((inner, ORANGE_D))
    # lower fascia under the headlamp (truck) = front face of the shoulder (robot): slots and sockets as on the toy
    P.append((bev(31, 48, 22, 94, 10, 27, k=2.0), ORANGE))
    P += [(bev(34, 45, y, y + 2.2, 9.4, 10.4, k=0.3), DARK) for y in (34, 40, 46)]
    P += [(cyl((39.5, y, 9.9), 'z', 2.4, 1.0, 16), DARK) for y in (60, 72)]
    P.append((bev(33, 46, 80, 93, 9.6, 10.6, k=0.6), ORANGE_D))
    P.append((arch('x', 74, 80, FW[1], FW[2], 33.5, 37.8, deg0=-10, deg1=190, n=16, k=1.0), ORANGE))   # fender flare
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
    P.append((slab(outline, 1.0, 3.6, inset=1.2), ORANGE))
    P.append((slab([(41, 29), (60.5, 29), (60.5, 31.5), (41, 31.5)], 3.4, 4.2), GREY_L))           # front edge band
    for off in (0.0, 5.5):                                                                      # silver chevrons
        P.append((slab([(42 + off * 0.4, 36 + off), (46 + off * 0.4, 36 + off), (62, 58.5 + off * 0.2), (62, 62 + off * 0.2)][:4], 3.4, 4.3), CHROME))
    P.append((slab([(58.5, 33), (62, 33), (62, 50), (58.5, 48)], 3.4, 4.1), DARK))                  # vent slot
    return P

CLAV_MOVE = (22.5, 0.0, 14.85)          # arms slide out (and up) of the cab sides: robot elbow on the kit elbow
ELB_MOVE = (0.0, -44.35, 0.0)           # upper-arm telescope (suitcase handle): up the kit bicep axis into the bicep
RAILS = ((42.5, 34.0), (47.5, 34.0))     # telescope rails (X, Z), truck: inside the bicep's section in robot mode

def clav_pieces():
    """Shoulder slider: a bar riding in a diagonal slot in the chest, with the rail block on its outer end (under the
    cab door in truck mode). Slides CLAV_MOVE out; in robot mode the block sits inside the top of the kit bicep and the
    bar is the short grey joint between chest and arm under the pauldron."""
    P = []
    z0, z1 = 28.45, 39.55
    P.append((bev(13.5, 39.0, 106, 117.5, z0, z1, k=1.2), GREY_D))      # front face 2 mm back: the hood plate folds past it
    blk = cut(bev(38.5, 56.0, 104, 117.5, z0, z1, k=1.6), *[cyl((x, 111, z), 'y', 2.1, 20, 16) for x, z in RAILS])
    P.append((blk, GREEN))
    P.append((bev(55.8, 57.0, 104.4, 117.1, z0 + 0.6, z1 - 0.6, k=0.5), ORANGE))               # step cover
    P += [(bev(56.8, 57.2, y, y + 1.2, z0 + 2.0, z1 - 2.0, k=0.2), CHROME) for y in (106.5, 110.0, 113.5)]
    return P

def uarm_pieces():
    return []

def elb_pieces():
    """Upper arm, sliding half: two rails through the shoulder block and the red elbow clevis with its pin. All of it
    fits the kit bicep's bottom section, so in robot mode it telescopes up into the bicep (latch at both ends)."""
    P = []
    P += [(cyl((x, 136.5, z), 'y', 1.8, 57, 16), SILVER) for x, z in RAILS]                # rails Y 108..165
    P.append((bev(40.7, 57.5, 162, 167, 28.6, 39.4, k=1.2), ORANGE))                          # clevis bridge
    P.append((bev(54.7, 57.5, 166.6, 184.5, 28.6, 39.4, k=1.0), ORANGE))                      # clevis ears
    P.append((bev(44.5, 47.3, 166.6, 184.5, 28.6, 39.4, k=1.0), ORANGE))
    P += [(bev(57.3, 57.7, y, y + 1.0, 30.5, 37.5, k=0.2), DARK) for y in (172.0, 175.0)]
    P.append((cyl(ELBOW, 'x', 2.5, 13.0, 14), SILVER))
    return P

def farm_pieces(fist=True):
    """Forearm authored in robot pose (pointing +Y from the elbow), then folded up 90 deg for the truck.
    Wide blue gauntlet, red cuff (Rover Mk II); fist=False leaves the fist off (the kit fist goes on instead)."""
    P = []
    P.append((cut(bev(47.4, 54.6, 170, 190, 27, 41, k=1.0), cyl(ELBOW, 'x', 2.9, 9, 14)), GREY_D))      # elbow knuckle
    blk = cut(bev(42.6, 66.8, 188, 222, 20, 51, k=2.5), box(46.5, 64.5, 193.6, 218.8, 19, 29.2))       # pocket: sliding plate
    P.append((blk, ORANGE))
    P.append((bev(59.8, 66.8, 168, 190, 20, 50, k=2.0), ORANGE))                            # outer elbow guard
    P.append((bev(46.5, 47.2, 193.6, 218.8, 20, 28.6, k=0.2), DARK))                      # slide rails (printed guides)
    P.append((bev(63.8, 64.5, 193.6, 218.8, 20, 28.6, k=0.2), DARK))
    P.append((bev(42.2, 66.8, 188.6, 193.4, 19.4, 51.4, k=1.4), DARK))                       # dark cuff band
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
    P.append((bev(47.4, 63.6, 194, 218.4, 19.6, 27.6, k=1.0), DARK))
    P.append((bev(47.4, 63.6, 194, 218.4, 18.6, 21.0, k=1.2), GREY_D))                        # dark face
    P.append((bev(49.5, 61.5, 196.5, 207.5, 17.8, 18.8, k=0.5), GREY_L))                  # light plate
    P += [(bev(50.6, 60.4, y, y + 1.2, 17.2, 17.9, k=0.2), GREY_D) for y in (198.6, 201.4, 204.2)]   # vents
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
    P.append((cut(bev(67.6, 81.3, 163, 191, 50, 60, k=1.2), *[box(80.3, 82.3, y, y + 1.6, 52, 58) for y in (165.5, 169.5, 185, 189)], *bores), SILVER))
    P.append((bev(67.6, 81.3, 162.2, 165.0, 59, 93, k=0.8), GREY_D))                       # backing plate behind the stacks
    P += [(bev(69.5, 79.4, 161.6, 162.3, z, z + 1.2, k=0.2), DARK) for z in (66, 74, 82)]
    P.append((bev(80.6, 81.3, 163, 191, 50.8, 59.2, k=0.2), GREY_D))
    clamp = cut(bev(X - 2.2, X + 2.2, 168, 186, 86, 90, k=0.6), *bores)
    P.append((clamp, CHROME))                                                            # tube clamp
    for y, ro, ri, top in STK:
        P.append((cut(cyl((X, y, 75), 'z', ro, 42, 24), cyl((X, y, 77), 'z', ri + 0.3, 42, 24)), CHROME))   # lower tube Z 54..96
        P.append((cut(cyl((X, y, 62), 'z', ro + 0.8, 5, 24), *bores), CHROME))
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
        P.append((t - cap, CHROME))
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
    P.append((cut(shell, panel, *pockets, *grooves), GREEN))
    for k in range(3):                                                                 # gold ///
        y = 209 + k * 10
        P.append((hull([(x, yy, z) for x in (53.2, 54.0) for yy, z in ((y, 57), (y + 4, 57), (y + 13, 82), (y + 9, 82))]), YELLOW))
    P.append((bev(53.4, 54.0, 206.6, 241.4, 55.6, 56.6, k=0.2), GREEN_D))
    P += [(bolt((53.6, y, z), 'x', 0.8, 0.8), GREY_D) for y in (203, 245) for z in (52, 86)]
    return P

def calf_armour(fit):
    """Blue calf plate (video 2 toy deck), rigid on the Rover greave: truck deck over the calf, robot calf armour."""
    P = []
    plate = px(LEG_JOIN + 0.5, 57, [(252, 84), (252, 92.5), (255.5, 96), (333, 96), (337, 92.5), (337, 84)], k=1.4)   # meets the other leg's in truck mode
    plate = cut(plate, grown(fit))
    pockets = [box(x - 7, x + 7, y, y + 13, 94.6, 97) for x in (17, 32, 47) for y in (262, 282, 302)]
    rib = [box(18, 57, 322.5, 323.4, 95, 97)]
    P.append((cut(plate, *pockets, *rib), GREEN))
    P += [(bolt((x, y, 95.6), 'z', 0.9, 0.8), GREY_D) for x in (22, 53) for y in (258, 328)]
    P.append((bev(24, 51, 326, 331, 95.4, 96.6, k=0.4), YELLOW))                          # gold tail strip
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
    P.append((cut(side, panel, *grooves), GREY_L))
    for k in range(3):                                                                 # gold ///
        y = 201 + k * 10
        P.append((hull([(x, yy, z) for x in (60.6, 61.4) for yy, z in ((y, 22), (y + 4, 22), (y + 11, 38), (y + 7, 38))]), YELLOW))
    P += [(bolt((61.6, y, z), 'x', 0.8, 0.8), GREY_D) for y in (194, 242) for z in (15, 42)]
    # robot front of the thigh guard (truck underside): raised armour panel with vents and a yellow tab (robot sheet thighs)
    zf = lambda y: 10.0 + (y - 202.0) * 7.0 / 38.0
    def on_face(x0, x1, y0, y1, lo, hi):
        return hull([(x, y, zf(y) - d) for x in (x0, x1) for y in (y0, y1) for d in (lo, hi)])
    P.append((cut(on_face(31.0, 57.0, 205.0, 237.0, 1.0, -0.6), grown(fit)), GREY))
    P += [(on_face(35.0, 53.0, y, y + 1.2, 1.3, 0.9), GREY_D) for y in (210.0, 213.0, 216.0)]
    P.append((on_face(41.0, 47.0, 226.0, 233.0, 1.4, 0.9), YELLOW))
    P += [(on_face(x - 1.0, x + 1.0, 229.0, 231.0, 1.4, 0.9), GREY_D) for x in (35.0, 53.0)]
    return P

def calf_cover(fit, sweep):
    """Blue cover over the dark greave outer face above the wheel arms (truck: the deck side over the rear wheels;
    robot: calf side armour behind the wheel wells). Hugs the greave, clear of the arm sweep."""
    P = []
    plate = px(50, 69, [(255, 59), (255, 85), (259, 88.5), (332, 88.5), (336, 85), (336, 59), (332, 56), (259, 56)], k=1.5)
    plate = cut(plate, grown(fit), sweep)
    pockets = [box(60, 70, y, y + 14, 66, 80) for y in (264, 284, 304)]
    P.append((cut(plate, *pockets), GREEN))
    P += [(bolt((68.6, y, z), 'x', 0.8, 0.8), GREY_D) for y in (259, 332) for z in (62, 84)]
    return P

def tail_pieces():
    """Rear of the truck, on the flat boot heel: gold radiator grille and red tail lamps (robot mode: heel plate)."""
    P = [(box(38, 69, 367.9, 370.4, 54, 90), BLACK)]
    for k in range(4):                                                                     # yellow light bar
        P.append((box(41, 66, 370.2, 371.0, 60 + k * 6.0, 63.6 + k * 6.0), YELLOW))
    P.append((box(38, 69, 367.9, 370.4, 26, 42), BLACK))
    P.append((box(40, 67, 370.2, 371.0, 30.5, 37.5), LAMP_R))                               # red tail lamp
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
            m.add(an + sd, 'shin_' + sd, [(mir(L['arm']), GREEN)], 'leg')
            wp = m.parts[wn + sd]
            nw = kin.Part(wp.name, an + sd, [(mir(L['wheel']), GREEN)], wp.role); nw.display = getattr(wp, 'display', None)
            m.parts[wn + sd] = nw
        LINKS[wn] = L

LINKS = {}

# ================================================================== model
def build(cavities=True):
    m = kin.Model('G: Rover Mk II truck -> robot')
    m.add('torso', None, torso_pieces(), 'torso')
    kit_helmet(m)
    m.add('cab', 'torso', cab_pieces(), 'cab')
    m.add('strip', 'cab', strip_pieces(), 'hood')
    m.add('glink', 'torso', glink_pieces(), 'link')
    m.add('grille', 'glink', grille_pieces(), 'grille')
    m.side('sst1_', 'torso', stage_pieces(), 'pod')
    m.side('sst2_', 'sst1_', stage2_pieces(), 'pod')
    kit_shoulders(m)
    m.side('clav_', 'torso', clav_pieces(), 'arm')
    m.side('elb_', 'clav_', elb_pieces(), 'arm')
    m.side('farm_', 'elb_', farm_pieces(fist=False), 'arm')
    kit_fists(m)
    m.side('fplate_', 'farm_', fplate_pieces(), 'arm')
    m.side('stack_', 'farm_', stack_pieces(), 'stack')
    m.side('stk2_', 'stack_', stack_top_pieces(), 'stack')
    for name, (parent, rp_, role) in rover_legs().items():
        m.add(name, parent, [(rp_.solid, GREEN)], role)
        m.parts[name].display = rp_.display
    from rover_parts import RoverPart
    tb = _disp_mesh(RoverPart('09_Boot_A', leg_place()))
    toe = [(surf_strip(tb, [(47.0, 356.8), (64.0, 356.8), (64.0, 363.6), (47.0, 363.6)], 'z', -30.0, 0.4, 1.4), BLACK)]
    toe += [(surf_strip(tb, [(48.4, y0), (62.6, y0), (62.6, y0 + 2.0), (48.4, y0 + 2.0)], 'z', -30.0, 0.9, 1.4), AMBER)
            for y0 in (357.6, 361.0)]                                                           # amber toe lights (robot sheet)
    add_pieces(m, 'foot_A', toe)
    add_pieces(m, 'foot_B', [(kin.mx(s_), c) for s_, c in toe])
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
    m.stroke('Shoulders', 'shoulders slide out along their axles, clear of the grille', S('sho_', (SHO_OUT, 0, 0)))
    m.stroke('Shoulders', 'arch skirts fold back onto the fender doors', R('skt_', (SK_AX[0], SK_AX[1], 0), Z, 180))
    FM, FN, _ = fwl_axis()
    m.stroke('Shoulders', 'fender doors swing in behind the pauldrons; front-wheel arms slide out on their pins',
             R('spl_', (SP_AX[0], SP_AX[1], 0), Z, 90), S('fwl_', tuple(FN * FWL_OUT)))
    m.stroke('Shoulders', 'front wheels flip up beside the pauldrons (swing arms)', R('fwl_', tuple(FM), tuple(FN), -180))
    m.stroke('Shoulders', 'hood plates fold down onto the backs of the pauldrons; wheels slide in onto their seats (latch)',
             R('hpl_', (0, HP_HINGE[0], HP_HINGE[1]), X, -90), S('fwl_', tuple(-FN * (FWL_SLIDE + FWL_OUT))))
    m.stroke('Arms', 'arms slide out (and up) of the cab sides', S('clav_', CLAV_MOVE))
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
    m.stroke('Shoulders', 'arms swing down on the shoulder axles', R('sho_', PIV_T, X, 90))
    m.stroke('Shoulders', 'shoulders drop down the chest sides (two-stage slider, latches)',
             S('sst1_', (0, ST1, 0)), S('sst2_', (0, SHO_DROP - ST1, 0)))
    m.stroke('Arms', 'upper arms telescope up into the biceps (suitcase-handle slider, latches)', S('elb_', ELB_MOVE))
    if cavities:
        for sd in 'AB':
            carve(m, 'hskirt_' + sd, [n + sd for n in ('farm_', 'fplate_', 'arm1_')])
            carve(m, 'ccov_' + sd, [n + sd for n in ('arm1_', 'arm2_', 'whl1_', 'whl2_')])
        for sd in 'AB':
            carve(m, 'tarm_' + sd, ['hax_' + sd], clear=0.6)
        carve_exact(m, 'pelvis', m.subtree('thigh_A'), clear=0.4, mirror=True)
        for tgt in ('torso', 'cab'):                                   # shoulder slider channels, arm slider slots
            carve(m, tgt, [n + sd for n in ('sst1_', 'sst2_', 'clav_') for sd in 'AB'], clear=0.4)
        for sd in 'AB':
            carve(m, 'sst1_' + sd, ['sst2_' + sd], clear=0.4)
            carve(m, 'clav_' + sd, ['fwl_' + sd], clear=0.4)
        carve_exact(m, 'sho_A', ['sst2_A', 'clav_A', 'elb_A', 'fwl_A', 'hpl_A', 'spl_A', 'skt_A'], clear=0.4, twin='sho_B')
        fit_forearms(m)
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

def fit_forearms(m):
    """Robot mode: the forearm's elbow end sits in the kit bicep (the knuckle in the fork gap, round the pin). Every
    other forearm piece is trimmed by the bicep (convex hull of the kit arm below the pauldron, grown 0.4) at its final
    pose and all the way along the telescope (the forearm rises straight up the bicep axis, so the sweep of a convex
    body is the hull of its two ends), so the bicep's flared elbow end slides down past the forearm's outer guard."""
    poses = kin.run(m); P0, P1 = poses[-2], poses[-1]
    v = _verts(KIT_SHO['A'])
    prox = hull([tuple(p) for p in v[v[:, 2] < 4.0 + 1.15 * 32.0]])
    for sd, mir in (('A', lambda s_: s_), ('B', kin.mx)):
        f = m.parts['farm_' + sd]
        ends = [mir(prox).transform((np.linalg.inv(P['farm_' + sd]) @ P['sho_' + sd])[:3, :].tolist()) for P in (P0, P1)]
        cutter = grown(hull([tuple(p) for e in ends for p in _verts(e)]), 0.4)
        e = np.array(ELBOW) * [1 if sd == 'A' else -1, 1, 1]
        pieces = []
        for s_, c in f.pieces:
            b = np.array(s_.bounding_box()).reshape(2, 3)
            knuckle = np.all(b[0] < e) and np.all(b[1] > e) and np.ptp(b, axis=0).max() < 25
            if os.environ.get('FIT_DEBUG'):
                print('farm', sd, b.round(1).tolist(), 'knuckle' if knuckle else '', round((s_ ^ cutter).volume(), 1))
            pieces.append((s_ if knuckle else s_ - cutter, c))
        pieces = [(s_, c) for s_, c in pieces if s_.volume() > 1e-3]
        new = kin.Part(f.name, f.parent, pieces, f.role)
        if getattr(f, 'display', None):
            patch_display(f.solid, new, f.display, cutter)
        m.parts['farm_' + sd] = new

def carve_exact(m, target, movers, clear=0.4, step=1.0, mirror=False, twin=None):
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
    if twin:
        q = m.parts[twin]; tw = kin.mx(pocket)
        new = kin.Part(twin, q.parent, [(s_ - tw, c) for s_, c in q.pieces if (s_ - tw).volume() > 1e-3], q.role)
        if getattr(q, 'display', None):
            patch_display(q.solid, new, q.display, tw)
        m.parts[twin] = new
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
