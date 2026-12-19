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

# ------------------------------------------------------------------ key dimensions (truck frame, mm)
HOOD_Y0, HOOD_Y1 = 13.0, 104.0          # hood front / windshield base
FW = (62.5, 73.0, 29.0)                 # front wheel centre (side A)
FR, FWID = 29.0, 25.0
RW1, RW2 = 250.0, 313.0                 # rear wheel centres (Y)
RR, RWID, RX = 29.5, 25.0, 62.0
WPIV_Z = 43.25                          # rear wheel pivot height: wheel centre goes 29.5 -> 57 (180 deg)
KNEE = 250.0
SOLE = 366.0                            # robot sole plane (truck Y): gold blocks and toe bottoms

POD_OUT, POD_FWD = 28.0, 6.0           # nose halves slide out of the nose (and 6 forward)
POD_IN, POD_DROP = 6.0, 37.0            # robot mode: shoulders close in, then drop over the upper arms
CLAV_OUT = 11.0                         # arms slide out of the cab sides
ELB_UP = 28.0                           # upper arm telescopes shut (suitcase-handle slider)
ELBOW = (51.0, 178.0, 34.0)             # side A, truck pose (before the telescope closes)
GLINK_P = (0.0, 87.5, 26.0)             # grille link pivot on the chest (robot grille sits right under the chin)
GLINK_E = (0.0, 28.0, 26.0)             # link to grille hinge
STACK_DROP = 35.4                       # upper stack tubes telescope into the lower ones
STRIP_SLIDE = 45.0
ANKLE_OUT = 6.4                         # ankle plates slide out of the shins over the empty toe pockets
HIP_OUT = 3.4                           # legs slide apart on the hip rails (suitcase-handle slider, latch)
WING_X0, WING_X1, WING_Y0 = 38.0, 64.0, 26.0   # raised fender panel on the hood half (side A, pod frame)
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
    pelvis = union([bev(-40, 40, 176, 190, 24, 66, k=2.5), bev(-30, 30, 186, 196, 24, 66, k=2.5)])
    core = union([chest, waist, pelvis])
    slots = union([box(14, 40.6, 103.5, 120.5, 27.5, 44.5), box(-40.6, -14, 103.5, 120.5, 27.5, 44.5)])
    recess = box(-17, 17, GLINK_P[1] - 5.5, 2 * GLINK_P[1] - GLINK_E[1] + 12, 17.5, 31.5)   # grille links + lugs lie here in robot mode
    neck_bore = union([cyl((0, 98.5, 47), 'y', 6.3, 25, 32), cyl((0, 102.5, 47), 'y', 7.8, 17, 32)])
    P.append((cut(chest, slots, recess, neck_bore), RED))                              # red chest round the grille (reference)
    P.append((cut(union([waist, pelvis]), recess), GREY_D))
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
    # blue pelvis band with the raised crotch plate
    belt = bev(-41, 41, 182, 196.4, 16.0, 25, k=2.4)
    P.append((belt, BLUE))
    crotch = hull([(x, y, z) for x, y in ((-13, 182.6), (13, 182.6), (8, 196.8), (-8, 196.8)) for z in (15.6, 16.6)] +
                  [(x, y, 12.8) for x, y in ((-10, 184.4), (10, 184.4), (6, 195.0), (-6, 195.0))])
    P.append((cut(crotch, box(-0.4, 0.4, 184, 196, 12, 14), box(-9, 9, 188.6, 189.4, 12, 13.8)), BLUE))
    P += [(bolt((x, 186.2, 12.6), 'z', 0.8, 0.6), GREY_D) for x in (-6, 6)]
    for s_ in (1, -1):
        P.append((bev(*sorted((s_ * 17, s_ * 38.5)), 184.4, 194.6, 15.2, 16.2, k=0.6), NAVY))    # chiselled hip recess
        P.append((cyl((s_ * 31, 189.5, 15.0), 'z', 3.2, 1.0, 16), SILVER))                       # hip joint caps
        P.append((cyl((s_ * 31, 189.5, 14.4), 'z', 1.4, 0.6, 8), GREY_D))
    # butt plate: the short deck between the cab and the legs in truck mode
    butt = bev(-42, 42, 159, 192, 66, 90, k=2)
    butt = cut(butt, box(-38, 38, 163, 189, 89.2, 91))
    P.append((butt, BLUE))
    P += [(r, BLUE) for r in ribs('z', 88.4, 89.6, -38, 38, 164, 188, n=4, along='v', k=0.3)]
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

def pod_pieces():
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

def farm_pieces():
    """Forearm authored in robot pose (pointing +Y from the elbow), then folded up 90 deg for the truck.
    Wide blue gauntlet, grey fist with a through-hole (video 2), red cuff (Rover Mk II)."""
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
    fist = cut(bev(45.5, 65.5, 223, 241.5, 20.5, 47.5, k=3.0), cyl((55.5, 232.5, 34), 'z', 3.8, 30, 20),
               *[box(45, 66, y, y + 0.9, 20, 22.4) for y in (228.5, 232.5, 236.5)])
    P.append((fist, GREY))
    P.append((cyl((55.5, 232.5, 20.3), 'z', 5.0, 0.8, 20) - cyl((55.5, 232.5, 20.3), 'z', 3.8, 2, 20), GREY_D))
    P.append((bev(43.6, 46.0, 226, 237, 28, 41, k=0.9), GREY))                            # thumb
    T = about(ELBOW, (1, 0, 0), 90)
    return [(xform(s_, T), c) for s_, c in P]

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

def _deck_poly(z0, z1, r=5.0, n=7):
    """X-Z section of a leg half: inner edge X 3, outer edge X 48, outer top edge rounded by r."""
    arc = [(48 - r + r * np.cos(t), z1 - r + r * np.sin(t)) for t in np.linspace(0, np.pi / 2, n)]
    return [(3, z0), (48, z0)] + arc + [(3, z1)]

def thigh_pieces():
    P = []
    P.append((bev(6, 45, 197.5, 250, 25, 82, k=2), GREY))
    deck = cut(py(197.2, 249.2, _deck_poly(76, 90), k=1.2), box(8, 44, 201, 245, 89.2, 91), cyl((23, 227, 90), 'z', 3.2, 10, 18))
    P.append((deck, BLUE))
    P += [(r, BLUE) for r in ribs('z', 88.4, 89.5, 8.5, 43.5, 202, 244, n=5, along='v', k=0.3)]
    P.append((cyl((23, 227, 85.5), 'z', 3.2, 1.2, 18), BLACK))
    P.append((bev(3, 8.6, 197.6, 249, 89.2, 93.0, k=1.0), BLUE))                         # centre spine half
    P += [(bev(3.6, 8.0, y, y + 2.4, 92.6, 93.4, k=0.3), GREY_D) for y in (205, 220, 235)]
    P.append((cyl((41, 203, 92.8), 'z', 3.2, 6, 18), BLUE))
    P.append((cyl((41, 203, 96.0), 'z', 4.0, 1.4, 18), BLUE))
    P.append((bev(44, 48, 197.2, 250, 26, 84.5, k=1.2), BLUE))
    P.append((bev(3, 7, 197.2, 250, 26, 86, k=1.0), BLUE))
    gold = px(47.4, 48.4, [(199, 56), (240, 56), (240, 76), (206, 76)])
    gold = cut(gold, *[px(48.0, 48.6, [(y0, 56.5), (y0 + 2.2, 56.5), (y0 + 8.2, 75.5), (y0 + 6, 75.5)]) for y0 in (207, 215, 223, 231)])
    P.append((gold, GOLD))
    P.append((cyl((48.2, 238.5, 78.5), 'x', 3.2, 1.4, 18), CHROME))
    P.append((bev(47.4, 48.4, 198, 226, 33, 50.5, k=0.4), GOLD))
    P.append((cyl((48.3, 206, 41.5), 'x', 4.8, 0.6, 20), DARK))
    P.append((cyl((48.45, 206, 41.5), 'x', 3.0, 0.5, 20), GOLD))
    # robot front: light grey thigh plate with an amber stripe, hip knuckle
    # robot front (reference): slim silver thigh between a blue hip-skirt panel and a blue inner strip
    col = rprism('y', 199.5, 238, [(13, 26.4), (15, 21.4), (18.6, 18.4), (31.4, 18.4), (35, 21.4), (37, 26.4)], 2.2, n=5)
    col = cut(col, *[box(12, 38, y, y + 0.9, 17, 19.4) for y in (206, 212, 218, 224, 230)])        # chiselled rings
    P.append((col, SILVER))
    P.append((rprism('y', 201.5, 204.5, [(19, 18.6), (20.5, 17.6), (29.5, 17.6), (31, 18.6)], 0.6, n=3), GREY_D))
    P.append((cyl((10.4, 219, 22.0), 'y', 2.2, 30, 16), GREY_D))                              # piston housing
    P.append((cyl((10.4, 233, 22.0), 'y', 1.3, 8, 12), CHROME))                               # piston rod
    skirt = [(36.4, 198.2), (48.4, 198.2), (48.4, 236), (44.6, 236), (38.2, 214)]
    P.append((pz(19.0, 26.0, skirt, k=1.0), BLUE))                                            # hip skirt panel
    P.append((pz(18.4, 19.4, [(40.6, 202), (42.8, 202), (47.6, 222), (45.4, 222)]), GOLD))   # gold stripe
    P.append((pz(18.4, 19.4, [(37.4, 200.2), (39.2, 200.2), (39.2, 205.2), (37.4, 205.2)]), GREY_D))
    P += [(bolt((x, 201.0, 18.6), 'z', 0.8, 0.6), GREY_D) for x in (45.6,)]
    P.append((bev(4, 11.4, 199.5, 236, 21.0, 26.0, k=1.0), BLUE))                              # inner strip
    P.append((bev(10, 41, 238, 249, 17.9, 22, k=1.2), GREY_D))                                 # thigh-knee collar
    P += [(bolt((x, 243.5, 17.6), 'z', 0.9, 0.6), SILVER) for x in (14, 37)]
    P.append((bev(12, 38, 197.2, 200, 32, 60, k=1.2), DARK))
    return P

def shin_pieces():
    P = []
    core = py(250.6, 343, _deck_poly(24, 90), k=1.6)
    core = cut(core, box(2, 49, 322, 344, 82, 91), box(8, 44, 255, 316, 89.2, 91), cyl((23, 276, 90), 'z', 3.2, 10, 18),
               box(5.5, 44.5, 315, 344, 21, 30.7), box(6, 44, 315.6, 344, 30.5, 37.5), box(47, 49, 268, 296, 62, 79), box(47, 49, 303, 319, 62, 79),
               box(46.9, 49, 256, 341, 58.4, 60.2))
    P.append((core, BLUE))
    P += [(r, BLUE) for r in ribs('z', 88.4, 89.5, 8.5, 43.5, 256, 315, n=6, along='v', k=0.3)]
    P.append((cyl((23, 276, 85.5), 'z', 3.2, 1.2, 18), BLACK))
    P.append((bev(3, 8.6, 251, 300.5, 89.2, 93.0, k=1.0), BLUE))                         # centre spine half
    P += [(bev(3.6, 8.0, y, y + 2.4, 92.6, 93.4, k=0.3), GREY_D) for y in (262, 277, 292)]
    P.append((bev(3, 21, 300, 343, 80, 92, k=1.2), BLUE))                               # hitch spine half
    P += [(r, BLUE) for r in ribs('z', 81.4, 82.6, 23, 44, 325, 340, n=3, along='v', k=0.3)]
    # robot front (reference): blue knee armour, silver mesh pad, blue vent block with square holes
    knee = hull([(x, y, 24.4) for x in (8.6, 42.4) for y in (263.6, 285.5)] +
                [(x, y, 18.6) for x in (12.5, 38.5) for y in (265.5, 283.5)] + [(x, y, 16.2) for x in (20, 31) for y in (267, 279)])
    knee = cut(knee, box(8, 43, 273.2, 274.0, 15, 19.4), box(25.1, 25.9, 266, 273.4, 15, 19.4))
    P.append((knee, BLUE))                                                                # sculpted kneecap
    P += [(bolt((x, 280.5, 20.4), 'z', 0.8, 0.6), GREY_D) for x in (13, 38)]
    # faceted shin guard (reference): V ridge down the lower shin, flaring toward the ankle, mesh pad inset, three vents
    def gsec(y, f):
        return [(3.6 - f * 0.4, y, 24.4), (3.6 - f * 0.4, y, 22.2 - f), (14, y, 19.6 - f), (25.5, y, 18.6 - f),
                (37, y, 19.6 - f), (47.4 + f * 0.2, y, 22.2 - f), (47.4 + f * 0.2, y, 24.4)]
    guard = hull(gsec(286.2, 0.0) + gsec(314.4, 1.2))
    guard = cut(guard, box(12.6, 38.4, 287.6, 306.4, 15, 22.0), *[box(x, x + 5.6, 309.8, 313.4, 15, 22.6) for x in (13.5, 22.7, 31.9)])
    P.append((guard, BLUE))
    P.append((mesh_z(13, 38, 288, 306, 20.6, 22.0, pitch=1.6), SILVER))                   # chiselled mesh pad
    P += [(box(x, x + 5.6, 309.8, 313.4, 22.6, 23.2), BLACK) for x in (13.5, 22.7, 31.9)]
    P += [(bev(x, x + 0.7, 263, 314, 23.6, 24.4, k=0.1), NAVY) for x in (6.2, 44.2)]   # chiselled shin edges
    P.append((cyl((25.5, 257.5, 22.5), 'x', 5.6, 34, 28), GREY))                         # knee cylinder (video 2)
    P.append((bev(19, 32, 251.6, 263, 16.4, 18.6, k=0.6), GREY_D))
    P += [(bev(x, x + 2, 253, 261, 17.8, 18.8, k=0.3), NAVY) for x in (14, 35)]
    # outer side: recessed panel and the two wheel-pivot bosses
    P.append((bev(46.2, 47.4, 268, 296, 62, 79, k=0.3), NAVY))                         # recessed panel floors
    P.append((bev(46.2, 47.4, 303, 319, 62, 79, k=0.3), NAVY))
    for y0 in (272, 278, 284):
        P.append((bev(46.6, 47.8, y0, y0 + 3, 65, 76, k=0.3), DARK))                     # vent slots
    for y in (RW1, RW2):
        P.append((cyl((48.1, y, WPIV_Z), 'x', 6.5, 0.6, 20), DARK))
    return P

def rwheel_pieces(y):
    P = wheel((RX, y, RR), RR, RWID)
    P.append((bev(49.2, 50.2, y - 9, y + 9, RR - 4, WPIV_Z + 5, k=0.4), DARK))           # pivot arm
    return P

def _pill(x0, x1, y0, y1, r, n=5):
    """Top-view outline of a block with its two rear (+Y) corners rounded by r."""
    pts = [(x0, y0), (x1, y0)]
    for a in np.linspace(0, np.pi / 2, n):
        pts.append((x1 - r + r * np.cos(a), y1 - r + r * np.sin(a)))
    for a in np.linspace(np.pi / 2, np.pi, n):
        pts.append((x0 + r + r * np.cos(a), y1 - r + r * np.sin(a)))
    return pts

def foot_pieces():
    P = []
    toe_slot = union([box(5.5, 44.5, 315, 367, 21, 30.7), box(44, 63, 342.6, 367, 21, 30.7)])
    pocket = box(6, 44, 342, 356.8, 30.5, 37.5)                                      # ankle plate stored here (truck)
    port = cyl((0, 362, 53), 'y', 6.2, 16, 24)
    body = cut(bev(3, 62, 343, 358.5, 22.5, 82, k=2), toe_slot, pocket)
    P.append((body, BLUE))
    P.append((bev(58, 71, 343, 359.5, 38, 88, k=1.5), BLUE))                            # rear corner guard
    # gold radiator: rounded finned block standing 8 mm proud of the rear face (the robot heel)
    P.append((bev(28, 56, 352, 362.5, 43, 66, k=1.0), GOLD_D))                          # dark core behind the fins
    for k_, z in enumerate((41.6, 46.4, 51.0, 55.6, 60.2)):
        th = 4.6 if k_ in (0, 4) else 3.4
        z0 = z if k_ < 4 else 67.4 - th
        P.append((pz(z0, z0 + th, _pill(26, 58, 352, 366, 5.0), k=0.9), GOLD))
    P.append((bev(26.4, 30, 352, 365, 41.6, 67.4, k=1.2), GOLD))                         # end caps
    P.append((bev(54, 57.6, 352, 365, 41.6, 67.4, k=1.2), GOLD))
    # tail-lamp bar under the radiator
    P.append((bev(27, 58, 357, 363.6, 31.8, 40.2, k=0.9), BLACK))
    for x, c in ((32.2, LAMP_R), (42.5, RED_D), (52.8, LAMP_R)):
        P.append((bev(x - 3.6, x + 3.6, 362.6, 364.6, 32.8, 39.2, k=0.6), c))
    # hitch spine half with half of the round tow port, and half of the bottom tow box
    P.append((cut(bev(3, 21, 343, 361, 31, 88, k=1.2), port), BLUE))
    P.append((cut(cyl((0, 356.5, 53), 'y', 8.6, 3.0, 24), cyl((0, 356.5, 53), 'y', 6.2, 4, 24), box(-20, 2.6, 340, 370, 0, 100)), GREY_D))
    P.append((cut(cyl((0, 362, 53), 'y', 8.4, 2.0, 24), port, box(-20, 2.6, 340, 370, 0, 100)), SILVER))
    P.append((cut(box(2.6, 7, 350, 351.5, 46, 60), box(-20, 2.6, 340, 370, 0, 100)), BLACK))
    P.append((bev(3, 19.5, 352, 363.6, 31.4, 38, k=0.8), BLACK))
    P.append((bev(6, 16, 362.8, 364.4, 32.8, 36.6, k=0.4), GREY_D))
    # ankle guard on the outer corner (robot front, above the wide instep)
    ag = hull([(x, y, z) for x in (57.2, 69.6) for y, z in ((344.4, 37.6), (357.6, 37.6), (357.6, 31.4), (344.4, 35.2))])
    P.append((cut(ag, box(56, 71, 350.6, 351.4, 30, 36.2)), BLUE))
    P.append((bolt((63.4, 354.6, 31.6), 'z', 0.9, 0.6), GREY_D))
    P = [(cut(s_, pocket), c) for s_, c in P]
    return [(s_, c) for s_, c in P if s_.volume() > 1e-3]

def ankle_pieces():
    """Ankle plate: stored in a pocket over the toe slot (truck), slides 6.4 mm out over the empty toe pocket in robot
    mode so the ankle reads solid (suitcase-handle slider, detent). Chisel detail is cut in, nothing stands proud."""
    P = []
    pl = bev(6.4, 43.6, 316.4, 356.4, 31.1, 37.1, k=1.0)
    pl = cut(pl, box(5, 45, 329.6, 330.4, 30, 31.8), box(5, 45, 343.6, 344.4, 30, 31.8),
             box(14.6, 15.4, 317, 329.6, 30, 31.8), box(34.6, 35.4, 317, 329.6, 30, 31.8),
             cyl((25, 350.2, 31.1), 'z', 5.0, 1.6, 24) - cyl((25, 350.2, 31.1), 'z', 4.2, 2, 24),
             *[cyl((x, 337, 31.1), 'z', 1.1, 1.6, 10) for x in (11, 39)])
    P.append((pl, BLUE))
    P.append((cyl((25, 350.2, 31.6), 'z', 3.6, 0.6, 24), GREY))                          # round boss (recessed)
    P += [(cyl((x, 337, 31.8), 'z', 0.8, 0.6, 8), GREY_D) for x in (11, 39)]               # recessed bolts
    return P

def toe_pieces():
    """Toe flap authored in robot pose (sticking forward), stored flat under the shin for the truck."""
    P = []
    plate = hull([(x, y, z) for x in (6, 44) for y, z in ((358, 22), (366, 22), (366, -27), (361, -27), (358, -21))])
    plate = cut(plate, box(5, 45, 356, 359.4, -12, 18),                                 # instep lowered: toe cap stands proud
                *[box(x, x + 0.8, 357, 358.7, -21, -12) for x in (17, 32.2)], box(9, 41, 359, 360.1, 4, 4.8))
    P.append((plate, BLUE))                                                               # blue feet (reference)
    P.append((bev(20, 30, 358.8, 359.8, -8, 12, k=0.4), GREY))
    P += [(bolt((x, 357.9, -16.5), 'y', 0.8, 0.6), GREY_D) for x in (10.5, 39.5)]
    wide = hull([(x, y, z) for x in (44, 57.4) for y, z in ((358, 22), (358, 5))] + [(x, y, z) for x in (44, 58.6) for y, z in ((366, 22), (366, 0))])
    P.append((cut(wide, box(43, 60, 357, 359.0, 9, 9.8)), BLUE))                          # wide outer instep
    P.append((bolt((51.5, 358.0, 15), 'y', 0.8, 0.6), GREY_D))
    P.append((hull([(x, y, z) for x in (7, 43) for y, z in ((361.2, -27.6), (366, -27.6), (366, -19), (358.8, -19))]), BLUE))
    T = about((0, SOLE, 22), (1, 0, 0), -90)
    return [(xform(s, T), c) for s, c in P]

# ================================================================== model
def build(cavities=True):
    m = kin.Model('F: reference truck -> Rover Mk II')
    m.add('torso', None, torso_pieces(), 'torso')
    m.add('head', 'torso', head_pieces(), 'head')
    m.add('cab', 'torso', cab_pieces(), 'cab')
    m.add('strip', 'cab', strip_pieces(), 'hood')
    m.add('glink', 'torso', glink_pieces(), 'link')
    m.add('grille', 'glink', grille_pieces(), 'grille')
    m.side('pod_', 'torso', pod_pieces(), 'pod')
    m.side('wing_', 'pod_', wing_pieces(), 'pod')
    m.side('clav_', 'torso', clav_pieces(), 'arm')
    m.side('uarm_', 'clav_', uarm_pieces(), 'arm')
    m.side('elb_', 'uarm_', elb_pieces(), 'arm')
    m.side('farm_', 'elb_', farm_pieces(), 'arm')
    m.side('fplate_', 'farm_', fplate_pieces(), 'arm')
    m.side('stack_', 'farm_', stack_pieces(), 'stack')
    m.side('stk2_', 'stack_', stack_top_pieces(), 'stack')
    m.side('thigh_', 'torso', thigh_pieces(), 'leg')
    m.side('shin_', 'thigh_', shin_pieces(), 'leg')
    m.side('whl1_', 'shin_', rwheel_pieces(RW1), 'wheel')
    m.side('whl2_', 'shin_', rwheel_pieces(RW2), 'wheel')
    m.side('foot_', 'shin_', foot_pieces(), 'leg')
    m.side('toe_', 'foot_', toe_pieces(), 'leg')
    m.side('ankle_', 'shin_', ankle_pieces(), 'leg')

    R, S = kin.rot_move, kin.slide_move
    X, Z = (1, 0, 0), (0, 0, 1)
    m.stroke('Shoulders', 'nose halves slide out of the nose', S('pod_', (POD_OUT, -POD_FWD, 0)))
    m.stroke('Arms', 'arms slide out of the cab sides', S('clav_', (CLAV_OUT, 0, 0)))
    m.stroke('Arms', 'upper arms telescope shut (suitcase-handle slider, latches)', S('elb_', (0, -ELB_UP, 0)))
    m.stroke('Legs', 'tandem wheels pivot 180° to the middle of the legs', R('whl1_', (RX, RW1, WPIV_Z), X, -180), R('whl2_', (RX, RW2, WPIV_Z), X, -180))
    m.stroke('Arms', 'forearms swing down off the cab corners (elbows straighten)', R('farm_', ELBOW, X, -90))
    m.stroke('Arms', 'stacks telescope shut', S('stk2_', (0, 0, -STACK_DROP)))
    m.stroke('Legs', 'legs slide apart on the hip rails (suitcase-handle slider, latch)', S('thigh_', (HIP_OUT, 0, 0)))
    m.stroke('Legs', 'rear chassis splits into two legs', R('thigh_', (25, 190, 45), Z, -6))
    m.stroke('Arms', 'gauntlet front plates slide out 6 mm (detent)', S('fplate_', (0, 6, 0)))
    m.stroke('Flip', 'turn it over: the underside is the robot front', R('torso', FLIP_PIV, X, 180))
    m.stroke('Legs', 'feet unfold', R('toe_', (25, SOLE, 22), X, 90))
    m.stroke('Legs', 'ankle plates slide out over the toe pockets (detent)', S('ankle_', (0, 0, -ANKLE_OUT)))
    m.stroke('Chest', 'grille swings out and over onto the chest', R('glink', GLINK_P, X, 180), R('grille', GLINK_E, X, -90))
    m.stroke('Back', 'hood centre panel slides into the cab', S('strip', (0, STRIP_SLIDE, 0)))
    m.stroke('Head', 'head pops up out of the chest', S('head', (0, -HEAD_UP, 0)))
    m.stroke('Stand', 'stand up', R('torso', STAND_PIV, X, 90))
    m.stroke('Shoulders', 'shoulders close in beside the head', S('pod_', (-POD_IN, 0, 0)))
    m.stroke('Shoulders', 'shoulders drop over the upper arms: robot mode', S('pod_', (0, POD_DROP, 0)))
    if cavities:
        for sd in 'AB':
            carve(m, 'pod_' + sd, [n + sd for n in ('clav_', 'uarm_', 'elb_', 'farm_', 'fplate_', 'stack_', 'stk2_')])
    return m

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
    m.parts[target] = kin.Part(target, p.parent, pieces, p.role)

if __name__ == '__main__':
    import time
    t0 = time.time(); m = build(); print('built', len(m.parts), 'parts', f'{time.time() - t0:.1f}s')
    poses = kin.run(m)
    pairs = kin.rigid_pairs(m, poses)
    print('truck overlaps', {k: round(v) for k, v in kin.overlaps(m, poses[0], pairs, 2).items()})
    print('robot overlaps', {k: round(v) for k, v in kin.overlaps(m, poses[-1], pairs, 2).items()})
    for k, l, w in kin.sweep(m, poses, samples=6, tol=2):
        print(k + 1, l, {a: round(v) for a, v in w.items()} if w else 'clear')
