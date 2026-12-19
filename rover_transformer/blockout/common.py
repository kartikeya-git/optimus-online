"""Parts shared by both concepts (x1.6 Rover proportions, robot mode, +X side; the -X side
is mirrored). Each function adds parts to a Model and returns nothing."""
import numpy as np
from kin import box, cyl, shell, rot, move, M
from palette import *

def frame_map(src_p, src_d, dst_p, dst_d):
    """Rigid transform taking the line (src_p, src_d) onto (dst_p, dst_d)."""
    a = np.asarray(src_d, float); a /= np.linalg.norm(a)
    b = np.asarray(dst_d, float); b /= np.linalg.norm(b)
    v = np.cross(a, b); c = a @ b
    if np.linalg.norm(v) < 1e-9:
        perp = np.cross(a, [1, 0, 0] if abs(a[0]) < 0.9 else [0, 1, 0])
        Rm = np.eye(3) if c > 0 else rot(perp, 180)
    else:
        Rm = rot(v, np.degrees(np.arccos(np.clip(c, -1, 1))))
    T = np.eye(4); T[:3, :3] = Rm
    return move(dst_p) @ T @ move(-np.asarray(src_p, float))

def legs(m, pelvis_parent=None, fifth_on_back=False, pelvis_y=(-26, 26)):
    """Pelvis, thighs, greaves with two wheels each, knee shields, deck wings, heels, toes.
    fifth_on_back: the 5th-wheel halves are on the calves (concept B, legs face down in truck);
    otherwise they are on the back of the knee shields (concept A)."""
    m.add('pelvis', pelvis_parent, [(box(-36, 36, pelvis_y[0], pelvis_y[1], 207, 249), DARK)])
    m.side('thigh_', 'pelvis', [(box(4, 40, -20, 20, 152, 203), GREY)])
    greave = [(box(1, 50, -28, 24, 36, 148), BLUE)]
    if fifth_on_back:
        disc = cyl((0, 24.75, 120), 'y', 30, 1.5) ^ box(2, 46, 24, 25.5, 80, 160)
        greave.append((disc, DARK))
    m.side('greave_', 'thigh_', greave)
    knee = [(box(6, 46, -36, -33, 96, 166), WHITE)]
    if not fifth_on_back:
        disc = cyl((52, -31.25, 131), 'y', 30, 3.5) ^ box(6, 46, -33, -29.5, 96, 166)
        knee += [(box(6, 46, -33, -29.5, 96, 166), GREY), (disc, DARK)]
    m.side('knee_', 'greave_', knee, role='fifth')
    for n, z in (('wheel1_', 121), ('wheel2_', 64)):
        m.side(n, 'greave_', [(cyl((67, 11, z), 'x', 27, 22), TYRE), (cyl((67, 11, z), 'x', 13, 23), SILVER)], role='wheel')
    wy = (24.5, 28) if fifth_on_back else (-32, -28.5)
    m.side('wing_', 'greave_', [(box(18, 50, wy[0], wy[1], 40, 94), BLUE)])
    m.side('heel_', 'greave_', [(shell((6, 48, -20, 26, 0, 34), (10, 44, -21, 22, 3, 31)), SILVER),
                                (box(12, 24, 26, 27.5, 6, 30), LAMP_R), (box(30, 42, 26, 27.5, 6, 30), LAMP_R)])
    m.side('toe_', 'heel_', [(box(11, 43, -62, -21, 4, 24), RED)])

def chest_pieces():
    """Rover radiator chest: grille, lamp blocks, bumper bar. Same part in both concepts."""
    p = [(box(-28, 28, -50, -22, 281, 338), SILVER),
         (box(28, 52, -46, -22, 281, 338), RED), (box(-52, -28, -46, -22, 281, 338), RED),
         (box(31, 49, -48, -46, 314, 334), LAMP), (box(-49, -31, -48, -46, 314, 334), LAMP),
         (box(-52, 52, -52, -22, 256, 280), SILVER),
         (box(40, 50, -53, -52, 262, 274), LAMP), (box(-50, -40, -53, -52, 262, 274), LAMP)]
    for x in (-20, -10, 0, 10, 20):
        p.append((box(x - 2, x + 2, -51.5, -50, 286, 334), DARK))
    return p

def pod(m, parent, carrier):
    """Shoulder pod: wheel, crown (fender), shoulder-back plate, dogleg blade."""
    m.side('pod_', parent, [(carrier, DARK),
                            (box(86, 116, -12, 40, 337, 362), RED),
                            (box(86, 118, 41, 47, 280, 334), RED)])
    m.side('fwheel_', 'pod_', [(cyl((102, 11, 306), 'x', 27, 22), TYRE), (cyl((102, 11, 306), 'x', 13, 23), SILVER)], role='wheel')
    m.side('blade_', 'pod_', [(box(88, 116, 24, 30, 363, 399), WHITE)])

BLADE_HINGE = (0, 35.5, 366.5)   # 180-degree flip lands the blade on the shoulder back, in line with the fender top

def arm(m, parent):
    m.side('bicep_', parent, [(box(62, 96, -20, 16, 238, 277), RED)])
    m.side('gauntlet_', 'bicep_', [(shell((70, 106, -24, 16, 176, 236), (76, 100, -18, 10, 175, 208)), SILVER),
                                   (box(106, 107.5, -18, 10, 184, 228), LAMP)])
    m.side('fist_', 'gauntlet_', [(box(78, 98, -16, 8, 156, 186), DARK)])

def stack_pieces(c, axis, length=100, r=7):
    c = np.asarray(c, float); a = {'x': np.array([1., 0, 0]), 'y': np.array([0, 1., 0]), 'z': np.array([0, 0, 1.])}[axis[-1]]
    sgn = -1 if axis.startswith('-') else 1
    top = c + sgn * a * (length / 2 - 6)
    return [(cyl(c, axis[-1], r, length), CHROME), (cyl(top, axis[-1], r + 1.5, 8), CHROME),
            (cyl(c - sgn * a * (length / 2 - 22), axis[-1], r + 1.5, 26), SILVER)]
