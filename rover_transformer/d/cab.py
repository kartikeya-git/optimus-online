"""The cab and the two exhaust stacks: new parts sculpted in the Rover's own design language
(chamfered tiers, raked glass, vent packs, amber lamps) in the Rover's own palette.
Authored in the TRUCK frame (x across, y_t rearward, z up) where the design is judged, then
carried to the robot frame by `to_robot`."""
import numpy as np
from kin import box, cyl, M
from sculpt import bev, hull, vents, loft, xform
import kin

RED = (0.78, 0.12, 0.10); RED_D = (0.52, 0.08, 0.07)
NAVY = (0.07, 0.13, 0.34); BLUE = (0.13, 0.26, 0.62)
D0 = (0.09, 0.10, 0.12); D1 = (0.20, 0.22, 0.25); D2 = (0.28, 0.30, 0.31); G3 = (0.43, 0.47, 0.49)
LG = (0.70, 0.72, 0.72); WH = (0.86, 0.85, 0.81); AMB = (0.92, 0.64, 0.28); AMB_L = (0.98, 0.75, 0.40)
GLASS = (0.10, 0.20, 0.30); CHR = (0.82, 0.85, 0.88); TAIL = (0.85, 0.10, 0.08)

ZOFF = 52.0
STOW = 90.0          # the cab rides this far up the back in robot mode (robot z)
W = 72.0             # half width
Y0, Y1 = 152.0, 232.0   # truck y of the windscreen foot and the rear wall
FLOOR, BELT, ROOF = 101.0, 128.0, 153.0

def to_robot(stowed=True):
    """4x4: truck-frame coordinates -> robot frame (cab stowed up the back, or deployed)."""
    T = np.eye(4)
    T[:3, :3] = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
    T[:3, 3] = [0, -ZOFF, 400.0 + (STOW if stowed else 0.0)]
    return T

def prism(poly, x0, x1):
    """Convex prism: polygon in (y, z) extruded across x0..x1."""
    return hull([(x, y, z) for x in (x0, x1) for y, z in poly])

def cab():
    P = []
    # ---- lower body: door and sill tiers
    P.append((bev(-W, W, Y0, Y1, FLOOR, BELT, k=3.0), RED))
    P.append((bev(-W - 1.0, W + 1.0, Y0 + 8, Y1 - 8, FLOOR, FLOOR + 6, k=1.6), LG))                 # sill band
    P.append((bev(-W + 8, W - 8, Y0 - 2.5, Y0 + 4, FLOOR + 8, BELT - 3, k=1.2), D1))                  # cowl face
    for s in (1, -1):
        a, b = (W - 0.5, W + 1.2) if s > 0 else (-W - 1.2, -W + 0.5)
        P.append((box(a, b, Y0 + 46, Y0 + 47.2, FLOOR + 7, BELT - 2), D0))                           # door seams
        P.append((box(a, b, Y1 - 30, Y1 - 28.8, FLOOR + 7, BELT - 2), D0))
        P.append((box(a, b, Y0 + 12, Y1 - 10, FLOOR + 6, FLOOR + 7.2), D0))
        hx0, hx1 = (W, W + 2.4) if s > 0 else (-W - 2.4, -W)
        P.append((bev(hx0, hx1, Y0 + 36, Y0 + 44, 113, 116, k=0.6), G3))                             # door handle
        sx0, sx1 = (W - 2, W + 11) if s > 0 else (-W - 11, -W + 2)
        P.append((bev(sx0, sx1, Y0 + 14, Y0 + 44, FLOOR - 9, FLOOR, k=1.2), D2))                     # step
        mx0, mx1 = (W - 1, W + 12) if s > 0 else (-W - 12, -W + 1)
        P.append((bev(mx0, mx1, Y0 + 15, Y0 + 18, 119, 122, k=0.5), D0))                             # mirror arm
        m2a, m2b = (W + 9, W + 14) if s > 0 else (-W - 14, -W - 9)
        P.append((bev(m2a, m2b, Y0 + 11, Y0 + 24, 112, 138, k=1.4), D0))                             # mirror head
        # fenders over the step corners: tier
        P.append((bev(hx0 - 0.5, hx1, Y1 - 24, Y1 - 6, FLOOR + 8, BELT - 8, k=1.0, faces=['+y', '-y', '+x', '-x', '+z', '-z']), RED_D))
    # ---- greenhouse
    gx = W - 5.0
    P.append((prism([(Y0 + 4, BELT - 1), (Y1 - 2, BELT - 1), (Y1 - 6, ROOF - 2), (Y0 + 24, ROOF - 2)], -gx, gx), RED))
    # windscreen glass: slightly proud of the rake
    wy0, wz0, wy1, wz1 = Y0 + 4, BELT - 1, Y0 + 24, ROOF - 2
    n = np.array([-(wz1 - wz0), (wy1 - wy0)]); n /= np.linalg.norm(n)       # outward normal (y, z)
    def off(y, z, d): return (y + n[0] * d, z + n[1] * d)
    g = []
    for d in (0.0, 0.9):
        for (yy, zz) in ((Y0 + 7.5, BELT + 2), (Y0 + 21, ROOF - 6)):
            p = off(yy, zz, d)
            for x in (-gx + 7, gx - 7):
                g.append((x, p[0], p[1]))
    P.append((hull(g), GLASS))
    # centre mullion on the glass
    P.append((hull([(x, *off(Y0 + 7.5, BELT + 2, d)) for x in (-1, 1) for d in (0.5, 1.6)] + [(x, *off(Y0 + 21, ROOF - 6, d)) for x in (-1, 1) for d in (0.5, 1.6)]), D1))
    for s in (1, -1):
        a, b = (gx - 0.2, gx + 0.9) if s > 0 else (-gx - 0.9, -gx + 0.2)
        P.append((prism([(Y0 + 14, BELT + 3), (Y0 + 49, BELT + 3), (Y0 + 49, ROOF - 6), (Y0 + 28, ROOF - 6)], a, b), GLASS))
        P.append((prism([(Y0 + 53, BELT + 3), (Y1 - 9, BELT + 3), (Y1 - 11, ROOF - 6), (Y0 + 53, ROOF - 6)], a, b), GLASS))
    # ---- roof tiers
    P.append((bev(-W + 2, W - 2, Y0 + 20, Y1 + 2, ROOF - 3, ROOF + 4, k=2.4), RED))
    P.append((bev(-W + 14, W - 14, Y0 + 30, Y1 - 10, ROOF + 4, ROOF + 6.5, k=1.2), RED_D))
    P.append((hull([(x, y, z) for x in (-W + 8, W - 8) for y, z in ((Y0 + 12, ROOF - 12), (Y0 + 12, ROOF - 8), (Y0 + 27, ROOF + 2), (Y0 + 27, ROOF - 3))]), D0))   # visor
    for cx in (-20, 0, 20):
        P.append((bev(cx - 5, cx + 5, Y0 + 14, Y0 + 20, ROOF - 12.5, ROOF - 8, k=0.8), AMB))       # marker lamps on the visor
    # ---- front: intake vents under the screen
    for sol, role in vents('y', Y0 - 2.4, Y0 - 0.2, -34, 34, BELT - 20, BELT - 8, n=6, along='u'):
        P.append((sol, D0 if role == 'frame' else G3))
    # ---- rear wall: sleeper panel, vents, tail lamps
    P.append((bev(-W + 6, W - 6, Y1, Y1 + 4, FLOOR + 6, ROOF - 8, k=1.4), D1))
    for sol, role in vents('y', Y1 + 5.5, Y1 + 2.0, -26, 26, 116, 140, n=5, along='u'):
        P.append((sol, D0 if role == 'frame' else G3))
    for s in (1, -1):
        x0, x1 = (W - 22, W - 8) if s > 0 else (-W + 8, -W + 22)
        P.append((bev(x0, x1, Y1 + 3, Y1 + 6.5, FLOOR + 6, FLOOR + 18, k=0.7), TAIL))
        # air deflector wedge at the roof's rear corner
        dx0, dx1 = (W - 14, W - 2) if s > 0 else (-W + 2, -W + 14)
        P.append((hull([(x, y, z) for x in (dx0, dx1) for y, z in ((Y1 - 26, ROOF + 4), (Y1 + 2, ROOF + 4), (Y1 + 2, ROOF - 2), (Y1 + 10, ROOF - 10), (Y1 - 26, ROOF - 3))]), D2))
    return P

# ---------------------------------------------------------------- stacks
STACK_L = 72.0
def stack_local():
    """One stack standing on the z axis from z = 0 (base plate) upward; chrome with clamp ears."""
    P = []
    P.append((cyl((0, 0, 3), 'z', 10.5, 6, n=28), D1))
    for k in range(6):
        a = np.radians(60 * k)
        P.append((cyl((8.0 * np.cos(a), 8.0 * np.sin(a), 6.3), 'z', 1.1, 1.0, n=6), G3))
    P.append((cyl((0, 0, STACK_L / 2 + 4), 'z', 6.6, STACK_L - 6, n=36), CHR))
    for z in (18, 38, 58):
        P.append((cyl((0, 0, z), 'z', 8.0, 3.4, n=32), LG))
    P.append((cyl((0, 0, STACK_L + 1.5), 'z', 8.2, 5, n=32), CHR))
    P.append((cyl((0, 0, STACK_L + 4.2), 'z', 5.2, 0.8, n=24), D0))              # dark bore
    return P

STACK_X, STACK_Y, STACK_Z = 56.0, 250.0, 88.2       # truck pose of the stack base centre (A side)
STOW_X, STOW_Y, STOW_Z = 56.0, Y0 - 2.8, 114.0            # stowed: on the cab front face, pointing forward

def stack_T(deployed, s=1):
    """Truck-frame transform of the stack's local frame."""
    if deployed:
        return kin.move([s * STACK_X, STACK_Y, STACK_Z])
    return kin.move([s * STOW_X, STOW_Y, STOW_Z]) @ kin.about((0, 0, 0), (1, 0, 0), 90)
