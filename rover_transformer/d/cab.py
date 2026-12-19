"""The cab and the two exhaust stacks: new parts sculpted in the Rover's own design language
(chamfered tiers, raked glass, vent packs, amber lamps) in the Rover's own palette.
Authored in the TRUCK frame (x across, y_t rearward, z up) where the design is judged, then
carried to the robot frame by `to_robot`."""
import numpy as np
from kin import box, cyl, M
from sculpt import bev, hull, vents, loft, xform, bolt
import kin

RED = (0.78, 0.12, 0.10); RED_D = (0.52, 0.08, 0.07)
NAVY = (0.07, 0.13, 0.34); BLUE = (0.13, 0.26, 0.62)
D0 = (0.09, 0.10, 0.12); D1 = (0.20, 0.22, 0.25); D2 = (0.28, 0.30, 0.31); G3 = (0.43, 0.47, 0.49)
LG = (0.70, 0.72, 0.72); WH = (0.86, 0.85, 0.81); AMB = (0.92, 0.64, 0.28); AMB_L = (0.98, 0.75, 0.40)
GLASS = (0.10, 0.20, 0.30); CHR = (0.82, 0.85, 0.88); TAIL = (0.85, 0.10, 0.08)

ZOFF = 52.0
STOW = 90.0          # the cab rides this far up the back in robot mode (robot z)
W = 72.0             # half width
Y0, Y1 = 152.0, 250.0   # truck y of the windscreen foot and the rear wall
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

SKIRT_DROP = 21.5
def skirt_box(sg):
    return (W - 5.2, W - 1.8, Y0 + 8, Y1 - 8, FLOOR - SKIRT_DROP, FLOOR + 3.5) if sg > 0 else (-W + 1.8, -W + 5.2, Y0 + 8, Y1 - 8, FLOOR - SKIRT_DROP, FLOOR + 3.5)

def skirt_pocket(sg):
    """Slot in the cab body the skirt retracts into (0.4 mm clearance all round)."""
    x0, x1, y0, y1, z0, z1 = skirt_box(sg)
    c = 0.4
    return box(x0 - c, x1 + c, y0 - c, y1 + c, FLOOR - 1.0, z1 + SKIRT_DROP + c)

def skirt():
    """Side skirt for +x, deployed pose (truck frame): a sculpted rocker panel that drops out of the door."""
    x0, x1, y0, y1, z0, z1 = skirt_box(1)
    P = [(bev(x0, x1, y0, y1, z0, z1, k=1.0), RED_D),
         (bev(x0 + 0.4, x1 + 0.3, y0 + 3, y1 - 3, z0 + 6, z0 + 8.2, k=0.4), D0),
         (bev(x0 + 0.4, x1 + 0.3, y0 + 3, y1 - 3, z0 + 11, z0 + 13.2, k=0.4), D0),
         (bev(x0 + 0.4, x1 + 0.3, y0 + 3, y1 - 3, z0, z0 + 3.4, k=0.8), LG)]
    for yy in np.linspace(y0 + 9, y1 - 9, 5):
        P.append((bolt('x', x1 - 0.2, x1 + 0.3, yy, z0 + 17.5, r=1.2), G3))
    return P

def cab():
    P = []
    # ---- lower body: door and sill tiers
    lower = bev(-W, W, Y0, Y1, FLOOR, BELT, k=3.0)
    for sg in (1, -1):
        lower = lower - skirt_pocket(sg)
    P.append((lower, RED))
    for sg in (1, -1):
        a, b = (W - 0.3, W + 1.0) if sg > 0 else (-W - 1.0, -W + 0.3)
        P.append((bev(a, b, Y0 + 8, Y1 - 8, FLOOR, FLOOR + 6, k=0.6), LG))                           # sill band
    P.append((bev(-W + 8, W - 8, Y0 - 1.2, Y0 + 4, FLOOR + 8, BELT - 3, k=1.2), RED_D))               # cowl tier
    P.append((bev(-46, 46, Y0 - 2.4, Y0 + 2, FLOOR + 10, BELT - 5, k=0.8), D0))                      # grille opening
    for i in range(5):
        z0 = FLOOR + 11.2 + i * 2.6
        P.append((bev(-44, 44, Y0 - 3.6, Y0 - 1.4, z0, z0 + 1.5, k=0.45), CHR))                      # chrome bars
    for sg in (1, -1):
        a, b = (52, 62) if sg > 0 else (-62, -52)
        P.append((bev(a, b, Y0 - 3.0, Y0 - 0.8, FLOOR + 11, BELT - 7, k=0.8), AMB))                   # turn lamps
    for s in (1, -1):
        a, b = (W - 0.5, W + 1.2) if s > 0 else (-W - 1.2, -W + 0.5)
        P.append((box(a, b, Y0 + 58, Y0 + 59.2, FLOOR + 7, BELT - 2), D0))                           # door seams
        P.append((box(a, b, Y1 - 30, Y1 - 28.8, FLOOR + 7, BELT - 2), D0))
        P.append((box(a, b, Y0 + 12, Y1 - 10, FLOOR + 6, FLOOR + 7.2), D0))
        hx0, hx1 = (W, W + 2.4) if s > 0 else (-W - 2.4, -W)
        P.append((bev(hx0, hx1, Y0 + 46, Y0 + 54, 113, 116, k=0.6), G3))                             # door handle
        sx0, sx1 = (W - 1.0, W + 11) if s > 0 else (-W - 11, -W + 1.0)
        P.append((bev(sx0, sx1, Y0 + 14, Y0 + 60, FLOOR - 9, FLOOR, k=1.2), D2))                     # step
        mx0, mx1 = (W - 1, W + 12) if s > 0 else (-W - 12, -W + 1)
        P.append((bev(mx0, mx1, Y0 + 15, Y0 + 18, 119, 122, k=0.5), D0))                             # mirror arm
        m2a, m2b = (W + 9, W + 14) if s > 0 else (-W - 14, -W - 9)
        P.append((bev(m2a, m2b, Y0 + 11, Y0 + 24, 112, 138, k=1.4), D0))                             # mirror head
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
        P.append((prism([(Y0 + 14, BELT + 3), (Y0 + 56, BELT + 3), (Y0 + 56, ROOF - 6), (Y0 + 28, ROOF - 6)], a, b), GLASS))
        P.append((prism([(Y0 + 60, BELT + 3), (Y1 - 9, BELT + 3), (Y1 - 11, ROOF - 6), (Y0 + 60, ROOF - 6)], a, b), GLASS))
    # ---- roof tiers
    P.append((bev(-W + 2, W - 2, Y0 + 20, Y1 + 2, ROOF - 3, ROOF + 4, k=2.4), RED))
    P.append((bev(-W + 14, W - 14, Y0 + 30, Y1 - 10, ROOF + 4, ROOF + 6.5, k=1.2), RED_D))
    P.append((hull([(x, y, z) for x in (-W + 8, W - 8) for y, z in ((Y0 + 12, ROOF - 12), (Y0 + 12, ROOF - 8), (Y0 + 27, ROOF + 2), (Y0 + 27, ROOF - 3))]), RED_D))   # visor
    P.append((hull([(x, y, z) for x in (-W + 10, W - 10) for y, z in ((Y0 + 12.2, ROOF - 13.2), (Y0 + 12.2, ROOF - 11.4), (Y0 + 27, ROOF - 4), (Y0 + 27, ROOF - 5.5))]), D0))   # visor underside
    for cx in (-20, 0, 20):
        P.append((bev(cx - 5, cx + 5, Y0 + 14, Y0 + 20, ROOF - 12.5, ROOF - 8, k=0.8), AMB))       # marker lamps on the visor
    # roof relief: centre rib and two louvre packs
    P.append((bev(-9, 9, Y0 + 34, Y1 - 10, ROOF + 6.5, ROOF + 10.5, k=1.4), D2))
    for u0, u1 in ((-52, -16), (16, 52)):
        for sol, role in vents('z', ROOF + 4.0, ROOF + 7.4, u0, u1, Y0 + 36, Y1 - 14, n=7, along='v'):
            P.append((sol, D0 if role == 'frame' else G3))
    for sg in (1, -1):
        # raised door tier with a louvre pack low on the rear quarter
        a, b = (W - 0.4, W + 1.8) if sg > 0 else (-W - 1.8, -W + 0.4)
        P.append((bev(a, b, Y0 + 10, Y0 + 56, FLOOR + 9, BELT - 3, k=0.9, faces=['+x', '-x', '+y', '-y', '+z', '-z']), RED_D))
        for sol, role in vents('x', (W + 2.6) * sg, (W + 0.4) * sg, Y1 - 30, Y1 - 10, FLOOR + 9, BELT - 5, n=4, along='u'):
            P.append((sol, D0 if role == 'frame' else G3))
    # ---- front: intake vents under the screen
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
STACK_L = 92.0
def tube(p0, p1, r, n=28):
    """Cylinder between two points (hull of two circles)."""
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float); a = (p1 - p0) / np.linalg.norm(p1 - p0)
    u = np.cross(a, [1.0, 0, 0]); u /= np.linalg.norm(u); v = np.cross(a, u)
    pts = [p + r * (np.cos(t) * u + np.sin(t) * v) for p in (p0, p1) for t in np.linspace(0, 2 * np.pi, n, endpoint=False)]
    return hull(pts)
PED = 12.4
def stack_local():
    """One stack standing on the z axis from z = 0 (base plate) upward; chrome with clamp ears."""
    P = []
    P.append((cyl((0, 0, -PED / 2), 'z', 8.6, PED + 0.2, n=28), D1))                                 # pedestal on the shin
    P.append((cyl((0, 0, -PED + 1.4), 'z', 11.0, 2.8, n=28), D2))
    P.append((cyl((0, 0, 3), 'z', 10.5, 6, n=28), D1))
    for k in range(6):
        a = np.radians(60 * k)
        P.append((cyl((8.0 * np.cos(a), 8.0 * np.sin(a), 6.3), 'z', 1.1, 1.0, n=6), G3))
    P.append((cyl((0, 0, STACK_L / 2 + 4), 'z', 6.6, STACK_L - 6, n=36), CHR))
    for z in (18, 40, 62):
        P.append((cyl((0, 0, z), 'z', 8.0, 3.4, n=32), LG))
    P.append((cyl((0, 0, STACK_L + 1.0), 'z', 8.2, 4, n=32), CHR))              # elbow collar
    c0 = np.array([0, 0, STACK_L + 2.0]); ax = np.array([0, np.sin(np.radians(38)), np.cos(np.radians(38))])
    P.append((tube(c0, c0 + ax * 15, 6.6), CHR))                                # bent tip, leaning back
    P.append((tube(c0 + ax * 15, c0 + ax * 19, 8.0), CHR))
    P.append((tube(c0 + ax * 18.9, c0 + ax * 19.7, 5.0), D0))                   # dark bore
    for z in (36, 66):                                                          # clamp ears reaching for the cab's rear wall
        P.append((bev(-4.5, 4.5, -11.0, -5.0, z - 3, z + 3, k=0.9), D1))
        P.append((bev(-3.2, 3.2, -6.5, 6.5, z - 3.6, z + 3.6, k=0.5), G3))
    return P

STACK_X, STACK_Y, STACK_Z = 64.0, Y1 + 18.0, 88.2       # truck pose of the stack base centre (A side)
STOW_X, STOW_Y, STOW_Z = 64.0, Y0 - 3.8 - PED, 114.0            # stowed: on the cab front face, pointing forward

def stack_T(deployed, s=1):
    """Truck-frame transform of the stack's local frame."""
    if deployed:
        return kin.move([s * STACK_X, STACK_Y, STACK_Z])
    return kin.move([s * STOW_X, STOW_Y, STOW_Z]) @ kin.about((0, 0, 0), (1, 0, 0), 90)
