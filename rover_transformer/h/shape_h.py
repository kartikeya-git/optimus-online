"""Sculpting tools for model H: rounded (filleted) solids, panel-line grooves, revolved parts and the off-road wheel.

Everything returns manifold3d solids in the truck frame (mm, X lateral, Y rearward, Z up)."""
import sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / 'f'), str(HERE.parent / 'd')]
import numpy as np
import manifold3d as m3d
from scipy.spatial import ConvexHull, HalfspaceIntersection
from scipy.optimize import linprog
from geom import M, hull, union, xform, about
from geom import cyl as _cyl, rod as _rod

# ------------------------------------------------------------------ tessellation density (the 'subdivision' level)
EDGE = 0.45                                     # target edge length (mm) along round edges and cylinders

def segs(r, n):
    """Segment count for a circle of radius r: n is a minimum; hex and other low counts (< 10) are kept as they are."""
    if n < 10:
        return n
    return int(max(n, min(128, max(24, np.ceil(2 * np.pi * r / EDGE)))))

def cyl(c, axis, r, h, n=40):
    return _cyl(c, axis, r, h, segs(r, n))

def rod(p0, p1, r, n=16):
    return _rod(p0, p1, r, segs(r, n))

# ------------------------------------------------------------------ fillets
_US = {}
_ROUND = {}                                     # solids that are already filleted, by id (kept here, so an id can't be reused)

def _usph(n):
    if n not in _US:
        _US[n] = np.asarray(M.sphere(1.0, n).to_mesh().vert_properties)[:, :3]
    return _US[n]

def rnd(solid, r, n=None):
    """Fillet every edge of a CONVEX solid with radius r, keeping its size: the solid is eroded by r through its own face
    planes, then spheres of radius r are hulled on the eroded corners. r shrinks for thin solids (at most 0.8 of the
    inscribed radius); solids too thin to round come back unchanged."""
    v = np.asarray(solid.to_mesh().vert_properties)[:, :3]
    if len(v) < 4:
        return solid
    try:
        h = ConvexHull(v)
    except Exception:
        return solid
    eq = np.unique(np.round(h.equations, 7), axis=0)
    A, b = eq[:, :3], -eq[:, 3]
    res = linprog(np.r_[0, 0, 0, -1], A_ub=np.c_[A, np.linalg.norm(A, axis=1)], b_ub=b,
                  bounds=[(None, None)] * 3 + [(0, None)], method='highs')
    if not res.success:
        return solid
    c, t = res.x[:3], res.x[3]
    r = min(r, 0.8 * t)
    if r < 0.12:
        return solid
    try:
        pts = HalfspaceIntersection(np.c_[A, -(b - r)], c).intersections
    except Exception:
        return solid
    n = n or (12 if r < 0.5 else 20 if r < 1.2 else 28)
    out = M.hull_points((pts[:, None, :] + r * _usph(n)[None]).reshape(-1, 3))
    _ROUND[id(out)] = out
    return out

def is_convex(solid):
    v = solid.volume()
    return v > 1e-6 and abs(solid.hull().volume() - v) <= 2e-3 * v

def soft(P, r=0.8):
    """Fillet every convex piece of a part ([(solid, colour)]) that is not filleted yet; other pieces are kept."""
    out = []
    for s, c in P:
        if id(s) not in _ROUND and is_convex(s):
            s = rnd(s, r)
        out.append((s, c))
    return out

def rbox(x0, x1, y0, y1, z0, z1, r=0.8):
    """Box with every edge filleted by r."""
    return rnd(M.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0]), r)

def rhull(pts, r=0.8):
    return rnd(hull(pts), r)

# ------------------------------------------------------------------ grooves and pockets
def slot(p0, p1, nrm, w=0.5, d=0.55, out=0.6):
    """Cutter for a panel-line groove along p0 -> p1 on a surface with outward normal nrm: w wide, d deep."""
    p0, p1, nrm = (np.asarray(p, float) for p in (p0, p1, nrm))
    nrm = nrm / np.linalg.norm(nrm)
    side = np.cross(p1 - p0, nrm); side = side / np.linalg.norm(side) * w / 2
    return hull([p + s * side + k * nrm for p in (p0, p1) for s in (-1, 1) for k in (-d, out)])

def grooves(solid, cutters):
    for c in cutters:
        solid = solid - c
    return solid

# ------------------------------------------------------------------ revolved parts (axle along X)
def _to_x(sol, c):
    return sol.rotate([0, 90, 0]).translate(list(c))

def _cs(pts):
    """CrossSection from one polygon, wound counter-clockwise whatever order the points come in."""
    pts = [(float(u), float(v)) for u, v in pts]
    a = sum(u0 * v1 - u1 * v0 for (u0, v0), (u1, v1) in zip(pts, pts[1:] + pts[:1]))
    return m3d.CrossSection([pts if a > 0 else pts[::-1]])

def revolve_x(profile, c, n=72):
    """Solid of revolution about the X axis through c: profile = [(radius, axial offset)] (closed polygon)."""
    return _to_x(M.revolve(_cs(profile), segs(max(p[0] for p in profile), n)), c)              # rotate([0, 90, 0]) maps local +Z to +X

def rounded_poly_x(x0, x1, poly, rc):
    """Prism along X (x0..x1) of the polygon poly [(y, z)], its corners rounded in plan by rc."""
    cs = _cs([(-z, y) for y, z in poly])
    cs = cs.offset(-rc, m3d.JoinType.Miter).offset(rc, m3d.JoinType.Round, quality=48)
    return cs.extrude(x1 - x0).rotate([0, 90, 0]).translate([x0, 0, 0])

# ------------------------------------------------------------------ the wheel
TYRE = (0.11, 0.11, 0.12)
RIM = (0.30, 0.32, 0.34)
GREY_L = (0.70, 0.72, 0.72)
SILVER = (0.74, 0.76, 0.80)
GREY_D = (0.28, 0.30, 0.31)
BLACK = (0.09, 0.10, 0.12)

def _cyl_pts(cx, cy, cz, pts):
    """(axial x, radius, angle) -> world points around the axle through (cx, cy, cz)."""
    return [(cx + x, cy + rr * np.cos(t), cz + rr * np.sin(t)) for x, rr, t in pts]

def rover_wheel(c, r=19.5, w=14.0, n=12):
    """Off-road toy wheel (truck sheet 'wheel & fender'), axle along X, outer face +X.
    Tyre: a revolved carcass with a tall, bulged sidewall, a bead ring and round shoulders, wrapped in 2n big filleted
    tread blocks in two staggered rows; each block runs over the shoulder and down the sidewall as a lug and has a sipe
    cut across it. Rim (about half the tyre radius, like the sheet): bright rolled lip, deep gunmetal dish with ten
    spokes over a dark well, a stepped silver hub with eight lug nuts and a dark centre cap."""
    cx, cy, cz = c
    h = w / 2
    rr = r * 0.53                                   # rim lip radius
    td = 3.0                                        # tread depth
    rc = r - td                                     # carcass crown radius
    sw = []                                         # sidewall, bead to shoulder, bulging outwards at mid height
    for s in np.linspace(0.0, 1.0, 9):
        sw.append((rr + 1.4 + (rc - 2.6 - rr - 1.4) * s, h - 0.8 + 0.8 * (1 - (2 * s - 1) ** 2)))
    sh = [(rc - 2.6 + 2.6 * np.sin(t), h - 3.4 + 2.6 * np.cos(t)) for t in np.radians(np.linspace(8, 90, 8))]
    half = [(rr - 0.6, h - 1.6), (rr + 0.4, h - 1.6), (rr + 1.0, h - 1.1)] + sw + sh
    carcass = half + [(rad, -a) for rad, a in half[::-1]]
    P = [(revolve_x(carcass, c, 160), TYRE)]
    P.append((revolve_x([(rr + 1.2, h - 1.2), (rr + 2.6, h - 1.0), (rr + 2.9, h - 0.55), (rr + 2.4, h - 0.3), (rr + 1.3, h - 0.6)],
                        c, 160), TYRE))                                                        # bead ring on the sidewall
    pitch = 2 * np.pi / n
    for j in range(n):
        for side in (1, -1):
            t0 = pitch * (j + (0.0 if side > 0 else 0.5))
            a = pitch * 0.30
            pts = []
            for x, rad, k in ((-0.9, r, 1.0), (h - 2.5, r, 1.0), (h - 0.2, r - 1.5, 0.98), (h + 0.7, r - 4.0, 0.90),
                              (h + 0.6, r - 6.4, 0.84), (-0.9, rc - 0.7, 1.0), (h - 3.2, rc - 0.7, 1.0), (h - 1.7, rc - 1.0, 0.95),
                              (h - 1.3, r - 7.2, 0.84)):
                ang = a * k * (rad / r) ** -0.2
                pts += [(side * x, rad, t0 - ang), (side * x, rad, t0 + ang)]
            blk = rhull(_cyl_pts(cx, cy, cz, pts), 0.7)
            q = t0 + a * 0.18 * side                                                            # sipe across the block
            sp = _cyl_pts(cx, cy, cz, [(side * x, rad, q + d) for x in (0.6, h - 1.6) for rad in (r + 0.5, r - 1.1)
                                       for d in (-0.022, 0.022)])
            P.append((blk - hull(sp), TYRE))
    o = h - 1.0                                                                                 # rim face plane
    dish = [(0.0, -h + 2.0), (rr - 0.4, -h + 2.0), (rr - 0.4, o - 1.4), (rr - 1.6, o - 1.6), (r * 0.40, o - 4.0),
            (r * 0.40, o - 4.6), (0.0, o - 4.6)]
    P.append((revolve_x(dish, c, 96), RIM))                                                     # deep gunmetal dish
    lip = [(rr - 1.8, o - 1.9), (rr - 0.6, o - 2.2), (rr + 0.35, o - 1.6), (rr + 0.45, o - 0.6), (rr + 0.1, o - 0.15),
           (rr - 0.6, o - 0.2), (rr - 1.4, o - 0.9)]
    P.append((revolve_x(lip, c, 128), SILVER))                                                  # bright rolled lip
    web = revolve_x([(r * 0.21, o - 4.2), (r * 0.42, o - 4.2), (r * 0.42, o - 2.9), (r * 0.37, o - 2.4), (r * 0.21, o - 2.4)], c, 96)
    wins = []
    for j in range(10):
        t = 2 * np.pi * (j + 0.5) / 10
        poly = [(cy + R * np.cos(t + s * da), cz + R * np.sin(t + s * da))
                for R, da, s in ((r * 0.245, np.radians(8.5), -1), (r * 0.245, np.radians(8.5), 1),
                                 (r * 0.395, np.radians(12.5), 1), (r * 0.395, np.radians(12.5), -1))]
        wins.append(rounded_poly_x(cx + o - 5.0, cx + o - 1.5, poly, 0.55))
    P.append((web - union(wins), RIM))                                                          # ten spokes
    P.append((cyl((cx + o - 4.45, cy, cz), 'x', r * 0.41, 0.3, 64), BLACK))                     # dark well behind the spokes
    hub = [(0.0, o - 3.2), (r * 0.235, o - 3.2), (r * 0.235, o - 2.1), (r * 0.215, o - 1.8), (r * 0.17, o - 1.75),
           (r * 0.155, o - 1.2), (r * 0.12, o - 0.85), (0.0, o - 0.8)]
    P.append((revolve_x(hub, c, 64), SILVER))                                                   # stepped silver hub
    P.append((revolve_x([(0.0, o - 1.0), (r * 0.105, o - 1.0), (r * 0.10, o - 0.4), (r * 0.07, o - 0.05), (0.0, o + 0.0)], c, 48), GREY_D))
    nuts = []
    for t in np.linspace(0, 2 * np.pi, 9)[:-1] + np.pi / 8:
        nuts.append(cyl((cx + o - 1.6, cy + np.cos(t) * r * 0.195, cz + np.sin(t) * r * 0.195), 'x', 0.42, 0.7, 6))
        nuts.append(M.sphere(0.27, 12).translate([cx + o - 1.25, cy + np.cos(t) * r * 0.195, cz + np.sin(t) * r * 0.195]))
    P.append((union(nuts), GREY_D))
    return P
