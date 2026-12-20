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
from geom import M, cyl, hull, union, xform, about

# ------------------------------------------------------------------ fillets
_US = {}
_ROUND = set()                                  # ids of solids that are already filleted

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
    n = n or (8 if r < 0.5 else 12 if r < 1.6 else 16)
    out = M.hull_points((pts[:, None, :] + r * _usph(n)[None]).reshape(-1, 3))
    _ROUND.add(id(out))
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
    return _to_x(M.revolve(_cs(profile), n), c)              # rotate([0, 90, 0]) maps local +Z to +X

def rounded_poly_x(x0, x1, poly, rc):
    """Prism along X (x0..x1) of the polygon poly [(y, z)], its corners rounded in plan by rc."""
    cs = _cs([(-z, y) for y, z in poly])
    cs = cs.offset(-rc, m3d.JoinType.Miter).offset(rc, m3d.JoinType.Round, quality=24)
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

def rover_wheel(c, r=19.5, w=14.0, n=16):
    """Off-road toy wheel (truck sheet 'wheel & fender'), axle along X, outer face +X.
    Tyre: a revolved carcass with rounded shoulders and bulged sidewalls, wrapped in 2n separate filleted tread blocks
    in two staggered rows that run down over the shoulders. Rim: revolved gunmetal dish with a rolled lip, eight
    round-cornered spoke windows, a domed silver hub, a dark cap and six hex lug nuts."""
    cx, cy, cz = c
    h = w / 2
    rr = r * 0.63
    carcass = [(rr - 0.8, -h + 0.6), (r - 7.0, -h + 0.1), (r - 4.6, -h), (r - 3.4, -h + 0.5), (r - 2.7, -h + 1.6),
               (r - 2.4, -h + 3.0), (r - 2.4, h - 3.0), (r - 2.7, h - 1.6), (r - 3.4, h - 0.5), (r - 4.6, h),
               (r - 7.0, h - 0.1), (rr - 0.8, h - 0.6)]
    P = [(revolve_x(carcass, c, 96), TYRE)]
    pitch = 2 * np.pi / n
    for j in range(n):
        for side in (1, -1):
            t0 = pitch * (j + (0.0 if side > 0 else 0.5))
            a, b = pitch * 0.30, pitch * 0.27
            pts = []
            for x, rad, half in ((-0.7, r, a), (h - 1.7, r, a), (h - 0.3, r - 1.6, a * 0.96), (h - 0.05, r - 4.6, b),
                                 (-0.7, r - 3.2, a), (h - 2.0, r - 3.4, a), (h - 1.0, r - 5.4, b)):
                pts += [(side * x, rad, t0 - half), (side * x, rad, t0 + half)]
            P.append((rhull(_cyl_pts(cx, cy, cz, pts), 0.6), TYRE))
    o = h
    rim = [(0.0, -h + 1.8), (rr, -h + 1.8), (rr, o - 1.5), (rr - 0.9, o - 1.0), (rr - 1.5, o - 1.3), (rr - 2.0, o - 2.4),
           (r * 0.30, o - 2.6), (r * 0.27, o - 1.9), (0.0, o - 1.9)]
    body = revolve_x(rim, c, 72)
    wins = []
    for j in range(8):
        t = 2 * np.pi * (j + 0.5) / 8
        poly = [(cy + R * np.cos(t + s * da), cz + R * np.sin(t + s * da))
                for R, da, s in ((r * 0.33, np.radians(10.0), -1), (r * 0.33, np.radians(10.0), 1),
                                 (r * 0.53, np.radians(14.0), 1), (r * 0.53, np.radians(14.0), -1))]
        wins.append(rounded_poly_x(cx + o - 4.6, cx + o - 1.0, poly, 0.9))
    P.append((body - union(wins), RIM))
    P.append((cyl((cx + o - 4.2, cy, cz), 'x', r * 0.55, 0.6, 48), BLACK))                      # dark behind the windows
    lip = [(rr - 1.3, o - 1.7), (rr + 0.25, o - 1.7), (rr + 0.25, o - 1.1), (rr - 0.2, o - 0.75), (rr - 1.0, o - 0.9)]
    P.append((revolve_x(lip, c, 72), GREY_L))
    hub = [(0.0, o - 2.0), (r * 0.26, o - 2.0), (r * 0.26, o - 1.3), (r * 0.22, o - 0.7), (r * 0.15, o - 0.45), (0.0, o - 0.4)]
    P.append((revolve_x(hub, c, 40), SILVER))
    P.append((revolve_x([(0.0, o - 0.6), (r * 0.10, o - 0.6), (r * 0.09, o - 0.05), (0.0, o + 0.05)], c, 24), GREY_D))
    nuts = []
    for t in np.linspace(0, 2 * np.pi, 7)[:-1]:
        nuts.append(cyl((cx + o - 0.75, cy + np.cos(t) * r * 0.175, cz + np.sin(t) * r * 0.175), 'x', 0.55, 0.9, 6))
    P.append((union(nuts), GREY_D))
    return P
