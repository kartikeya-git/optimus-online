"""Sculpting tools for model H: rounded (filleted) solids, panel-line grooves, revolved parts and the wheel.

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

def rover_wheel(c, r=19.5, w=14.0, n=26):
    """Road wheel (truck sheet 'Wheel & Fender', robot sheet side view), axle along X, outer face +X.
    Tyre: one revolved body with a flat crown, crisp shoulders and a low sidewall; three grooves round it and n thin cuts across make four rows of flat, square blocks, the cuts of the inner and
    the outer rows half a block apart; short cuts run down over the shoulders. Rim 62 % of the tyre's diameter: a bright rolled lip, a light grey dish with ten round-cornered windows over a dark
    well, and a stepped hub with eight nuts and a dark cap."""
    cx, cy, cz = c
    h = w / 2
    rr = r * 0.62                                   # rim lip radius
    td = 1.3                                        # tread depth
    half = [(rr - 0.6, h - 1.6), (rr + 0.4, h - 1.6), (rr + 1.0, h - 1.1), (rr + 1.4, h - 0.5), (rr + 2.2, h + 0.1), (rr + 3.2, h + 0.4), (r - 3.6, h + 0.5), (r - 2.6, h + 0.3), (r - 1.4, h - 0.3), (r - 0.5, h - 1.0), (r, h - 1.7)]
    body = revolve_x(half + [(rad, -a) for rad, a in half[::-1]], c, 160)
    x1 = h * 0.50; ring = lambda a, g: revolve_x([(r - td, a - g / 2), (r - td, a + g / 2), (r + 1.0, a + g / 2 + 0.15), (r + 1.0, a - g / 2 - 0.15)], c, 160)
    cuts = [ring(0.0, 1.0)] + [ring(s * x1, 0.9) for s in (1, -1)]; pitch = 2 * np.pi / n; g = 0.45 / r
    for j in range(n):
        for s in (1, -1):
            t = pitch * (j + (0.0 if s > 0 else 0.25)); u = t + pitch / 2
            cuts.append(hull(_cyl_pts(cx, cy, cz, [(s * x, rad, t + d) for x in (0.2, x1) for rad in (r + 1.0, r - td) for d in (-g, g)])))
            cuts.append(hull(_cyl_pts(cx, cy, cz, [(s * x, rad, u + d) for x, rad in ((x1, r + 1.0), (x1, r - td), (h + 1.2, r + 1.0), (h - 0.6, r - td), (h - 0.1, r - 3.4), (h + 1.2, r - 3.4)) for d in (-1.25 * g, 1.25 * g)])))
    P = [(body - union(cuts), TYRE)]
    P.append((revolve_x([(rr + 1.3, h - 0.9), (rr + 2.4, h - 0.2), (rr + 2.7, h + 0.25), (rr + 2.1, h + 0.35), (rr + 1.4, h - 0.2)], c, 160), TYRE))      # bead ring on the sidewall
    o = h - 1.0                                                                                 # rim face plane
    dish = [(0.0, -h + 2.0), (rr - 0.4, -h + 2.0), (rr - 0.4, o - 1.4), (rr - 1.4, o - 1.6), (r * 0.52, o - 3.4), (r * 0.52, o - 4.6), (0.0, o - 4.6)]
    P.append((revolve_x(dish, c, 96), GREY_L))
    lip = [(rr - 1.7, o - 1.9), (rr - 0.6, o - 2.2), (rr + 0.35, o - 1.6), (rr + 0.45, o - 0.6), (rr + 0.1, o - 0.15), (rr - 0.6, o - 0.2), (rr - 1.4, o - 0.9)]
    P.append((revolve_x(lip, c, 128), SILVER))                                                  # bright rolled lip
    web = revolve_x([(r * 0.23, o - 4.2), (r * 0.53, o - 4.2), (r * 0.53, o - 3.0), (r * 0.47, o - 2.2), (r * 0.36, o - 1.7), (r * 0.23, o - 1.7)], c, 96); wins = []
    for j in range(10):
        t = 2 * np.pi * (j + 0.5) / 10
        poly = [(cy + R * np.cos(t + s * da), cz + R * np.sin(t + s * da)) for R, da, s in ((r * 0.345, np.radians(8.0), -1), (r * 0.345, np.radians(8.0), 1), (r * 0.475, np.radians(10.0), 1), (r * 0.475, np.radians(10.0), -1))]
        wins.append(rounded_poly_x(cx + o - 5.0, cx + o - 1.2, poly, 0.75))
    P.append((web - union(wins), GREY_L))                                                       # the disc with its ten windows
    P.append((cyl((cx + o - 4.45, cy, cz), 'x', r * 0.51, 0.3, 64), BLACK))                     # dark well behind them
    hub = [(0.0, o - 3.2), (r * 0.285, o - 3.2), (r * 0.285, o - 1.6), (r * 0.265, o - 1.3), (r * 0.19, o - 1.3), (r * 0.175, o - 0.8), (r * 0.14, o - 0.5), (0.0, o - 0.45)]
    P.append((revolve_x(hub, c, 64), SILVER))                                                   # stepped hub
    P.append((revolve_x([(0.0, o - 1.0), (r * 0.12, o - 1.0), (r * 0.115, o - 0.2), (r * 0.08, o + 0.1), (0.0, o + 0.15)], c, 48), GREY_D))
    nuts = []
    for t in np.linspace(0, 2 * np.pi, 9)[:-1] + np.pi / 8:
        nuts.append(cyl((cx + o - 1.15, cy + np.cos(t) * r * 0.228, cz + np.sin(t) * r * 0.228), 'x', 0.45, 0.7, 6))
        nuts.append(M.sphere(0.28, 12).translate([cx + o - 0.8, cy + np.cos(t) * r * 0.228, cz + np.sin(t) * r * 0.228]))
    P.append((union(nuts), GREY_D))
    return P
