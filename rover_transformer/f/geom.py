"""Geometry kit for model F: prisms, chamfered blocks, wheels, ribs and lamps on manifold3d solids.

Truck frame (the authored frame for every part): mm, X across (+X = side A), Y = 0 at the front bumper and
+Y towards the rear, Z = 0 on the ground. The robot lies face down inside the truck: robot up = -Y,
robot front = -Z."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'd'))
from kin import M, box, cyl, rot, about, move          # noqa: E402,F401
from sculpt import hull, bev, arch, xform               # noqa: E402,F401

# ------------------------------------------------------------------ palette (red/blue Optimus only)
RED = (0.78, 0.12, 0.10)
RED_D = (0.52, 0.08, 0.07)
BLUE = (0.13, 0.26, 0.62)
NAVY = (0.07, 0.13, 0.34)
SILVER = (0.74, 0.76, 0.80)
CHROME = (0.86, 0.88, 0.92)
GOLD = (0.83, 0.65, 0.25)
GOLD_D = (0.55, 0.42, 0.16)
GREY_L = (0.70, 0.72, 0.72)
GREY = (0.43, 0.47, 0.49)
GREY_D = (0.28, 0.30, 0.31)
DARK = (0.20, 0.22, 0.25)
BLACK = (0.09, 0.10, 0.12)
TYRE = (0.11, 0.11, 0.12)
GLASS = (0.12, 0.17, 0.24)
AMBER = (0.92, 0.64, 0.28)
YELLOW = (0.98, 0.80, 0.20)
LAMP_R = (0.85, 0.10, 0.08)
CYAN = (0.40, 0.88, 0.92)
CLEAR = (0.80, 0.86, 0.92)
WHITE = (0.92, 0.92, 0.90)

# ------------------------------------------------------------------ prisms
def _shrink(poly, k):
    p = np.asarray(poly, float); c = p.mean(0)
    d = p - c; n = np.linalg.norm(d, axis=1, keepdims=True); n[n < 1e-9] = 1
    return c + d * np.maximum(0, 1 - k / n)

def prism(axis, a0, a1, poly, k=0.0):
    """Convex polygon poly [(u, v)] (the other two axes in x-y-z order) extruded a0..a1 along axis,
    both end caps chamfered by k."""
    i = 'xyz'.index(axis)
    def pts(a, pl):
        out = []
        for u, v in pl:
            q = [u, v]; q.insert(i, a); out.append(q)
        return out
    if k <= 0:
        return hull(pts(a0, poly) + pts(a1, poly))
    s = _shrink(poly, k)
    return hull(pts(a0, s) + pts(a0 + k, poly) + pts(a1 - k, poly) + pts(a1, s))

def offset_in(poly, d):
    """Convex polygon [(u, v)] (counter-clockwise or clockwise) moved inward by d along every edge normal."""
    p = np.asarray(poly, float); n = len(p)
    area = 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])
    sgn = 1 if area > 0 else -1
    lines = []
    for i in range(n):
        a, b = p[i], p[(i + 1) % n]; t = (b - a) / np.linalg.norm(b - a)
        nin = sgn * np.array([-t[1], t[0]])
        lines.append((a + nin * d, t))
    out = []
    for i in range(n):
        (p0, t0), (p1, t1) = lines[i - 1], lines[i]
        A = np.array([t0, -t1]).T
        s_ = np.linalg.solve(A, p1 - p0)
        out.append(tuple(p0 + t0 * s_[0]))
    return out

def rprism(axis, a0, a1, poly, r, n=6):
    """Convex polygon extruded a0..a1 along axis with both end-cap edges ROUNDED by radius r (true arc sections)."""
    i = 'xyz'.index(axis); pts = []
    for ang in np.linspace(0, np.pi / 2, n):
        d = r * (1 - np.cos(ang)); e = r * (1 - np.sin(ang))
        for a in (a0 + e, a1 - e):
            for u, v in offset_in(poly, d) if d > 1e-6 else poly:
                q = [u, v]; q.insert(i, a); pts.append(q)
    return hull(pts)

def px(x0, x1, poly, k=0.0): return prism('x', x0, x1, poly, k)
def py(y0, y1, poly, k=0.0): return prism('y', y0, y1, poly, k)
def pz(z0, z1, poly, k=0.0): return prism('z', z0, z1, poly, k)

def union(solids):
    solids = [s for s in solids if s is not None]
    if not solids: return None
    out = solids[0]
    for s in solids[1:]: out = out + s
    return out

def cut(solid, *cutters):
    for c in cutters:
        if c is not None: solid = solid - c
    return solid

def ribs(axis, a0, a1, u0, u1, v0, v1, n, along='v', k=0.4):
    """n raised ribs on a face: returns a list of chamfered bars (for slats, grille bars, deck ridges)."""
    out = []
    span0, span1 = (v0, v1) if along == 'v' else (u0, u1)
    w = (span1 - span0) / (2 * n - 1)
    for j in range(n):
        s0 = span0 + 2 * j * w
        if along == 'v':
            lo = [u0, s0]; hi = [u1, s0 + w]
        else:
            lo = [s0, v0]; hi = [s0 + w, v1]
        i = 'xyz'.index(axis); lo.insert(i, a0); hi.insert(i, a1)
        out.append(bev(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2], k=k))
    return out

def rod(p0, p1, r, n=16):
    """Round bar between two points (hull of two discs)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0; L = np.linalg.norm(d); d /= L
    a = np.array([1, 0, 0]) if abs(d[0]) < 0.9 else np.array([0, 1, 0])
    u = np.cross(d, a); u /= np.linalg.norm(u); v = np.cross(d, u)
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = [np.cos(q) * u * r + np.sin(q) * v * r for q in t]
    return hull([p0 + q for q in ring] + [p1 + q for q in ring])

def disc(c, axis, r, h, n=24):
    return cyl(c, axis, r, h, n)

# ------------------------------------------------------------------ wheels
def wheel(c, r, w, n_lug=18, hub=CHROME):
    """Toy truck wheel with its axle along X: chunky tyre with alternating tread blocks, a recessed silver
    rim with eight holes and a raised centre cap. Returns [(solid, colour)]."""
    cx, cy, cz = c
    t1 = cyl(c, 'x', r, w - 5, 56); t2 = cyl(c, 'x', r - 2.6, w, 56)
    tyre = M.batch_hull([t1, t2])
    # tread: cut a groove between every block, alternating halves, and a centre groove
    grooves = []
    for j in range(n_lug):
        a = 2 * np.pi * j / n_lug
        half = 1 if j % 2 else -1
        g = bev(-w * 0.27, w * 0.27, -1.4, 1.4, r - 2.3, r + 2, k=0.2)
        g = g.translate([half * w * 0.25, 0, 0])
        g = xform(g, about((0, 0, 0), (1, 0, 0), np.degrees(a)))
        grooves.append(g.translate([cx, cy, cz]))
    tyre = tyre - union(grooves)
    # rim recess on both faces
    rec = cyl((cx + w / 2, cy, cz), 'x', r * 0.66, 4.6, 40) + cyl((cx - w / 2, cy, cz), 'x', r * 0.66, 4.6, 40)
    tyre = tyre - rec
    rim = cyl(c, 'x', r * 0.66, w - 3.8, 40)
    holes = []
    for j in range(8):
        a = 2 * np.pi * j / 8
        for s in (1, -1):
            holes.append(cyl((cx + s * (w / 2 - 1.9), cy + np.cos(a) * r * 0.45, cz + np.sin(a) * r * 0.45), 'x', r * 0.075, 2.4, 10))
    rim = rim - union(holes)
    cap = cyl((cx + (w / 2 - 1.2), cy, cz), 'x', r * 0.25, 2.4, 20) + cyl((cx - (w / 2 - 1.2), cy, cz), 'x', r * 0.25, 2.4, 20)
    nut = cyl((cx + (w / 2 - 0.2), cy, cz), 'x', r * 0.11, 1.0, 6) + cyl((cx - (w / 2 - 0.2), cy, cz), 'x', r * 0.11, 1.0, 6)
    out = [(tyre, TYRE), (rim, hub), (cap, CHROME), (nut, GREY_D)]
    # outer face only (the inner face is never seen and sits close to the legs): rim lip, lug nuts, shoulder lugs
    lip = cyl((cx + w / 2 - 1.5, cy, cz), 'x', r * 0.665, 1.4, 40) - cyl((cx + w / 2 - 1.5, cy, cz), 'x', r * 0.59, 2, 40)
    out.append((lip, CHROME))
    nuts = [cyl((cx + w / 2 + 0.1, cy + np.cos(a) * r * 0.175, cz + np.sin(a) * r * 0.175), 'x', r * 0.035, 1.0, 6)
            for a in np.linspace(0, 2 * np.pi, 7)[:-1]]
    out.append((union(nuts), GREY_D))
    notches = []
    for j in range(n_lug):
        a = 2 * np.pi * (j + 0.5) / n_lug
        r0 = r - (7.5 if j % 2 else 5.5)
        g = bev(w / 2 - 1.3, w / 2 + 1.0, -1.3, 1.3, r0, r + 1, k=0.2)
        notches.append(xform(g, about((0, 0, 0), (1, 0, 0), np.degrees(a))).translate([cx, cy, cz]))
    out[0] = (out[0][0] - union(notches), TYRE)          # shoulder lugs cut into the outer sidewall
    return out

# ------------------------------------------------------------------ frames
def R2T(solid, ox=0.0, oy=0.0, oz=0.0):
    """Robot-local -> truck frame: a solid authored standing (x right, -y front, z up, origin at ox, oy, oz
    of the truck frame) is laid face down: z -> -Y, y -> +Z."""
    T = about((0, 0, 0), (1, 0, 0), 90)
    return xform(solid, T).translate([ox, oy, oz])
