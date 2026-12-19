"""Sculpting kit for the new parts, in the style of Relay Prime (optimus_new/relay/kit.py):
chamfered slabs with stepped relief tiers, crowned lofted sections, white wheel-arch flares,
vent packs, lamp bezels and engraved panel seams. Everything is built from convex hulls and
booleans on manifold3d solids, so it drops straight into kin parts.

Faces are named '+x', '-x', '+y', '-y', '+z', '-z' (or 'all')."""
import numpy as np
import manifold3d as m3d
from kin import M, box, cyl

def hull(pts):
    return M.hull_points([[float(a) for a in p] for p in pts])

def _faces(faces):
    return ('+x', '-x', '+y', '-y', '+z', '-z') if faces == 'all' else tuple(faces)

def bev(x0, x1, y0, y1, z0, z1, k=1.5, faces='all'):
    """Box with every edge around the listed faces chamfered by k (Rover slab lip)."""
    lo, hi = np.array([x0, y0, z0], float), np.array([x1, y1, z1], float)
    fs = _faces(faces)
    k = min(k, *((hi - lo) * 0.45))
    if k < 0.05 or not fs:
        return box(x0, x1, y0, y1, z0, z1)
    clo, chi = lo.copy(), hi.copy()
    for f in fs:
        a = 'xyz'.index(f[1])
        if f[0] == '+':
            chi[a] -= k
        else:
            clo[a] += k
    pts = []
    def corners(l, h):
        for x in (l[0], h[0]):
            for y in (l[1], h[1]):
                for z in (l[2], h[2]):
                    pts.append((x, y, z))
    corners(clo, chi)
    for f in fs:
        a = 'xyz'.index(f[1])
        l, h = clo.copy(), chi.copy()
        if f[0] == '+':
            h[a] = hi[a]
        else:
            l[a] = lo[a]
        for o in range(3):
            if o != a:
                l[o], h[o] = lo[o] + k, hi[o] - k
        corners(l, h)
    return hull(pts)

def loft(axis, sections):
    """Convex loft: sections = [(position along axis, [(u, v), ...])]; (u, v) are the other two
    axes in x-y-z order."""
    i = 'xyz'.index(axis)
    pts = []
    for a, poly in sections:
        for u, v in poly:
            p = [u, v]; p.insert(i, a); pts.append(p)
    return hull(pts)

def crown(axis, a0, a1, u0, u1, v0, v_edge, v_top, n=9, k=1.5, ui=None):
    """Crowned panel along `axis` (a0..a1): flat underside v0, top rising from v_edge at the
    u0/u1 edges to v_top in the middle (a gentle automotive crown), ends chamfered by k.
    ui: the half to crown (None both; '+' raise only towards u1 ...)."""
    us = np.linspace(u0, u1, n)
    mid = (u0 + u1) / 2
    def top(u):
        t = abs(u - mid) / ((u1 - u0) / 2)
        return v_top - (v_top - v_edge) * t ** 2
    sec = [(u0, v0), (u1, v0)] + [(u, top(u)) for u in us[::-1]]
    shrink = [(u0 + k, v0), (u1 - k, v0)] + [(min(max(u, u0 + k), u1 - k), top(u) - k) for u in us[::-1]]
    return loft(axis, [(a0, shrink), (a0 + k, sec), (a1 - k, sec), (a1, shrink)])

def arch(axis, a0, a1, cu, cv, r0, r1, deg0=0, deg1=180, n=12, k=0.8):
    """Wheel-arch flare: a ring segment around (cu, cv) between radii r0..r1, from deg0 to deg1
    (0 = +u, 90 = +v), extruded a0..a1 along axis, with the a1 face chamfered by k."""
    out = None
    ts = np.radians(np.linspace(deg0, deg1, n + 1))
    for t0, t1 in zip(ts[:-1], ts[1:]):
        secs = []
        for a, ro, ri in ((a0, r1, r0), (a1 - k, r1, r0), (a1, r1 - k, r0 + k)):
            secs.append((a, [(cu + ro * np.cos(t), cv + ro * np.sin(t)) for t in (t0, t1)] +
                            [(cu + ri * np.cos(t), cv + ri * np.sin(t)) for t in (t1, t0)]))
        seg = loft(axis, secs)
        out = seg if out is None else out + seg
    return out

def vents(axis, a0, a1, u0, u1, v0, v1, n=4, along='u'):
    """Vent pack on a face: a dark recessed frame and n raised slats. Returns [(solid, role)]
    with role 'frame' / 'slat' so callers pick the colours."""
    frame = bev(*_box(axis, a0, a0 + (a1 - a0) * 0.5, u0, u1, v0, v1), k=0.5)
    slats = []
    span = (u1 - u0) if along == 'u' else (v1 - v0)
    w = span / (2 * n + 1)
    for j in range(n):
        s0 = (u0 if along == 'u' else v0) + w * (2 * j + 1)
        if along == 'u':
            slats.append(bev(*_box(axis, a0, a1, s0, s0 + w, v0 + w, v1 - w), k=0.35))
        else:
            slats.append(bev(*_box(axis, a0, a1, u0 + w, u1 - w, s0, s0 + w), k=0.35))
    return [(frame, 'frame')] + [(s, 'slat') for s in slats]

def _box(axis, a0, a1, u0, u1, v0, v1):
    """box() bounds for a face-aligned rectangle: axis range a0..a1, the other two axes u, v."""
    lo = [u0, v0]; hi = [u1, v1]
    i = 'xyz'.index(axis)
    lo.insert(i, min(a0, a1)); hi.insert(i, max(a0, a1))
    return lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]

def fbox(axis, a0, a1, u0, u1, v0, v1):
    return box(*_box(axis, a0, a1, u0, u1, v0, v1))

def seams(solid, cuts):
    """Engrave panel lines: cuts are box() argument tuples subtracted from the solid."""
    for c in cuts:
        solid = solid - box(*c)
    return solid

def bolt(axis, a0, a1, u, v, r=1.3):
    c = [u, v]; c.insert('xyz'.index(axis), (a0 + a1) / 2)
    return cyl(tuple(c), axis, r, abs(a1 - a0), n=6)

def xform(solid, T):
    return solid.transform(np.asarray(T, float)[:3, :].tolist())
