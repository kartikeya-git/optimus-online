"""Real Rover Mk II meshes (x1.6) laid over the M0 block-out parts.

Each Rover print is cut, where a concept needs a new joint, into pieces; each piece rides on
one block-out part, so it follows that part through every stroke. Pieces are fitted to their
block-out part by a rigid move: the legs are straightened (the Rover stands with a 15.9 degree
splay), the wheel axles are levelled, and each piece is centred on its block-out part. Block-out
parts with no Rover piece are NEW parts (cab shells, hood, links, wings, stacks ...).

The meshes come from the Rover viewer (optimus-robot/Rover_MkII_Viewer.html): same triangles,
per-face paint and baked ambient occlusion, in native mm with Z up and front = -Y.
"""
import re, json, base64
from pathlib import Path
import numpy as np
from kin import rot, about, move

ROOT = Path(__file__).resolve().parents[2]
VIEWER = ROOT / 'optimus-robot' / 'Rover_MkII_Viewer.html'
K = 1.6                                       # Rover native -> block-out scale

HIP = np.array([12, 0, 139]) * K              # native joint pivots, scaled
SPLAY = np.degrees(np.arctan2(33, 116))       # Rover hip-to-ankle splay, 15.9 deg
LIFT = 14.0                                   # straight legs: raise so the boots sit on Z = 0

# where the Rover prints are cut (in the straightened, scaled frame)
CHEST_Y = -21.0       # 01_Cab: faces in front of this go with the chest (radiator)
FIN_Z = 338.0         # ... and those above this are the chest's top fins (cut off where a rebuild drops them)
SHOULDER_Z = 281.0    # 04_UpperArm: faces above this go with the shoulder pod (wheel housing, crown)
TOE_Y = -24.0         # 09_Boot: faces in front of this are the toe
KNEE_Y = -29.0        # 08_Greave: front armour plate in front of this, above KNEE_Z, is the knee shield
KNEE_Z = 40.0

# Rover print -> pieces: (piece, block-out part, cut by PLANES?); the last entry takes the rest
CUTS = {
    '01_Cab':           [('fins', 'chest', True), ('chest', 'chest', True), ('torso', 'torso', False)],
    '02_Helmet':        [('head', 'head', False)],
    '03_Pelvis':        [('pelvis', 'pelvis', False)],
    '04_UpperArm':      [('shoulder', 'pod_', True), ('bicep', 'bicep_', False)],
    '05_Gauntlet':      [('gauntlet', 'gauntlet_', False)],
    '06_Fist':          [('fist', 'fist_', False)],
    '07_Thigh':         [('thigh', 'thigh_', False)],
    '08_Greave':        [('kneeplate', 'knee_', True),
                         ('greave', 'greave_', False)],
    '09_Boot':          [('toe', 'toe_', True), ('heel', 'heel_', False)],
    '10_ShoulderWheel': [('fwheel', 'fwheel_', False)],
    '11_UpperWheel':    [('wheel1', 'wheel1_', False)],
    '12_LowerWheel':    [('wheel2', 'wheel2_', False)],
}
LEG = ('07_Thigh', '08_Greave', '09_Boot', '11_UpperWheel', '12_LowerWheel')
WHEEL = ('10_ShoulderWheel', '11_UpperWheel', '12_LowerWheel')

# body region of each piece, for the "where parts go" colouring
REGION = {'torso': 'torso', 'chest': 'chest', 'fins': 'chest', 'head': 'head', 'pelvis': 'pelvis',
          'shoulder': 'shoulder', 'bicep': 'arm', 'gauntlet': 'arm', 'fist': 'arm', 'fwheel': 'wheel',
          'thigh': 'thigh', 'greave': 'shin', 'kneeplate': 'knee', 'toe': 'foot', 'heel': 'foot',
          'wheel1': 'wheel', 'wheel2': 'wheel'}
REGION_RGB = {'torso': (0.84, 0.18, 0.12), 'chest': (0.98, 0.62, 0.10), 'head': (0.20, 0.45, 0.90),
              'pelvis': (0.55, 0.35, 0.75), 'shoulder': (0.95, 0.35, 0.55), 'arm': (0.98, 0.80, 0.25),
              'thigh': (0.30, 0.70, 0.45), 'shin': (0.10, 0.55, 0.55), 'knee': (0.60, 0.85, 0.35),
              'foot': (0.55, 0.40, 0.25), 'wheel': (0.22, 0.22, 0.24)}
NEW_RGB = (0.80, 0.84, 0.88)

# fit groups: Rover pieces in a group are scaled (X and Y only, shrink only, not below
# MIN_SCALE) and moved together onto the union of their block-out parts, so joints between them
# stay where the Rover has them. Wheels are never scaled: they are centred on their block-out
# wheel. 'z' in the flags also centres the group in Z (otherwise Rover heights are kept).
MIN_SCALE = 0.65
GROUPS = {
    'leg':      (('greave', 'kneeplate', 'heel', 'toe', 'wheel1', 'wheel2'),
                 ('greave_', 'knee_', 'heel_', 'toe_', 'wheel1_', 'wheel2_'), ''),
    'thigh':    (('thigh',), ('thigh_',), ''),
    'arm':      (('bicep', 'gauntlet', 'fist'), ('bicep_', 'gauntlet_', 'fist_'), 'z'),
    'shoulder': (('shoulder', 'fwheel'), ('pod_', 'fwheel_'), 'z'),
    'body':     (('torso', 'chest', 'fins'), ('torso', 'chest'), ''),
    'head':     (('head',), ('head',), ''),
    'pelvis':   (('pelvis',), ('pelvis',), ''),
}
POD_BOX = (np.array([83., -16, 279]), np.array([128., 47, 362]))   # shoulder pad envelope: crown, back plate, wheel
def _b64(s, t):
    return np.frombuffer(base64.b64decode(s), t)

# The Rover viewer carries the orange/green paint. Orange/green and red/blue are two schemes for
# the same robot and never mix: every Rover colour is mapped to the red/blue (Optimus) scheme.
# Greys, white, gold trim, lamps and the eye stay as they are.
RED_BLUE = {(236, 114, 45): (199, 31, 26), (171, 73, 30): (132, 20, 18),
            (38, 100, 79): (34, 66, 158), (18, 56, 46): (18, 32, 86)}

def _scheme(c):
    return np.array([RED_BLUE.get(tuple(int(x) for x in col), tuple(col)) for col in c], float) / 255

def rover_prints():
    """{name: dict(v, f, ao, ci, c)} for the 21 printed Rover parts, scaled x1.6."""
    s = VIEWER.read_text()
    d = json.loads(re.search(r'<script id="parts" type="application/json">(.*?)</script>', s, re.S).group(1))
    out = {}
    for p in d['parts']:
        if p['hw']:
            continue
        v = _b64(p['v'], np.int16).reshape(-1, 3) / 128.0 * K
        out[p['name']] = dict(v=v, f=_b64(p['f'], np.uint16).reshape(-1, 3).astype(np.int64),
                              ao=_b64(p['ao'], np.uint8).astype(float) / 255, ci=_b64(p['i'], np.uint8),
                              c=_scheme(p['c']))
    return out

def _xf(T, v):
    return v @ T[:3, :3].T + T[:3, 3]

def _axle(v):
    """Axle direction of a wheel mesh: the direction of least spread."""
    w, V = np.linalg.eigh(np.cov((v - v.mean(0)).T))
    a = V[:, 0]
    return a if a[0] >= 0 else -a

def straighten(name, v):
    """Rigid pre-move into the straight-legged neutral pose with level axles."""
    base, sgn = (name[:-2], 1 if name.endswith('_A') else -1) if name[-2:] in ('_A', '_B') else (name, 0)
    T = np.eye(4)
    if base in LEG:
        T = move([0, 0, LIFT]) @ about(HIP * [sgn, 1, 1], (0, 1, 0), SPLAY * sgn)
    if base in WHEEL:
        w = _xf(T, v); c = (w.min(0) + w.max(0)) / 2
        a = _axle(w); ax = np.array([1., 0, 0]) * (1 if sgn >= 0 else -1)
        if a @ ax < 0:
            a = -a
        n = np.cross(a, ax); s = np.linalg.norm(n)
        if s > 1e-9:
            T = about(c, n, np.degrees(np.arcsin(min(1.0, s)))) @ T
    return T

def split(mesh, n, d):
    """Cut a mesh with the plane n.x = d; returns (side n.x >= d, other side). Triangles that
    cross the plane are split, so the cut is clean (left open: these are display meshes)."""
    v, f, ao, ci = mesh
    s = v @ np.asarray(n, float) - d
    pos = s[f] >= 0
    allp, alln = pos.all(1), (~pos).all(1)
    mixed = np.where(~(allp | alln))[0]
    V, A = [v], [ao]; nv = len(v)
    fp, fn, cp, cn = [f[allp]], [f[alln]], [ci[allp]], [ci[alln]]
    extra_p, extra_n, ecp, ecn = [], [], [], []
    for t in mixed:
        tri = f[t]; p = pos[t]
        lone = int(np.where(p != (p.sum() >= 2))[0][0]) if p.sum() in (1, 2) else 0
        i, j, k = tri[lone], tri[(lone + 1) % 3], tri[(lone + 2) % 3]
        pts = []
        for a, b in ((i, j), (i, k)):
            u = s[a] / (s[a] - s[b])
            V.append((v[a] + u * (v[b] - v[a]))[None]); A.append(np.array([ao[a] + u * (ao[b] - ao[a])]))
            pts.append(nv); nv += 1
        pij, pik = pts
        lone_side = [(i, pij, pik)]; other = [(pij, j, k), (pij, k, pik)]
        if s[i] >= 0:
            extra_p += lone_side; extra_n += other; ecp += [ci[t]]; ecn += [ci[t]] * 2
        else:
            extra_n += lone_side; extra_p += other; ecn += [ci[t]]; ecp += [ci[t]] * 2
    v2, a2 = np.vstack(V), np.concatenate(A)
    def pack(F, C, ef, ec):
        F = np.vstack(F + ([np.array(ef, np.int64)] if ef else []))
        C = np.concatenate(C + ([np.array(ec, np.uint8)] if ec else []))
        return v2, F, a2, C
    return pack(fp, cp, extra_p, ecp), pack(fn, cn, extra_n, ecn)

def _compact(mesh):
    v, f, ao, ci = mesh
    used = np.unique(f); remap = -np.ones(len(v), np.int64); remap[used] = np.arange(len(used))
    return v[used], remap[f], ao[used], ci

# cuts as half-space lists (n, d): the piece is where n.x >= d for every plane (side A frame)
PLANES = {
    'fins':      [((0, -1, 0), -CHEST_Y), ((0, 0, 1), FIN_Z)],
    'chest':     [((0, -1, 0), -CHEST_Y)],
    'shoulder':  [((0, 0, 1), SHOULDER_Z)],
    'toe':       [((0, -1, 0), -TOE_Y)],
    'kneeplate': [((0, -1, 0), -KNEE_Y), ((0, 0, 1), KNEE_Z)],
}

def _raw_pieces():
    """Straightened, cut Rover pieces at true size: [(piece, part, print, side, mesh)]."""
    out = []
    for name, d in rover_prints().items():
        base, suf = (name[:-2], name[-1]) if name[-2:] in ('_A', '_B') else (name, '')
        mesh = (_xf(straighten(name, d['v']), d['v']), d['f'], d['ao'], d['ci'])
        for piece, part, cut in CUTS[base]:
            if not cut:
                cur, mesh = mesh, None
            else:
                cur, rest = mesh, []
                for n, dd in PLANES[piece]:
                    inside, outside = split(cur, n, dd)
                    rest.append(outside); cur = inside
                # put the outside pieces back together for the next cut
                v = rest[0][0]; F = [rest[0][1]]; C = [rest[0][3]]; A = rest[0][2]
                for r in rest[1:]:
                    off = len(v); v = np.vstack([v, r[0]]); A = np.concatenate([A, r[2]])
                    F.append(r[1] + off); C.append(r[3])
                mesh = (v, np.vstack(F), A, np.concatenate(C))
            if len(cur[1]):
                out.append((piece, part, name, suf, _compact(cur)))
    return out

_RAW = None

def pieces(model):
    """Rover pieces fitted to `model`'s block-out parts.
    Returns [dict(piece, part, print, region, v (true-size, straightened), f, ao, ci, c,
                  fit (4x4: scaled onto the block-out), true (4x4: moved only))]."""
    global _RAW
    if _RAW is None:
        _RAW = _raw_pieces()
    prints = rover_prints()
    bb = {}
    for k, p in model.parts.items():
        b = p.solid.bounding_box(); bb[k] = (np.array(b[:3]), np.array(b[3:]))
    def box_of(parts, suf):
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        for q in parts:
            n = q + suf if q.endswith('_') else q
            if q == 'pod_':
                l, h = POD_BOX
                if suf == 'B':
                    l, h = l * [-1, 1, 1], h * [-1, 1, 1]; l, h = np.minimum(l, h), np.maximum(l, h)
            else:
                l, h = bb[n]
            lo, hi = np.minimum(lo, l), np.maximum(hi, h)
        return lo, hi
    out = []
    for gname, (members, parts, flags) in GROUPS.items():
        for suf in ('A', 'B') if gname in ('leg', 'thigh', 'arm', 'shoulder') else ('',):
            mine = [r for r in _RAW if r[0] in members and r[3] == suf]
            if not mine:
                continue
            P = np.vstack([r[4][0] for r in mine])
            rlo, rhi = P.min(0), P.max(0); rc = (rlo + rhi) / 2
            blo, bhi = box_of(parts, suf); bc = (blo + bhi) / 2
            sc = np.ones(3)
            if 'noscale' not in flags:
                sc[:2] = np.clip((bhi - blo)[:2] / (rhi - rlo)[:2], MIN_SCALE, 1.0)
            t = np.array([bc[0] - rc[0], bc[1] - rc[1], bc[2] - rc[2] if 'z' in flags else 0.0])
            Fit = move(rc + t) @ np.diag(list(sc) + [1.]) @ move(-rc)
            Tru = move(t)
            for piece, part, name, s_, mesh in mine:
                target = part + suf if part.endswith('_') else part
                if target not in model.parts or piece in getattr(model, 'rebuilt', ()):
                    continue
                v, f, ao, ci = mesh
                fit, tru = Fit, Tru
                if piece.startswith(('wheel', 'fwheel')):     # wheels: exact centre, never scaled
                    l, h = bb[target]; c = (v.min(0) + v.max(0)) / 2
                    fit = tru = move((l + h) / 2 - c)
                out.append(dict(piece=piece + ('_' + suf if suf else ''), part=target, print=name,
                                region=REGION[piece], v=v, f=f, ao=ao, ci=ci, c=prints[name]['c'],
                                fit=fit, true=tru, scale=sc if not piece.startswith(('wheel', 'fwheel')) else np.ones(3)))
    return out

def piece_meshes(model, pcs, pose, S=np.eye(4), colour='paint', size='fit'):
    """{piece: [(verts, faces, rgba)]} posed like the block-out (for the matplotlib renderer).
    colour: 'paint' (Rover paint x AO) or 'region' (body-region colour)."""
    out = {}
    for p in pcs:
        T = S @ pose[p['part']] @ p[size]
        v = _xf(T, p['v'])
        if colour == 'region':
            out[p['piece']] = [(v, p['f'], np.array(list(REGION_RGB[p['region']]) + [1.]))]
            continue
        # one item per paint colour and occlusion band, so the painter shades per face
        items = []
        band = np.minimum((p['ao'][p['f']].mean(1) * 5).astype(int), 4)
        for ci in np.unique(p['ci']):
            for b in range(5):
                m = (p['ci'] == ci) & (band == b)
                if m.any():
                    items.append((v, p['f'][m], np.array(list(p['c'][ci] * (0.3 + 0.7 * (b + 0.5) / 5)) + [1.])))
        out[p['piece']] = items
    return out
