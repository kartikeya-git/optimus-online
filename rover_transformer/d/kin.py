"""M0 block-out kit: rigid parts made of simple solids, strokes (hinges and slides),
swept collision checks and quick renders.

Coordinates while authoring (robot mode): mm, X across the body, -Y = robot front, Z up,
feet on Z = 0. Parts are authored where they sit in robot mode, so every part starts with
the identity transform. A stroke moves one or more subtrees at the same time (a coupled
stroke). Each move's axis is given in robot-mode coordinates of a reference part (default:
the moving part's parent) and follows that part as it moves.
"""
import numpy as np
import manifold3d as m3d

M = m3d.Manifold

# ---------------------------------------------------------------- solids
def box(x0, x1, y0, y1, z0, z1):
    return M.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])

def cyl(c, axis, r, h, n=40):
    m = M.cylinder(h, r, r, n).translate([0, 0, -h / 2])
    if axis == 'x':
        m = m.rotate([0, 90, 0])
    elif axis == 'y':
        m = m.rotate([90, 0, 0])
    return m.translate(list(c))

def shell(outer, inner):
    """outer and inner are box() argument tuples; returns outer minus inner."""
    return box(*outer) - box(*inner)

def mx(solid):
    return solid.mirror([1, 0, 0])

# ---------------------------------------------------------------- transforms
def rot(axis, deg):
    a = np.asarray(axis, float); a /= np.linalg.norm(a)
    t = np.radians(deg); c, s = np.cos(t), np.sin(t)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + s * K + (1 - c) * K @ K

def about(point, axis, deg):
    T = np.eye(4); R = rot(axis, deg); p = np.asarray(point, float)
    T[:3, :3] = R; T[:3, 3] = p - R @ p
    return T

def move(v):
    T = np.eye(4); T[:3, 3] = v
    return T

# ---------------------------------------------------------------- model
class Part:
    def __init__(self, name, parent, pieces, role=''):
        self.name, self.parent, self.role = name, parent, role
        self.pieces = pieces                      # [(solid, rgb)]
        self.solid = M.batch_boolean([p for p, _ in pieces], m3d.OpType.Add) if len(pieces) > 1 else pieces[0][0]

class Model:
    def __init__(self, name):
        self.name = name
        self.parts = {}
        self.strokes = []          # [(phase, label, [moves])]
        self.initial = []          # moves that take the authored neutral pose to robot mode
        self.S = np.eye(4)         # set-down: final robot frame -> truck frame (truck: -Y forward, Z up)
    def add(self, name, parent, pieces, role=''):
        if not isinstance(pieces, list):
            pieces = [pieces]
        self.parts[name] = Part(name, parent, pieces, role)
        return name
    def side(self, name, parent, pieces, role=''):
        """Add a part for side A (+X) and its mirror for side B (-X). pieces are authored for +X."""
        if not isinstance(pieces, list):
            pieces = [pieces]
        assert name.endswith('_')
        for s, suf in ((1, 'A'), (-1, 'B')):
            pp = [(p if s > 0 else mx(p), c) for p, c in pieces]
            par = parent + suf if parent and parent.endswith('_') else parent
            self.add(name + suf, par, pp, role)
    def stroke(self, phase, label, *moves):
        self.strokes.append((phase, label, list(moves)))
    def children(self):
        ch = {k: [] for k in self.parts}
        for k, p in self.parts.items():
            if p.parent:
                ch[p.parent].append(k)
        return ch
    def subtree(self, name, ch=None):
        ch = ch or self.children()
        out, todo = [], [name]
        while todo:
            n = todo.pop(); out.append(n); todo += ch[n]
        return out

class During(float):
    """an angle that is turned only between t0 and t1 of its step (two joints of a hinge, one after the other)"""
    def __new__(cls, deg, t0=0.0, t1=1.0):
        v = float.__new__(cls, deg); v.t0, v.t1 = t0, t1; return v
    def __getnewargs__(self):
        return float(self), self.t0, self.t1

def rot_move(part, point, axis, deg, ref=None, sides=True):
    return ('rot', part, point, axis, deg, ref, sides)

def slide_move(part, vec, ref=None, sides=True):
    return ('slide', part, vec, None, None, ref, sides)

def place_move(part, T, ref=None):
    """Unplug a removable part and plug it in elsewhere: T is its new transform in the
    robot-mode frame of `ref`. Not swept (done by hand); it jumps at t = 0.5."""
    return ('place', part, T, None, None, ref, False)

def expand(model, moves):
    """A move on 'name_' expands to name_A (as given) and name_B (mirrored in X)."""
    out = []
    for kind, part, a, b, c, ref, sides in moves:
        if kind == 'place':
            if part.endswith('_'):
                F = np.diag([-1., 1, 1, 1])
                out.append(('place', part + 'A', a, None, None, ref + 'A' if ref and ref.endswith('_') else ref))
                out.append(('place', part + 'B', F @ a @ F, None, None, ref + 'B' if ref and ref.endswith('_') else ref))
            else:
                out.append(('place', part, a, None, None, ref))
            continue
        if part.endswith('_'):
            for s, suf in ((1, 'A'), (-1, 'B')):
                r = ref + suf if ref and ref.endswith('_') else ref
                if kind == 'rot':
                    p = np.array(a, float) * [s, 1, 1]
                    ax = np.array(b, float) * [1, s, s]          # axial vector under X-mirror
                    out.append(('rot', part + suf, p, ax, c, r))
                else:
                    out.append(('slide', part + suf, np.array(a, float) * [s, 1, 1], None, None, r))
        else:
            out.append((kind, part, np.array(a, float), None if b is None else np.array(b, float), c, ref))
    return out

def apply(model, pose, moves, t, ch=None):
    ch = ch or model.children()
    pose = dict(pose)
    for kind, part, a, b, c, ref in expand(model, moves):
        ref = ref if ref is not None else model.parts[part].parent
        Tr = pose[ref] if ref else np.eye(4)
        if kind == 'place':
            if t >= 0.5:
                pose[part] = Tr @ a
            continue
        if kind == 'rot':
            p = Tr[:3, :3] @ a + Tr[:3, 3]; d = Tr[:3, :3] @ b
            if isinstance(c, During):
                G = about(p, d, float(c) * min(max((t - c.t0) / (c.t1 - c.t0), 0.0), 1.0))
            else:
                G = about(p, d, c * t)
        else:
            G = move(Tr[:3, :3] @ a * t)
        for n in model.subtree(part, ch):
            pose[n] = G @ pose[n]
    return pose

def run(model):
    pose = {k: np.eye(4) for k in model.parts}
    if model.initial:
        pose = apply(model, pose, model.initial, 1.0)
    poses = [pose]
    for _, _, mv in model.strokes:
        pose = apply(model, pose, mv, 1.0)
        poses.append(pose)
    return poses

def placed(model, pose, name, S=np.eye(4)):
    T = S @ pose[name]
    return model.parts[name].solid.transform(T[:3, :].tolist())

# ---------------------------------------------------------------- checks
def _bb(s):
    b = s.bounding_box(); return np.array(b[:3]), np.array(b[3:])

def overlaps(model, pose, pairs, tol=0.5):
    """Return {(a,b): volume} for pairs that intersect by more than tol mm^3."""
    sol = {}
    hits = {}
    for a, b in pairs:
        for n in (a, b):
            if n not in sol:
                sol[n] = placed(model, pose, n)
        la, ha = _bb(sol[a]); lb, hb = _bb(sol[b])
        if np.any(la > hb) or np.any(lb > ha):
            continue
        v = (sol[a] ^ sol[b]).volume()
        if v > tol:
            hits[(a, b)] = v
    return hits

def rigid_pairs(model, poses):
    """Pairs whose relative transform never changes are one rigid body; skip them."""
    names = list(model.parts)
    rel = lambda P, a, b: np.linalg.inv(P[a]) @ P[b]
    keep = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            r0 = rel(poses[0], a, b)
            if any(not np.allclose(rel(P, a, b), r0, atol=1e-6) for P in poses[1:]):
                keep.append((a, b))
    return keep

def sweep(model, poses, samples=8, tol=0.5, allow=()):
    """Check every stroke at `samples` points. Only pairs that move relative to each
    other during that stroke are tested. Returns [(stroke_index, label, {(a,b): max_vol})]."""
    ch = model.children()
    allow = {tuple(sorted(p)) for p in allow}
    report = []
    names = list(model.parts)
    for k, (phase, label, mv) in enumerate(model.strokes):
        P0, P1 = poses[k], poses[k + 1]
        moving = [(a, b) for i, a in enumerate(names) for b in names[i + 1:]
                  if not np.allclose(np.linalg.inv(P0[a]) @ P0[b], np.linalg.inv(P1[a]) @ P1[b], atol=1e-6)
                  and tuple(sorted((a, b))) not in allow]
        worst = {}
        for t in np.linspace(0, 1, samples + 1)[1:]:
            P = apply(model, P0, mv, t, ch)
            for key, v in overlaps(model, P, moving, tol).items():
                worst[key] = max(worst.get(key, 0), v)
        report.append((k, f"{phase}: {label}", worst))
    return report

# ---------------------------------------------------------------- meshes for drawing
def meshes(model, pose, S=np.eye(4), skip=()):
    out = {}
    for k, p in model.parts.items():
        if k in skip:
            continue
        T = S @ pose[k]
        items = []
        for solid, rgb in p.pieces:
            mm = solid.transform(T[:3, :].tolist()).to_mesh()
            v = np.asarray(mm.vert_properties)[:, :3]; f = np.asarray(mm.tri_verts)
            items.append((v, f, np.array(list(rgb) + [1.0])))
        out[k] = items
    return out
