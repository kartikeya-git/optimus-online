"""The printed pieces.  RULE: what does not have to move is one piece with its neighbour; every hinge and slide is printed in place; only what cannot be printed that way is put together, with a snap.
Model I is two prints and one push (and, if you like, the small core for its chest): the FRONT half (torso, arms, head) and the REAR half (waist, legs). Each is laid out in the place of the fold that shuts in the least support.
    python print_i.py CACHE.solids check           what each print is, its size, the gaps between its moving parts as printed, the support it needs
    python print_i.py CACHE.solids export DIR     front_half and rear_half as .3mf (one object, one part per colour) and .stl"""
import sys, os, pickle, zipfile
import numpy as np
H = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [H, H + '/../d', H + '/../f']
import kin
from manifold3d import Manifold as M, Mesh64, OpType
import manifold3d as m3d

# name, the part everything hangs on, what does not belong to it, printed as it stands after the step that starts with ..., the direction that points up on the bed (in the truck's axes)
PRINTS = [('front_half', 'cab', (), 'flanks: each headlight block', (0, -1, 0)), ('rear_half', 'waist', ('cab', 'core', 'chim_A', 'chim_B'), 'back skirt: each', (0, 0, 1)), ('core', 'core', (), None, (0, 0, -1))]
RIDE = {'tank_A': 'chim_A', 'tank_B': 'chim_B'}          # the long exhausts are printed standing in the side tanks, as in the truck
G = .15


def load(path):
    d = pickle.load(open(path, 'rb')); m = kin.Model('I')
    for n, (par, v, f) in d['p'].items():
        m.add(n, par, [(M(Mesh64(v, f)), (0, 0, 0))])
    m.strokes = d['s']; return m, kin.run(m)


def group(m, root, stop):
    own = [root]
    for a in own:
        own += [n for n, p in m.parts.items() if p.parent == a and n not in stop and n not in own]
    return own


def lay(m, P, root, stop, step, up):
    """-> parts of the print and each one's place on the bed (4x4, from the truck's drawing)"""
    N = group(m, root, stop); k = 0 if step is None else max(i for i, s in enumerate(m.strokes) if s[1].startswith(step)) + 1; q = P[k]; z = np.array(up, float); a = np.array([1.0, 0, 0]) if abs(z[0]) < .5 else np.array([0, 1.0, 0]); R = np.stack([a, np.cross(z, a), z]); B = np.eye(4); B[:3, :3] = R
    T = {n: B @ np.linalg.inv(q[root]) @ q[n] for n in N}; T.update({r: T[c] @ np.linalg.inv(P[0][c]) @ P[0][r] for c, r in RIDE.items() if c in N and r in m.parts}); N = list(T); b = np.array([m.parts[n].solid.transform(T[n][:3].tolist()).bounding_box() for n in N]); lo, hi = b[:, :3].min(0), b[:, 3:].max(0); S = np.eye(4); S[:3, 3] = [-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]]
    return N, {n: S @ T[n] for n in N}, hi - lo, k


def gaps(m, N, T):
    """-> neighbouring pairs, those closer than G (true distance, mm), and how many loose bodies the print has"""
    S = {n: m.parts[n].solid.transform(T[n][:3].tolist()) for n in N}; B = {n: np.array(s.bounding_box()) for n, s in S.items()}; R = []; pairs = 0
    for i, a in enumerate(N):
        for b in N[i + 1:]:
            if (B[a][:3] - G < B[b][3:]).all() and (B[b][:3] - G < B[a][3:]).all():
                pairs += 1; g = S[a].min_gap(S[b], G)
                if g < G:
                    R.append((round(g, 3), a, b))
    return pairs, sorted(R), len([d for d in M.batch_boolean(list(S.values()), OpType.Add).decompose() if d.volume() > .5])


COLOURS = {'orange': '#EC722D', 'green': '#235845', 'silver': '#8F959C', 'white': '#EEF0ED', 'black': '#16181C', 'red': '#D91A14'}      # six filaments; or print it in one and paint it


def filament(c):
    a = np.array(c[:3], float)
    if .78 < a.min() and a.max() < .85:          # the exhausts' chrome is silver, not white
        return 'silver'
    H = {k: np.array([int(v[i:i + 2], 16) for i in (1, 3, 5)]) / 255 for k, v in COLOURS.items()}; return min(H, key=lambda k: np.abs(a - H[k]).sum())


def slim(s, tol=.012):
    """the mesh with fewer triangles; if a corner strays outside the shape (it happened once: a spike of 3 mm) a finer tolerance is used"""
    b = np.array(s.bounding_box())
    for t in (tol, tol / 3, tol / 12, 0):
        q = s.simplify(t) if t else s; k = q.to_mesh64(); v = np.asarray(k.vert_properties)[:, :3]
        if (v.min(0) > b[:3] - .02).all() and (v.max(0) < b[3:] + .02).all() and abs(q.volume() - s.volume()) < .001 * s.volume():
            return k
        print(f'   a corner strayed at a tolerance of {t}:', np.round(v.min(0), 2).tolist(), 'the shape', np.round(b[:3], 2).tolist())
    raise ValueError('the shape itself is broken')


def export(path, out):
    m, P = load(path); os.makedirs(out, exist_ok=True); pieces = {n: [(M(m3d.Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32))), filament(c)) for v, f, c in L] for n, L in pickle.load(open(path, 'rb'))['c'].items()}
    for name, root, stop, step, up in PRINTS:
        N, T, size, k = lay(m, P, root, stop, step, up); cols = {}; W = []; plain = lambda q: (lambda k: M(Mesh64(np.asarray(k.vert_properties)[:, :3], np.asarray(k.tri_verts))))(q.to_mesh64())
        for n in N:                                                              # part by part: parts never touch, so their meshes are simply put side by side (one union of everything needed more memory than the machine has)
            own = plain(m.parts[n].solid); g = {}; t_ = T[n][:3].tolist()
            for q, c in pieces[n]:
                if not q.is_empty():
                    g.setdefault(c, []).append(q)
            g = {c: plain(M.batch_boolean(q, OpType.Add) ^ own) for c, q in g.items()}; rest = own - M.batch_boolean(list(g.values()), OpType.Add)
            if rest.volume() > .2:                                               # nothing of a part may be missing from the coloured file: it goes to the part's main colour
                c = max(g, key=lambda a: g[a].volume()); print(f'   {n}: {rest.volume():.1f} mm3 without a colour, printed {c}'); g[c] = plain(g[c] + rest)
            done = None
            for c, q in sorted(g.items(), key=lambda x: x[1].volume()):          # where two colours lie in each other the smaller one shows
                s = q if done is None else plain(q - done); done = q if done is None else plain(done + q)
                if not s.is_empty() and s.volume() > 1e-4:
                    cols.setdefault(c, []).append(slim(s.transform(t_)))
            W.append(slim(own.transform(t_)))
        join = lambda L: (lambda V, F_: (np.vstack(V), np.vstack([f_ + o for f_, o in zip(F_, np.cumsum([0] + [len(v_) for v_ in V[:-1]]))])))([np.asarray(k_.vert_properties)[:, :3] for k_ in L], [np.asarray(k_.tri_verts).astype(np.int64) for k_ in L])
        objs = [(c, *join(L)) for c, L in sorted(cols.items(), key=lambda x: len(x[1]))]; v, f = join(W); v = v.astype('<f4'); t = v[f]; nn = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); nn /= np.maximum(np.linalg.norm(nn, axis=1, keepdims=True), 1e-12)
        rec = np.zeros(len(f), dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])); rec['n'], rec['v'] = nn, t
        open(f'{out}/{name}.stl', 'wb').write(b'Rover Mk II model I'.ljust(80, b' ') + np.uint32(len(f)).tobytes() + rec.tobytes())
        mats = ''.join(f'<base name="{c}" displaycolor="{COLOURS[c]}FF"/>' for c, *_ in objs); xml = []
        for i, (c, v, f) in enumerate(objs):
            xml.append(f'<object id="{i + 2}" type="model" name="{c}" pid="1" pindex="{i}"><mesh><vertices>' + ''.join('<vertex x="%.5f" y="%.5f" z="%.5f"/>' % tuple(p) for p in v.tolist()) + '</vertices><triangles>' + ''.join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(p) for p in f.tolist()) + '</triangles></mesh></object>')
        top = len(objs) + 2; doc = '<?xml version="1.0" encoding="UTF-8"?><model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><metadata name="Title">Rover Mk II ' + name.replace('_', ' ') + f'</metadata><resources><basematerials id="1">{mats}</basematerials>' + ''.join(xml) + f'<object id="{top}" type="model" name="{name}"><components>' + ''.join(f'<component objectid="{i + 2}"/>' for i in range(len(objs))) + f'</components></object></resources><build><item objectid="{top}"/></build></model>'
        with zipfile.ZipFile(f'{out}/{name}.3mf', 'w', zipfile.ZIP_DEFLATED, compresslevel=9) as z:
            z.writestr('[Content_Types].xml', '<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
            z.writestr('_rels/.rels', '<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>'); z.writestr('3D/3dmodel.model', doc)
        print(f'{name}: {len(N)} moving parts, {len(objs)} colours, {np.round(size, 1).tolist()} mm, solid volume {sum(m.parts[n].solid.volume() for n in N) / 1000:.0f} cm3,', *(f'{e} {os.path.getsize(f"{out}/{name}.{e}") / 1e6:.1f} MB' for e in ('stl', '3mf')))


def check(path, tries=None):
    m, P = load(path)
    for name, root, stop, step, up in tries or PRINTS:
        N, T, size, k = lay(m, P, root, stop, step, up); pairs, R, bodies = gaps(m, N, T)
        print(f'{name}: {len(N)} moving parts in one print, {bodies} separate bodies{"" if bodies == len(N) else "   <- PARTS FUSED"}, laid out as after step {k}, {size[0]:.0f} x {size[1]:.0f} mm on the bed, {size[2]:.0f} mm high, {sum(m.parts[n].solid.volume() for n in N) / 1000 * 1.24:.0f} g if solid; {pairs} neighbouring pairs, closer than {G} mm: {len(R)}')
        print('   ' + (', '.join(f'{a}/{b} {g:.2f}' for g, a, b in R) or 'none'))


if __name__ == '__main__':
    if sys.argv[2] == 'check':
        check(sys.argv[1])
    else:
        export(sys.argv[1], sys.argv[3])
