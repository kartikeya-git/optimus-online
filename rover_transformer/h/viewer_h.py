"""Build Truck_to_Rover.html for model H:  python viewer_h.py [out.html]
Truck first: stroke 0 is the reference truck, the last stroke ends standing in robot mode."""
import sys, json, base64, gzip
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
import model_h as model_f, h_text as f_text
import kin
Q = 64.0

def b64(a): return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()
def z64(a): return base64.b64encode(gzip.compress(np.ascontiguousarray(a).tobytes(), 9, mtime=0)).decode()
def colmajor(T): return [round(float(x), 5) for x in np.asarray(T, float).T.reshape(-1)]

CREASE = 33.0                                               # faces meeting at more than this stay a hard edge

def smooth_normals(v, f, crease=CREASE):
    """Smooth shading: per-vertex normals (corner-angle weighted), with vertices split wherever faces meet at more than
    `crease` degrees so hard edges stay crisp. Returns (v, f, normals) re-indexed."""
    F = len(f)
    p = v[f]
    fn = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
    fn = fn / np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-12)
    def ang(a, b, c):
        u, w = b - a, c - a
        cs = (u * w).sum(1) / np.maximum(np.linalg.norm(u, axis=1) * np.linalg.norm(w, axis=1), 1e-12)
        return np.arccos(np.clip(cs, -1, 1))
    wa = np.stack([ang(p[:, 0], p[:, 1], p[:, 2]), ang(p[:, 1], p[:, 2], p[:, 0]), ang(p[:, 2], p[:, 0], p[:, 1])], 1).reshape(-1)
    vid = f.reshape(-1); fid = np.repeat(np.arange(F), 3)
    order = np.argsort(vid, kind='stable'); sv = vid[order]
    starts = np.r_[0, np.flatnonzero(np.diff(sv)) + 1]; counts = np.diff(np.r_[starts, len(sv)])
    grp = np.repeat(np.arange(len(starts)), counts); d = counts[grp]
    a_idx = np.repeat(np.arange(len(sv)), d)
    b_idx = starts[grp[a_idx]] + (np.arange(len(a_idx)) - np.repeat(np.cumsum(d) - d, d))
    ca, cb = order[a_idx], order[b_idx]
    ok = (fn[fid[ca]] * fn[fid[cb]]).sum(1) > np.cos(np.radians(crease))
    acc = np.zeros((3 * F, 3)); np.add.at(acc, ca[ok], fn[fid[cb[ok]]] * wa[cb[ok]][:, None])
    ln = np.linalg.norm(acc, axis=1, keepdims=True)
    n = np.where(ln > 1e-9, acc / np.maximum(ln, 1e-12), fn[fid])
    key = np.c_[vid, np.round(n * 40).astype(np.int64)]
    uk, inv = np.unique(key, axis=0, return_inverse=True); inv = inv.reshape(-1)
    n2 = np.zeros((len(uk), 3)); np.add.at(n2, inv, n)
    n2 /= np.maximum(np.linalg.norm(n2, axis=1, keepdims=True), 1e-12)
    return v[uk[:, 0]], inv.reshape(F, 3), n2

def part_mesh(m, n):
    V, F, AO, C, N, pal = [], [], [], [], [], []
    off = 0
    part = m.parts[n]
    if getattr(part, 'display', None):                      # kit parts: painted surfaces (collision uses part.solid)
        src = [(np.asarray(v, float), np.asarray(f), rgb) for v, f, rgb in part.display]
    else:
        src = []
        for solid, rgb in part.pieces:
            mm = solid.to_mesh(); src.append((np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), rgb))
    for v, f, rgb in src:
        if not len(f): continue
        v, f, nr = smooth_normals(v, f)
        key = tuple(int(round(x * 255)) for x in rgb)
        if key not in pal: pal.append(key)
        V.append(v); F.append(f + off); N.append(nr); AO.append(np.full(len(v), 255, np.uint8)); C.append(np.full(len(f), pal.index(key), np.uint8)); off += len(v)
    v = np.vstack(V); f = np.vstack(F)
    return dict(v=v, f=f, n=np.vstack(N), ao=np.concatenate(AO), ci=np.concatenate(C), c=pal)

def bake_ao(meshes, poses0, names, rays=24, reach=7.0, floor=0.42):
    """Ambient occlusion baked per vertex in the truck pose: rays over each vertex's hemisphere, hits within `reach`
    mm darken it (nearer hits darken more). Crevices, grooves and the undersides of lips go dark, open faces stay lit.
    Needs embreex (fast ray casting); without it every vertex stays fully lit."""
    try:
        import trimesh
        from trimesh.ray.ray_pyembree import RayMeshIntersector
    except Exception:
        return
    W, Fs, off = [], [], 0
    for n, mm in zip(names, meshes):
        big = len(mm['v']) >= 65535
        T = np.asarray(poses0[n]); v = mm['v'] @ T[:3, :3].T + T[:3, 3]
        W.append(v); Fs.append(mm['f'] + off); off += len(v)
    scene = trimesh.Trimesh(np.vstack(W), np.vstack(Fs), process=False)
    hit = RayMeshIntersector(scene)
    rng = np.random.default_rng(7)
    u = rng.random((rays, 2)); r = np.sqrt(u[:, 0]); ph = 2 * np.pi * u[:, 1]
    local = np.c_[r * np.cos(ph), r * np.sin(ph), np.sqrt(1 - u[:, 0])]           # cosine-weighted hemisphere
    for n, mm, v in zip(names, meshes, W):
        T = np.asarray(poses0[n]); nr = mm['n'] @ T[:3, :3].T
        a = np.where(np.abs(nr[:, 0:1]) < 0.9, np.array([[1.0, 0, 0]]), np.array([[0, 1.0, 0]]))
        t1 = np.cross(nr, a); t1 /= np.linalg.norm(t1, axis=1, keepdims=True); t2 = np.cross(nr, t1)
        occ = np.zeros(len(v))
        for k in range(0, len(v), 40000):
            sl = slice(k, k + 40000)
            d = (local[None, :, 0:1] * t1[sl, None] + local[None, :, 1:2] * t2[sl, None] + local[None, :, 2:3] * nr[sl, None]).reshape(-1, 3)
            o = np.repeat(v[sl] + nr[sl] * 0.06, rays, axis=0)
            loc, ir, _ = hit.intersects_location(o, d, multiple_hits=False)
            dist = np.full(len(o), np.inf); dist[ir] = np.linalg.norm(loc - o[ir], axis=1)
            w = np.clip(1 - dist / reach, 0, 1)
            occ[sl] = w.reshape(-1, rays).mean(1)
        ao = np.clip(1 - 1.25 * occ, 0, 1)
        mm['ao'] = np.round(255 * (floor + (1 - floor) * ao)).astype(np.uint8)

def facts(m, poses, sweep, pairs):
    def bbox(P):
        pts = np.vstack([np.array(kin.placed(m, P, n).bounding_box()).reshape(2, 3) for n in m.parts])
        return pts.min(0), pts.max(0)
    tl, th = bbox(poses[0]); rl, rh = bbox(poses[-1])
    st = [n for n, p in m.parts.items() if p.role == 'stack']
    pts = np.vstack([np.array(kin.placed(m, poses[0], n).bounding_box()).reshape(2, 3) for n in m.parts if n not in st])
    return dict(truck=th - tl, truck_body=pts.max(0) - pts.min(0), robot=rh - rl,
                to=kin.overlaps(m, poses[0], pairs, 2), ro=kin.overlaps(m, poses[-1], pairs, 2),
                sweep=[(k, l, w) for k, l, w in sweep])

def build(out='Truck_to_Rover.html'):
    m = model_f.build(); poses = kin.run(m)
    names = list(m.parts); idx = {n: i for i, n in enumerate(names)}
    parts = []
    meshes = [part_mesh(m, n) for n in names]
    bake_ao(meshes, poses[0], names); truck_ao = [mm['ao'].copy() for mm in meshes]
    bake_ao(meshes, poses[-1], names)                       # the lighter of truck and robot: faces hidden in one mode aren't black in the other
    for mm, ao in zip(meshes, truck_ao): mm['ao'] = np.maximum(mm['ao'], ao)
    for n, mm in zip(names, meshes):
        big = len(mm['v']) >= 65535
        lo, hi = mm['v'].min(0), mm['v'].max(0)
        parts.append(dict(name=n, parent=idx[m.parts[n].parent] if m.parts[n].parent else -1, role=m.parts[n].role, rover=False,
                          v=z64(np.round(mm['v'] * Q).astype(np.int16)), f=z64(mm['f'].astype(np.uint32 if big else np.uint16)), f32=int(big),
                          n=z64(np.round(mm['n'] * 127).astype(np.int8)), ao=z64(mm['ao']), i=z64(mm['ci']), c=mm['c'], bb=[*np.round(lo, 1).tolist(), *np.round(hi, 1).tolist()]))
    base = np.array([[colmajor(P[n]) for n in names] for P in poses], np.float32)
    pairs = kin.rigid_pairs(m, poses)
    sweep = kin.sweep(m, poses, samples=8, tol=2)
    strokes = []
    for k, (phase, label, mv) in enumerate(m.strokes):
        moves = []
        for kind, part, a, b, c, ref in kin.expand(m, mv):
            ref = ref if ref is not None else m.parts[part].parent
            ri = idx[ref] if ref else -1
            if kind == 'place': moves.append(dict(k=2, p=idx[part], r=ri, T=colmajor(a)))
            elif kind == 'rot': moves.append(dict(k=0, p=idx[part], r=ri, a=np.round(a, 4).tolist(), b=np.round(b, 6).tolist(), c=float(c)))
            else: moves.append(dict(k=1, p=idx[part], r=ri, a=np.round(a, 4).tolist()))
        P0, P1 = poses[k], poses[k + 1]
        moving = [idx[n] for n in names if not np.allclose(P0[n], P1[n], atol=1e-6)]
        if len(moving) == len(names): moving = []           # whole-toy turns: no highlight
        strokes.append(dict(phase=phase, label=label, moves=moves, moving=moving, clear=not sweep[k][2]))
    jp = []                                                 # posable joints (robot mode): unit moves per side, scaled by the slider
    for key, lab, part, pnt, ax, sg, lo, hi, clk in getattr(m, 'poses', []):
        side = {}
        st = getattr(model_f, 'STANCE', {}).get(key, 0.0)       # its angle in the robot's stance, the pose the moves start from
        for k_, val in (('A', (st + 1.0, st)), ('B', (st, st + 1.0))):
            side[k_] = [dict(k=0, p=idx[pt_], r=idx[ref if ref is not None else m.parts[pt_].parent], a=np.round(a_, 4).tolist(), b=np.round(b_, 6).tolist(), c=float(c_))
                        for kind, pt_, a_, b_, c_, ref in kin.expand(m, model_f.pose_moves({key: val})) if kind == 'rot' and part in (pt_, pt_[:-1])]
        one = part in m.parts                                # a part in the middle has one value, kept as side A's
        if one: side['B'] = []
        lk = {}
        if key in getattr(model_f, 'LOCKS', {}):
            for k_, val in (('A', (1.0, 0.0)), ('B', (0.0, 1.0))):
                full = kin.expand(m, model_f.pose_moves({key: val}, unlock=(key,)))
                lk[k_] = [dict(k=1, p=idx[pt_], r=idx[ref if ref is not None else m.parts[pt_].parent], a=np.round(a_, 4).tolist())
                          for kind, pt_, a_, b_, c_, ref in full if kind == 'slide' and pt_.endswith(k_)]
            lk['at'] = list(model_f.LOCKS[key][2])
        jp.append(dict(key=key, st=st, label=lab, lo=lo, hi=hi, step=clk, A=side['A'], B=side['B'], lock=lk or None, one=one))
    F = facts(m, poses, sweep, pairs)
    data = dict(q=Q, parts=parts, base=b64(base), nparts=len(names), strokes=strokes, S=colmajor(np.eye(4)), tips=[],
                blurb=f_text.BLURB, where=f_text.WHERE, added=f_text.ADDED, joints=f_text.JOINTS, notes=f_text.NOTES,
                checks=f_text.checks(F), poses=jp, presets=getattr(model_f, 'PRESETS', {}), skirt=dict(fskirt=['hip', *model_f.SKIRT_LIFT], bskirt=['hip', [-x for x in model_f.BACK_LIFT[0][::-1]], list(model_f.BACK_LIFT[1][::-1])], sskirt=['twist', *model_f.TWIST_LIFT]))
    html = (HERE / 'viewer_h_template.html').read_text().replace('__DATA__', json.dumps(data, separators=(',', ':')))
    p = HERE / out; p.write_text(html)
    return p, F

if __name__ == '__main__':
    p, F = build(*(sys.argv[1:2]))
    print(p, f'{p.stat().st_size / 1e6:.2f} MB')
    for t in f_text.checks(F): print(' -', t)
