"""Build Truck_Viewer.html for model E:  python viewer_e.py [module] [out.html]
Real Rover meshes (painted, baked occlusion) plus the new parts, replayed stroke by stroke in the page."""
import sys, json, base64, importlib
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
import kin, ovl
Q = 64.0

def b64(a): return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()
def colmajor(T): return [round(float(x), 5) for x in np.asarray(T, float).T.reshape(-1)]

def setdown_tips(S):
    R = S[:3, :3]
    for tips in ([], [((1, 0, 0), -90), ((0, 0, 1), 180)], [((1, 0, 0), 90)], [((1, 0, 0), -90)]):
        M = np.eye(3)
        for ax, deg in tips: M = kin.rot(ax, deg) @ M
        if np.allclose(M, R, atol=1e-9): return [[*ax, deg] for ax, deg in tips]
    raise ValueError('set-down rotation not covered')

def part_mesh(m, n):
    """One mesh per part in its authored frame: painted Rover mesh (with occlusion) or new-part colours."""
    pcs = ovl.disp(n)
    V, F, AO, C, pal = [], [], [], [], []
    off = 0
    if pcs:
        for v, f, ao, ci, cols in pcs:
            idx = []
            for c in cols:
                key = tuple(int(round(x * 255)) for x in c)
                if key not in pal: pal.append(key)
                idx.append(pal.index(key))
            V.append(v); F.append(f + off); AO.append(np.round(ao * 255).astype(np.uint8)); C.append(np.array(idx, np.uint8)[ci]); off += len(v)
        rover = True
    else:
        for solid, rgb in m.parts[n].pieces:
            mm = solid.to_mesh(); v = np.asarray(mm.vert_properties)[:, :3]; f = np.asarray(mm.tri_verts)
            key = tuple(int(round(x * 255)) for x in rgb)
            if key not in pal: pal.append(key)
            V.append(v); F.append(f + off); AO.append(np.full(len(v), 255, np.uint8)); C.append(np.full(len(f), pal.index(key), np.uint8)); off += len(v)
        rover = False
    v = np.vstack(V); f = np.vstack(F)
    assert len(v) < 65535, (n, len(v))
    return dict(v=v, f=f, ao=np.concatenate(AO), ci=np.concatenate(C), c=pal, rover=rover)

def build(modname='model_e', out='Truck_Viewer.html'):
    mod = importlib.import_module(modname)
    text = importlib.import_module('e_text')
    m = mod.build(); poses = kin.run(m)
    names = list(m.parts); idx = {n: i for i, n in enumerate(names)}
    parts = []
    for n in names:
        mm = part_mesh(m, n)
        lo, hi = mm['v'].min(0), mm['v'].max(0)
        parts.append(dict(name=n, parent=idx[m.parts[n].parent] if m.parts[n].parent else -1, role=m.parts[n].role, rover=mm['rover'],
                          v=b64(np.round(mm['v'] * Q).astype(np.int16)), f=b64(mm['f'].astype(np.uint16)), ao=b64(mm['ao']),
                          i=b64(mm['ci']), c=mm['c'], bb=[*np.round(lo, 1).tolist(), *np.round(hi, 1).tolist()]))
    base = np.array([[colmajor(P[n]) for n in names] for P in poses], np.float32)
    pairs = kin.rigid_pairs(m, poses)
    sweep = kin.sweep(m, poses, samples=6, tol=2)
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
        strokes.append(dict(phase=phase, label=label, moves=moves, moving=moving, clear=not sweep[k][2]))
    ro = kin.overlaps(m, poses[0], pairs, 2); to = kin.overlaps(m, poses[-1], pairs, 2)
    import run
    lo, hi = run.bbox(m, poses[-1], m.S); rlo, rhi = run.bbox(m, poses[0], np.eye(4))
    facts = dict(robot=(rhi - rlo), truck=(hi - lo), ro=ro, to=to, sweep=[(k, l, w) for k, l, w in sweep])
    data = dict(q=Q, parts=parts, base=b64(base), nparts=len(names), strokes=strokes, S=colmajor(m.S), tips=setdown_tips(m.S),
                blurb=text.BLURB, where=text.WHERE, added=text.ADDED, joints=text.JOINTS, notes=text.NOTES, checks=text.checks(facts))
    html = (HERE / 'viewer_e_template.html').read_text().replace('__DATA__', json.dumps(data, separators=(',', ':')))
    p = HERE / out; p.write_text(html)
    return p

if __name__ == '__main__':
    p = build(*(sys.argv[1:3]))
    print(p, f'{p.stat().st_size / 1e6:.2f} MB')
