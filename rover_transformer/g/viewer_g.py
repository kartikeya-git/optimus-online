"""Build Truck_to_Rover.html for model F:  python viewer_f.py [out.html]
Truck first: stroke 0 is the reference truck, the last stroke ends standing in robot mode."""
import sys, json, base64
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
import model_g as model_f, g_text as f_text
import kin
Q = 64.0

def b64(a): return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()
def colmajor(T): return [round(float(x), 5) for x in np.asarray(T, float).T.reshape(-1)]

def part_mesh(m, n):
    V, F, AO, C, pal = [], [], [], [], []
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
        key = tuple(int(round(x * 255)) for x in rgb)
        if key not in pal: pal.append(key)
        V.append(v); F.append(f + off); AO.append(np.full(len(v), 255, np.uint8)); C.append(np.full(len(f), pal.index(key), np.uint8)); off += len(v)
    v = np.vstack(V); f = np.vstack(F)
    assert len(v) < 65535, (n, len(v))
    return dict(v=v, f=f, ao=np.concatenate(AO), ci=np.concatenate(C), c=pal)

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
    for n in names:
        mm = part_mesh(m, n)
        lo, hi = mm['v'].min(0), mm['v'].max(0)
        parts.append(dict(name=n, parent=idx[m.parts[n].parent] if m.parts[n].parent else -1, role=m.parts[n].role, rover=False,
                          v=b64(np.round(mm['v'] * Q).astype(np.int16)), f=b64(mm['f'].astype(np.uint16)), ao=b64(mm['ao']),
                          i=b64(mm['ci']), c=mm['c'], bb=[*np.round(lo, 1).tolist(), *np.round(hi, 1).tolist()]))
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
    F = facts(m, poses, sweep, pairs)
    data = dict(q=Q, parts=parts, base=b64(base), nparts=len(names), strokes=strokes, S=colmajor(np.eye(4)), tips=[],
                blurb=f_text.BLURB, where=f_text.WHERE, added=f_text.ADDED, joints=f_text.JOINTS, notes=f_text.NOTES,
                checks=f_text.checks(F))
    html = (HERE / '../f/viewer_f_template.html').read_text().replace('__DATA__', json.dumps(data, separators=(',', ':')))
    p = HERE / out; p.write_text(html)
    return p, F

if __name__ == '__main__':
    p, F = build(*(sys.argv[1:2]))
    print(p, f'{p.stat().st_size / 1e6:.2f} MB')
    for t in f_text.checks(F): print(' -', t)
