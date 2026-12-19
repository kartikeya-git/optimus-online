"""Build Transformation_Viewer.html: the three M0 concepts with the real Rover parts on them.

    python viewer.py          (from this folder, with the requirements.txt environment)

The page is one self-contained file (WebGL 2, no network). The Rover meshes are shared by the
three concepts; each concept carries its block-out parts, its strokes (re-played in the page
exactly as kin.apply does) and its set-down into truck mode.
"""
import sys, json, base64
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import kin, overlay, concept_a, concept_b, run
from palette import *

OUT = HERE / 'Transformation_Viewer.html'
Q = 64.0                                   # vertex quantisation: 1/64 mm in int16 (range +-512 mm)

def b64(a):
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()

def colmajor(T):
    return [round(float(x), 5) for x in np.asarray(T, float).T.reshape(-1)]

# ---------------------------------------------------------------- what each concept does, in words
CONCEPTS = [
    dict(key='A', build=concept_a.build,
         blurb='Backpack cab. The upper body turns 180° at the waist and the hollow backpack slides down the back to become the cab. The chest flips up and slides down the nose as the grille.',
         notes=['Cab is a rigid hollow backpack: it adds 52 mm behind the robot\'s back.',
                'Stacks ride inside the hollow cab in robot mode, then plug in behind it.',
                'Closed cab, continuous long hood, fenders with flares, fuel boxes from the forearms.',
                '19 strokes, none coupled.']),
    dict(key='A+', build=lambda: concept_a.build(collapsible=True),
         blurb='Telescoping backpack cab. Same as A, but the cab is two nested shells: the roof shell pulls out 34 mm only in truck mode, so the robot\'s backpack is 34 mm thinner.',
         notes=['Only change from A: the cab, and where the stacks live.',
                'Robot is 34 mm slimmer than A (upper body 118 deep vs 152).',
                'Stacks stand upright on the backpack corners in robot mode.',
                '20 strokes (one extra: pull the roof shell out). Recommended at M0.']),
    dict(key='B', build=concept_b.build,
         blurb='Chest cab. The torso stays upright and is the cab. The chest slides forward on rails and pulls three nested hood shells out; the pods swing to the front axle on parallel links; the legs swing back.',
         notes=['No waist turn: the Rover torso itself is the cab, upright.',
                'Slimmest robot (upper body 100 deep), fewest strokes (16), 4 coupled.',
                'Truck: open windscreen, head under a roof hole, stepped hood, links and thighs on show.',
                'Arms fold behind the cab as pods wider than the cab.']),
]

# Rover region -> what it becomes, per concept (A, A+, B)
WHERE = [
    ('chest', 'Chest (radiator)', 'flips up, slides down the nose: grille and bumper', 'same as A', 'slides out on rails: grille and bumper, pulls the hood shells'),
    ('torso', 'Torso', 'turns 180° at the waist: under the hood', 'same as A', 'stays upright: the cab'),
    ('head', 'Head', 'drops into the torso, hidden under the hood', 'same as A', 'drops into the cab, seen through the windscreen'),
    ('shoulder', 'Shoulder pads', 'slide down and in on a rail: front fenders', 'same as A', 'swing on parallel links: front fenders'),
    ('wheel', 'Shoulder wheels', 'front wheels', 'same as A', 'front wheels'),
    ('arm', 'Arms', 'lie along the frame under the cab: fuel boxes', 'same as A', 'fold behind the cab: sleeper pods'),
    ('pelvis', 'Pelvis', 'under the cab', 'same as A', 'slides up into the cab'),
    ('thigh', 'Thighs', 'under the cab (the cab slides over them)', 'same as A', 'swing back 90°, on show behind the cab'),
    ('shin', 'Shins', 'lie face-up: rear deck', 'same as A', 'swing back 90°: rear deck'),
    ('knee', 'Knee plates', 'swivel 180° to show the 5th wheel', 'same as A', 'stay on the shins (5th wheel on the calves)'),
    ('wheel', 'Shin wheels', 'rear tandem', 'same as A', 'rear tandem (slide forward in slots)'),
    ('foot', 'Feet', 'heels are the rear bumper, toes retract', 'same as A', 'same as A'),
]
NEW_PARTS = {'A': 'hollow cab, hood plate, chest arm, shoulder hubs, deck wings, blades, stacks',
             'A+': 'two-shell cab, hood plate, chest arm, shoulder hubs, deck wings, blades, stacks',
             'B': 'three hood shells, pod links, shoulder hubs, deck wings, blades, stacks'}

def setdown_tips(S):
    """Rotations (axis, deg) that, applied in order about the origin, give S's rotation."""
    R = S[:3, :3]
    for tips in ([], [((1, 0, 0), -90), ((0, 0, 1), 180)], [((1, 0, 0), 90)], [((1, 0, 0), -90)]):
        M = np.eye(3)
        for ax, deg in tips:
            M = kin.rot(ax, deg) @ M
        if np.allclose(M, R, atol=1e-9):
            return [[*ax, deg] for ax, deg in tips]
    raise ValueError('set-down rotation not covered')

def block_meshes(m):
    """Per part: one mesh (authored frame) with a colour index per face."""
    out = {}
    for k, p in m.parts.items():
        V, F, C, pal = [], [], [], []
        n = 0
        for solid, rgb in p.pieces:
            mm = solid.to_mesh()
            v = np.asarray(mm.vert_properties)[:, :3]; f = np.asarray(mm.tri_verts)
            key = tuple(int(round(c * 255)) for c in rgb)
            if key not in pal:
                pal.append(key)
            V.append(v); F.append(f + n); C.append(np.full(len(f), pal.index(key), np.uint8)); n += len(v)
        out[k] = dict(v=np.vstack(V), f=np.vstack(F), ci=np.concatenate(C), c=pal)
    return out

def concept_data(spec, rover_index):
    m = spec['build']()
    r, poses = run.evaluate(m)
    pcs = overlay.pieces(m)
    names = list(m.parts)
    idx = {n: i for i, n in enumerate(names)}
    with_rover = {p['part'] for p in pcs}
    meshes = block_meshes(m)
    parts = []
    for n in names:
        mm = meshes[n]
        lo, hi = mm['v'].min(0), mm['v'].max(0)
        parts.append(dict(name=n, parent=idx[m.parts[n].parent] if m.parts[n].parent else -1,
                          role=m.parts[n].role, rover=n in with_rover,
                          v=b64(np.round(mm['v'] * Q).astype(np.int16)), f=b64(mm['f'].astype(np.uint16)),
                          i=b64(mm['ci']), c=mm['c'], bb=[*np.round(lo, 1).tolist(), *np.round(hi, 1).tolist()]))
    base = np.array([[colmajor(P[n]) for n in names] for P in poses], np.float32)
    strokes = []
    for k, (phase, label, mv) in enumerate(m.strokes):
        moves = []
        for kind, part, a, b, c, ref in kin.expand(m, mv):
            ref = ref if ref is not None else m.parts[part].parent
            ri = idx[ref] if ref else -1
            if kind == 'place':
                moves.append(dict(k=2, p=idx[part], r=ri, T=colmajor(a)))
            elif kind == 'rot':
                moves.append(dict(k=0, p=idx[part], r=ri, a=np.round(a, 4).tolist(), b=np.round(b, 6).tolist(), c=float(c)))
            else:
                moves.append(dict(k=1, p=idx[part], r=ri, a=np.round(a, 4).tolist()))
        P0, P1 = poses[k], poses[k + 1]
        moving = [idx[n] for n in names if not np.allclose(P0[n], P1[n], atol=1e-6)]
        sw = r['sweep'][k][2]
        strokes.append(dict(phase=phase, label=label, moves=moves, moving=moving, clear=not sw))
    fits = []
    for p in pcs:
        j = rover_index[p['piece']]
        fits.append(dict(piece=j, part=idx[p['part']], fit=colmajor(p['fit']), true=colmajor(p['true'])))
    st = run.fmt
    metrics = dict(strokes=r['strokes'], coupled=r['coupled'], kinds=r['kinds'],
                   robot=st(r['robot']), upper=f"{r['upper_depth']:.0f}",
                   truck=st(r['truck_body'][[1, 0, 2]]), truck_h=f"{r['truck'][2]:.0f}",
                   clashes=f"{len(r['robot_overlaps'])} / {len(r['truck_overlaps'])} / {sum(bool(w) for *_, w in r['sweep'])}")
    scale = {}
    for p in pcs:
        if not p['piece'].endswith('_B'):
            scale[p['piece'].removesuffix('_A')] = np.round(p['scale'][:2], 2).tolist()
    return dict(key=spec['key'], name=m.name, blurb=spec['blurb'], notes=spec['notes'], parts=parts,
                base=b64(base), nparts=len(names), strokes=strokes, S=colmajor(m.S), tips=setdown_tips(m.S),
                fits=fits, metrics=metrics, newparts=NEW_PARTS[spec['key']], scale=scale)

def rover_data(model):
    pcs = overlay.pieces(model)
    out, index = [], {}
    for p in pcs:
        index[p['piece']] = len(out)
        out.append(dict(name=p['piece'], print=p['print'], region=p['region'],
                        v=b64(np.round(p['v'] * Q).astype(np.int16)), f=b64(p['f'].astype(np.uint16)),
                        ao=b64(np.round(p['ao'] * 255).astype(np.uint8)), i=b64(p['ci'].astype(np.uint8)),
                        c=np.round(p['c'] * 255).astype(int).tolist()))
    return out, index

def build():
    rover, index = rover_data(concept_a.build())
    concepts = [concept_data(s, index) for s in CONCEPTS]
    regions = {k: [round(c * 255) for c in v] for k, v in overlay.REGION_RGB.items()}
    data = dict(q=Q, rover=rover, concepts=concepts, regions=regions,
                region_names={'torso': 'Torso', 'chest': 'Chest', 'head': 'Head', 'pelvis': 'Pelvis', 'shoulder': 'Shoulders',
                              'arm': 'Arms', 'thigh': 'Thighs', 'shin': 'Shins', 'knee': 'Knee plates', 'foot': 'Feet', 'wheel': 'Wheels'},
                new_rgb=[round(c * 255) for c in overlay.NEW_RGB], where=WHERE)
    html = (HERE / 'viewer_template.html').read_text()
    html = html.replace('__DATA__', json.dumps(data, separators=(',', ':')))
    OUT.write_text(html)
    return OUT

if __name__ == '__main__':
    p = build()
    print(p, f"{p.stat().st_size / 1e6:.2f} MB")
