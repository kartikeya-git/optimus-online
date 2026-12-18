"""Export local-space smooth-normal rest GLB and exact 43-stop kinematic poses for step-by-step OptiX rendering."""
import struct
from .source import OUT, np, json, rig
from .data import assembly
from .layout import STAGES, frames, standing, rx, ry, I
from .views import COLORS

ROTATIONS = {
    'align', 'elbows', 'open', 'wings', 'visor', 'tips', 'twist', 'lamps',
    'lip', 'nose_out', 'nose_fold', 'nose_up', 'turn_half', 'turn', 'joint',
    'arches', 'forward', 'top', 'stacks', 'deck', 'truck'
}

# Tailored camera presets (view_tag, cam_dir_xyz, focus_mode, zoom_mult)
# focus_mode: 'full' (whole body), 'upper' (chest/head/cab/arms), 'lower' (legs/knees/feet), 'cab' (backpack/cab)
CAM_PRESETS = {
    'robot':     ('FRONT 3/4',    ( 2.45, -3.25,  1.15), 'full',  1.00),
    'align':     ('FRONT',        ( 0.85, -3.75,  0.45), 'lower', 1.15),
    'turn_half': ('FRONT 3/4',    ( 2.45, -3.15,  0.70), 'full',  1.02),
    'turn':      ('FRONT 3/4',    ( 2.45, -3.15,  0.70), 'full',  1.02),
    'wings':     ('REAR 3/4',     ( 2.40,  3.10,  1.50), 'upper', 1.08),
    'release':   ('REAR 3/4',     ( 2.65,  3.00,  1.55), 'upper', 1.12),
    'open':      ('REAR-SIDE',    ( 3.05,  2.45,  1.25), 'upper', 1.12),
    'visor':     ('REAR CLOSE',   ( 2.25,  2.55,  1.65), 'cab',   1.05),
    'blasters':  ('RIGHT 3/4',    ( 2.85, -2.55,  0.65), 'upper', 1.15),
    'grip':      ('RIGHT 3/4',    ( 2.70, -2.70,  0.55), 'upper', 1.15),
    'elbows':    ('RIGHT 3/4',    ( 2.80, -2.65,  0.65), 'upper', 1.15),
    'twist':     ('RIGHT 3/4',    ( 2.85, -2.60,  0.75), 'upper', 1.15),
    'reach':     ('RIGHT 3/4',    ( 2.80, -2.65,  0.80), 'upper', 1.15),
    'head':      ('FRONT HIGH',   ( 2.00, -3.10,  1.65), 'upper', 1.05),
    'lip':       ('FRONT-RIGHT',  ( 2.95, -2.40,  1.15), 'upper', 1.10),
    'nose_out':  ('FRONT-RIGHT',  ( 3.15, -2.15,  1.15), 'upper', 1.12),
    'lamps':     ('FRONT CLOSE',  ( 2.15, -3.10,  1.15), 'upper', 1.02),
    'nose_fold': ('FRONT-RIGHT',  ( 3.10, -2.20,  1.25), 'upper', 1.12),
    'nose_up':   ('FRONT-RIGHT',  ( 2.90, -2.45,  1.25), 'upper', 1.12),
    'width':     ('FRONT 3/4',    ( 2.25, -3.20,  1.10), 'upper', 1.08),
    'batten':    ('FRONT-RIGHT',  ( 2.65, -2.80,  1.30), 'upper', 1.10),
    'bonnet':    ('TOP-SIDE 3/4', ( 2.60,  2.70,  1.50), 'upper', 1.10),
    'lights':    ('TOP-SIDE 3/4', ( 2.65,  2.65,  1.55), 'upper', 1.12),
    'drawstep':  ('FRONT-RIGHT',  ( 3.00, -2.40,  1.05), 'upper', 1.14),
    'level':     ('FRONT-RIGHT',  ( 3.00, -2.40,  1.05), 'upper', 1.14),
    'joint':     ('FRONT-RIGHT',  ( 3.10, -2.20,  1.05), 'upper', 1.14),
    'tips':      ('FRONT HIGH',   ( 2.65, -2.65,  1.75), 'upper', 1.06),
    'arches':    ('FRONT-RIGHT',  ( 3.00, -2.35,  1.10), 'upper', 1.14),
    'corners':   ('FRONT 3/4',    ( 2.45, -3.00,  1.00), 'upper', 1.10),
    'bumper':    ('FRONT 3/4',    ( 2.35, -3.10,  0.95), 'upper', 1.08),
    'lower':     ('FRONT-RIGHT',  ( 3.10, -2.25,  1.05), 'upper', 1.14),
    'track':     ('FRONT 3/4',    ( 2.55, -2.95,  1.05), 'upper', 1.12),
    'steps':     ('FRONT-RIGHT',  ( 3.15, -2.15,  0.95), 'full',  1.02),
    'forward':   ('REAR-RIGHT',   ( 3.10,  2.30,  1.35), 'upper', 1.12),
    'top':       ('CAB TOP 3/4',  ( 2.85,  2.45,  1.45), 'upper', 1.14),
    'seat':      ('CAB TOP 3/4',  ( 2.90,  2.45,  1.35), 'full',  1.02),
    'stacks':    ('REAR 3/4',     ( 2.65,  3.00,  1.55), 'upper', 1.12),
    'toes':      ('TAIL LOW 3/4', ( 2.75,  2.60, -0.25), 'lower', 1.08),
    'deck':      ('DECK 3/4',     ( 2.55,  2.75,  0.45), 'lower', 1.05),
    'unlock':    ('DECK SIDE',    ( 3.15,  2.05,  0.35), 'lower', 1.08),
    'shorten':   ('DECK FULL',    ( 2.85,  2.55,  0.65), 'full',  1.00),
    'lock':      ('DECK SIDE',    ( 3.15,  2.05,  0.45), 'lower', 1.08),
    'truck':     ('TRUCK HERO',   ( 2.50, -2.50,  1.40), 'full',  1.00),
}

def export_rest_glb(items, path, palette=COLORS):
    view = rx(-90)
    doc = {
        'asset': {'version': '2.0', 'generator': 'RelayPrimeV6Steps'},
        'scene': 0, 'scenes': [{'nodes': []}],
        'nodes': [], 'meshes': [], 'materials': [], 'bufferViews': [], 'accessors': []
    }
    blob = bytearray()
    def acc(values, kind, component=5126):
        k = len(doc['accessors'])
        doc['bufferViews'].append(dict(buffer=0, byteOffset=len(blob), byteLength=values.nbytes))
        blob.extend(values.tobytes())
        doc['accessors'].append(dict(
            bufferView=k, componentType=component, count=len(values), type=kind,
            min=np.atleast_1d(values.min(0)).tolist(), max=np.atleast_1d(values.max(0)).tolist()
        ))
        return k
    for key, rgb in palette.items():
        mat = dict(name=key, pbrMetallicRoughness=dict(
            baseColorFactor=list(rgb) + [1.],
            metallicFactor=.75 if key == 'S' else (.48 if key == 'G' else .08),
            roughnessFactor=.18 if key in ('V', 'S') else (.82 if key == 'D' else .38)
        ))
        if key in ('L', 'I'):
            mat.update(emissiveFactor=[min(1.0, 1.2 * x) for x in rgb])
        doc['materials'].append(mat)
    groups = {}
    for l in items.values():
        xyz = rig.apply(view, l.v)
        groups.setdefault(l.group, {}).setdefault(l.color, []).append(xyz[l.f])
    for group, sub in groups.items():
        primitives = []
        for c, ts in sub.items():
            tri = np.vstack(ts)
            fn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            fn /= np.maximum(1.e-14, np.linalg.norm(fn, axis=1))[:, None]
            pts = tri.reshape(-1, 3)
            keys = np.round(pts * 1000).astype(np.int64)
            vnorm = np.repeat(fn, 3, axis=0).copy()
            _, inv = np.unique(keys, axis=0, return_inverse=True)
            order = np.argsort(inv, kind='mergesort')
            s_inv = inv[order]
            splits = np.flatnonzero(np.diff(s_inv)) + 1
            groups_idx = np.split(order, splits)
            cos_thresh = 0.788
            for idxs in groups_idx:
                if len(idxs) <= 1:
                    continue
                ns = vnorm[idxs]
                mask = (ns @ ns.T) >= cos_thresh
                avg = mask @ ns
                avg /= np.maximum(1.e-14, np.linalg.norm(avg, axis=1))[:, None]
                vnorm[idxs] = avg
            data = np.hstack([pts.round(5) / 1000, vnorm.round(5)]).astype('<f4')
            verts, ix = np.unique(data, return_inverse=True, axis=0)
            attributes = dict(POSITION=acc(verts[:, :3], 'VEC3'), NORMAL=acc(verts[:, 3:], 'VEC3'))
            primitives.append(dict(
                attributes=attributes,
                indices=acc(ix.ravel().astype('<u4'), 'SCALAR', 5125),
                material=list(palette).index(c)
            ))
        j = len(doc['meshes'])
        doc['meshes'].append(dict(name=group, primitives=primitives))
        doc['nodes'].append(dict(mesh=j, name=group))
        doc['scenes'][0]['nodes'].append(j)
    doc['buffers'] = [dict(byteLength=len(blob))]
    meta = json.dumps(doc, separators=(',', ':')).encode()
    meta += b' ' * ((-len(meta)) % 4)
    path.write_bytes(
        struct.pack('<4sIII4s', b'glTF', 2, 28 + len(meta) + len(blob), len(meta), b'JSON')
        + meta
        + struct.pack('<I4s', len(blob), b'BIN\0') + blob
    )
    print('EXPORTED', path.name, len(blob), 'bytes', flush=True)

def main():
    D = assembly()
    out_prev = OUT / 'preview'
    out_prev.mkdir(parents=True, exist_ok=True)
    export_rest_glb(D, out_prev / 'rest_groups.glb', COLORS)

    poses = [frames(i) for i in range(len(STAGES) + 1)]
    stills = [('robot', 1, 0, 'Standing Robot Mode (Start)'), *STAGES, ('truck', 5, 90, 'Set the locked 6x6 Semi-Truck down onto all 6 rolling wheels')]
    steps = []
    previous = None
    for i, (name, sheet, amount, label) in enumerate(stills):
        j = min(i, len(poses) - 1)
        pose = poses[j]
        base = standing @ ry(180, 0, 44) @ np.linalg.inv(pose['torso']) if i == j else I
        tr = {k: base @ m for k, m in pose.items()}
        moved = []
        if previous is not None:
            moved = [k for k in pose if not np.allclose(tr[k], previous[k], atol=1e-4)]
        previous = tr
        unit = 'deg' if name in ROTATIONS else 'mm'
        travel = (f'{amount}°' if unit == 'deg' else f'{amount} mm') if i else 'Start'
        view_tag, cam_dir, focus_mode, zoom = CAM_PRESETS[name]
        mats = {}
        for k, m in tr.items():
            mm = m.copy()
            mm[:3, 3] /= 1000.0
            mats[k] = mm.round(8).tolist()
        steps.append(dict(
            index=i, key=name, sheet=sheet, label=label, travel=travel,
            unit=unit, amount=amount, moved=moved,
            view_tag=view_tag, cam_dir=list(cam_dir), focus_mode=focus_mode, zoom=zoom,
            filename=f'step_{i:02d}_{name}.png',
            matrices=mats
        ))
    (out_prev / 'steps_poses.json').write_text(json.dumps(steps, separators=(',', ':')))
    print('EXPORTED steps_poses.json:', len(steps), 'steps', flush=True)

if __name__ == '__main__':
    main()
