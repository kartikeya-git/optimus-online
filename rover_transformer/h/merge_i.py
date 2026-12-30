"""Fewer parts: whatever does not have to move is printed as one piece with what carries it.  Each entry says which place the part keeps: the truck's ('T'), the robot's ('R'), or so far (0 to 1) of the way it slid.
Found with a test that freezes one part after the other and folds the whole model: these touch nothing if they stay put."""
import numpy as np
import arms_i as AR
from chest_i import C
from legs_i import M, hull
import leg_exact as L

GAP = .36                                   # parts closer than twice this are welded where they face each other
# part, the place it keeps; it goes into the part that carried it
FUSE = [('wknk_', 'T'), ('warm_', 'T'),                                                  # the front wheel's old folding arm: the wheel now turns on the shoulder itself
        ('pipe_', 'R'), ('sleeve_', 'R'), ('stack_', 'R'),                                 # an exhaust is one piece on its swinging arm
        ('mirr_', 'R'), ('fplate_', 'T'), ('fin_', .75), ('ctip', .35), ('hpawl_', 'T')]
DROP = ('mirrors:', 'exhausts: the lower section', 'exhausts: each heat shield slides', 'forearm plates:', 'centre plate:', 'head: the two fins')      # steps that are no longer there


def grown(q, r=GAP):
    return M.batch_boolean([q.translate((np.array(d) * r).tolist()) for d in L.SPH[::3]] + [q], __import__('manifold3d').OpType.Add)


def fuse(m, child, carrier, T):
    """child becomes part of carrier; T places it (4x4, from the truck's drawing to its place on the carrier)"""
    a, b = m.parts[child], m.parts[carrier]; f = lambda q: q.transform(T[:3].tolist()); S = f(a.solid); bb = np.array(S.bounding_box()); near = AR.bx(*[v for i in range(3) for v in (bb[i] - 1, bb[i + 3] + 1)])
    weld = grown(S) ^ grown(b.solid ^ near); weld = (weld - S) - b.solid; ma, mb = m.mats.get(child) or m.mats.get(child[:-1]), m.mats.get(carrier) or m.mats.get(carrier[:-1])
    col = [c for _, c in a.pieces]; big = max(b.pieces, key=lambda p: p[0].volume())[1]
    b.pieces = list(b.pieces) + [(f(q), c) for q, c in a.pieces] + ([(weld, big)] if weld.volume() > .01 else []); solid = b.solid + S + weld; solid.num_tri(); D = solid.decompose(); D.sort(key=lambda d: -d.volume())
    if len([d for d in D if d.volume() > .01]) > 1:
        m.log[f'{child} loose from {carrier}'] = [round(d.volume(), 1) for d in D[1:] if d.volume() > .01]
    b.solid = D[0]
    for k in (carrier, carrier[:-1]):
        m.mats.pop(k, None)
    m.mats.pop(child, None); m.parts.pop(child)
    if b.parent == child:                                 # (the torso's foot goes into the cab that stands on it)
        b.parent = a.parent
    for n, p in m.parts.items():
        if p.parent == child:
            p.parent = carrier; m.moved[n] = T @ m.moved.get(n, np.eye(4))


def apply(m, poses):
    """poses: the model's fold with every part still on its own (truck first, robot last)"""
    rel = lambda q, n, p: np.linalg.inv(q[p]) @ q[n]; m.moved = {}
    for n, keep in FUSE:
        for suf in (('A', 'B') if n.endswith('_') else ('',)):
            a = n + suf; b = m.parts[a].parent; T = rel(poses[0] if keep == 'T' else poses[-1], a, b) @ np.linalg.inv(rel(poses[0], a, b))
            if not isinstance(keep, str):
                assert abs(T[:3, :3] - np.eye(3)).max() < 1e-6; T[:3, 3] *= keep
            fuse(m, a, b, T)
    fuse(m, 'chassis', 'cab', np.eye(4))
    for suf, f in (('A', 1), ('B', -1)):                   # the raised exhaust's foot stays clear of the backpack it swings over
        p = m.parts['sarm_' + suf]; g = AR.bx(*sorted((f * 26, f * 41)), 116, 136, 78, 83.32); p.solid = max((p.solid - g).decompose(), key=lambda d: d.volume()); p.pieces = [(q, c) for q, c in ((q - g, c) for q, c in p.pieces) if not q.is_empty()]; m.mats.pop('sarm_' + suf, None); m.mats.pop('sarm_', None)
    # what stays out now needs a little room: the tips of the helmet's fins under the roof's edge
    h = m.parts['head'].solid; g = M.batch_boolean([h.translate((np.array(d) * .36).tolist()) for d in L.SPH], __import__('manifold3d').OpType.Add) ^ AR.bx(-20, 20, 60, 100, 74, 95)
    for n in ('pec', 'roof'):
        p = m.parts[n]; p.solid = max((p.solid - g).decompose(), key=lambda d: d.volume()); k = [(q - g, c) for q, c in p.pieces]; keep_ = [i for i, (q, _) in enumerate(k) if not q.is_empty()]; p.pieces = [k[i] for i in keep_]
        if n in m.mats:
            m.mats[n] = [m.mats[n][i] for i in keep_]
    left = {n: T for n, T in m.moved.items() if n in m.parts and abs(T - np.eye(4)).max() > 1e-6}; assert not left, left


def strokes(S):
    gone = {a for a, _ in FUSE} | {'chassis'}
    name = {'chassis': 'cab'}; return [(ph, lab, [(q[0], name.get(q[1], q[1]), *q[2:]) for q in mv if q[1] not in gone or q[1] in name]) for ph, lab, mv in S if not lab.startswith(DROP)]
