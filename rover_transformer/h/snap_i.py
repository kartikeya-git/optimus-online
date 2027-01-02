"""Snaps: every part clicks where it comes to rest, in the truck and on the robot, and the posable joints click at their steps.
One of the two parts has a small round bump that stands DEEP into the other's face; that face has a dimple for every rest. Between far apart rests a shallow track keeps the bump off the face,
so a joint turns freely and clicks at its ends.  The places were found with a search: solid behind the bump, solid under the dimple, a face round it to ride over, nothing else in the way."""
import numpy as np
import manifold3d as m3d
import kin
import arms_i as AR
import doors_i as DR
import compact_i as CO
import leg_exact as L
from chest_i import C
from legs_i import M

DEEP, ROOM, HUMP = .15, .10, 2.3        # how deep a bump stands in the face; the room round it in its dimple (as a share of its radius); the track starts this far from a rest
# part, where it rests ('rests 0 1': the first two of all its places in the fold), True: the bump is on the part itself (False: on what carries it), the bump's place its direction, its radius, drawn as in the truck (side A; side B is its mirror image); and, when it clicks against another part than the one that carries it, that part
SNAPS = [
    ('hlink_', 'both', True, (6.1, 27.75, 55.56), (-1.0, 0.0, 0.0), 0.5),
    ('hood', 'both', False, (6.1, 25.55, 55.45), (-1.0, 0.0, 0.0), 0.5),
    ('grille', 'both', True, (9.6, 5.45, 54.25), (-1.0, 0.0, 0.0), 0.6),
    ('neck', 'both', True, (13.45, 101.2, 81.4), (-1.0, 0.0, 0.0), 0.95),
    ('roof', 'both', True, (13.45, 104.15, 83.9), (-1.0, 0.0, 0.0), 0.7),
    ('slink_', 'truck', False, (1.54, 63.62, 37.87), (0.0, 0.93, -0.367), 0.95),
    ('slink_', 'robot', False, (23.22, 50.4, 46.8), (0.0, -0.595, 0.804), 0.95),
    ('lamp_', 'truck', False, (16.31, 3.9, 43.1), (0.0, 0.0, -1.0), 0.95),
    ('rbody_', 'truck', False, (35.5, 219.68, 28.86), (-1.0, 0.0, 0.0), 0.95),
    ('shang_', 'truck', False, (11.13, 120.5, 47.15), (0.0, -1.0, -0.0), 0.95),
    ('shang_', 'robot', True, (12.68, 121.72, 45.7), (0.0, 0.0, 1.0), 0.95),
    ('bshelf_', 'truck', False, (6.3, 132.82, 53.84), (-1.0, 0.0, 0.0), 0.95),
    ('bshelf_', 'robot', False, (6.3, 137.31, 48.05), (-1.0, -0.0, 0.0), 0.95),
    ('spine', 'truck', True, (-2.15, 54.94, 62.34), (1.0, 0.0, 0.0), 0.95),
    ('spine', 'robot', True, (-2.15, 55.44, 65.96), (1.0, 0.0, 0.0), 0.95),
    ('calf1_', 'truck', True, (4.34, 170.76, 55.6), (0.0, 1.0, 0.0), 0.95),
    ('calf1_', 'robot', False, (11.89, 212.4, 55.75), (-1.0, 0.0, -0.0), 0.95),
    ('calf2_', 'truck', True, (34.94, 215.24, 55.58), (0.0, -1.0, 0.0), 0.95),
    ('calf2_', 'robot', False, (28.91, 212.84, 55.83), (1.0, -0.0, -0.0), 0.95),
    ('sole_', 'truck', False, (35.75, 242.69, 48.98), (1.0, 0.0, 0.0), 0.95, 'tail_A'),
    ('sole_', 'robot', True, (6.25, 234.47, 50.56), (1.0, 0.0, 0.0), 0.95, 'tail_A'),
    ('heel_', 'both', False, (39.0, 257.92, 41.12), (1.0, 0.0, 0.0), 0.95),
    ('lbar', 'both', False, (24.5, 69.17, 77.34), (1.0, 0.0, 0.0), 0.5),
    ('wind_', 'rests 0 1', True, (25.12, 65.96, 77.06), (0.0, -0.765, -0.644), 0.6),
    ('wind_', 'rests 0 1 2', False, tuple(DR.on(DR.DX - DR.CAM[1] * np.cos(np.radians(DR.CAM[0] + DR.WIDE)), DR.KNF[0][1] + .3, DR.DB + DR.CAM[1] * np.sin(np.radians(DR.CAM[0] + DR.WIDE)))), (0.0, -0.765, -0.644), 0.4),
    ('lid_', 'both', True, (8.42, 64.16, 75.79), (-0.996, -0.056, 0.067), 0.45),
    ('bplate', 'truck', False, (13.9, 138.28, 62.43), (-1.0, 0.0, 0.0), 0.6),
    ('bplate', 'robot', False, (16.0, 140.58, 60.95), (0.0, -0.831, 0.556), 0.6),
    ('deck_', 'both', False, (30.5, 81.68, 79.72), (1.0, 0.0, 0.0), 0.7),
    ('ax1_', 'truck', False, (38.2, 173.96, 18.16), (-1.0, 0.0, 0.0), 0.95),
    ('toe_', 'truck', False, (35.9, 250.85, 44.3), (1.0, 0.0, 0.0), 0.95),
    ('toe_', 'robot', True, (36.3, 244.46, 40.94), (-1.0, 0.0, 0.0), 0.95),
    ('bump_', 'truck', False, (34.0, 8.07, 23.21), (-1.0, 0.0, 0.0), 0.95),
    ('bump_', 'robot', True, (28.3, 7.28, 10.08), (-1.0, -0.0, 0.0), 0.95),
    ('vent_', 'both', False, (21.4, 26.24, 27.16), (1.0, 0.0, 0.0), 0.95),
    ('crown_', 'robot', False, (15.42, 21.2, 50.93), (0.03, -0.075, 0.997), 0.95),
    ('pack', 'both', True, (14.89, 106.51, 68.9), (0.0, 0.0, 1.0), 0.95),
    ('door_', 'truck', False, (34.3, 96.95, 34.88), (1.0, 0.0, 0.0), 0.95),
    ('door_', 'robot', False, (34.3, 101.91, 30.42), (1.0, -0.0, -0.0), 0.95),
    ('tank_', 'both', False, (39.5, 104.0, 25.8), (0.0, 0.0, -1.0), 0.95),          # the forearm on the elbow's rail (arms3_i)
    ('farm_', 'pose elbow', False, (31.2, 89.98, 27.52), (-1.0, 0.0, 0.0), 0.95),
    ('fender_', 'pose arm', True, (6.2, 43.69, 17.17), (-1.0, 0.0, -0.0), 0.95),
    ('tcap_', 'pose twist', True, (26.51, 145.6, 27.86), (-0.0, 1.0, -0.0), 0.95),
    ('bskirt_', 'truck', True, (11.47, 131.05, 54.77), (0.0, -0.981, 0.195), 0.7),
    ('bskirt_', 'robot', True, (9.62, 131.04, 54.74), (-0.0, -0.967, 0.255), 0.7),
    ('thigh_', 'pose abd', False, (17.96, 154.95, 41.2), (0.0, 0.0, -1.0), 0.7),
    ('kneeb_', 'pose knee', False, (12.45, 208.09, 34.17), (1.0, 0.0, 0.0), 0.7),
    ('anklb_', 'pose ank_x', True, (27.8, 220.3, 29.89), (-1.0, -0.0, -0.0), 0.7),
]
NARROW = ('bskirt_', 'wind_')                       # their two places are about 1 mm apart: tighter dimples, or the ridge between them is gone
PAIR = ('spine', 'grille', 'hood', 'neck', 'roof', 'lbar', 'pack', 'bplate')          # parts in the middle get a second snap, mirrored


def change(m, name, add=None, cut=None):
    p = m.parts[name]; S = p.solid; P = list(p.pieces); key = name if name in m.mats else name[:-1]; mats = m.mats.get(key)
    if cut is not None:
        S = S - cut; b = np.array(cut.bounding_box()); far = lambda q: (np.array(q.bounding_box())[:3] > b[3:]).any() or (np.array(q.bounding_box())[3:] < b[:3]).any(); n = [q if far(q) else q - cut for q, _ in P]; P = [(q, c) for q, (_, c) in zip(n, P)]
    if add is not None:
        at = max(range(len(P)), key=lambda i: (P[i][0] ^ add).volume()); P[at] = (P[at][0] + add, P[at][1]); S = S + add          # (the bump has the colour of what it stands on)
    S.num_tri(); D = S.decompose(); p.solid = max(D, key=lambda d: d.volume()); lost = [round(d.volume(), 2) for d in D if d.volume() > .01 and d.volume() < p.solid.volume() - 1e-6]
    if lost:
        m.log[f'{name} snap'] = lost
    p.pieces = P


def apply(m, poses, pose_moves, joints):
    """poses: the whole fold; pose_moves, joints: the posable joints and their steps"""
    inv = np.linalg.inv; rel = lambda q, c, p=None: inv(q[p or m.parts[c].parent]) @ q[c]; ball = M.sphere(1.0, 24); zero = {'abd': (0, 0), 'ank_z': (0, 0), 'arm': (0, 0), 'elbow': (0, 0)}; way = {}
    for i, s in enumerate(m.strokes):
        for x in kin.expand(m, s[2]):
            if x[1] not in way or way[x[1]][-1][0] != i:
                way.setdefault(x[1], []).append((i, s[2]))
    for name, tag, on_part, p, n, R, *other in SNAPS:
        c = name + 'A' if name.endswith('_') else name; par = (other or [m.parts[c].parent])[0]; moves = way.get(c, []) + (way.get(m.parts[c].parent, []) if other else []); p, n = np.array(p, float), np.array(n, float); p = CO.at(c if on_part else par, p); deep = DEEP if R > .6 else .13
        if tag.startswith('pose'):
            q = joints[tag[5:]]; at = lambda v: rel(kin.apply(m, poses[-1], pose_moves({**zero, tag[5:]: (v, v)}), 1.0), c); rests = [at(v) for v in np.arange(q[6], q[7] + .1, q[8])]; path = []
        elif tag.startswith('rests'):
            U = []
            for q in poses:
                t = rel(q, c, par); U += [t] if all(abs(t - u).max() > .05 for u in U) else []
            rests = [U[int(k)] for k in tag.split()[1:]]; path = [rel(kin.apply(m, poses[i], mv, t), c, par) for i, mv in moves for t in np.linspace(0, 1, 61)]
        else:
            rests = {'truck': [poses[0]], 'robot': [poses[-1]], 'both': [poses[0], poses[-1]]}[tag]; rests = [rel(q, c, par) for q in rests]; path = [rel(kin.apply(m, poses[i], mv, t), c, par) for i, mv in moves for t in np.linspace(0, 1, 61)]
        A, B = (par, c) if on_part else (c, par); X = [inv(T) if not on_part else T for T in rests]; W = [inv(T) if not on_part else T for T in path]            # B's frame -> A's frame
        o = p + n * (R - deep); put = lambda T, r: ball.scale([r] * 3).translate((T[:3, :3] @ o + T[:3, 3]).tolist()); base = [T[:3, :3] @ o + T[:3, 3] for T in X]
        cut = [put(T, R + (.115 if name in NARROW else .13)) for T in X]; track = [T for T in W if min(np.linalg.norm(T[:3, :3] @ o + T[:3, 3] - b) for b in base) > HUMP]
        b = np.array(m.parts[A].solid.bounding_box()); track = [T for T in track if ((T[:3, :3] @ o + T[:3, 3] > b[:3] - R).all() and (T[:3, :3] @ o + T[:3, 3] < b[3:] + R).all())]
        cut += [put(T, R * (1 + ROOM * .6)) for T in track]; D = M.batch_boolean(cut, m3d.OpType.Add); D.num_tri(); bump = put(np.eye(4), R); mir = lambda q: q.mirror([1, 0, 0])
        if name.endswith('_'):
            for s, f in (('A', lambda q: q), ('B', mir)):
                on = lambda k: k[:-1] + s if k.endswith('_A') else k; change(m, on(A), cut=f(D)); change(m, on(B), add=f(bump))
        else:
            for s, f in ((('A', lambda q: q), ('B', mir)) if name in PAIR else (('A', lambda q: q),)):
                on = lambda k: k[:-1] + s if k.endswith('_A') else k; change(m, on(A), cut=f(D)); change(m, on(B), add=f(bump))


def tight(c, o, lo, hi, side=7.0):
    """where the two come closer than .092: small boxes, found by halving the big one again and again -> [(box, what of o is in it and .35 round it)]. (Growing o over the whole common box took over 12 GB where two large parts are neighbours.)"""
    cube = lambda a, b: M.cube((b - a).tolist()).translate(a.tolist()); c = c ^ cube(lo - .35, hi + .35); o = o ^ cube(lo - .35, hi + .35)
    if c.is_empty() or o.is_empty() or c.min_gap(o, .1) >= .092:
        return []
    if (hi - lo).max() <= side:
        return [(cube(lo, hi), o)]
    k = int(np.argmax(hi - lo)); mid = (lo[k] + hi[k]) / 2; h1, l2 = hi.copy(), lo.copy(); h1[k] = l2[k] = mid; return tight(c, o, lo, h1, side) + tight(c, o, l2, hi, side)


def free(m, prints):
    """in the place it is printed in nothing may touch, or it would fuse: where a bump of another rest still grazes a face there, the face gets a hollow.
    prints: [(parts, their places)]"""
    from front_i import plain          # (without the history of their cuts: with it every look at a pair works that off again)
    spots = []
    for N, T in prints:
        S = {n: plain(m.parts[n].solid.transform(T[n][:3].tolist())) for n in N}; B = {n: np.array(s.bounding_box()) for n, s in S.items()}
        for i, a in enumerate(N):
            for b in N[i + 1:]:
                if not ((B[a][:3] - .1 < B[b][3:]).all() and (B[b][:3] - .1 < B[a][3:]).all()):
                    continue
                w = S[a] ^ S[b]
                if w.volume() <= 0:
                    continue
                c = a if m.parts[a].solid.volume() > m.parts[b].solid.volume() else b
                for d in w.decompose():
                    g = M.batch_boolean([d.translate((v * .16).tolist()) for v in np.vstack([np.eye(3), -np.eye(3), np.array([(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) / 3 ** .5])] + [d], m3d.OpType.Add); g = M.hull(g) if hasattr(g, 'hull') else g
                    change(m, c, cut=g.transform(np.linalg.inv(T[c])[:3].tolist())); spots.append((a, b, round(w.volume(), 3)))
    # and nothing may come closer than .1: a hair's breadth fuses too. The nearer face is set back to .17, only where it is that close
    for N, T in [*prints, *prints]:                          # (twice: the first pass leaves a hair at the ends of long edges)
        S = {n: plain(m.parts[n].solid.transform(T[n][:3].tolist())) for n in N}; B = {n: np.array(s.bounding_box()) for n, s in S.items()}
        for i, a in enumerate(N):
            for b in N[i + 1:]:
                if not ((B[a][:3] - .1 < B[b][3:]).all() and (B[b][:3] - .1 < B[a][3:]).all()) or S[a].min_gap(S[b], .1) >= .092:
                    continue
                c, o = (a, b) if m.parts[a].solid.volume() > m.parts[b].solid.volume() else (b, a); bc, bo = B[c], B[o]; cuts = []
                for z, so in tight(S[c], S[o], np.array([max(bc[k], bo[k]) - 1 for k in range(3)]), np.array([min(bc[k + 3], bo[k + 3]) + 1 for k in range(3)])):
                    fat = lambda r: M.batch_boolean([so.translate((np.array(d) * r).tolist()) for d in L.SPH], m3d.OpType.Add); near = fat(.092) ^ S[c] ^ z; near.num_tri()
                    boxes = [M.cube((np.array(d.bounding_box())[3:] - np.array(d.bounding_box())[:3] + .3).tolist()).translate((np.array(d.bounding_box())[:3] - .15).tolist()) for d in near.decompose()]
                    if boxes:
                        g = M.batch_boolean(boxes, m3d.OpType.Add) ^ (fat(.17) + fat(.08)); g.num_tri(); cuts.append(g)
                if not cuts:
                    continue
                g = M.batch_boolean(cuts, m3d.OpType.Add); change(m, c, cut=g.transform(np.linalg.inv(T[c])[:3].tolist())); S[c] = plain(m.parts[c].solid.transform(T[c][:3].tolist())); spots.append((a, b, 'set back'))
    return spots
