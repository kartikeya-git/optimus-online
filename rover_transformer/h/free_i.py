"""Where a part has room: takes from a new piece everything that any other part needs at any moment of the fold, in any pose, and along every posable joint. So plates and mechanical detail can be drawn freely where they look right and never meet anything.
    room = Room(m); piece = room.fit('fender_A', piece, gap=.35)          piece in the part's own drawing
    room.at('fender_A', piece)                                             the same for a piece drawn in the robot's pose"""
import numpy as np
import kin
import front_i as F
from front_i import M, ev, uni, plain


class Room:
    def __init__(self, m, steps=10, skip=()):
        import model_i as mi
        self.m = m; P = kin.run(m); Q = list(P); self.P = P
        for i, s in enumerate(m.strokes):
            far = max([abs(float(q[4])) / 9 if q[0] == 'rot' else np.linalg.norm(q[2]) / 4 for q in s[2] if q[0] != 'place'] or [1]); Q += [kin.apply(m, P[i], s[2], t) for t in np.linspace(0, 1, int(np.clip(far, 4, 24)) + 1)[1:-1]]
        R = P[-1]
        for k, _, part, p, ax, sg, lo, hi, st in mi.POSES:
            if k in ('fskirt', 'bskirt', 'sskirt'):
                continue
            Q += [kin.apply(m, R, mi.pose_moves({k: (a, a), **({} if k != 'elbow' else {'arm': (b, b)})}), 1.0) for a in np.linspace(lo, hi, 7) for b in ((0, 45, 90) if k == 'elbow' else (0,))]
        Q += [kin.apply(m, R, mi.pose_moves(v), 1.0) for v in mi.PRESETS.values()]; self.Q = Q; self.S = {}; self.C = {}

    def solid(self, n):
        if n not in self.S:
            s = plain(self.m.parts[n].solid).simplify(.06); b = np.array(s.bounding_box()); self.S[n] = (s, np.array([(x, y, z) for x in b[[0, 3]] for y in b[[1, 4]] for z in b[[2, 5]]]))
        return self.S[n]

    def rel(self, n, o):
        """the different places of o, seen from n"""
        if (n, o) not in self.C:
            seen = {}
            for q in self.Q:
                t = np.linalg.inv(q[n]) @ q[o]; seen.setdefault(np.round(t[:3], 1).tobytes(), t)
            self.C[n, o] = list(seen.values())
        return self.C[n, o]

    def fit(self, n, piece, gap=.35, keep=(), least=1.0):
        """-> the piece without what others need (and without what n itself already fills)"""
        piece = ev(piece); b = np.array(piece.bounding_box()); T = self.block(n, b, gap, keep)
        if T is not None:
            piece = ev(piece - T)
        return uni(d for d in piece.decompose() if d.volume() > least) if not piece.is_empty() else piece

    def block(self, n, b, gap=.35, keep=(), near=None):
        """-> what others need of the box b (+1 mm), grown by the gap, in n's drawing; None if nothing does. near: only what lies in this solid (for a thin panel round a big room: saves most of the work)"""
        b = np.array(b, float); lo, hi = b[:3] - 1, b[3:] + 1; zone = M.cube((hi - lo).tolist()).translate(lo.tolist()); T = []
        for o in self.m.parts:
            if o == n or o in keep:
                continue
            s, c = self.solid(o)
            for t in self.rel(n, o):
                w = c @ t[:3, :3].T + t[:3, 3]
                if (w.min(0) > hi).any() or (w.max(0) < lo).any():
                    continue
                x = s.transform(t[:3].tolist()) ^ (zone if near is None else near)
                if not x.is_empty():
                    T.append(plain(x))
        while len(T) > 1:          # a few at a time, simplified in between: many almost equal copies united at once can take over 12 GB
            T = [plain(ev(uni(T[i:i + 6])).simplify(.03)) for i in range(0, len(T), 6)]
        return F.fat(T[0].simplify(.05), gap) if T else None

    def at(self, n, piece):
        return piece.transform(np.linalg.inv(self.P[-1][n])[:3].tolist())


def relieve(m, pairs, gap=.25, fine=61):
    """(n, o): looks at every step, and every posable joint, much more finely; where o still grazes n, n gives way there. Right side, and the same on the left"""
    import model_i as mi
    P = kin.run(m); R = P[-1]; rel = lambda q, n, o: np.linalg.inv(q[n]) @ q[o]
    for n, o, *zone in pairs:          # zone: only there (so a click elsewhere stays)
        T = []
        for i, s in enumerate(m.strokes):
            a, b = rel(P[i], n, o), rel(kin.apply(m, P[i], s[2], .5), n, o)
            if abs(a - b).max() > 1e-6 or abs(a - rel(P[i + 1], n, o)).max() > 1e-6:
                T += [rel(kin.apply(m, P[i], s[2], t), n, o) for t in np.linspace(0, 1, fine)]
        for k, _, part, p, ax, sg, lo, hi, st in mi.POSES:
            q0, q1 = [kin.apply(m, R, mi.pose_moves({k: (a, a)}), 1.0) for a in (lo, hi)]
            if abs(rel(q0, n, o) - rel(q1, n, o)).max() > 1e-6:
                T += [rel(kin.apply(m, R, mi.pose_moves({k: (a, a)}), 1.0), n, o) for a in np.linspace(lo, hi, fine)]
        A, B = plain(m.parts[n].solid), plain(m.parts[o].solid); K = []
        A = plain(ev(A ^ zone[0])) if zone else A
        for t in T:
            b = B.transform(t[:3].tolist()); x = A ^ b
            if x.volume() > .004:
                K += [b ^ M.cube((np.array(d.bounding_box())[3:] - np.array(d.bounding_box())[:3] + 1.0).tolist()).translate((np.array(d.bounding_box())[:3] - .5).tolist()) for d in x.decompose()]
        if not K:
            m.log[f'relief {n} {o}'] = 0; continue
        cut = F.fat(plain(ev(uni(K))).simplify(.02), gap); v = m.parts[n].solid.volume(); F.put(m, n, cut=cut); m.log[f'relief {n} {o}'] = round(v - m.parts[n].solid.volume(), 1); D = m.parts[n].solid.decompose()
        if len(D) > 1:                                      # crumbs
            main = plain(max(D, key=lambda d: d.volume())); F.put(m, n, cut=F.fat(plain(ev(m.parts[n].solid - main)), .02))
        if n.endswith('_A'):
            F.put(m, n[:-1] + 'B', P=[(q.mirror([1, 0, 0]), c) for q, c in F.names(m.parts[n].pieces)])


def clear(m, zones, gap=.25, mm=.8, log=True):
    """zones: {part: solid in its drawing}. Every step in looks of `mm` of the fastest point, every posable joint every degree: wherever any other part comes into a zone, the part gives way there and only there. Right side, and the same on the left"""
    import model_i as mi
    P = kin.run(m); R = P[-1]; N = list(m.parts); box = {n: np.array(m.parts[n].solid.bounding_box()) for n in N}; cor = {n: np.array([(x, y, z, 1.0) for x in b[[0, 3]] for y in b[[1, 4]] for z in b[[2, 5]]]) for n, b in box.items()}; Q = []
    place = lambda q: np.stack([(cor[n] @ q[n].T)[:, :3] for n in N])
    for i, s in enumerate(m.strokes):
        h = [place(kin.apply(m, P[i], s[2], t)) for t in (0, .25, .5, .75, 1)]; far = sum(np.linalg.norm(b - a, axis=2).max() for a, b in zip(h, h[1:])); Q += [kin.apply(m, P[i], s[2], t) for t in np.linspace(0, 1, int(np.clip(far / mm, 6, 260)) + 1)]
    for k, _, part, p, ax, sg, lo, hi, st in mi.POSES:
        Q += [kin.apply(m, R, mi.pose_moves({k: (a, a)}), 1.0) for a in np.linspace(lo, hi, int(hi - lo) + 1)]
    W = {n: np.stack([q[n] for q in Q]) for n in N}
    import time
    for n, zone in zones.items():
        t0 = time.time(); inv = np.linalg.inv(W[n]); K = []; hit = {}; A = [(plain(d), np.array(d.bounding_box())) for d in ev(plain(m.parts[n].solid) ^ zone).decompose() if d.volume() > .01]; tested = 0
        for o in N:
            if o == n:
                continue
            T = inv @ W[o]
            if np.abs(T - T[0]).max() < 1e-6:
                continue          # (never moves against it: what stands still was cut when the panel was drawn)
            C = np.einsum('kij,cj->kci', T, cor[o])[:, :, :3]; lo, hi = C.min(1), C.max(1); B = None
            for a, b in A:          # panel by panel: small boxes, small shapes
                near = np.flatnonzero((lo < b[3:] + .1).all(1) & (hi > b[:3] - .1).all(1)); seen = {}
                if not len(near):
                    continue
                e = np.array([(x, y, z, 1.0) for x in b[[0, 3]] for y in b[[1, 4]] for z in b[[2, 5]]]); I = np.linalg.inv(T[near]); g = np.einsum('kij,cj->kci', I, e)[:, :, :3]; l_, h_ = g.min((0, 1)) - .5, g.max((0, 1)) + .5; B = B or plain(m.parts[o].solid); part = plain(ev(B ^ M.cube((h_ - l_).tolist()).translate(l_.tolist()))); g = np.round(g / .7).astype(np.int32)          # the panel's corners, seen from the other part: the same to .7 mm is the same place
                if part.is_empty():
                    continue
                for k, key in zip(near, g):
                    seen.setdefault(key.tobytes(), T[k])
                for t in seen.values():          # the panel goes to the other part, not the other way round: only the small shape is moved
                    tested += 1; x = a.transform(np.linalg.inv(t)[:3].tolist()) ^ part
                    if x.volume() > .004:
                        hit[o] = max(hit.get(o, 0), round(x.volume(), 2)); K += [M.hull_points(np.vstack([v + s_ * gap for s_ in F.D14])) for d in x.decompose() if d.volume() > .002 for v in (np.asarray(d.transform(t[:3].tolist()).to_mesh().vert_properties)[:, :3],)]
        if K:
            cut = plain(ev(ev(uni(K)) ^ zone)); v = m.parts[n].solid.volume(); F.put(m, n, cut=cut); D = m.parts[n].solid.decompose(); m.log[f'clear {n}'] = (round(v - m.parts[n].solid.volume(), 1), hit)
            if len(D) > 1:          # crumbs
                main = plain(max(D, key=lambda d: d.volume())); F.put(m, n, cut=F.fat(plain(ev(m.parts[n].solid - main)), .02))
            if n.endswith('_A'):
                F.put(m, n[:-1] + 'B', P=[(q.mirror([1, 0, 0]), c) for q, c in F.names(m.parts[n].pieces)])
        else:
            m.log[f'clear {n}'] = (0, {})
        print('   clear', n, round(time.time() - t0, 1), 's,', tested, 'positions,', m.log[f'clear {n}'], flush=True)
