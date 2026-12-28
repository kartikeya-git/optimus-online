"""Stage 1 layout for a new truck rear that takes the free-sculpted legs (concept_leg.py).
A static layout study, not a mechanism: the sculpt is split into rigid pieces, each placed for the
truck with a proposed joint chain.  model_h.py is not changed.  Run from this folder:
    PYTHONPATH=../d:../f:. python concept_rear.py HEAD.pkl report.txt
HEAD.pkl is a render cache of the current model (names, poses, meshes), used for the cab, nose,
chest, stacks, feet and wheels."""
import sys, pickle, time, resource
import numpy as np
import manifold3d as m3d
import concept_leg as C

M = m3d.Manifold
XC = 23.6            # leg centre line in the truck (side A)
YS = 267.0           # truck Y = YS - z for the shin (legs 14 mm further back than now)
ZS = 32.0            # truck Z = ZS + y: the robot's front faces the road
HIPY, HIPZ = 135.0, 35.5       # the model's hip pin
SLIDE = HIPY + 170 - YS        # thigh slides this far into the shin: 38 mm
WHEEL_X = 57.3       # outer face of the rear tyres (now 46.8)
TAIL_SHIFT = 14.0    # the model's feet move this far back with the shins
WHEEL_SHIFT = 12.0


def frame(rows, t):
    return np.array([list(rows[i]) + [t[i]] for i in range(3)], float)


def fresh(m):
    q = m.to_mesh()
    return M(m3d.Mesh(vert_properties=np.asarray(q.vert_properties)[:, :3], tri_verts=np.asarray(q.tri_verts)))


def move(m, T):
    return m.transform(T.tolist())


def pick(P, idx):
    return [P[i] for i in idx]


def body(P):
    return C.union(m for m, c in P)


SH, TH, HP = C.shin(), C.thigh(), C.hips()
R = lambda a, b: list(range(a, b))

# ---- rigid pieces (leg frame: upright, x outward from the leg's own centre line)
GROUPS = {
    'shin':    pick(SH, R(0, 27) + R(33, len(SH))) + pick(TH, R(6, 10)),     # incl. inner flank and knee cradle
    'wing':    pick(SH, R(27, 33)),                                         # outer flank plates
    'thcore':  pick(TH, [0, 10, 11, 12, 13] + R(14, 20) + R(39, len(TH))),
    'thfront': pick(TH, R(1, 5) + R(20, 39)),
    'thside':  pick(TH, [5]),
}
HGROUPS = {      # hip frame: x across the robot, both sides
    'pelvis': pick(HP, R(0, 36) + R(40, 53) + R(57, 60)),
    'leaf_A': pick(HP, R(53, 57)),
    'leaf_B': pick(HP, R(36, 40)),
}
NOT_PLACED = {'waist stack and chrome pipe bar (placeholders in the sculpt)': R(60, len(HP))}

# ---- truck placement of side A, as leg frame -> truck
LEG = frame(((1, 0, 0), (0, 0, -1), (0, 1, 0)), (XC, YS, ZS))             # shin
THIGH = frame(((1, 0, 0), (0, 0, -1), (0, 1, 0)), (XC, YS + SLIDE, ZS))   # slid into the shin
HIPS = frame(((1, 0, 0), (0, 0, -1), (0, 1, 0)), (0, HIPY + 170, HIPZ))
# wing: slid out and up to stand over the wheels as the body side
WING = frame(((1, 0, 0), (0, 0, -1), (0, 1, 0)), (XC + 6.0, YS, ZS + 27.0))
LEAF_OUT, LEAF_DOWN = 21.0, 7.0                                          # skirt leaves -> side fairings


def trim_x(m, lo=None, hi=None):
    a = -200 if lo is None else lo
    b = 200 if hi is None else hi
    return m ^ M.cube([b - a, 600, 600]).translate([a, -300, -300])


def load_head(path):
    D = pickle.load(open(path, 'rb'))
    out = {}
    for n in D['names']:
        T = D['poses'][0][n]
        ms, pcs = [], []
        for v, f, c in D['mesh'][n]:
            if not len(f):
                continue
            q = (v @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
            s = M(m3d.Mesh(vert_properties=q, tri_verts=f.astype(np.uint32)))
            pcs.append((s, tuple(c)))
        out[n] = pcs
    return out


OLD_REAR = ('waist', 'fskirt', 'sskirt', 'sblade', 'shang', 'bskirt', 'bshelf', 'ctip', 'latch', 'hipj', 'hpawl', 'tcap',
            'thigh', 'thfo', 'thfi', 'knee', 'kpawl', 'klock', 'rbody', 'pod', 'guard', 'calf', 'rwh', 'ankle', 'anklb',
            'tail', 'toe', 'heel', 'cheek')
FEET = ('ankle_', 'anklb_', 'tail_', 'toe_', 'heel_', 'cheek_')


def vol(a, b):
    v = (a ^ b).volume()
    return v if v > 0.5 else 0.0


def layout(head_path, log):
    log('start ' + time.strftime('%H:%M:%S'))
    H = load_head(head_path)
    kept = {n: p for n, p in H.items() if not n.startswith(OLD_REAR)}
    keptm = {n: body(p) for n, p in kept.items() if p}
    feet = {n: [(s.translate([0, TAIL_SHIFT, 0]), c) for s, c in H[n]] for n in H if n.startswith(FEET)}
    wheels = {}
    for n in H:
        if n.startswith('rwh'):
            s = 1 if n.endswith('_A') else -1
            wheels[n] = [(m.translate([s * (WHEEL_X - 46.8), WHEEL_SHIFT, 0]), c) for m, c in H[n]]

    # pieces in their own (robot) frame
    piece = {k: [(m, c) for m, c in v] for k, v in GROUPS.items()}
    hip = {k: list(v) for k, v in HGROUPS.items()}

    def cut(store, k, tool, why):
        before = body(store[k]).volume()
        store[k] = [(m - tool, c) for m, c in store[k]]
        store[k] = [(fresh(m), c) for m, c in store[k] if m.num_tri() and m.volume() > 0.05]
        lost = before - body(store[k]).volume()
        log('  trimmed %-8s %7.0f mm3 of %7.0f : %s' % (k, lost, before, why))
        print('    mem %d MB %s' % (resource.getrusage(resource.RUSAGE_SELF).ru_maxrss // 1024, time.strftime('%H:%M:%S')), flush=True)
        return lost

    log('TRIMS (volume removed from the sculpt so that the pieces can exist)')
    wide = M.cube([50, 600, 600]).translate([-73.2, -300, -300])
    cut(piece, 'shin', wide, 'inner side past x -23.2, so the two legs can lie side by side')
    cut(piece, 'shin', M.cube([60, 600, 600]).translate([20.0, -300, -300]), 'outer side past x 20, clear of the tyres')
    # thigh core runs down into the shin when the truck folds: a slot the whole slide long
    core = body(piece['thcore'])
    slot = C.union(core.translate([dx, dy, -d]) for d in np.linspace(0, SLIDE, 9)
                   for dx, dy in ((0.4, 0.4), (-0.4, -0.4)))
    cut(piece, 'shin', slot, 'the slot the thigh core slides down')
    # robot pose: armour pieces must not share volume with the shin, or with the thigh core
    cut(piece, 'thfront', core + body(piece['shin']), 'robot pose, where it ran into the core and knee')
    cut(piece, 'thside', core + body(piece['shin']) + body(piece['thfront']), 'robot pose, core and front plate')
    cut(piece, 'wing', body(piece['shin']), 'robot pose, root buried in the shin')

    # the model's feet and the hips' place in the truck: pockets cut from the legs
    invL = np.linalg.inv(np.vstack([LEG, [0, 0, 0, 1]]))[:3]
    footA = C.union(body(p) for n, p in feet.items() if n.endswith('_A'))
    cut(piece, 'shin', move(footA, invL), "pocket for the model's folded foot (truck)")
    cut(piece, 'wing', move(footA, np.linalg.inv(np.vstack([WING, [0, 0, 0, 1]]))[:3]), 'foot, where the wing ends at the tail')
    pel = body(hip['pelvis'])
    pel_t = move(pel, HIPS)
    cut(piece, 'shin', move(pel_t + pel_t.mirror([1, 0, 0]), invL), 'pocket for the pelvis above the knee (truck)')
    cut(hip, 'leaf_A', pel, 'robot pose, root against the pelvis')
    cut(hip, 'leaf_B', pel, 'robot pose, root against the pelvis')

    log('trims done ' + time.strftime('%H:%M:%S'))
    # ---- pockets for the parts the truck keeps (cab side)
    def keep(*names):
        return C.union(body(kept[n]) for n in names if n in kept)
    around = keep('farm_A', 'sleeve_A', 'shell_A', 'chassis', 'farm_B', 'sleeve_B', 'shell_B')
    cut(piece, 'shin', move(around, invL), 'pockets for the forearm, stack foot and frame behind the cab (truck)')
    inv = lambda F: np.linalg.inv(np.vstack([F, [0, 0, 0, 1]]))[:3]
    cut(piece, 'thcore', move(around, inv(THIGH)), 'forearm (truck)')
    for leaf, sg in (('leaf_A', 1), ('leaf_B', -1)):
        t = move(around, frame(((1, 0, 0), (0, 1, 0), (0, 0, 1)), (-sg * LEAF_OUT, 0, LEAF_DOWN)))
        cut(hip, leaf, move(t, inv(HIPS)), 'forearm, side shell and frame (truck)')
    chas = move(keep('chassis'), inv(HIPS))
    cut(hip, 'pelvis', chas, 'the frame behind the cab (truck)')
    ct = move(body(piece['thcore']), THIGH)
    cut(hip, 'pelvis', move(ct + ct.mirror([1, 0, 0]), inv(HIPS)), 'hip ends of the thigh cores (truck)')

    # ---- robot pose: hips against thighs and shins, in the stance
    up_f = lambda z: float(np.interp(z, [119, 170], [31.0, C.HIPX]))
    low_f = lambda z: float(np.interp(z, [25, 119], [44.0, 31.0]))
    def legs_in_hip_frame(k):
        a = body(piece[k]).warp(stance(low_f if k in ('shin', 'wing') else up_f))
        return a + a.mirror([1, 0, 0])
    for k in ('shin', 'thcore', 'thfront', 'thside'):
        tool = legs_in_hip_frame(k)
        for leaf in ('leaf_A', 'leaf_B'):
            cut(hip, leaf, tool, 'robot pose against %s' % k)
        if k != 'shin':
            cut(hip, 'pelvis', tool, 'robot pose against %s' % k)
    # and the leg pieces against one another once sheared
    done = ['shin']
    for k in ('thcore', 'thfront', 'thside', 'wing'):
        f = low_f if k == 'wing' else up_f
        for other in done:
            g = low_f if other in ('shin', 'wing') else up_f
            tool = body(piece[other]).warp(stance(g)).warp(stance(lambda z, f=f: -f(z)))
            if other != 'wing' and k != 'wing':
                cut(piece, k, tool, 'robot pose against %s' % other)
            elif k == 'wing' and other == 'shin':
                cut(piece, k, tool, 'robot pose against shin')
        done.append(k)

    # drop loose crumbs, and say so
    for store in (piece, hip):
        for k in list(store):
            parts = [p for p in body(store[k]).decompose() if p.volume() > 0.5]
            big = max(parts, key=lambda p: p.volume())
            for p in parts:
                if p is big:
                    continue
                b = p.bounding_box()
                where = '%6.0f mm3 at x %.0f..%.0f y %.0f..%.0f z %.0f..%.0f' % (p.volume(), b[0], b[3], b[1], b[4], b[2], b[5])
                if k == 'shin' and p.volume() > 200:
                    name = 'knee%d' % (1 + sum(n.startswith('knee') for n in store))
                    store[name] = [(m ^ p, c) for m, c in store[k] if (m ^ p).volume() > 0.05]
                    log('  NO JOINT %-6s %s: the thigh slot cuts it off the shin' % (name, where))
                else:
                    log('  dropped crumb of %-6s %s' % (k, where))
                store[k] = [(m - p, c) for m, c in store[k]]
            store[k] = [(fresh(m), c) for m, c in store[k] if m.num_tri() and m.volume() > 0.05]

    # ---- place in the truck
    T = {'shin': LEG, 'wing': WING, 'thcore': THIGH}
    truck = {}
    knees = [k for k in piece if k.startswith('knee')]
    T.update({k: LEG for k in knees})
    for k in ['shin', 'wing', 'thcore'] + knees:
        truck[k + '_A'] = [(move(m, T[k]), c) for m, c in piece[k]]

    def mirrored(name):
        truck[name[:-1] + 'B'] = [(m.mirror([1, 0, 0]), c) for m, c in truck[name]]
    for k in ['shin', 'wing', 'thcore'] + knees:
        mirrored(k + '_A')
    truck['pelvis'] = [(move(m, HIPS), c) for m, c in hip['pelvis']]
    for s, sg in (('A', 1), ('B', -1)):
        truck['leaf_' + s] = [(move(m, HIPS).translate([sg * LEAF_OUT, 0, -LEAF_DOWN]), c) for m, c in hip['leaf_' + s]]
    for n, p in wheels.items():
        truck[n] = p

    # the two big thigh plates lie on the deck: lower each until it touches what is under it
    def settle(name, rows, x, y):
        src = piece[name[:-2]]
        one = body(src)
        b = move(one, frame(rows, (0, 0, 0))).bounding_box()
        placed = lambda z0: move(one, frame(rows, (x - b[0], y - b[1], z0 - b[2])))
        lo = np.array([x, y, 0]); hi = lo + [b[3] - b[0], b[4] - b[1], 200]
        obst = []
        for p in list(truck.values()) + list(kept.values()) + list(feet.values()):
            if not p:
                continue
            m = body(p)
            m.num_tri()                 # evaluate once
            q = m.bounding_box()
            if all(q[i] < hi[i] and q[i + 3] > lo[i] for i in range(3)):
                obst.append(m)
        one.num_tri()
        hit = lambda z0: any(vol(placed(z0), m) for m in obst)
        z = 110.0
        while z > 20 and not hit(z - 4):
            z -= 4
        while z > 20 and not hit(z - 0.5):
            z -= 0.5
        log('  settled %s at Z %.1f (%s)' % (name, z, time.strftime('%H:%M:%S')))
        F = frame(rows, (x - b[0], y - b[1], z - b[2]))
        truck[name] = [(move(m, F), c) for m, c in src]
        T[name[:-2]] = F
        mirrored(name)

    UP_X = ((0, -1, 0), (0, 0, -1), (1, 0, 0))     # outer side face turned up
    UP_F = ((-1, 0, 0), (0, 0, -1), (0, -1, 0))    # front face turned up
    settle('thfront_A', UP_F, 0.3, 139.0)
    settle('thside_A', UP_X, 24.0, 137.0)

    robot = robot_pose(piece, hip)
    return dict(piece=piece, hip=hip, truck=truck, T=T, kept=kept, feet=feet, robot=robot, H=H)


def stance(x_of_z):
    return lambda p: [p[0] + x_of_z(p[2]), p[1], p[2]]


def robot_pose(piece, hip):
    """The pieces as the sculpt stands: legs sheared into the stance, concept's feet and wheels."""
    out = {}
    low = lambda z: float(np.interp(z, [25, 119], [44.0, 31.0]))
    up = lambda z: float(np.interp(z, [119, 170], [31.0, C.HIPX]))
    for k, v in piece.items():
        f = stance(low if k in ('shin', 'wing') or k.startswith('knee') else up)
        out[k + '_A'] = [(m.warp(f), c) for m, c in v]
        out[k + '_B'] = [(m.mirror([1, 0, 0]), c) for m, c in out[k + '_A']]
    out.update(hip)
    full = C.whole_leg()
    n = len(C.shin()) + len(C.thigh())
    rest = full[n:]                     # feet, wheel pod, wheels
    out['rest_A'] = rest
    out['rest_B'] = [(m.mirror([1, 0, 0]), c) for m, c in rest]
    return out


def report(L, log):
    truck = dict(L['truck'])
    T = {k: body(v) for k, v in truck.items() if v}
    K = {n: body(p) for n, p in L['kept'].items() if p}
    F = {n: body(p) for n, p in L['feet'].items() if p}
    allp = {**T, **F, **K}
    pts = []
    for m in allp.values():
        b = m.bounding_box()
        pts += [b[:3], b[3:]]
    lo, hi = np.min(pts, 0), np.max(pts, 0)
    log('\nTRUCK SIZE  width %.1f  length %.1f  height %.1f   (now 102.4 x 256 x 106.9)' % (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]))
    log('  rear deck top (plates) Z %.1f, shin top Z %.1f, lowest rear point Z %.1f' % (
        max(T[k].bounding_box()[5] for k in T if k.startswith('th')), T['shin_A'].bounding_box()[5],
        min(m.bounding_box()[2] for m in list(T.values()))))
    log('  wing outer X %.1f, tyre outer X %.1f, side fairing outer X %.1f' % (
        T['wing_A'].bounding_box()[3], T['rwh1_A'].bounding_box()[3], T['leaf_A'].bounding_box()[3]))
    log('\nTRUCK-MODE BOXES')
    for n, m in T.items():
        if not n.endswith('_B'):
            b = m.bounding_box()
            log('  %-10s X %6.1f..%5.1f  Y %6.1f..%6.1f  Z %5.1f..%5.1f' % (n, b[0], b[3], b[1], b[4], b[2], b[5]))
    log('\nTRUCK-MODE OVERLAPS (mm3, over 0.5)')
    names = list(allp)
    new = set(T)
    worst = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if a not in new and b not in new:
                if not ((a in F and b in K) or (a in K and b in F)):
                    continue
            v = vol(allp[a], allp[b])
            if v:
                worst.append((v, a, b))
    for v, a, b in sorted(worst, reverse=True):
        log('  %8.1f  %s / %s' % (v, a, b))
    if not worst:
        log('  none')
    log('\nTRUCK-MODE GAPS (mm, smallest to any neighbour; 0 = touching)')
    for n in T:
        if n.endswith('_B') or n.startswith('rwh'):
            continue
        g = min((T[n].min_gap(m, 12.0), k) for k, m in allp.items() if k != n)
        log('  %-10s %5.2f to %s' % (n, g[0], g[1]))
    log('\nROBOT-POSE OVERLAPS between pieces (mm3, over 0.5; feet and wheels left out)')
    Rb = {k: body(v) for k, v in L['robot'].items() if v and not k.startswith('rest')}
    names = list(Rb)
    found = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            v = vol(Rb[a], Rb[b])
            if v:
                found.append((v, a, b))
    for v, a, b in sorted(found, reverse=True):
        log('  %8.1f  %s / %s' % (v, a, b))
    if not found:
        log('  none')
    log('\nPIECES IN SEVERAL BODIES (a printable part needs one)')
    for k, v in {**L['piece'], **L['hip']}.items():
        d = [p.volume() for p in body(v).decompose() if p.volume() > 1]
        log('  %-8s %d bodies (largest %.0f of %.0f mm3)' % (k, len(d), max(d), sum(d)))


def rot_about(axis_pt, ang):
    """Rotation by ang (deg) about the leg-long axis (z) through (x, y)."""
    a = np.radians(ang)
    c, s = np.cos(a), np.sin(a)
    x, y = axis_pt
    return np.array([[c, -s, 0, x - c * x + s * y], [s, c, 0, y - s * x - c * y], [0, 0, 1, 0]], float)


def sweeps(L, log):
    """Rough sweeps of the hard moves, each relative to the piece that carries it (leg frame)."""
    piece, T = L['piece'], L['T']
    log('\nJOINT CHAINS and rough sweeps (13 samples; overlap with the carrier and the other leg)')
    shin = body(piece['shin'])
    core = body(piece['thcore'])

    def H4(a):
        return np.vstack([a, [0, 0, 0, 1]])

    def sweep(name, path, obst, chain):
        worst = 0.0
        src = body(piece[name])
        for t in np.linspace(0, 1, 13)[1:-1]:
            worst = max(worst, vol(move(src, path(t)), obst))
        log('  %-8s worst overlap %7.0f mm3 | %s' % (name, worst, chain))

    # wing: a parallel-link pair keeps its angle; try three paths and report the best
    best = None
    for label, path in (
            ('straight', lambda t: (6 * t, 27 * t)),
            ('out early', lambda t: (6 * np.sin(t * np.pi / 2), 27 * t)),
            ('out 12, up, back in', lambda t: (12 * np.sin(t * np.pi) + 6 * t, 27 * t))):
        w = 0.0
        for t in np.linspace(0, 1, 13)[1:-1]:
            dx, dy = path(t)
            w = max(w, vol(body(piece['wing']).translate([dx, dy, 0]), shin))
        if best is None or w < best[0]:
            best = (w, label)
    log('  wing     worst overlap %7.0f mm3 | two parallel links on the shin, wing moves 6 out and 27 back (path: %s)' % best)
    # thigh plates: one turn about an axis along the thigh, made while the thigh is still drawn out
    other = (shin + core).mirror([1, 0, 0]).translate([-2 * XC, 0, 0])
    for name in ('thfront', 'thside'):
        rel = np.linalg.inv(H4(THIGH)) @ H4(T[name])
        ang = np.degrees(np.arctan2(rel[1, 0], rel[0, 0]))
        piv = np.linalg.solve(np.eye(2) - rel[:2, :2], rel[:2, 3])
        dz = rel[2, 3]
        src = body(piece[name])
        best = None
        for sign in (1, -1):
            a_ = ang if sign > 0 else ang - 360 * np.sign(ang)
            w = [0.0, 0.0]
            for t in np.linspace(0, 1, 13)[1:-1]:
                P = rot_about(piv, a_ * t)
                P[2, 3] = dz * t
                q = move(src, P)
                w = [max(w[0], vol(q, shin + core)), max(w[1], vol(q, other))]
            if best is None or sum(w) < sum(best[0]):
                best = (w, a_)
        stowed = move(src, rel[:3])
        ride = max(vol(stowed.translate([0, 0, SLIDE * t]), shin) for t in np.linspace(0, 1, 13))
        log('  %-8s hinge along the thigh, axis (x %.0f, y %.0f), turns %.0f deg, %.0f mm along: hits own leg %.0f, '
            'other leg %.0f mm3; riding the slide hits the shin %.0f mm3' % (name, piv[0], piv[1], best[1], dz, best[0][0], best[0][1], ride))
    log('  thcore   slide %.1f mm down the shin (slot cut above); the model\'s thigh slide' % SLIDE)
    log('  shin     the model\'s knee and hip; unchanged kinematics, 14 mm longer in the truck')
    hip = L['hip']
    pel = move(body(hip['pelvis']), HIPS)
    for s, sg in (('A', 1), ('B', -1)):
        worst = 0.0
        src = move(body(hip['leaf_' + s]), HIPS)
        for t in np.linspace(0, 1, 13)[1:-1]:
            worst = max(worst, vol(src.translate([sg * LEAF_OUT * t, 0, -LEAF_DOWN * t]), pel))
        log('  leaf_%s   worst overlap %7.0f mm3 | swing link from the pelvis top (axis along Y): %.0f out, %.0f down' % (s, worst, LEAF_OUT, LEAF_DOWN))
    log('  pelvis   fixed: it is the waist block')
    log('  wheels   the model\'s wheel swing arms, lengthened 10.5 mm outward; the sculpt\'s green wheel pod is NOT carried over')


if __name__ == '__main__':
    out = open(sys.argv[2], 'w')

    def log(s):
        print(s, flush=True)
        out.write(s + '\n')
    L = layout(sys.argv[1], log)
    report(L, log)
    sweeps(L, log)
    pickle.dump({'truck': {k: [(np.asarray(m.to_mesh().vert_properties)[:, :3], np.asarray(m.to_mesh().tri_verts), c) for m, c in v]
                           for k, v in {**L['truck'], **L['feet'], **L['kept']}.items()},
                 'robot': {k: [(np.asarray(m.to_mesh().vert_properties)[:, :3], np.asarray(m.to_mesh().tri_verts), c) for m, c in v]
                           for k, v in L['robot'].items()}}, open(sys.argv[2] + '.pkl', 'wb'))
