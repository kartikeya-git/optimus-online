"""Stress in the parts that carry load, by finite elements on a voxel grid (8-node bricks, linear elastic PLA, E 3.5 GPa, 100 % solid).
Each part is loaded where it touches the part towards the foot or the hand, and held where it touches the part towards the body. A contact face can only push, never pull; the
turning force about a joint's own axis is held by its click, lock and friction, spread over the joint.
 legs : the floor pushes up on the foot with 35 N (a 6 kg press on both shoulders plus the robot's weight, over two feet), alone, with 10 N sideways or forwards, and 0.3 N m twisting it
 arms : 10 N (1 kg) on the fist, pushed in, pulled out, forwards, down;  neck, latch, back arms: 10 N on what they carry
Limit used: 25 MPa, half of printed PLA's strength along the layers and about its strength across them.  No print flaws: an estimate, not a test.
python strength_i.py CACHE.pkl part[,part..] [voxel mm]"""
import sys, os, pickle, time
import numpy as np, scipy.sparse as sp
from scipy.ndimage import binary_dilation, label
H = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [H, H + '/../d', H + '/../f']
import kin
from manifold3d import Manifold as M, Mesh64
from PIL import Image, ImageDraw
try:
    import pyamg
except ImportError:
    pyamg = None

E, NU, LIMIT = 3500.0, .36, 25.0
LEG = ['waist', 'hipj_A', 'tcap_A', 'thigh_A', 'kneeb_A', 'rbody_A', 'anklb_A', 'tail_A']
ARM = ['cab', 'slink_A', 'fender_A', 'farm_A', 'door_A', 'fist_A']
OTHER = {'neck': ('chest', 'head'), 'head': ('neck', None), 'latch': ('waist', 'cab'), 'bshelf_A': ('waist', 'cab'), 'stack_A': ('crown_A', None), 'lid_A': ('wind_A', None), 'deck_A': ('chest', None), 'shell_A': ('farm_A', 'gplate_A'), 'gplate_A': ('shell_A', None), 'bplate': ('pack', 'chim_A'), 'vent_A': ('fender_A', None), 'ax1_A': ('rbody_A', None), 'crown_A': ('fender_A', None), 'chim_A': ('bplate', None), 'pack': ('chest', 'bplate'), 'pec': ('chest', 'lbar'), 'lbar': ('pec', None), 'lamp_A': ('grille', None), 'grille': ('hood', 'lamp_A'), 'hood': ('hlink', 'grille'), 'spine': ('chest', 'hlink'), 'hlink_A': ('spine', 'hood'), 'wind_A': ('pec', None), 'heel_A': ('tail_A', 'sole_A'), 'sole_A': ('heel_A', None), 'chest': ('cab', 'neck')}


def brick(h):
    """stiffness of one voxel, 24 x 24 (nodes in x-y-z binary order), and the strain matrix at its middle"""
    C = E / ((1 + NU) * (1 - 2 * NU)) * np.array([[1 - NU, NU, NU, 0, 0, 0], [NU, 1 - NU, NU, 0, 0, 0], [NU, NU, 1 - NU, 0, 0, 0], [0, 0, 0, .5 - NU, 0, 0], [0, 0, 0, 0, .5 - NU, 0], [0, 0, 0, 0, 0, .5 - NU]])
    N = np.array([(i, j, k) for i in (0, 1) for j in (0, 1) for k in (0, 1)]) * 2 - 1.0

    def B(p):
        d = np.array([[n[0] * (1 + n[1] * p[1]) * (1 + n[2] * p[2]), n[1] * (1 + n[0] * p[0]) * (1 + n[2] * p[2]), n[2] * (1 + n[0] * p[0]) * (1 + n[1] * p[1])] for n in N]) / 8 * 2 / h
        b = np.zeros((6, 24))
        for a, (x, y, z) in enumerate(d):
            b[:, 3 * a:3 * a + 3] = [[x, 0, 0], [0, y, 0], [0, 0, z], [y, x, 0], [0, z, y], [z, 0, x]]
        return b
    g = 1 / np.sqrt(3); K = sum(B((a, b, c)).T @ C @ B((a, b, c)) for a in (-g, g) for b in (-g, g) for c in (-g, g)) * (h / 2) ** 3
    return K, C @ B((0, 0, 0))


def voxels(s, lo, n, h, up=2):
    """middle-of-voxel fill from slices"""
    G = np.zeros(n, bool); b = s.bounding_box()
    for k in range(n[2]):
        z = lo[2] + (k + .5) * h
        if z < b[2] or z > b[5]:
            continue
        im = Image.new('L', (n[0] * up, n[1] * up)); d = ImageDraw.Draw(im); A = []
        for p in s.slice(z).to_polygons():
            A.append((np.sum(p[:, 0] * np.roll(p[:, 1], -1) - p[:, 1] * np.roll(p[:, 0], -1)), p))
        for a, p in sorted(A, key=lambda t: -abs(t[0])):
            d.polygon([((x - lo[0]) / h * up - .5, (y - lo[1]) / h * up - .5) for x, y in p], fill=1 if a > 0 else 0)
        G[:, :, k] = np.asarray(im).T.reshape(n[0], up, n[1], up).mean((1, 3)) >= .5
    return G


GAP = .45                                                  # faces closer than this touch once the play is taken up (the joints' play is .25 to .35)


def contact(G, o, lo, h):
    """faces of G that the other part o meets when it is moved GAP towards them: (voxel, middle of the face, direction it can push into G)"""
    V, X, N = [], [], []; own = voxels(o, lo, G.shape, h) & ~G
    for ax in range(3):
        for sg in (1, -1):
            e = np.zeros(3); e[ax] = sg; O = own | voxels(o.translate((-e * GAP).tolist()), lo, G.shape, h); out = lambda A: np.roll(A, -sg, ax)
            c = np.argwhere(G & ~out(G) & (out(O) | (O & G)))
            V.append(c); X.append((c + .5 + e / 2) * h + lo); N.append(np.tile(-e, (len(c), 1)))
    return np.vstack(V), np.vstack(X), np.vstack(N)


def push_only(X, N, F, Mo, axis):
    """forces on the faces X that only push (along N), as even as they can be, and together give the force F and the moment Mo about the origin. What turns the joint about its own
    axis (point, direction) is held by friction, clicks and lock: spread along the faces. -> forces, part that nothing holds"""
    f = np.zeros_like(X); Mo = np.array(Mo, float); F = np.array(F, float)
    if axis is not None:
        a0, a = axis; r = X - a0; t = np.cross(a, r); mt = np.dot(Mo - np.cross(a0, F), a); k = (t * t).sum()
        f += t * mt / k; Mo = Mo - np.cross(X, f).sum(0); F = F - f.sum(0)
    c = X.mean(0); L = 10.0; A = np.vstack([N.T, np.cross(X - c, N).T / L]); w = np.concatenate([F, (Mo - np.cross(c, F)) / L]); lam = np.linalg.lstsq(A @ A.T + 1e-9 * np.eye(6), w, rcond=None)[0]
    phi = lambda l: .5 * (np.maximum(A.T @ l, 0) ** 2).sum() - l @ w
    for _ in range(200):
        p = np.maximum(A.T @ lam, 0); g = A @ p - w
        if np.linalg.norm(g) < 1e-6 * np.linalg.norm(w):
            break
        q = p > 0; Hs = (A[:, q] @ A[:, q].T) + 1e-7 * np.trace(A @ A.T) * np.eye(6); d = np.linalg.solve(Hs, -g); t = 1.0; f0 = phi(lam)
        while phi(lam + t * d) > f0 + 1e-4 * t * (g @ d) and t > 1e-8:
            t /= 2
        lam = lam + t * d
        if np.linalg.norm(lam) > 1e9:
            break
    p = np.maximum(A.T @ lam, 0); g = A @ p - w; return f + N * p[:, None], np.linalg.norm(g) / np.linalg.norm(w)


def glued(X, F, Mo):
    """forces on the faces of a joint that is one piece: it can pull as well as push"""
    c = X.mean(0); r = X - c; A = np.einsum('ij,ij->', r, r) * np.eye(3) - r.T @ r; return np.array(F) / len(X) + np.cross(np.linalg.solve(A, np.array(Mo) - np.cross(c, F)), r)


def solve(G, cases, lo, h, pin=None, hide=None):
    """G voxels; cases: lists of (voxel indices, forces) that balance each other (or pin: a mask of voxels held fast) -> von Mises for each"""
    idx = -np.ones(np.array(G.shape) + 1, int); c = np.argwhere(G); O8 = np.array([(i, j, k) for i in (0, 1) for j in (0, 1) for k in (0, 1)])
    nd = [c + o for o in O8]
    for q in nd:
        idx[tuple(q.T)] = 0
    k = idx >= 0; idx[k] = np.arange(k.sum()); X = np.argwhere(k) * h + lo; nn = len(X)
    el = np.stack([idx[tuple(q.T)] for q in nd], 1); dof = (el[:, :, None] * 3 + np.arange(3)).reshape(len(el), 24)
    Ke, S = brick(h); I = np.repeat(dof, 24, 1).ravel(); J = np.tile(dof, (1, 24)).ravel()
    K = sp.csr_matrix((np.tile(Ke.ravel(), len(el)), (I, J)), shape=(3 * nn, 3 * nn)); del I, J
    free = np.ones(3 * nn, bool)
    if pin is not None:
        fn = np.unique(el[pin[tuple(c.T)]]); free[(fn[:, None] * 3 + np.arange(3)).ravel()] = False
    else:                                                    # three far corners hold the balanced part in space; they carry nothing
        a = np.argmin(X.sum(1)); b = np.argmax(((X - X[a]) ** 2).sum(1)); u = (X[b] - X[a]) / np.linalg.norm(X[b] - X[a]); r = X - X[a]; e = np.argmax((np.cross(r, u) ** 2).sum(1))
        w1 = np.cross(u, X[e] - X[a]); m1 = int(np.argmax(np.abs(w1))); two = np.argsort(-np.abs(u))[1:] if True else None
        free[3 * a:3 * a + 3] = False; free[3 * b + two] = False; free[3 * e + m1] = False
    Kf = K[free][:, free]; dinv = 1 / Kf.diagonal(); out = []; pre = lambda r: dinv * r
    if pyamg and nn > 6000:                                  # multigrid with the six rigid motions: far fewer rounds on the big parts
        Y = X - X.mean(0); B = np.zeros((3 * nn, 6)); B[0::3, 0] = B[1::3, 1] = B[2::3, 2] = 1
        B[1::3, 3], B[2::3, 3] = -Y[:, 2], Y[:, 1]; B[0::3, 4], B[2::3, 4] = Y[:, 2], -Y[:, 0]; B[0::3, 5], B[1::3, 5] = -Y[:, 1], Y[:, 0]
        ml = pyamg.smoothed_aggregation_solver(Kf, B=B[free] / np.abs(B).max(0), max_coarse=300, strength=('symmetric', {'theta': .0}), smooth=('jacobi', {'omega': 4 / 3}), improve_candidates=None).aspreconditioner(cycle='V'); pre = lambda r: ml @ r
    for load in cases:
        f = np.zeros((nn, 3)); hot = np.zeros(G.shape, bool)
        for v, x, q in load:                                  # each force goes to the four corners of its face
            d = np.abs((x - lo)[:, None] / h - (v[:, None] + O8)); w = (d.max(2) < .51).astype(float); w /= w.sum(1, keepdims=True); n8 = np.stack([idx[tuple((v + o).T)] for o in O8], 1)
            for a in range(8):
                np.add.at(f, n8[:, a], q * w[:, a:a + 1])
            hot[tuple(v[np.linalg.norm(q, axis=1) > .3 * np.linalg.norm(q, axis=1).max()].T)] = True
        b = f.ravel()[free]; x = np.zeros_like(b); r_ = b.copy(); z = pre(r_); p = z.copy(); rz = r_ @ z; t = np.linalg.norm(b) * 2e-4
        for it in range(6000):
            Ap = Kf @ p; a = rz / (p @ Ap); x += a * p; r_ -= a * Ap
            if np.linalg.norm(r_) < t:
                break
            z = pre(r_); rn = r_ @ z; p = z + rn / rz * p; rz = rn
        u = np.zeros(3 * nn); u[free] = x; s = u[dof] @ S.T
        vm = np.sqrt(.5 * ((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) + 3 * (s[:, 3:] ** 2).sum(1))
        away = ~binary_dilation(hot if pin is None else pin | hot)[tuple(c.T)]; v = np.where(away, vm, 0); j = int(np.argsort(v)[-max(3, len(v) // 20000)])      # (skips the loaded voxels and a few single hot ones at sharp corners)
        U = u.reshape(-1, 3); Q = np.c_[X - X.mean(0)]; Z = np.zeros((3 * nn, 6)); Z[0::3, 0] = Z[1::3, 1] = Z[2::3, 2] = 1; Z[1::3, 3], Z[2::3, 3] = -Q[:, 2], Q[:, 1]; Z[0::3, 4], Z[2::3, 4] = Q[:, 2], -Q[:, 0]; Z[0::3, 5], Z[1::3, 5] = -Q[:, 1], Q[:, 0]
        flex = u if pin is not None else u - Z @ np.linalg.lstsq(Z, u, rcond=None)[0]
        out.append((v[j], (c[j] + .5) * h + lo, np.linalg.norm(flex.reshape(-1, 3), axis=1).max(), it))
    return out


def chain(n):
    for L in (LEG, ARM):
        if n in L:
            i = L.index(n); return (L[i - 1] if i else {'waist': 'cab', 'cab': 'waist'}[n]), (L[i + 1] if i + 1 < len(L) else None), L is LEG
    return (*OTHER[n], None)


AX = dict(slink_=((24.0, 64.7, 40.4), (1, 0, 0)), door_=((34.0, 99.3, 32.6), (1, 0, 0)), latch=None)
import doors_i as _D, heels_i as _H, compact_i as _C
_y = np.array([0, _C.D, 0]); AX.update(wind_=(tuple(_D.on(_D.DX, 0, _D.DB) + _y), (0, *_D.F.U)), sole_=((21.15, *_H.AX), (1, 0, 0)), lbar=(tuple(np.array([0, *_D.on(0, _D.BA, _D.BB)[1:]]) + _y), (1, 0, 0)))


def run(path, names, h0=.8):
    import model_i as mi
    d = pickle.load(open(path, 'rb')); m = kin.Model('I')
    for n, (par, v, f) in d['p'].items():
        m.add(n, par, [(M(Mesh64(v, f)), (0, 0, 0))])
    m.strokes = d['s']; P = kin.run(m); q = P[-1]; W = {n: kin.placed(m, q, n) for n in m.parts}; W['hlink'] = W['hlink_A'] + W['hlink_B']; joint = {k[2]: (k[3], k[4]) for k in mi.POSES}; joint.update({k: v for k, v in AX.items() if v}); joint.update({a[1]: (a[2], a[3]) for _, _, mv in m.strokes for a in mv if a[0] == 'rot' and a[1] in ('lid_', 'shell_', 'gplate_', 'bplate')})
    foot = [np.array(W[n].bounding_box()) for n in ('tail_A', 'toe_A', 'sole_A')]; fp = np.array([(foot[0][0] + foot[0][3]) / 2, (min(b[1] for b in foot) + max(b[4] for b in foot)) / 2, min(b[2] for b in foot)])
    b = np.array(W['fist_A'].bounding_box()); hand = (b[:3] + b[3:]) / 2

    def axis(child):
        k = child[:-1] if child.endswith('_A') else child
        if k not in joint:
            return None
        T = q[m.parts[child].parent]; a = T[:3, :3] @ np.array(joint[k][1], float); return T[:3, :3] @ np.array(joint[k][0], float) + T[:3, 3], a / np.linalg.norm(a)
    for n in names:
        t = time.time(); par, ch, leg = chain(n); s = W[n]; b = np.array(s.bounding_box()); h = h0
        while s.volume() / h ** 3 > 70000:
            h *= 1.06
        lo = b[:3] - 2 * h; N = tuple(np.ceil((b[3:] - lo) / h).astype(int) + 2); G = voxels(s, lo, N, h)
        L, k = label(G); G = L == np.argmax(np.bincount(L.ravel())[1:]) + 1
        up = contact(G, W[par], lo, h); note = ''; one = (W[n] ^ W[par]).volume() > 2          # (printed in one piece with its parent)
        if not len(up[0]):
            print(n, 'does not touch', par); continue
        if ch:
            dn = contact(G, W[ch], lo, h)
        if leg is True:
            C = {'35 N up': ((0, 0, 35), None), '+10 N side': ((10, 0, 35), None), '+10 N fore': ((0, 10, 35), None), '0.3 Nm twist': ((0, 0, 35), (0, 0, 300))}; p = fp
        else:
            C = {'10 N in': ((10, 0, 0), None), '10 N out': ((-10, 0, 0), None), '10 N fore': ((0, 10, 0), None), '10 N down': ((0, 0, -10), None)}; p = hand if leg is False else None
        cases = []
        for F, mo in C.values():
            F = np.array(F, float)
            if ch:
                pt = p if p is not None else dn[1].mean(0); Mo = np.cross(pt, F) + (np.array(mo, float) if mo else 0); f1, e1 = push_only(dn[1], dn[2], F, Mo, axis(ch)); L1 = (dn[0], dn[1], f1)
            else:                                            # the last part of a chain: the load goes on its far end
                c = np.argwhere(G); x = (c + .5) * h + lo; far = np.linalg.norm(x - up[1].mean(0), axis=1); k = x[:, 2] < b[2] + 1.0 if n == 'tail_A' else far > .82 * far.max()
                pt = p if p is not None else x[k].mean(0); Mo = np.cross(pt, F) + (np.array(mo, float) if mo else 0); xx = x[k]; r0 = xx.mean(0); r = xx - r0; A = np.einsum('ij,ij->', r, r) * np.eye(3) - r.T @ r
                f1 = F / len(xx) + np.cross(np.linalg.solve(A, Mo - np.cross(r0, F)), r); L1 = (c[k], xx, f1); e1 = 0
            if e1 > .5 or not np.isfinite(L1[2]).all():          # the parts only rest on each other: this push can't be passed on
                cases.append(None); continue
            Fi = L1[2].sum(0); Mi = np.cross(L1[1], L1[2]).sum(0); f2, e2 = (glued(up[1], -Fi, -Mi), 0) if one else push_only(up[1], up[2], -Fi, -Mi, axis(n)); cases.append([L1, (up[0], up[1], f2)])
            if max(e1, e2) > .02:
                note = f' (contact leaves {100 * max(e1, e2):.0f} % unheld)'
        R = [solve(G, [k], lo, h)[0] if k else (0.0, np.zeros(3), 0.0) for k in cases] if None in cases else solve(G, cases, lo, h); Ti = np.linalg.inv(q[n]); w = max(R, key=lambda r: r[0])
        print(f'{n:9s} {G.sum():6d} voxels of {h:.2f} mm | ' + ' | '.join(f'{k} {r[0]:5.1f}' if q_ else f'{k}     -' for k, r, q_ in zip(C, R, cases)) + f' MPa | worst x{LIMIT / w[0]:.1f} at {np.round(Ti[:3, :3] @ w[1] + Ti[:3, 3], 1).tolist()} (part, truck) | bends {max(r[2] for r in R):.2f} mm | {time.time() - t:.0f} s{note}', flush=True)


def selftest(h=1.0):
    """a 10 x 10 x 60 mm beam held at one end with 20 N across its other end, against the textbook: 6 F L / b^3 at the middle, bend F L^3 / 3EI"""
    G = np.ones((10, 10, 60), bool); fix = np.zeros_like(G); fix[:, :, 0] = 1; load = np.zeros_like(G); load[:, :, -1] = 1; lo = np.zeros(3)
    v = np.argwhere(load); x = (v + (.5, .5, 1.0)) * h; r = solve(G, [[(v, x, np.tile((20.0 / len(v), 0, 0), (len(v), 1)))]], lo, h, pin=fix)[0]
    print('self-test: peak %.1f MPa (textbook %.1f at the hottest voxel), bend %.3f mm (textbook %.3f)' % (r[0], 20 * (60 - r[1][2]) * 4.5 * 12 / 1e4, r[2], 20 * 59.3 ** 3 / 3 / E / (1e4 / 12)))


if __name__ == '__main__':
    if sys.argv[1] == 'selftest':
        selftest(); sys.exit()
    run(sys.argv[1], sys.argv[2].split(','), float(sys.argv[3]) if len(sys.argv) > 3 else .8)
