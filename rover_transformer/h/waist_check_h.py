"""Estimates for the waist of model H:  python waist_check_h.py [folder with another model_h.py]
What carries the torso on the skirt (robot), how wide that is, how far the torso can lean on it, the sections that carry the load, the stress
in them, and how much the waist can wobble.  All figures are hand formulas on the modelled shapes, not tests.  Assumptions: PLA, printed solid
(1.24 g/cm3; real prints are lighter), strength about 50 MPa along the layers and about 25 MPa across them; no stress raisers counted."""
import sys
from pathlib import Path
HERE = Path(__file__).resolve().parent; sys.path[:0] = [sys.argv[1] if len(sys.argv) > 1 else str(HERE), str(HERE), str(HERE / '../d'), str(HERE / '../f')]
import numpy as np, itertools, kin, model_h as mh
RHO, G, PUSH, PRESS = 1.24e-6, 9.81, 10.0, 20.0             # kg/mm3; m/s2; N sideways at the shoulders with the legs held; N pressed down

def mass(solids):
    c, V = np.zeros(3), 0.0
    for s in solids:
        me = s.to_mesh(); v = np.asarray(me.vert_properties)[:, :3].astype(float); f = np.asarray(me.tri_verts)
        a, b, d = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]; w = np.einsum('ij,ij->i', a, np.cross(b, d)) / 6
        c += (w[:, None] * (a + b + d) / 4).sum(0); V += w.sum()
    return V * RHO * G, c / V

def section(s, z):
    """Area, and the section moduli for bending sideways (about Y) and fore and aft (about X), of a solid cut at height z."""
    A = Sx = Sy = Ixx = Iyy = 0.0; P = []
    for q in s.slice(z).to_polygons():
        q = np.asarray(q, float); x, y = q.T; x1, y1 = np.roll(q, -1, 0).T; k = x * y1 - x1 * y; P.append(q)
        A += k.sum() / 2; Sx += ((x + x1) * k).sum() / 6; Sy += ((y + y1) * k).sum() / 6
        Ixx += ((y * y + y * y1 + y1 * y1) * k).sum() / 12; Iyy += ((x * x + x * x1 + x1 * x1) * k).sum() / 12
    if not P: return None
    P = np.vstack(P); cx, cy = Sx / A, Sy / A
    return A, (Iyy - A * cx ** 2) / abs(P[:, 0] - cx).max(), (Ixx - A * cy ** 2) / abs(P[:, 1] - cy).max(), P.min(0), P.max(0)

def main():
    m = mh.build(); R = kin.run(m)[-1]; ch = m.children(); names = list(m.parts); pl = lambda n: kin.placed(m, R, n)
    tor = list(m.subtree('chassis', ch)); W, C = mass([pl(n) for n in tor]); WA, CA = mass([pl(n) for n in names])
    print(f'torso with arms: {W:.1f} N, balance point y {C[1]:.1f} z {C[2]:.1f}; whole robot {WA:.1f} N, y {CA[1]:.1f} z {CA[2]:.1f}')
    near = mh.box(-45, 45, 90, 165, 10, 72); up = {n: pl(n) ^ near for n in ('chassis', 'cab')}; low = {n: pl(n) ^ near for n in names if mh_base(n) in ('waist', 'bshelf', 'latch')}
    top = sum((q for q in up.values()), mh.M()); bot = sum((q for q in low.values()), mh.M())
    # 1. what carries: the torso moved down until it touches, then 0.15 mm more
    hit = lambda T: (top.transform(T[:3].tolist()) ^ bot).volume()
    mv = lambda v, p=(0, 0, 0), ax=(1, 0, 0), d=0.0: (lambda K: (K.__setitem__((slice(0, 3), 3), K[:3, 3] + np.array(v)), K)[1])(np.array(kin.about(p, ax, d), float))
    dz = next(d for d in np.arange(0.0, 3.0, 0.05) if hit(mv((0, 0, -d))) > 0.02)
    pads = []
    for a, q in up.items():
        for b, r in low.items():
            for c in (q.translate([0, 0, -dz - 0.15]) ^ r).decompose():
                bb = np.round(c.bounding_box(), 1)
                if c.volume() > 0.1: pads.append((a, b, bb))
    print(f'the torso settles {dz:.2f} mm; then it stands on:'); B = np.array([b for *_, b in pads])
    for a, b, q in pads: print(f'   {a} on {b}: x {q[0]:.1f}..{q[3]:.1f}, y {q[1]:.1f}..{q[4]:.1f}, z {q[5]:.1f}')
    x0, x1, y0, y1, z = B[:, 0].min(), B[:, 3].max(), B[:, 1].min(), B[:, 4].max(), B[:, 5].min(); h = C[2] - z
    lean = lambda d, h_: np.degrees(np.arctan2(d, h_))
    print(f'bearing {x1 - x0:.1f} mm wide, {y1 - y0:.1f} mm front to back; the torso, held by nothing else, leans before it tips: {lean(C[1] - y0, h):.0f} deg forward, {lean(y1 - C[1], h):.0f} back, {lean(x1 - C[0], h):.0f} sideways')
    F = np.array([pl(n).bounding_box() for n in names if mh_base(n) in ('tail', 'toe', 'heel', 'cheek')]); fz = F[:, 2].min(); H = CA[2] - fz
    print(f'whole robot on its feet: {lean(CA[1] - F[:, 1].min(), H):.0f} deg forward, {lean(F[:, 4].max() - CA[1], H):.0f} back, {lean(F[:, 3].max(), H):.0f} sideways (balance point {H:.0f} mm up)')
    # 2. the neck between the torso's foot and the cab
    q = up['chassis']; S = [(z_, section(q, z_)) for z_ in np.arange(mh.BLOCK_TOP + 0.4, 68.0, 0.5)]; S = [(a, b) for a, b in S if b]
    arm = lambda z_: 112.0 - z_
    for k, lab in ((1, 'sideways'), (2, 'fore and aft')):
        z_, s = min(S, key=lambda t: t[1][k]); print(f'neck, weakest {lab}: z {z_:.1f}, {s[4][0] - s[3][0]:.1f} x {s[4][1] - s[3][1]:.1f} mm, area {s[0]:.0f} mm2, modulus {s[k]:.0f} mm3; own weight {W / s[0]:.2f} MPa; {PUSH:.0f} N at the shoulders {PUSH * arm(z_) / s[k]:.0f} MPa')
    # 3. the hip: all the weight on one leg, and a hand pressing down
    d = 2 * mh.PIN_R; leg = mass([pl(n) for n in m.subtree('hipj_A', ch)])[0]; M_ = lambda f: f * 12.4 * 6.4 / 18.8; Zp = np.pi * d ** 3 / 32
    print(f'hip pin {d:.1f} mm: standing on one leg {M_(WA - leg) / Zp:.1f} MPa, with {PRESS:.0f} N pressed down on the torso {M_(WA - leg + PRESS) / Zp:.1f} MPa')
    # 4. the back skirt's arms
    if 'bshelf_A' in names:
        f0, f1 = 121.0, 144.0; r = lambda f: f * (C[1] - f0) / (f1 - f0)
        w, t = mh.BRK_X[1] - mh.BRK_X[0], 56.6 - 50.6; Z2 = 2 * w * t ** 2 / 6; print(f'back skirt arms: carry {r(W):.1f} N of the torso ({100 * r(W) / W:.0f} %); {r(W) * 5.8 / Z2:.2f} MPa at their roots, {(r(W) + PRESS) * 5.8 / Z2:.1f} MPa with {PRESS:.0f} N more')
        legs = WA - W; stem, hook = lambda f: f / (2.8 * 2.3), lambda f: f * 1.6 / (2 * 2.2 * 1.65 ** 2 / 6)
        print(f'latch: carries the skirt and legs ({legs:.1f} N) when the robot is picked up by its torso: {stem(legs):.1f} MPa in the bar\'s stem, {hook(legs):.1f} MPa in the hook\'s two fingers')
        M0 = PUSH * (112.0 - 57.0); fb, ff = (M0 + W * (C[1] - f0)) / (f1 - f0), max(0.0, M0 - W * (C[1] - y0)) / (134.9 - y0)
        print(f'{PUSH:.0f} N at the shoulders, legs held: pushed back, the arms take {fb:.0f} N ({fb * 5.8 / Z2:.1f} MPa); pushed forward, the latch takes {ff:.0f} N ({stem(ff):.0f} MPa in the stem, {hook(ff):.0f} in the hook)')
    # 5. play: the largest turn that still fits somewhere, with the torso shifted as it likes
    g = np.arange(-0.5, 0.51, 0.1); ctr = (0.0, float(np.mean([y0, y1])), float(z))
    def play(ax, i, j, lim):
        ok = lambda d: any(hit(mv([a * (i == k) + b * (j == k) for k in range(3)], ctr, ax, s * d)) < 0.01 for s in (1,) for a, b in sorted(itertools.product(g, g), key=lambda t: abs(t[0]) + abs(t[1])))
        best = 0.0
        for d in np.arange(0.25, lim, 0.25):
            if not ok(d): break
            best = d
        return best
    print(f'play at the waist (chassis and cab on the skirt), each way: turning {play((0, 0, 1), 0, 1, 8):.2f} deg, leaning sideways {play((0, 1, 0), 0, 2, 8):.2f} deg, leaning back {play((-1, 0, 0), 1, 2, 8):.2f} deg, forward {play((1, 0, 0), 1, 2, 8):.2f} deg')

mh_base = lambda n: n[:-2] if n[-2] == '_' else n
if __name__ == '__main__': main()
