"""The heels of model I. The end of the truck's deck stood upright behind each foot on the robot, a flat panel. Now its middle is a sole: it slides out with its carriage as before, swings down and round (270 degrees) and lies in the hollow
the claws have left, level with the ground; its last third stays behind the foot as a low heel. The two sides of the old panel stay on the foot as slim fins, and between them, where the panel was, the back of the foot is sculpted.
(Before, two small plates a foot folded over as well: they are part of the sole now, two parts less a foot.) Runs after front_i, before the clicks. Truck frame, side A; on the robot +Y is down and +Z the back."""
import numpy as np
import front_i as F
from front_i import M, ev, put, names, bx, hull, cyl, uni, C, layers, plain

XA, XB_ = 6.55, 35.75                       # the sole lies between these (X): so wide is the hollow of the foot
AX = (261.35, 49.75)                        # its hinge (Y, Z): in the panel's lower inner edge
RA, RE = 1.25, 1.75                         # the axle, the eye round it
mir = lambda q: q.mirror([1, 0, 0])


def apply(m):
    T, H = m.parts['tail_A'], m.parts['heel_A']; hp = [m.parts['hpl1_A'], m.parts['hpl2_A']]; J = names(H.pieces) + [q for p in hp for q in names(p.pieces)]; back = bx(-5, 45, 200, 270, 47.85, 80); mid = bx(XA, XB_, 200, 270, 40, 80)
    gapfill = ev(F.fat(plain(uni(p.solid for p in hp)), .36) ^ bx(-5, 45, 219.6, 251, 48.2, 55.6)); J = [(ev(q - gapfill), c) for q, c in J] + [(gapfill, 'dark')]; J = [(q, c) for q, c in J if not q.is_empty()]
    rod = lambda r, x0, x1: cyl((x0, *AX), (x1, *AX), r, n=32)
    # --- the sole: the panel's middle; hollowed inside for the sculpted heel; its lower edge is round about the hinge
    relief = hull([(x, y, z) for x, y in ((9.2, 224), (33.1, 224), (33.1, 249.5), (30.5, 252.0), (11.8, 252.0), (9.2, 249.5)) for z in (40, 51.5)]); corner = bx(-5, 50, AX[0], 270, 40, AX[1]) - rod(RE, -5, 50)
    S = [(ev((q ^ back ^ mid) - relief - corner), c) for q, c in J]; S = [(q, c) for q, c in S if not q.is_empty()]; S = layers(S + [(rod(RE, XA, XB_), 'dark'), (rod(RA + .3, 0, 50), 'cut')]); S = [(ev(q - rod(RA + .3, 0, 50)), c) for q, c in S]
    sole = ev(uni(q for q, _ in S)); D = sorted(sole.decompose(), key=lambda q: -q.volume()); m.log['sole_'] = [round(d.volume(), 2) for d in D][:5]; sole = D[0]; S = [(ev(q ^ sole), c) for q, c in S]; S = [(q, c) for q, c in S if not q.is_empty()]
    # --- the carriage: the two rails that ran in the foot, and the axle between them
    rails = [(ev(q ^ bx(-5, 45, 245, 270, 20, 47.9)), c) for q, c in names(H.pieces)]; rails = [(q, c) for q, c in rails if not q.is_empty()]; b = [ev(uni(q for q, _ in rails) ^ bx(a, c_, 240, 270, 0, 60)).bounding_box() for a, c_ in ((0, 20), (20, 42))]; K = list(rails)
    for lo in b:
        K.append((hull([(x, y, z) for x in (lo[0], lo[3]) for y, z in ((lo[1] + .2, 46), (lo[1] + .2, 50.6), (AX[0] - 1.2, AX[1] + 1.9), (AX[0] + 1.2, AX[1] + 1.55), (AX[0] + 1.55, AX[1] - .8), (lo[4], 46))]), 'dark'))
    K.append((rod(RA, b[0][0] + .2, b[1][3] - .2), 'steel')); K = layers([(ev(q), c) for q, c in K]); car = ev(uni(q for q, _ in K)); m.log['heel_'] = [round(d.volume(), 2) for d in car.decompose()][:5]
    # --- the foot: fins on both sides of the old panel, a sculpted heel between them, a way for the sole and the rails
    fins = [(ev((q ^ back) - bx(XA - .3, XB_ + .3, 200, 270, 40, 80)), 'green' if c in ('dark', 'steel', 'steelL') else c) for q, c in J]; fins = [(q, c) for q, c in fins if not q.is_empty()]
    web = [(hull([(x, y, z) for y in (222.0, 251.5) for x, z in ((a, 46.4), (b_, 46.4), (a, 49.5), (b_, 49.5))]), 'dark') for a, b_ in ((1.2, XA - .35), (XB_ + .35, 39.8))]
    pr = lambda pts, z0, z1: hull([(x, y, z) for x, y in pts for z in (z0, z1)]); c_ = (XA + XB_) / 2
    heel = [(pr([(c_ - 10.8, 233), (c_ + 10.8, 233), (c_ + 10.8, 247), (c_ + 8.4, 250.6), (c_ - 8.4, 250.6), (c_ - 10.8, 247)], 46.6, 48.3), 'green'), (pr([(c_ - 2.3, 232.5), (c_ + 2.3, 232.5), (c_ + 5.4, 250.6), (c_ - 5.4, 250.6)], 47, 50.4), 'silver'), (pr([(c_ - 1.2, 233.5), (c_ + 1.2, 233.5), (c_ + 2.9, 249.6), (c_ - 2.9, 249.6)], 50, 51.1), 'silver')]
    for y in (237.0, 241.2, 245.4):
        heel.append((pr([(c_ - 9.6, y - 2.2), (c_ - 4.4 - (y - 233) * .17, y), (c_ - 4.4 - (y - 233) * .17, y + 1.7), (c_ - 9.6, y - .5)], 47.6, 49.5), 'orange')); heel.append((pr([(c_ + 9.6, y - 2.2), (c_ + 4.4 + (y - 233) * .17, y), (c_ + 4.4 + (y - 233) * .17, y + 1.7), (c_ + 9.6, y - .5)], 47.6, 49.5), 'orange'))
    way = F.fat(plain(car), .28); way = ev(uni(way.translate([0, 0, z]) for z in np.arange(-.6, 16.1, 1.6))); turn = lambda a: np.vstack([F.AR.about((0, *AX), (1, 0, 0), a), [0, 0, 0, 1.0]])
    shell = M.hull(ev(sole - rod(RE, XA - 1, XB_ + 1))); rest = ev(F.fat(plain(sole.transform(turn(-270.0)[:3].tolist()).translate([0, 0, 15.0])), .3)); inn = ev(uni(F.ev(shell.transform(turn(-a)[:3].tolist()).translate([0, 0, 15.0])) for a in (232, 241, 250, 259, 265, 270)))
    add = layers(fins + [(ev(q), c) for q, c in web] + heel); clear = ev(way + rest + F.fat(plain(inn), .25) + F.fat(plain(sole), .28)); old = T.solid
    put(m, 'tail_A', add=[(ev(q - old), c) for q, c in add]); put(m, 'tail_A', cut=clear); put(m, 'toe_A', cut=ev(way + F.fat(plain(sole), .28))); m.log['tail_'] = [round(d.volume(), 2) for d in m.parts['tail_A'].solid.decompose()][:4]
    for n in ('tail_', 'toe_'):
        put(m, n + 'B', P=[(mir(q), c) for q, c in names(m.parts[n + 'A'].pieces)])
    for s, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'heel_' + s, P=[(f(q), c) for q, c in K]); m.add('sole_' + s, 'heel_' + s, [(f(q), C[c]) for q, c in S], 'sole'); put(m, 'sole_' + s, P=[(f(q), c) for q, c in S])
        for n in ('hpl1_', 'hpl2_'):
            m.parts.pop(n + s); m.mats.pop(n + s, None); m.mats.pop(n, None)
    Z = []
    for ph, lab, mv in m.strokes:
        mv = [q for q in mv if q[1] not in ('hpl1_', 'hpl2_')]
        if any(q[1] == 'calf1_' for q in mv):
            lab = 'calves: the two long deck plates on the back of each shin fold 180 degrees in on their hinges and lie side by side; their sculpted undersides are the robot\'s calves'
        if any(q[1] == 'heel_' for q in mv):
            Z.append((ph, 'heels: the end of the deck slides 15 mm back out of each foot on its carriage', mv)); Z.append((ph, 'soles: each deck end swings down, round and up under the foot until it clicks: it is the sole, and behind the foot a low heel', [('rot', 'sole_', (0, *AX), (1, 0, 0), -270.0, None, True)])); continue
        Z.append((ph, lab, mv))
    m.strokes = Z
    # --- the ankle still turns freely: the fins' upper ends give way to the shin and the wheel carriage wherever the foot can go
    import kin, model_i as mi
    R = kin.run(m)[-1]; zone = bx(-3, 46, 205, 232, 24, 80); low = []
    for x in np.arange(-15, 15.1, 2.5):
        for z in (0, 11, 22):
            q = kin.apply(m, R, mi.pose_moves({'ank_x': (x, x), 'ank_z': (z, z)}), 1.0)
            low += [ev(m.parts[n].solid.transform((np.linalg.inv(q['tail_A']) @ q[n])[:3].tolist()) ^ zone) for n in ('rbody_A', 'ax1_A', 'calf1_A', 'calf2_A')]
    low = [plain(q) for q in low if not q.is_empty()]; low = F.fat(plain(ev(uni(low))), .28); fin = ev(low ^ (bx(-3, 46, 205, 240, 46, 80) + bx(37.9, 46, 205, 240, 20, 80))); m.log['ankle'] = round((m.parts['tail_A'].solid ^ fin).volume(), 1)
    put(m, 'tail_A', cut=fin); put(m, 'tail_B', P=[(mir(q), c) for q, c in names(m.parts['tail_A'].pieces)])
