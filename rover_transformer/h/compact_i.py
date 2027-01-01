"""A shorter truck with a narrower door (user, 2027-01-01): everything in front (hood, cab, chest, head, shoulders) stands D mm further back over the rear half.
The room comes from the cab (empty between turntable and rear wall), the chest's thick rear wall, the backpack's block and the upper arm, which gets D shorter. Head and neck keep their place behind the windshield.
On the robot the whole upper body stands D further forward over the hips, and the torso is D thinner. Runs after every other shape, before the clicks; the places of clicks and joints on the front parts are moved along (snap_i, model_i.POSES)."""
import numpy as np
import front_i as F
import shoulders_i as SH
from front_i import M, ev, put, names, bx, hull, cyl, uni, C, layers, plain
from manifold3d import OpType

D = 9.0
FRONT = ('cab', 'chest', 'roof', 'neck', 'head', 'pec', 'wind_', 'lid_', 'deck_', 'lbar', 'spine', 'hlink_', 'hood', 'grille', 'lamp_', 'slink_', 'fender_', 'crown_', 'vent_', 'bump_', 'fwh_')
CUTF, CUTC = 62.0, 94.0                     # here (Y, old drawing) the upper arm is shortened; the cab's rear wall starts here and stays with the rear half
mir = lambda q: q.mirror([1, 0, 0])
base = lambda n: n[:-1] if n.endswith(('_A', '_B')) else n
front = lambda n: base(n) in FRONT
at = lambda n, p: p + [0, D, 0] if front(n) and not (base(n) == 'fender_' and p[1] > CUTF) and not (n == 'cab' and p[1] > CUTC and p[2] < 55.2) else p          # a point of the old drawing on part n
fat = lambda q, g=.3: F.fat(plain(ev(q)).simplify(.02), g)


def apply(m):
    import kin
    sol = lambda n: m.parts[n].solid; old = {n: names(m.parts[n].pieces) for n in ('cab', 'fender_A')}; olds = {n: plain(sol(n)) for n in old}
    for n, p in m.parts.items():
        if front(n):
            p.solid = plain(p.solid.translate([0, D, 0])); p.pieces = [(plain(ev(q.translate([0, D, 0]))), c) for q, c in p.pieces]
    # --- steps: a joint moves with the part that turns on it (but the cab's foot, which stays over the hips)
    S = []
    for ph, lab, mv in m.strokes:
        S.append((ph, lab, [(q[0], q[1], (q[2][0], q[2][1] + D, q[2][2]), *q[3:]) if q[0] == 'rot' and base(q[1]) in FRONT and q[1] != 'cab' else q for q in mv]))
    m.strokes = S; SH.exhaust_strokes(m, D); core = [i for i, s in enumerate(m.strokes) if any(q[1] == 'core' for q in s[2])][0]; ph, lab, mv = m.strokes[core]; m.strokes[core] = (ph, lab, [(q[0], q[1], (q[2][0], q[2][1] - D, q[2][2]), *q[3:]) for q in mv])
    # --- the upper arm: its lower end with the elbow stays
    Z = bx(-5, 70, CUTF + D, 200, -5, 90); low = [(ev(q ^ Z), c) for q, c in old['fender_A']]; up = [(ev(q - bx(-5, 70, CUTF + D + .02, 200, -5, 90)), c) for q, c in names(m.parts['fender_A'].pieces)]; P = [(q, c) for q, c in up + low if not q.is_empty()]
    for s, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'fender_' + s, P=[(f(q), c) for q, c in P])
    # --- the cab: rear wall, foot, and what it holds on the waist stay; the deck with the turntable moves
    R = bx(-60, 60, CUTC, 130, 0, 55.2) + bx(-6.2, 6.2, 70, CUTC + .1, 20, 33.02); rear = [(ev(q ^ R), c) for q, c in old['cab']]; fr = [(ev(q - bx(-60, 60, CUTC + .3, 140, 0, 55.2) - bx(-6.2, 6.2, 70, 110, 20, 33.0)), c) for q, c in names(m.parts['cab'].pieces)]
    tie = bx(-9.2, 9.2, 99.0, 112.4, 46.0, 56.2) + bx(-13.8, 13.8, 99.0, 104.6, 46.0, 56.2); P = [(q, c) for q, c in fr + rear if not q.is_empty()]; W = ev(uni(q for q, _ in P)); P.append((ev(tie - W), 'dark'))
    put(m, 'cab', P=P)
    put(m, 'cab', cut=fat(sol('chest') ^ bx(-60, 60, 60, 125, 50, 61.5), .28))
    # what stands in the cab's new place in the truck, and on its way up: the doors with the fists (they leave to the side), the waist and the skirts (they stay below)
    box = [M.hull(ev((sol('door_A') + sol('fist_A')) ^ bx(0, 60, 60, 96, a, b))) for a, b in ((30, 46), (46, 70))]; side = ev(uni(M.hull(q + q.translate([22, 0, 0])) for q in box)); below = [n for n in ('waist', 'fskirt_A', 'shang_A', 'sskirt_A', 'bskirt_A', 'bshelf_A', 'latch')]; zone = bx(-45, 45, 60, CUTC + .6, 0, 90)
    sunk = ev(uni(ev(sol(n) ^ bx(-60, 60, 60, 125, 0, 70)).translate([0, 0, -dz]) for n in below for dz in np.arange(0, 30, 3.0))); gone = ev(fat(side) + fat(sunk) ^ zone); put(m, 'cab', cut=ev(gone + mir(gone))); flap = fat(ev(uni(ev(sol('bskirt_A')).translate([0, 0, -dz]) for dz in np.arange(0, 12.1, 1.5)))); put(m, 'cab', cut=ev(flap + mir(flap))); gone = fat(ev(side ^ bx(0, 45, 60, 100, 50, 64))); put(m, 'chest', cut=ev(gone + mir(gone)))
    # --- the chest's rear wall and the backpack's block
    back = ev(uni(ev(sol('pack')).translate([0, -dy, 0]) for dy in np.r_[np.arange(0, 9.8, .5), 9.8])); hn = ev(fat(sol('neck')) + fat(sol('head'))); put(m, 'pack', cut=ev(hn + bx(-60, 60, 90, 140, 50, 61.35))); put(m, 'chest', cut=fat(back, .3))          # (its lower edge passes over the cab's deck as the chest turns)
    P = kin.run(m); R_, inv = P[-1], np.linalg.inv; rel = lambda a, b, q: (inv(q[a]) @ q[b])[:3].tolist(); k_ = next(i for i, s in enumerate(m.strokes) if s[1].startswith('head:')); rise = ev(uni(ev(sol(n)).transform(rel('pack', n, kin.apply(m, P[k_], m.strokes[k_][2], t))) for n in ('neck', 'head') for t in np.linspace(0, 1, 19))); put(m, 'pack', cut=ev(fat(rise) + fat(ev(sol('neck')).transform(rel('pack', 'neck', R_)))))
    foot = ev(uni(ev(sol('stack_A')).transform(rel('chest', 'stack_A', R_)).translate([0, dy, 0]) for dy in np.arange(-.3, 10.3, 1.5))); foot = fat(foot); put(m, 'chest', cut=ev(foot + mir(foot)))          # the exhausts' feet stand on the roof's lower step
    # --- what guides and stops the backpack: a block on each side of its tongues, and lugs at their front ends that can't pass it
    two = lambda q: ev(q + mir(q)); guide = ev(two(bx(13.35, 19.5, 108.0, 115.8, 67.6, 76.2) + bx(13.35, 17.1, 108.0, 115.8, 67.6, 79.6)) - sol('chest')); put(m, 'chest', add=[(guide, 'dark')]); put(m, 'chest', cut=ev(two(bx(13.0, 15.32, 95.0, 130.0, 68.88, 78.12) + bx(13.0, 16.95, 95.6, 107.95, 69.7, 77.3))))
    up = ev(uni(ev(sol('neck')).transform(rel('chest', 'neck', kin.apply(m, P[k_], m.strokes[k_][2], t))) for t in np.linspace(0, 1, 19))); put(m, 'chest', cut=ev(fat(up) ^ bx(-25, 25, 104, 118, 66, 81))); put(m, 'chest', cut=ev(fat(back) ^ bx(-25, 25, 104, 130, 60, 84)))
    lug = ev(two(bx(13.4, 16.6, 106.0, 107.6, 70.0, 77.0)) - sol('pack')); put(m, 'pack', add=[(lug, 'dark')])
    # --- the flap behind the front wheel, also when the elbow bends
    import model_i as mi
    el = next(q for q in mi.POSES if q[0] == 'elbow'); wheel = cyl((36.5, 48 + D, 21), (54, 48 + D, 21), 21.6, n=72); wheel = ev(uni(wheel.transform(kin.about(el[3], el[4], -el[5] * a)[:3].tolist()) for a in np.arange(0, 91, 3.0)))
    for s, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'farm_' + s, cut=f(wheel))
    # --- the nose comes down in front of the skirt: the waist's front gives way to the headlight blocks and the grille
    k_ = next(i for i, s in enumerate(m.strokes) if s[1].startswith('nose: the rear half')); path = [kin.apply(m, P[k_], m.strokes[k_][2], t) for t in np.r_[np.linspace(.8, 1, 21)]] + [kin.apply(m, P[k_ + 1], m.strokes[k_ + 1][2], t) for t in np.linspace(.1, 1, 10)]
    way = ev(uni(ev(sol(n)).transform(rel('waist', n, q)) for n in ('lamp_A', 'lamp_B', 'grille') for q in path)); put(m, 'waist', cut=fat(ev(way ^ bx(-60, 60, 85, 142, 0, 58)), .28))
    for n in ('cab', 'chest', 'pack', 'waist', 'fender_A', 'farm_A'):
        m.log[n + ' bodies'] = [round(d.volume(), 1) for d in sorted(sol(n).decompose(), key=lambda q: -q.volume())][:6]
