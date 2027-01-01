"""The shoulder of model I as a compact cube, after the user's picture of 2027-01-01 (a block above a bare mechanical upper arm).
Before, the whole hood side hung on the arm, 88 mm from the cap to the rear end of the mudguard. Now the mudguard ends behind the top of the wheel (as on the user's truck pictures: the door starts right behind it), the cap rises only level with the
block's edge, and below the block the upper arm is free. Runs after doors_i, before the clicks. Truck frame, side A; on the robot -Y is up and +Z the front."""
import numpy as np
import front_i as F
import shoulders_i as SH
from front_i import M, ev, put, names, bx, hull, cyl, uni, C, layers, plain

CAP = 9.1                                   # the cap rises this far: level with the block's upper edge
END = lambda z: 51.2 + .62 * (52.0 - z)     # the mudguard's rear end (Y), slanted
mir = lambda q: q.mirror([1, 0, 0])


def body(P):
    """the largest body of the pieces, and what was lost"""
    u = ev(uni(q for q, _ in P)); D = sorted(u.decompose(), key=lambda q: -q.volume()); return [(q, c) for q, c in ((ev(a ^ D[0]), c) for a, c in P) if not q.is_empty()], [round(d.volume(), 1) for d in D]


def apply(m):
    # --- the mudguard ends here
    behind = hull([(x, y, z) for x in (0, 62) for y, z in ((END(62), 62), (END(20), 20), (95, 20), (95, 62))]); crown = [(ev(q - behind), c) for q, c in names(m.parts['crown_A'].pieces)]; crown, m.log['crown_A'] = body([(q, c) for q, c in crown if not q.is_empty()])
    # --- the cap: the box alone, without the bent arm
    vent = [(ev(q - bx(30.3, 60, 0, 60, 20, 60)), c) for q, c in names(m.parts['vent_A'].pieces)]; vent, m.log['vent_A'] = body([(q, c) for q, c in vent if not q.is_empty()])
    # --- the block ends with the band: what lies below it is a louvre (on the truck a vent across the hood's side and the mudguard)
    lou = lambda P, x0, x1, y0, top, n: F.layers([(ev(q - bx(-1, 62, y0, 70, 30, 70)), c) for q, c in P] + [(ev(q ^ bx(-1, 62, y0, 70, 30, 70)), 'steel') for q, c in P] + [(hull([(x, y + k, top(x, y) + b) for x in (x0, x1) for y, k in ((y0 + 1.1 + 2.9 * i, 0), (y0 + 1.1 + 2.9 * i, 1.3)) for b in (-1.0, 3)]), 'cut') for i in range(n)])
    own = ev(uni(q for q, _ in crown)); crown = [(ev(q ^ own), c) for q, c in lou(crown, 35.2, 49.4, 42.0, SH.TO, 3)]; crown = [(q, c) for q, c in crown if not q.is_empty()]
    for n, P in (('crown_', crown), ('vent_', vent)):
        for s, f in (('A', lambda q: q), ('B', mir)):
            put(m, n + s, P=[(f(q), c) for q, c in P])
    # --- the upper arm, free now: a mechanical arm, not a panel. Grooves in flat steps, two pistons in front
    Y, Z0 = (52.0, 78.0), 31.0; A = []
    for k in range(5):
        y = 56.0 + 4.6 * k; A.append((bx(14.5, 29.0, y, y + 1.6, 29.6, 40), 'cut'))
    A += [(cyl((x, 53.5, 30.9), (x, 77.0, 30.3), 2.0, n=24), 'cut') for x in (32.6,)] + [(cyl((x, 54.2, 30.2), (x, 66.0, 29.9), 1.55, n=24), 'steelL') for x in (32.6,)] + [(cyl((x, 66.0, 29.9), (x, 76.4, 29.6), 1.05, n=24), 'chrome') for x in (32.6,)]
    zone = bx(10, 37.2, 50.5, 79.5, 8, 33); arm = [(ev(q ^ zone), 'steel' if c in ('orange', 'green', 'silver', 'dark') else c) for q, c in names(m.parts['fender_A'].pieces)]; rest = [(ev(q - zone), c) for q, c in names(m.parts['fender_A'].pieces)]; own = plain(m.parts['fender_A'].solid)
    strip = bx(15.0, 33.6, 41.5, 49.0, 49.5, 60); rest = [(ev(q - strip), c) for q, c in rest] + [(ev(q ^ strip), 'steel') for q, c in rest]; A += [(hull([(x, y + k, SH.TI(x, y) + b) for x in (17.0, 31.6) for k in (0, 1.3) for b in (-1.0, 3)]), 'cut') for y in (43.1, 46.0)]
    P = [(q, c) for q, c in rest if not q.is_empty()] + layers([(q, c) for q, c in arm if not q.is_empty()] + [(ev(q ^ own) if c != 'cut' else q, c) for q, c in A])
    P, m.log['fender_A cube'] = body([(ev(q), c) for q, c in P if not q.is_empty()])
    for s, f in (('A', lambda q: q), ('B', mir)):
        put(m, 'fender_' + s, P=[(f(q), c) for q, c in P])
    # the cap stops earlier than it used to: a dimple for the bump it meets there
    rise = [0, -CAP, 0]; V = m.parts['vent_A']; hit = ev(m.parts['fender_A'].solid ^ V.solid.translate(rise)); m.log['cap meets'] = [round(d.volume(), 2) for d in hit.decompose()]
    if not hit.is_empty():
        pit = F.fat(plain(hit), .14).translate([0, CAP, 0])
        for s, f in (('A', lambda q: q), ('B', mir)):
            put(m, 'vent_' + s, cut=ev(f(pit)))
    S = []
    for ph, lab, mv in m.strokes:
        if any(q[1] == 'vent_' for q in mv):
            lab = 'shoulder caps: an orange block rises 9 mm out of each shoulder, level with its edge: the top of the cube'; mv = [(q[0], q[1], (0.0, -CAP, 0.0), *q[3:]) if q[1] == 'vent_' else q for q in mv]
        if any(q[1] == 'crown_' for q in mv):
            lab = 'mudguards: the top of each, with the front corner, slides 17 mm in under the hood\'s side on its rail until it clicks: the shoulder is a cube, and below it the upper arm is free'
        S.append((ph, lab, mv))
    m.strokes = S
