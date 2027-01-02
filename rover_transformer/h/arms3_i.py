"""Longer arms (user, 2027-01-02: "you may redesign the shoulder and arms from scratch if needed, and also adjust the truck transformation while still keeping its look"). Measured against the user's pictures the arms were about 28 mm too short and the
upper arm hardly showed. One new part a side and one new step; the truck stays as it is:
 farm_   from here on only the elbow's carriage: what turns round the elbow's pin, with a T-shaped rail that runs inside the forearm's solid outer half
 tank_   that outer half (the truck's side tank). It carries door and fist, hangs on the rail and slides L = 15 mm down. Both ends of the slot are closed, so it can't come off
Side A, in the truck's drawing (Y runs down the arm, its front is up). Called at the end of body_i."""
import numpy as np
from front_i import M, ev, put, names, bx, hull, cyl, uni, plain

mir = lambda q: q.mirror([1, 0, 0])
L = 15.0                                     # the slide
ELB = (88.0, 22.5)                           # the elbow's axis (Y, Z)
XF, LIP, HEAD = 34.58, 37.8, 41.2            # where the forearm's outer half begins; the rail's neck ends and its head ends (X)
NZ, HZ = (15.0, 23.0), (12.5, 25.5)          # neck and head (Z)
Y0, Y1, TOP = 97.5, 110.0, 82.2              # the head from, to; the slot's closed upper end (Y)
F = .3


def rail(f=0.0, slot=False):
    """the rail, or with f and slot what the forearm needs free for it over the whole slide"""
    if slot:
        return ev(bx(XF - .2, LIP + .1 + f, 60, Y1 + f, NZ[0] - f, NZ[1] + f) + bx(LIP - f, HEAD + f, TOP, Y1 + f, HZ[0] - f, HZ[1] + f))
    c = .8; head = hull([(x, y, z) for x, k in ((LIP, 0), (HEAD - c, 0), (HEAD, c)) for y in (Y0 + k, Y1 - k) for z in (HZ[0] + k, HZ[1] - k)])
    return ev(bx(XF - .6, LIP + .1, 80.5, Y1, *NZ) + head)


def split(m):
    for s, f in (('A', lambda q: q), ('B', mir)):
        n = 'farm_' + s; P = [(f(q), c) for q, c in names(m.parts[n].pieces)]; zone = bx(0, XF, 60, 100.2, 0, 31.2); guard = bx(XF - .01, 37.2, 55, 79.4, 0, 34)          # (the thin plate beside the upper arm goes: it would hide it)
        car = [(plain(ev(q ^ zone)), c) for q, c in P]; car = [(q, c) for q, c in car if not q.is_empty() and q.volume() > .02]; own = uni(q for q, _ in car); r = rail(); car.append((plain(ev(r - own)), 'steel'))
        slot = rail(F, True); rest = [(plain(ev(q - zone - slot - guard)), c) for q, c in P]; rest = [(q, c) for q, c in rest if not q.is_empty() and q.volume() > .02]
        m.add('tank_' + s, n, [(f(q), (.5, .5, .5)) for q, c in rest], 'forearm'); put(m, 'tank_' + s, P=[(f(q), c) for q, c in rest]); put(m, n, P=[(f(q), c) for q, c in car])
        for k, p in m.parts.items():          # door, fist and the exhausts in the tank ride on the sliding half
            if p.parent == n and k != 'tank_' + s:
                p.parent = 'tank_' + s
        m.log['elbow ' + s] = [[round(d.volume(), 1) for d in m.parts[k].solid.decompose()][:4] for k in (n, 'tank_' + s)]


def steps(m):
    """the slide as a step of its own before the elbows bend"""
    i = next(k for k, s in enumerate(m.strokes) if s[1].startswith('arms: bend each elbow')); ph = m.strokes[i][0]; fist = next(x for s in m.strokes for x in s[2] if x[0] == 'slide' and x[1] == 'fist_')
    m.strokes.insert(i, (ph, f'forearms: pull each one {L:.0f} mm down out of the elbow until it clicks; the upper arm shows', [('slide', 'tank_', [0.0, L, 0.0], *fist[3:])]))


def apply(m, room=None, grow=None):
    split(m); steps(m)
