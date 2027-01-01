"""The skirt (user, 2027-01-01: "the skirt looks out of place"): one set of armour plates in flat planes, after the hips in the user's picture. Two front plates with a keel, two long side plates that widen downwards to a slanted edge, two rear plates; all green, a silver edge, one orange band at the same height.
Hinges, hooks and what lies behind them stay as they were: only what stands in front of them is redrawn. Where another part passes the new plates give way (free_i). Runs after mech_i. In the truck's drawing, side A."""
import numpy as np
import front_i as F
import free_i
from front_i import M, ev, put, names, bx, hull, cyl, uni, C, layers, plain

mir = lambda q: q.mirror([1, 0, 0])


def swap(m, room, n, front, P, recolour=(), gap=.3):
    """n loses `front` (a solid) and gets the pieces P; what stays takes the colour recolour[old]"""
    old = [(plain(ev(q - front)), dict(recolour).get(c, c)) for q, c in names(m.parts[n].pieces)]; old = [(q, c) for q, c in old if not q.is_empty()]; J = layers(P); whole = ev(uni(q for q, _ in J)); B = room.block(n, whole.bounding_box(), gap)
    if B is not None:
        J = [(plain(ev(q - B)), c) for q, c in J]
    J = [(q, c) for q, c in J if not q.is_empty()]; new = plain(ev(uni(q for q, _ in J))); A = [(plain(ev(q - new)), c) for q, c in old] + J; A = [(q, c) for q, c in A if not q.is_empty()]
    D = ev(uni(q for q, _ in A)).decompose(); big = plain(max(D, key=lambda d: d.volume())); A = [(plain(ev(q ^ big)), c) for q, c in A]; A = [(q, c) for q, c in A if not q.is_empty()]; m.log['skirt ' + n] = (round(whole.volume()), round(new.volume()), [round(d.volume()) for d in D][:4])
    for s, f in (('A', lambda q: q), ('B', mir)):
        put(m, n[:-1] + s, P=[(f(q), c) for q, c in A])


def facet(pts, back, e=0.0):
    """pts: (u, v, front)"""
    return [(u, v, f) for u, v, f in pts], back


def apply(m):
    room = free_i.Room(m); G = {'silver': 'green', 'steelL': 'green', 'chrome': 'green', 'amber': 'green', 'black': 'green', 'steel': 'green'}
    # --- front: X, Z and how far its face stands forward (Y); a keel runs down it
    f = lambda pts, yb: hull([(x, y, z) for x, z, y in pts] + [(x, yb, z) for x, z, _ in pts]); yb = 99.0
    o = dict(a=(11.0, 43.4, 97.4), b=(29.4, 43.4, 97.4), c=(30.4, 40.0, 97.8), d=(30.4, 29.4, 97.8), e=(27.0, 20.6, 98.0), g=(15.0, 20.4, 98.0), h=(11.0, 27.0, 97.8), k1=(20.4, 41.6, 95.9), k2=(20.8, 27.0, 95.9), k3=(21.2, 21.4, 97.0), i1=(13.2, 41.0, 96.5), i2=(13.0, 28.4, 96.6), j1=(28.2, 40.6, 96.5), j2=(28.4, 29.6, 96.6))
    P = [(f([o[k] for k in 'abcdegh'] + [o[k] for k in ('k1', 'k2', 'k3', 'i1', 'i2', 'j1', 'j2')], yb), 'green')]
    band = hull([(x, y, z) for y in (90, 105) for x, z in ((9, 25.4), (32, 27.0), (32, 29.0), (9, 27.4))]); edge = hull([(x, y, z) for y in (90, 105) for x, z in ((9, 18), (32, 18), (32, 23.0), (9, 21.4))]); body = ev(uni(q for q, _ in P)); P += [(ev(body ^ band), 'orange'), (ev(body ^ edge), 'silver')]
    P += [(hull([(x, y, z + k) for x in (23.4, 27.4) for k in (0, 1.0) for y in (96.75, 92)]), 'cut') for z in (31.6, 33.6, 35.6)] + [(hull([(x, y, z) for y in (96.9, 92) for x, z in ((14.2, 31.4), (17.4, 31.2), (17.4, 39.0), (14.2, 39.2))]), 'cut'), (hull([(x, y, z) for y in (98, 96.55) for x, z in ((14.6, 31.8), (17.0, 31.6), (17.0, 38.6), (14.6, 38.8))]), 'silver')]
    swap(m, room, 'fskirt_A', bx(9, 32, 90, 97.9, 19, 45), P, G)
    # --- sides: Y, Z; the outer face is X
    o = [(112.0, 54.4), (125.6, 54.4), (127.2, 50.0), (128.2, 33.0), (128.2, 19.6), (118.6, 10.0), (110.2, 14.4), (109.7, 32.0), (110.6, 50.0)]; c = np.mean(o, axis=0); i_ = [tuple(np.array(p) + (c - p) / np.linalg.norm(c - p) * 1.7) for p in o]; xf = 34.35
    P = [(hull([(x, y, z) for y, z in o for x in (30.6, xf - 1.0)] + [(xf, y, z) for y, z in i_]), 'green')]; body = P[0][0]
    P += [(ev(body ^ hull([(x, y, z) for x in (20, 40) for y, z in ((105, 23.0), (132, 27.4), (132, 29.9), (105, 25.5))])), 'orange'), (ev(body ^ hull([(x, y, z) for x in (20, 40) for y, z in ((108, 14.4), (118.6, 8.0), (130, 19.4), (130, 21.9), (118.5, 11.0), (108, 16.8))]) - hull([(x, y, z) for x in (20, 40) for y, z in ((108, 16.9), (118.6, 12.1), (130, 23.2), (130, 30), (108, 30))])), 'silver')]
    P += [(hull([(x, y, z) for x in (xf - .6, 40) for y, z in ((113.6, 35.4), (124.6, 35.4), (123.8, 49.0), (114.0, 49.0))]), 'cut'), (hull([(x, y, z) for x in (xf - 1.2, xf - .55) for y, z in ((113.7, 35.5), (124.5, 35.5), (123.7, 48.9), (114.1, 48.9))]), 'silver')] + [(hull([(x, y, z + k) for x in (xf - 1.05, 40) for y in (115.0, 123.0) for k in (0, 1.1)]), 'cut') for z in (37.2, 39.8, 42.4, 45.0)]
    P += [(hull([(x, y, z) for x in (xf - .5, 40) for y, z in ((112.6, 32.6), (125.8, 32.6), (125.8, 33.1), (112.6, 33.1))]), 'cut')] + [(cyl((xf - .6, y, 51.4), (xf + .25, y, 51.4), .8, n=6), 'silver') for y in (114.6, 123.2)]
    swap(m, room, 'sskirt_A', bx(31.4, 40, 105, 132, 8, 56), P, {**G, 'dark': 'dark'})
    # --- rear: one colour
    for n in ('bskirt_A', 'bskirt_B', 'bshelf_A', 'bshelf_B'):
        put(m, n, P=[(q, G.get(c, c) if c != 'amber' else 'silver') for q, c in names(m.parts[n].pieces)])
