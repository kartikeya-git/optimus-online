"""The truck's seams (user, 2027-01-01: "it should actually look similar to the images"): one plain orange cab and nose. Open corners are filled by the part that can carry the filling through the whole fold (free_i.Room), and the grey patches, strips and hinge knuckles on orange surfaces become orange. Runs last. Side A, in the truck's drawing."""
import numpy as np
import front_i as F
import free_i
from front_i import M, ev, put, names, bx, hull, cyl, uni, C, layers, plain

mir = lambda q: q.mirror([1, 0, 0])
METAL = ('silver', 'steelL', 'steel', 'dark', 'chrome')


def fill(m, room, n, g, c='orange', gap=.3):
    """adds g to part n where nothing else is or ever comes"""
    own = plain(m.parts[n].solid); f = room.fit(n, ev(ev(g) - F.fat(plain(ev(uni(p.solid for k, p in m.parts.items() if k != n) ^ M.cube((np.array(g.bounding_box())[3:] - np.array(g.bounding_box())[:3] + 2).tolist()).translate((np.array(g.bounding_box())[:3] - 1).tolist()))), .12)), gap=gap)
    J = ev(f + own); big = max(J.decompose(), key=lambda d: d.volume()); f = plain(ev(ev(f ^ big) - own)); m.log['fill ' + n] = round(f.volume()); D = [d for d in f.decompose() if d.volume() > 1]
    if D:
        f = ev(uni(D)); put(m, n, add=[(f, c)])
        if n.endswith('_A'):
            put(m, n[:-1] + 'B', add=[(mir(f), c)])


def tint(m, n, zone, c='orange', only=METAL):
    put(m, n, tint=[(zone, c, only)])
    if n.endswith('_A'):
        put(m, n[:-1] + 'B', tint=[(mir(zone), c, only)])


def apply(m):
    room = free_i.Room(m)
    cowl = hull([(x, y, z) for x in (33.4, 35.9) for y, z in ((61.0, 50.4), (66.8, 42.6), (74.6, 42.6), (74.6, 60.6), (71, 60.6), (66, 55))]); fill(m, room, 'chest', cowl); fill(m, room, 'chest', mir(cowl))          # the cowl's side under the windshield's corner
    fill(m, room, 'fender_A', hull([(x, y, z) for x, z1 in ((48.0, 46.9), (57.6, 46.6)) for y in (39.5, 43.6) for z in (41.5, z1)]))          # the notch in the wheel arch
    fill(m, room, 'hood', hull([(x, y, z) for x in (-4.1, 4.1) for y, z in ((12.6, 53.2), (12.6, 56.9), (18, 57.4), (18, 53.2))]))          # the notch in the hood's front edge
    fill(m, room, 'fender_A', bx(44.0, 51.6, 40.6, 47.4, 45.8, 49.4)); fill(m, room, 'fender_A', hull([(x, y, z) for x in (9.5, 15.6) for y, z in ((7.6, 50.4), (13.4, 56.0), (17, 56.0), (17, 48), (9, 48))]))          # the corners between grille, hood and headlights
    # the rear bed's side: the wavy edge left by the heel plate's way becomes one flat step
    flat = bx(36.4, 45, 219, 253.4, 49.4, 60); put(m, 'tail_A', cut=flat); put(m, 'tail_B', cut=mir(flat)); tint(m, 'sole_A', bx(31.5, 40, 215, 252.5, 48, 60), 'green'); tint(m, 'sole_A', bx(-5, 8.6, 215, 252.5, 48, 60), 'green')
    two = lambda q: ev(q + mir(q))
    import doors_i as D, compact_i as CO
    on = lambda x, a_, b: tuple(np.array(F.on(x, a_, D.s_(x) + b)) + [0, CO.D, 0]); fill(m, room, 'spine', hull([on(x, a_, b) for x in (-15, 15) for a_ in (-4.2, .4) for b in (-3.5, -.7)]), gap=.25); fill(m, room, 'fender_A', hull([on(x, a_, b) for x in (15.6, 38) for a_ in (-6.5, -3.75) for b in (-3.5, -.7)]), gap=.25)          # the shadow gap under the windshield
    tint(m, 'crown_A', bx(30, 60, 40, 72, 38, 56)); tint(m, 'crown_A', bx(50, 61.4, 23.4, 30, 34.8, 41.3), only=None); tint(m, 'fender_A', bx(10, 50, 35.5, 60, 49, 60), only=('silver', 'steelL')); tint(m, 'pec', two(bx(28.5, 45, 50, 82, 50, 90))); tint(m, 'wind_A', bx(36, 45, 48, 80, 50, 90))
    tint(m, 'cab', two(bx(30.5, 37, 60, 76, 33.5, 52))); tint(m, 'fender_A', bx(10, 50, 54, 66, 44, 60), only=('silver', 'steelL'))
    tint(m, 'door_A', bx(33.0, 45, 74, 104, 42.5, 60)); tint(m, 'chest', bx(-36, 36, 60, 122, 76.5, 90)); tint(m, 'chest', two(bx(36.01, 42, 66, 122, 56, 61.5))); tint(m, 'pack', two(bx(18, 40, 110, 140, 78.5, 90)))
    free_i.relieve(m, [('spine', 'pec'), ('spine', 'wind_A'), ('spine', 'hood'), ('spine', 'grille'), ('spine', 'hlink_A'), ('fender_A', 'pec'), ('fender_A', 'wind_A'), ('fender_A', 'hood'), ('fender_A', 'slink_A'), ('farm_A', 'fender_A'), ('fender_A', 'grille'), ('spine', 'wind_B'), ('chest', 'cab', two(bx(28, 45, 55, 85, 40, 62))), ('waist', 'chest')] + [('waist', k + s) for k in ('shang_', 'bskirt_') for s in 'AB'] + [('fskirt_A', 'waist'), ('fskirt_A', 'grille')]); free_i.relieve(m, [('waist', 'lamp_A'), ('waist', 'lamp_B')], fine=241)
