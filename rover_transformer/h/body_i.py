"""One closed truck (user, 2027-01-01: "the truck looks so open, make it look like a whole truck and not like attached pieces"). The cab and the rear were two blocks with a gap one could look through, and there were holes behind the roof, in front of the deck, in the deck and behind the front wheels.
Every hole is closed by a panel that grows out of the part next to it. Which part can carry it through the whole fold was searched with points (every opening against every part in every position); free_i.Room trims the exact shape. Nothing moves that did not move before. Runs after truck_i. Side A, in the truck's drawing."""
import numpy as np
import front_i as F
import free_i
from front_i import M, ev, put, names, bx, hull, cyl, uni, C, layers, plain

mir = lambda q: q.mirror([1, 0, 0])
WHEEL = (57.0, 20.7)                        # the front wheel's middle (Y, Z)
yz = lambda x0, x1, pts: hull([(x, y, z) for x in (x0, x1) for y, z in pts])


def grow(m, room, n, P, gap=.3, least=4.0):
    """P: pieces (colour 'cut' cuts those before it). What of them has room and hangs on part n joins it, on both sides"""
    J = layers(P); whole = ev(uni(q for q, _ in J)); own = plain(m.parts[n].solid); b = np.array(whole.bounding_box()); zone = M.cube((b[3:] - b[:3] + 2).tolist()).translate((b[:3] - 1).tolist())
    others = ev(uni(p.solid ^ zone for k, p in m.parts.items() if k != n)); B = room.block(n, b, gap, near=plain(F.fat(whole, gap + .25))); free = ev(whole - F.fat(plain(others).simplify(.06), .24)); free = ev(free - B) if B is not None else free; free = plain(ev(uni(d for d in free.decompose() if d.volume() > least)))
    D = ev(free + own).decompose(); big = plain(max(D, key=lambda d: d.volume())); new = plain(ev(ev(free ^ big) - own)); new = [d for d in new.decompose() if d.volume() > least]; m.log[f'body {n}'] = m.log.get(f'body {n}', []) + [(round(whole.volume()), round(sum(d.volume() for d in new)))]
    if not new:
        return
    new = plain(ev(uni(new))); A = [(plain(ev(q ^ new)), c) for q, c in J]; A = [(q, c) for q, c in A if not q.is_empty() and q.volume() > .05]; put(m, n, add=A); room.S.pop(n, None)          # (the next panel has to see this one)
    if n.endswith('_A'):
        put(m, n[:-1] + 'B', add=[(mir(q), c) for q, c in A]); room.S.pop(n[:-1] + 'B', None)


def apply(m):
    import time; t0 = time.time(); g0 = globals()['grow']

    def grow(m_, room_, n, P, **k):
        t = time.time(); g0(m_, room_, n, P, **k); print('   panel on', n, round(time.time() - t, 1), 's', m_.log.get(f'body {n}', [''])[-1], flush=True)

    room = free_i.Room(m, steps=14); two = lambda q: ev(q + mir(q))
    # --- the rear body runs forward to the exhausts: a side wall with a slanted front edge and three louvres, and the bed's sides, in front of the shin's mechanics. All on the mudguard, which goes back with the
    # wheels on the robot and carries no load of the leg (on the shin the front wall doubled the stress beside the knee: 39 MPa)
    P = [(yz(41.35, 43.7, [(155.0, 43.0), (214.0, 43.0), (221.0, 46.0), (221.0, 55.6), (155.0, 55.6)]), 'green')] + [(yz(43.2, 46, [(y, 42), (y + .6, 42), (y + .6, 60), (y, 60)]), 'cut') for y in (173.0, 196.0)] + [(yz(43.2, 46, [(150, 52.4), (225, 52.4), (225, 53.0), (150, 53.0)]), 'cut')] + [(yz(43.3, 44.2, [(y, 47.6), (y + 5, 47.6), (y + 5, 50.0), (y, 50.0)]), 'amber') for y in (162.0, 182.5, 206.0)]
    slat = lambda y: [(y, 27.5), (y + 2.0, 27.5), (y + 4.4, 47.5), (y + 2.4, 47.5)]
    P += [(yz(41.35, 44.3, [(135.3, 55.6), (135.3, 33.0), (143.0, 17.5), (150.0, 17.5), (156.0, 34.0), (160.0, 43.0), (160.0, 55.6)]), 'green')] + [(yz(43.6, 47, slat(y)), 'cut') for y in (139.0, 142.8, 146.6)] + [(yz(42.9, 43.65, slat(y)), 'silver') for y in (139.0, 142.8, 146.6)] + [(yz(43.8, 47, [(134, 52.4), (161, 52.4), (161, 53.0), (134, 53.0)]), 'cut')]
    grow(m, room, 'ax1_A', P); grow(m, room, 'ax1_A', [(bx(36.5, 41.5, 135.3, 156.0, 53.4, 55.6), 'green')])          # (from above: no slit between the wall and the deck)
    # --- the deck runs forward to the cab
    P = [(bx(.35, 36.1, 137.4, 149.8, 49.5, 57.2), 'green')] + [(bx(x0, x1, 139.0, 148.4, 56.5, 60), 'cut') for x0, x1 in ((6.0, 16.5), (19.0, 32.5))] + [(bx(x0, x1, 139.0, 148.4, 55.9, 56.55), 'black') for x0, x1 in ((6.0, 16.5), (19.0, 32.5))] + [(bx(x0, x1, y, y + 1.1, 56.0, 57.1), 'silver') for x0, x1 in ((6.0, 16.5), (19.0, 32.5)) for y in np.arange(139.8, 148.0, 2.0)]
    grow(m, room, 'hipj_A', P)
    # --- the deck's cross seam and the slit along its middle
    grow(m, room, 'rbody_A', [(bx(.3, 41.0, 213.4, 222.2, 50.5, 56.6), 'green')]); grow(m, room, 'rbody_A', [(bx(.2, 3.4, 148.0, 214.0, 46.0, 55.2), 'green')])
    # --- the cab: its roof runs back to the rear wall, its sides run round the corner
    grow(m, room, 'pack', [(two(bx(7.0, 36.8, 111.5, 126.5, 79.6, 82.8)), 'orange')] + [(two(bx(10, 34, y, y + .6, 82.3, 90)), 'cut') for y in (116.0, 121.0)])
    # --- the cab's side between the windshield's pillar and the rear corner was a deep black recess: a wall with a rectangular window, its glass just behind the frame
    fr = ev(bx(36.9, 39.7, 88.4, 118.2, 60.6, 83.0) - bx(38.3, 45, 93.0, 113.6, 66.2, 79.6)); glass = bx(37.6, 38.45, 92.4, 114.2, 65.6, 80.2)
    P = [(two(fr), 'orange'), (two(glass), 'black')] + [(two(bx(39.2, 45, y, y + .6, 60, 84)), 'cut') for y in (90.4, 116.0)] + [(two(bx(39.4, 39.95, 93.0, 113.6, 64.6, 65.5)), 'silver'), (two(hull([(x, y, z) for x in (39.3, 42.0) for y, z in ((89.2, 68.0), (91.6, 67.2), (91.6, 77.0), (89.2, 76.2))])), 'silver')]
    # the strip beside the windshield's pillar, the sill that slopes down to the door, the roof's edge
    sill = hull([(x, y, z) for y in (80.5, 118.2) for x, z in ((34.2, 61.4), (34.2, 55.6), (35.2, 55.6), (39.7, 60.4), (39.7, 61.4))])
    P += [(two(bx(36.4, 39.7, 80.5, 88.9, 60.6, 83.0)), 'orange'), (two(sill), 'orange'), (two(bx(7.0, 36.8, 108.0, 128.0, 79.6, 83.2)), 'orange')]
    grow(m, room, 'chest', P)
    c_ = [(41.2, 118.6), (41.2, 133.6), (38.4, 136.6), (33.0, 136.6), (33.0, 133.8), (37.0, 133.8), (38.6, 132.0), (38.6, 118.6)]; side = hull([(x, y, z) for x, y in ((38.6, 118.6), (41.2, 118.6), (41.2, 133.6), (38.6, 133.6)) for z in (61.6, 82.8)]) + hull([(x, y, z) for x, y in ((38.6, 132.0), (41.2, 133.6), (38.4, 136.6), (37.0, 134.0)) for z in (61.6, 82.8)]) + hull([(x, y, z) for x, y in ((38.4, 136.6), (37.0, 133.8), (33.0, 133.8), (33.0, 136.6)) for z in (61.6, 82.8)]) + bx(33.0, 41.0, 126.0, 136.0, 61.6, 64.0) + bx(33.0, 41.0, 126.0, 136.0, 80.4, 82.8)
    grow(m, room, 'pack', [(two(side), 'orange')] + [(two(bx(40.6, 45, 121.0, 131.4, z, z + .7)), 'cut') for z in (66.0, 78.0)])
    # --- the front wheel's arch goes on behind the wheel, with a wall on its inner side (on the crown, over the arch's whole section: on the fender it hung by an edge)
    arc = lambda r, a0, a1: [(WHEEL[0] + r * np.cos(np.radians(a)), WHEEL[1] + r * np.sin(np.radians(a))) for a in (a0, a1)]
    ring = ev(uni(hull([(x, *p) for x in (34.4, 57.0) for p in arc(22.9, a, a + 6) + arc(26.2, a, a + 6)]) for a in range(42, 66, 6))); wall = yz(32.8, 36.0, [(62.0, 50.0), (68.5, 42.0), (74.0, 37.2), (78.4, 37.2), (78.4, 59.4), (70.0, 59.4), (66.0, 55.0)])
    grow(m, room, 'crown_A', [(ring, 'orange'), (wall, 'orange')])
    # --- the slides were looked at every 4 mm only: where something still grazes a new panel in between, the panel gives way (only there, so the clicks stay)
    side = two(bx(33.0, 43.0, 79.0, 119.0, 54.5, 84.0)) + bx(-37, 37, 107.5, 128.5, 79.0, 84.0); rear = two(bx(32.0, 42.0, 118.0, 137.5, 61.0, 84.0)) + bx(-37, 37, 111.0, 127.0, 79.0, 84.0); arch = bx(32.0, 58.0, 58.0, 86.0, 8.0, 60.0)
    free_i.relieve(m, [(n, f'{o}_{k}', z) for n, o, z in (('chest', 'door', side), ('chest', 'fender', side), ('pack', 'door', rear)) for k in 'AB'] + [('pack', 'chest', rear), ('crown_A', 'door_A', arch), ('crown_A', 'chest', arch), ('rbody_A', 'sole_A', bx(.2, 41.2, 213.0, 222.5, 50.0, 57.0)), ('ax1_A', 'rbody_A', bx(41.2, 47.0, 134.9, 221.5, 17.0, 56.0)), ('ax1_A', 'kneeb_A', bx(41.2, 47.0, 134.9, 160.5, 17.0, 56.0)), ('hipj_A', 'waist', bx(.2, 36.3, 137.0, 150.0, 49.0, 57.6)), ('chest', 'neck', bx(-37, 37, 107.5, 128.5, 79.0, 84.0))], gap=.25, fine=49)
    # the same for the robot's joints, a look every degree: the shoulder block under the cab's corner as the arm goes up, the back skirt over the deck's front edge as the leg goes back
    free_i.relieve(m, [(n, f'bump_{k}', z) for n, z in (('pack', rear), ('chest', side)) for k in 'AB'] + [('hipj_A', 'bskirt_A', bx(.2, 36.3, 137.0, 150.0, 49.0, 57.6))], gap=.3, fine=161)
