"""One closed truck (user, 2027-01-01: "the truck looks so open, make it look like a whole truck and not like attached pieces"). The cab and the rear were two blocks with a gap one could look through, and there were holes behind the roof, in front of the deck, in the deck and behind the front wheels.
Every hole is closed by a panel that grows out of the part next to it. Which part can carry it through the whole fold was searched with points (every opening against every part in every position); free_i.Room trims the exact shape. Nothing moves that did not move before. Runs after truck_i. Side A, in the truck's drawing."""
import numpy as np
import front_i as F
import free_i
from front_i import M, ev, put, names, bx, hull, cyl, uni, C, layers, plain

mir = lambda q: q.mirror([1, 0, 0])
WHEEL = (57.0, 20.7)                        # the front wheel's middle (Y, Z)
yz = lambda x0, x1, pts: hull([(x, y, z) for x in (x0, x1) for y, z in pts])


NEW = {}                                    # what every part got: free_i.clear goes over it at the end


def grow(m, room, n, P, gap=.3, least=4.0):
    """P: pieces (colour 'cut' cuts those before it). What of them has room and hangs on part n joins it, on both sides"""
    J = layers(P); whole = plain(ev(uni(q for q, _ in J))); own = plain(m.parts[n].solid); b = np.array(whole.bounding_box())
    # only what lies next to the panels counts: their convex hulls, half a millimetre larger (anything bigger, and the build needs over 12 GB)
    near = plain(ev(uni(M.hull_points(np.vstack([np.asarray(d.to_mesh().vert_properties)[:, :3] + e * (gap + .3) for e in F.D14])) for q, c in P if c != 'cut' for d in ev(q).decompose())))
    others = ev(uni(p.solid ^ near for k, p in m.parts.items() if k != n)); B = room.block(n, b, gap, near=near); free = ev(whole - F.fat(plain(others).simplify(.06), .24)); free = ev(free - B) if B is not None else free; free = plain(ev(uni(d for d in free.decompose() if d.volume() > least)))
    D = ev(free + own).decompose(); big = plain(max(D, key=lambda d: d.volume())); new = plain(ev(ev(free ^ big) - own)); new = [d for d in new.decompose() if d.volume() > least]; m.log[f'body {n}'] = m.log.get(f'body {n}', []) + [(round(whole.volume()), round(sum(d.volume() for d in new)))]
    if not new:
        return
    new = plain(ev(uni(new))); NEW[n] = NEW.get(n, M()) + new; A = [(plain(ev(q ^ new)), c) for q, c in J]; A = [(q, c) for q, c in A if not q.is_empty() and q.volume() > .05]; put(m, n, add=A); room.S.pop(n, None)          # (the next panel has to see this one)
    if n.endswith('_A'):
        put(m, n[:-1] + 'B', add=[(mir(q), c) for q, c in A]); room.S.pop(n[:-1] + 'B', None)


def apply(m):
    import time; t0 = time.time(); g0 = globals()['grow']; NEW.clear()

    def grow(m_, room_, n, P, **k):
        t = time.time(); g0(m_, room_, n, P, **k); print('   panel on', n, round(time.time() - t, 1), 's', m_.log.get(f'body {n}', [''])[-1], flush=True)

    room = free_i.Room(m, steps=14); two = lambda q: ev(q + mir(q))
    # the shoulder block turns about the arm's axis, 25.7 to 38.7 mm from it, and never comes further in than 36.8: what it needs is cut as one smooth arc (its place seen from the backpack and from the chest)
    swing = lambda y0: (two(ev(bx(36.45, 46, y0 - .3, y0 + 40, 30, 96) - cyl((36, y0, 52.77), (47, y0, 52.77), 25.35, n=120))), 'cut'); SP, SC = swing(117.29), swing(107.49)
    import smooth_i; smooth_i.apply(m, room, grow, two)          # bonnet, door and forearm
    # --- the rear body runs forward to the exhausts: a side wall with a slanted front edge and three louvres, and the bed's sides, in front of the shin's mechanics. All on the mudguard, which goes back with the
    # wheels on the robot and carries no load of the leg (on the shin the front wall doubled the stress beside the knee: 39 MPa)
    P = [(yz(41.35, 43.7, [(155.0, 43.0), (214.0, 43.0), (221.0, 46.0), (221.0, 55.6), (155.0, 55.6)]), 'green')] + [(yz(43.2, 46, [(y, 42), (y + .6, 42), (y + .6, 60), (y, 60)]), 'cut') for y in (173.0, 196.0)] + [(yz(43.2, 46, [(150, 52.4), (225, 52.4), (225, 53.0), (150, 53.0)]), 'cut')] + [(yz(43.3, 44.2, [(y, 47.6), (y + 5, 47.6), (y + 5, 50.0), (y, 50.0)]), 'amber') for y in (162.0, 182.5, 206.0)]
    P += [(yz(41.35, 44.3, [(131.6, 31.2), (131.6, 23.0), (137.0, 15.5), (146.0, 17.5), (140.0, 33.0), (135.3, 33.0)]), 'green')]          # on below the short exhaust, to the end of the step
    slat = lambda y: [(y, 27.5), (y + 2.0, 27.5), (y + 4.4, 47.5), (y + 2.4, 47.5)]
    P += [(yz(41.35, 44.3, [(135.3, 55.6), (135.3, 33.0), (143.0, 17.5), (150.0, 17.5), (156.0, 34.0), (160.0, 43.0), (160.0, 55.6)]), 'green')] + [(yz(43.6, 47, slat(y)), 'cut') for y in (139.0, 142.8, 146.6)] + [(yz(42.9, 43.65, slat(y)), 'silver') for y in (139.0, 142.8, 146.6)] + [(yz(43.8, 47, [(134, 52.4), (161, 52.4), (161, 53.0), (134, 53.0)]), 'cut')]
    grow(m, room, 'ax1_A', P); grow(m, room, 'ax1_A', [(bx(36.5, 41.5, 135.3, 156.0, 53.4, 55.6), 'green')])          # (from above: no slit between the wall and the deck)
    # --- the deck runs forward to the cab
    P = [(bx(.35, 36.1, 137.4, 149.8, 49.5, 57.2), 'green')] + [(bx(x0, x1, 139.0, 148.4, 56.5, 60), 'cut') for x0, x1 in ((6.0, 16.5), (19.0, 32.5))] + [(bx(x0, x1, 139.0, 148.4, 55.9, 56.55), 'black') for x0, x1 in ((6.0, 16.5), (19.0, 32.5))] + [(bx(x0, x1, y, y + 1.1, 56.0, 57.1), 'silver') for x0, x1 in ((6.0, 16.5), (19.0, 32.5)) for y in np.arange(139.8, 148.0, 2.0)]
    grow(m, room, 'hipj_A', P)
    # --- the deck's cross seam and the slit along its middle
    grow(m, room, 'rbody_A', [(bx(.3, 41.0, 213.4, 222.2, 50.5, 56.6), 'green')]); grow(m, room, 'rbody_A', [(bx(.2, 3.4, 148.0, 214.0, 46.0, 55.2), 'green')])
    # --- the cab: its roof runs back to the rear wall, its sides run round the corner
    grow(m, room, 'pack', [(two(bx(7.0, 36.4, 111.5, 126.5, 79.6, 82.8)), 'orange')] + [(two(bx(10, 34, y, y + .6, 82.3, 90)), 'cut') for y in (116.0, 121.0)])
    # --- the cab's side: one plane from the windshield to the rear corner, with one rectangular window in it and nothing drawn on it (user, 2027-01-02: door, window and triangle looked like attached pieces). Its foot
    # leans in to the door, which has to lie 5 mm further in. Round the windows nothing stays open: a lid over the trench between roof and side wall, a filler between the lamp bar's end and the wall
    for s_ in (1, -1):
        over = bx(39.7, 47, 54, 119, 55, 84); put(m, 'chest', cut=over if s_ > 0 else mir(over))
    WIN = [(72.9, 66.0), (84.0, 79.4), (104.6, 79.4), (105.6, 78.4), (105.6, 67.0), (104.6, 66.0)]          # right behind the windshield's pillar, its front edge parallel to it (user, 2027-01-02: it stood too far back, at the exhausts)
    for f in (lambda q: q, mir):          # the old black pane below the new wall
        put(m, 'chest', tint=[(f(bx(36.0, 42.0, 54.0, 84.0, 55.0, 83.0)), 'orange', None)])
    room.S.pop('chest', None); wall = ev(ev(yz(38.0, 39.7, [(55.5, 62.0), (118.2, 62.0), (118.2, 83.0), (80.6, 83.0), (74.5, 80.0)]) + bx(36.4, 39.0, 80.5, 118.2, 60.6, 83.0)) - yz(39.1, 45, WIN)); glass = yz(38.55, 39.15, WIN)
    foot = hull([(x, y, z) for y in (73.8, 118.2) for x, z in ((34.2, 65.0), (34.2, 56.0), (34.9, 56.0), (39.7, 64.2), (39.7, 65.0))]); mirror = hull([(x, y, z) for x in (39.5, 42.2) for y, z in ((76.4, 66.4), (79.0, 65.4), (79.0, 76.6), (76.4, 73.4))])
    grow(m, room, 'chest', [(two(wall), 'orange'), (two(glass), 'black'), (two(foot), 'orange'), (two(mirror), 'silver'), SC], least=.1)
    grow(m, room, 'chest', [(two(bx(7.0, 30.0, 108.0, 128.0, 79.6, 83.2)), 'orange')])
    grow(m, room, 'chest', [(two(hull([(x, y, z) for y in (84.0, 117.0) for x, z in ((29.5, 80.4), (29.5, 82.9), (37.6, 82.9), (37.6, 80.0))])), 'orange'), SC])
    grow(m, room, 'chest', [(two(yz(33.0, 39.6, [(74.6, 74.0), (81.5, 74.0), (87.0, 79.0), (87.0, 82.9), (80.6, 82.9)])), 'orange')])
    # --- the cavity under the windshield's lower corner: the same wall goes on down to the door, its rear edge leaning in as well (on the crown it closed just as well, but hung under the robot's shoulder as a ragged stub)
    grow(m, room, 'chest', [(two(hull([(x, y, z) for x in (33.0, 39.7) for y, z in ((56.0, 54.5), (62.0, 48.0), (69.5, 46.6), (69.5, 62.0), (60.0, 62.0))] + [(x, y, z) for x in (33.0, 35.0) for y, z in ((74.4, 46.0), (74.4, 62.0))])), 'orange')], least=.1)
    # (the shoulder block swings past the rear corner and needs a bite out of it: a wall further in closes the view)
    grow(m, room, 'pack', [(two(yz(31.0, 36.4, [(108.2, 61.8), (132.0, 61.8), (132.0, 82.5), (108.2, 82.5)])), 'orange')])
    c_ = [(41.2, 118.6), (41.2, 133.6), (38.4, 136.6), (33.0, 136.6), (33.0, 133.8), (37.0, 133.8), (38.6, 132.0), (38.6, 118.6)]; side = hull([(x, y, z) for x, y in ((38.6, 118.6), (41.2, 118.6), (41.2, 133.6), (38.6, 133.6)) for z in (61.6, 82.8)]) + hull([(x, y, z) for x, y in ((38.6, 132.0), (41.2, 133.6), (38.4, 136.6), (37.0, 134.0)) for z in (61.6, 82.8)]) + hull([(x, y, z) for x, y in ((38.4, 136.6), (37.0, 133.8), (33.0, 133.8), (33.0, 136.6)) for z in (61.6, 82.8)]) + bx(33.0, 41.0, 126.0, 136.0, 61.6, 64.0) + bx(33.0, 41.0, 126.0, 136.0, 80.4, 82.8)
    grow(m, room, 'pack', [(two(side), 'orange')] + [(two(bx(40.6, 45, 121.0, 131.4, z, z + .7)), 'cut') for z in (66.0, 78.0)] + [SP])
    # --- the front wheel's arch goes on behind the wheel, with a wall on its inner side (on the crown, over the arch's whole section: on the fender it hung by an edge)
    arc = lambda r, a0, a1: [(WHEEL[0] + r * np.cos(np.radians(a)), WHEEL[1] + r * np.sin(np.radians(a))) for a in (a0, a1)]
    ring = ev(uni(hull([(x, *p) for x in (34.4, 57.0) for p in arc(22.9, a, a + 6) + arc(26.2, a, a + 6)]) for a in range(42, 66, 6))); wall = yz(32.8, 36.0, [(62.0, 50.0), (68.5, 42.0), (74.0, 37.2), (78.4, 37.2), (78.4, 59.4), (70.0, 59.4), (66.0, 55.0)])
    grow(m, room, 'crown_A', [(ring, 'orange'), (wall, 'orange')])
    # --- slimmer arms, a V for chest, waist and back, more mechanical legs (user, 2027-01-02, after four pictures)
    import arms2_i, torso2_i, legs2_i
    for k in (arms2_i, torso2_i, legs2_i):
        k.apply(m, room, grow)
    # --- second round (user, 2027-01-02: hips and skirt like the pictures, everything refined, arms and folding may change): longer arms with one more step, then hips, skirt and the details
    import arms3_i, hips2_i, trim2_i
    arms3_i.apply(m); room = free_i.Room(m, steps=14)
    for k in (hips2_i, trim2_i):
        k.apply(m, room, grow)
    for s_ in ('_A', '_B'):
        if 'farm' + s_ in NEW:
            NEW['tank' + s_] = NEW['farm' + s_]          # (what was added to the forearm went over to its sliding half)
    # --- the search above looks at a slide every 4 mm only. So every new panel is gone over once more, against every part, in the steps of the final check
    free_i.clear(m, {n: F.fat(plain(ev(q)), .06) for n, q in NEW.items()})
    smooth_i.melt(m, list(NEW) + [n[:-1] + 'B' for n in NEW if n.endswith('_A')])
