"""What keeps the parts of model I on: hinge pins that a later clearance cut had taken away (the nose, the fold of the hood), and hard end stops for the slides that only had a click.
A stop is a peg on one part that runs in a closed groove of the other; the groove is as long as the travel."""
import numpy as np
from chest_i import C
from legs_i import M, hull
import arms_i as AR
import leg_exact as L
from leg_exact import uni

CLEAR = .3
# holder (has the peg), runner (has the groove), a point on the runner's face, that face's normal, the runner's travel seen from the holder, radius and depth of the peg, gap between the two
STOPS = [('kneeb', 'rbody', (35.5, 217.5, 29.8), (-1, 0, 0), (0, 52.0, 4.8), 1.0, 1.2, .3), ('kneeb', 'rbody', (7.3, 210.9, 42.1), (1, 0, 0), (0, 52.0, 4.8), 1.0, 1.2, .3),        # the shin on the knee
         ('toe', 'tail', (36.3, 245.4, 42.9), (-1, 0, 0), (0, 0, 29.0), 1.0, 1.2, .4), ('toe', 'tail', (6.5, 243.2, 43.6), (1, 0, 0), (0, 0, 29.0), 1.0, 1.2, .4),                       # the claws in the foot
         ('tail', 'heel', (4.6, 253.6, 41.9), (0, -1, 0), (0, 0, 15.0), .9, 1.0, .3), ('tail', 'heel', (38.3, 253.6, 42.6), (0, -1, 0), (0, 0, 15.0), .9, 1.0, .3),                     # the heel in the foot
         ('ax1', 'rbody', (37.8, 215.8, 18.9), (1, 0, 0), (0, 0, -20.0), 1.0, 1.2, .4), ('ax1', 'rbody', (37.8, 172.2, 19.1), (1, 0, 0), (0, 0, -20.0), 1.0, 1.2, .4)]                  # the wheels' carriage on the shin


def rod(a, b, r, n=36):
    a, b = np.array(a, float), np.array(b, float); d = b - a; L = np.linalg.norm(d); d /= L; u = np.cross(d, (0, 0, 1) if abs(d[2]) < .9 else (1, 0, 0)); u /= np.linalg.norm(u); v = np.cross(d, u)
    return hull([p + r * (np.cos(t) * u + np.sin(t) * v) for p in (a, b) for t in np.linspace(0, 2 * np.pi, n + 1)[:-1]])


def change(m, name, add=None, cut=None, colour='steel'):
    """for both sides, or for one part in the middle"""
    for suf in (('_A', '_B') if name + '_A' in m.parts else ('',)):
        f = (lambda q: q.mirror([1, 0, 0])) if suf == '_B' else (lambda q: q); p = m.parts[name + suf]; S = p.solid; P = list(p.pieces); key = name + suf if name + suf in m.mats else name + '_'
        mats = m.mats.get(key)
        if suf == '_A':
            both = mats                                      # (one list serves both sides)
        elif suf == '_B' and key == name + '_':
            mats = both
        if cut is not None:
            S = S - f(cut); n = [q - f(cut) for q, _ in P]; keep = [i for i, q in enumerate(n) if not q.is_empty()]; P = [(n[i], P[i][1]) for i in keep]; mats = [mats[i] for i in keep] if mats else mats
        if add is not None:
            P.append((f(add) - S, C[colour])); S = S + f(add); mats = mats + [colour] if mats else mats
        S.num_tri(); D = S.decompose(); big = max(D, key=lambda d: d.volume()); lost = [round(d.volume(), 1) for d in D if d is not big and d.volume() > .001]
        if lost:
            m.log[f'{name}{suf} stops'] = lost
        p.solid, p.pieces = big, P
        if mats is not None:
            m.mats[key] = mats


MAGNETS = (('rbody', (166.0, 49.4)), ('tail', (234.4, 44.9)))          # 6 x 2 mm discs in the legs' inner faces (Y, Z): they pull the two legs together in the truck
MAG_R, MAG_D = 3.1, 2.2


def waist_lock(m):
    """The front half (torso, arms) and the rear half (waist, legs) are printed apart and go together with one push: the torso's foot slides down its bore in the waist until a finger springs over its flange.
    The finger is part of the bore's back wall, cut free on three sides; a thin tool through the slot beside it lets the torso go again."""
    import model_h as mh
    y = mh.POST_Y; bore = 4.95
    open_ = M.cylinder(24, bore, bore, 72).translate([0, y, 42.0])                                                  # the bore is open to the top: nothing but the finger holds the flange
    gap = AR.bx(-3.6, 3.6, 121.0, 122.5, 26.0, 60) + AR.bx(-3.6, -3.0, y + 3.0, 122.5, 26.0, 60) + AR.bx(3.0, 3.6, y + 3.0, 122.5, 26.0, 60)      # the slots round the finger, which is 6 wide, 2 thick, 25 long
    head = hull([(x, q, z) for x in (-2.7, 2.7) for q, z in ((119.6, 45.0), (y + 3.9, 45.0), (y + 3.9, 45.9), (y + 5.1, 48.6), (119.6, 51.0), (121.0, 51.0), (121.0, 45.0))])
    finger = AR.bx(-3.0, 3.0, y + bore + .05, 121.0, 25.0, 51.0) + head
    change(m, 'waist', cut=(open_ + gap) - finger); change(m, 'waist', add=finger - m.parts['waist'].solid, colour='steel')


def exhaust_hinge(m):
    """each exhaust is one piece now and hangs on one hinge: its eye and pin are 12 mm tall and the pin is 5 mm thick (4.4 and 3.6 on model H). A hole down the pin takes an M3 x 16 screw, if you want a steel core"""
    import model_h as mh
    x, y = mh.SARM; z = 83.0; col = lambda r, a, b: M.cylinder(b - a, r, r, 48).translate([x, y, a]); cone = lambda r0, r1, a, b: M.cylinder(b - a, r0, r1, 48).translate([x, y, a])
    two = lambda q: q + q.mirror([1, 0, 0])
    change(m, 'pack', cut=two(AR.bx(x - 4.6, x + 4.6, y - 4.6, y + 4.6, z, 100))); change(m, 'pack', add=two(col(2.5, z - 2, 95.4) + cone(2.5, 3.2, 95.3, 96.0) + col(3.2, 96.0, 97.0)), colour='steel'); change(m, 'pack', cut=two(col(1.3, z - 2.5, 98)))
    hole = col(2.8, z - 1, 95.05) + cone(2.8, 3.9, 95.0, 96.1); sx, sy = mh.STK_X, mh.STK_Y
    eye = col(4.1, z + .3, 95.0) + hull([(x + a, y + b, c) for a, b in ((0, 3.6), (0, -3.6)) for c in (z + .3, 95.0)] + [(sx - 5.0, sy + b, c) for b in (-4.2, 4.2) for c in (z + .3, 95.0)])
    change(m, 'sarm', cut=hole + AR.bx(x - 4.6, x + 4.6, y - 4.6, y + 4.6, 95.0, 100) + AR.bx(x - 4.6, sx - 4.6, y - 9, y + 6, 80, z + .3)); near = m.parts['stack_A'].solid + m.parts['sleeve_A'].solid.translate([0, 0, mh.SLV_UP]); near = near ^ AR.bx(26, 42, 100, 150, 40, 130); near.num_tri(); path = uni(near.translate((np.array(d) * .3 + [0, 0, k]).tolist()) for k in np.arange(0, mh.PIPE_UP + .1, 1.5) for d in L.SPH[::4]); path.num_tri(); eye = eye - path          # (the exhaust slides past the eye)
    change(m, 'sarm', add=eye - hole - AR.bx(x - 6, x + 6, y + 3.65, y + 9, 80, 100), colour='dark')          # (flat behind: the bumper halves pass there)


def torso_foot(m):
    """a fillet in the corner where the torso's foot turns"""
    r = 1.7; k = hull([(x, y, z) for x in (-2.3, 2.3) for y, z in ((105.0, 32.5), (105.9, 33.6 + r), (106.1 + r, 33.6), (106.1 + r, 32.5))]); change(m, 'chassis', add=k)


def magnets(m):
    for n, (y, z) in MAGNETS:
        change(m, n, add=rod((.45, y, z), (3.6, y, z), MAG_R + .8), colour='dark'); change(m, n, cut=rod((-1, y, z), (.45 + MAG_D, y, z), MAG_R))


def apply(m):
    import model_h as mh
    for holder, runner, p, n, v, r, d, g in STOPS:
        p, n, v = (np.array(q, float) for q in (p, n, v)); a, b = p + n * .5, p - n * (d + CLEAR); u = v / np.linalg.norm(v)
        G = hull(np.vstack([np.asarray(rod(a - v * s, b - v * s, r + CLEAR).to_mesh().vert_properties)[:, :3] for s in (0, 1)]))
        change(m, runner, cut=G); change(m, holder, add=rod(p + n * (g + 1.6), p - n * d, r))
    change(m, 'chest', add=rod((-6.6, *mh.NOSE), (6.6, *mh.NOSE), 1.45), colour='silver')                                          # the nose's hinge
    pin = rod((3.6, *mh.FOLD), (8.4, *mh.FOLD), .75); change(m, 'hood', add=pin + pin.mirror([1, 0, 0]), colour='silver')          # the fold of the hood
    waist_lock(m); magnets(m); torso_foot(m); exhaust_hinge(m)
