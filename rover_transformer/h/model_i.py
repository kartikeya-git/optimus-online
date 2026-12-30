"""Model I: model H from the waist up, on the folding legs of legs_i.py (the approved leg sculpt).
build() makes everything (minutes); build(cache) takes the parts above the legs from a cache written by save_cache()."""
import pickle
import numpy as np
import manifold3d as m3d
import model_h as mh
import kin
import legs_i as I
import hips_i
import arms_i
from model_h import cyl, box, hull, union, M, DARK, GREY, GREY_D, GREY_L, SILVER, HIP, PIN_R, PIN_C, RATCHET_R, GROOVE_C, HIP_CLICKS, HIP_TEETH, PLATE_Y

HX = I.HX
AX = (15.0 + HX, 35.5)                    # thigh twist and abduction axes, moved out to the middle of the new leg
ABD_Y = 165.3
GONE = ('hipj_', 'tcap_', 'thigh_', 'kneeb_', 'kpawl_', 'klock_', 'rbody_', 'pod_', 'guard_', 'rwh1_', 'rwh2_', 'knee_', 'ankle_', 'anklb_', 'tail_', 'toe_', 'heel_', 'cheek_')
ANK = (I.X0, I.TAIL - I.AZ, I.ZS + I.AY)
KNEE = (I.X0, I.TAIL + I.DROP - I.KZ, I.ZS + I.SHIFT)


def hip_yoke():
    """model H's hip yoke with its plate and twist post moved HX out; the knuckle stays on the waist's pin"""
    P = []
    c = (12.0, HIP[0], HIP[1])
    kn = cyl(c, 'x', RATCHET_R, 12.0, 96) - cyl(c, 'x', PIN_R + PIN_C, 14.0, 64)
    kn = kn - mh.grooves_on(c, 'x', GROOVE_C, [180 - t for t in HIP_CLICKS], 13.0, 'yz')
    kn = union([kn] + [mh.sector_x(c, 4.9, 6.08, b - 10.0, b + 10.0, 17.9, 19.4, 9) for b in HIP_TEETH]) - cyl(c, 'x', PIN_R + PIN_C, 30.0, 64)
    P.append((kn, GREY)); P.append((M.sphere(0.55, 16).translate([18.0, HIP[0], HIP[1] + mh.HIP_DET]), GREY_D))
    y0, y1 = PLATE_Y; tx, tz = AX
    plate = union([box(6.0, 18.0, HIP[0], y1, HIP[1] - 3.5, HIP[1] + 3.5),
                   mh.rnd(hull(mh.thigh_ring(y0, 5.4, 24.6 + HX, 23.0, 48.6, 5.0, 5.0) + mh.thigh_ring(y1, 4.2, 25.8 + HX, 21.4, 49.8, 5.4, 5.4)), 0.4)]) - cyl(c, 'x', PIN_R + PIN_C, 14.0, 64)
    P.append((plate, DARK))
    P.append((union([cyl((tx, 147.15, tz), 'y', 3.0, 4.3, 48), cyl((tx, 148.55, tz), 'y', 5.5, 1.6, 64)]), SILVER))
    P.append((union([cyl((tx, 145.95, tz - 8.0), 'y', 0.8, 1.9, 20), box(tx - 0.8, tx + 0.8, y1 - 0.4, y1, tz - 8.8, tz - 7.2)]), GREY_D))
    d = mh.FACE_DET['twist']
    P.append((union([M.sphere(0.55, 16).translate([tx, y1 - 0.15, tz + d]), box(tx - 0.6, tx + 0.6, y1 - 0.5, y1 - 0.1, tz + d - 0.6, tz + d + 0.6)]), GREY_D))
    rest_ = mh.px(mh.BRK_X[0] - 1.1, mh.BRK_X[1] + 1.1, [(139.2, 40.6), (140.1, 38.2), (142.0, 38.2), (142.0, 41.6), (139.2, 41.6)])
    P = [(q - rest_, c) for q, c in P]
    # the front end of the deck on two posts
    cap = [(q, I.COL[c]) for q, c in I.to_shin(I.deck_cap())]
    P += cap + [(union([box(x, x + 4.0, y0 + 0.4, 150.4, 48.0, 54.2) for x in (9.0, 27.0)]) - box(0, 50, y1 + .1, 160, 40, 50.6), DARK)]
    return mh.keep(P)


def carrier():
    P = [(q.translate([HX, 0, 0]), c) for q, c in mh.thigh_carrier()]
    kn = cyl((12.8, HIP[0], HIP[1]), 'x', RATCHET_R + 0.4, 15.0, 96)
    cut = union([mh.rot_about(kn, (AX[0], 0.0, AX[1]), 'y', a) for a in range(-33, 34, 3)])
    P = mh.keep([(q - cut, c) for q, c in P])
    body = union([q for q, _ in P]); body.num_tri()
    cf = I.to_thigh(I.cuff()[0])                 # the hip cuff, one piece with the carrier
    kn2 = union([mh.rot_about(kn, (AX[0], 0.0, AX[1]), 'y', a) for a in range(-33, 34, 11)])
    return P + [(q - body - kn2, I.COL[c]) for q, c in cf], body + (cf.solid - kn2)


def add_legs(m):
    m.side('hpawl_', 'waist', mh.hip_pawl(), 'leg')
    m.side('hipj_', 'waist', hip_yoke(), 'leg')
    P, whole = carrier()
    m.side('tcap_', 'hipj_', P, 'leg')
    for suf, q in (('A', whole), ('B', kin.mx(whole))):
        m.parts['tcap_' + suf].solid = q
    parts, log = I.leg_parts()
    for n, (P, par, role) in parts.items():
        m.side(n, par, [(q, I.COL[c]) for q, c in P], role)
        if P.solid is not None:
            for suf, q in (('A', P.solid), ('B', kin.mx(P.solid))):
                m.parts[n + suf].solid = q
    m.mats = {n: [c for _, c in P] for n, (P, _, _) in parts.items()}
    m.log = log


R, S = kin.rot_move, kin.slide_move


def leg_strokes():
    """replaces model H's strokes from its number 24 (ankles) to 32 (knee guards)"""
    return [
        ('Legs', 'calves and heels: the long deck plates on the back of each leg, two on the shin and two on the heel, fold 180 degrees in on their hinges and lie side by side; their sculpted undersides are the robot\'s calves and heels',
         *[R(n, (I.X0 + I.HXS[s_], 0, I.ZS + I.HY), (0, 1, 0), -180.0 * s_) for n, s_ in (('calf1_', -1), ('calf2_', 1), ('hpl1_', -1), ('hpl2_', 1))]),
        ('Legs', 'wheels: the carriage with both wheels and their mudguard slides 20 mm up its two slots on each leg, off the road and round to the back', S('ax1_', (0, 0, I.BACK))),
        ('Legs', f'claws: each foot\'s claws slide {I.CLAW:.0f} mm forward out of the foot (detents at both ends)', S('toe_', (0, 0, -I.CLAW))),
        ('Legs', 'claws: the two outer claws of each foot swing 16 degrees apart', R('claw1_', (I.X0 - 10.8, 0, I.ZS - 21 + I.CLAW), (0, 1, 0), 16.0), R('claw2_', (I.X0 + 10.8, 0, I.ZS - 21 + I.CLAW), (0, 1, 0), -16.0)),
        ('Legs', f'heels: each heel block, the end of the deck, slides {I.HEEL:.0f} mm back out of the foot', S('heel_', (0, 0, I.HEEL))),
    ]


def strokes(m):
    out = []
    done = False
    for ph, lab, mv in m.strokes:
        names = {a[1] for a in mv}
        if 'rbody_' in names:
            out.append(('Legs', f'thighs: each hollow shin slides {I.DROP:.0f} mm down off its thigh; the knee, with its V bracket, comes out of its top end (detents at both ends)', [S('rbody_', (0, I.DROP, I.SHIFT))]))
        elif 'thigh_' in names:
            out.append((ph, lab, [R('thigh_', (AX[0], ABD_Y, 35.5), (0, 0, 1), -11), R('tail_', ANK, (0, 0, 1), 11)]))
        elif names & set(GONE) - {'hipj_'}:
            if not done:
                out += [(p, l, list(mm)) for p, l, *mm in leg_strokes()]; done = True
        else:
            out.append((ph, lab.replace(' (their lower plates stay in: the thighs show)', '').replace('its green tip', 'its tip'), mv))
    # the side skirts swing out before the broad legs come down between them
    k = [i for i, (_, l, _) in enumerate(out) if l.startswith('side skirts: flare')][0]; flare = out.pop(k)
    k = [i for i, (_, l, _) in enumerate(out) if l.startswith('side skirts: each slides')][0]; out.insert(k + 1, flare)
    m.strokes = arms_i.strokes(out, kin)


KEY_OUT = 3.8                             # the knee's lock key: this far out to unlock
_p = {q[0]: q for q in mh.POSES}
POSES = [q if q[0] not in ('twist', 'abd', 'knee', 'ank_x', 'ank_z') else
         {'twist': q[:3] + ((AX[0], mh.CARRIER_Y0, AX[1]),) + q[4:], 'abd': q[:3] + ((AX[0], ABD_Y, 35.5),) + q[4:], 'knee': q[:3] + ((KNEE[0], KNEE[1], KNEE[2]),) + q[4:],
          'ank_x': q[:3] + ((ANK[0], ANK[1], ANK[2]),) + q[4:], 'ank_z': q[:3] + ((ANK[0], ANK[1], ANK[2]),) + q[4:6] + (0, 22, 11)}[q[0]] for q in mh.POSES]
LOCKS = {'hip': mh.LOCKS['hip'], 'knee': ('klock_', (KEY_OUT, 0.0, 0.0), mh.KNEE_LOCKS)}
PRESETS, STANCE = mh.PRESETS, mh.STANCE


SKIRT_LIFT = ((0, 15, 30, 45), (0, 8, 40, 78))           # the thighs are deeper than model H's: they push the front skirts further up,
SIDE_BY_HIP, SIDE_BY_TWIST = ((0, 15, 30, 45), (0, 1, 4, 10)), ((0, 10, 20, 30), (0, 4, 8, 10))      # and the side skirts out


def pose_moves(values, unlock=()):
    v = dict(values); hp, tw, sk = v.get('hip', (0, 0)), v.get('twist', (0, 0)), v.get('sskirt', (0, 0))
    v['sskirt'] = tuple(max(s, float(np.interp(h, *SIDE_BY_HIP)), float(np.interp(t, *SIDE_BY_TWIST))) for s, h, t in zip(sk, hp, tw))
    old = mh.LOCKS, mh.SKIRT_LIFT; mh.LOCKS, mh.SKIRT_LIFT = LOCKS, SKIRT_LIFT
    try:
        return mh.pose_moves(v, POSES, unlock)
    finally:
        mh.LOCKS, mh.SKIRT_LIFT = old


def save_cache(path):
    m = mh.build()
    D = {n: (p.parent, p.role, [(np.asarray(q.to_mesh64().vert_properties)[:, :3], np.asarray(q.to_mesh64().tri_verts), c) for q, c in p.pieces]) for n, p in m.parts.items()}
    pickle.dump(dict(parts=D, strokes=m.strokes, initial=m.initial, poses=None), open(path, 'wb'))


def from_cache(path):
    D = pickle.load(open(path, 'rb'))
    m = kin.Model('I')
    gone = {g + s for g in GONE + ('hpawl_',) for s in 'AB'}
    for n, (par, role, L) in D['parts'].items():
        if n in gone:
            continue
        P = []
        for v, f, c in L:
            q = M(m3d.Mesh64(np.asarray(v, np.float64), np.asarray(f, np.uint64)))
            if q.is_empty():
                q = M(m3d.Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32)))
            P.append((q, c))
        m.add(n, par, P, role)
    m.strokes = D['strokes']
    return m


def build(cache=None):
    if cache:
        m = from_cache(cache); add_legs(m); hips_i.apply(m); arms_i.apply(m); strokes(m)
        return m
    keep_legs = mh.add_legs
    mh.add_legs = add_legs
    try:
        m = mh.build()
    finally:
        mh.add_legs = keep_legs
    hips_i.apply(m); arms_i.apply(m); strokes(m)
    return m
