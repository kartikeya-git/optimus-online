"""Model I: model H from the waist up, on the folding legs of legs_i.py (the approved leg sculpt).
build() makes everything (about two minutes); build(cache) takes the parts above the legs from a cache written by save_cache()."""
import pickle
import numpy as np
import manifold3d as m3d
import model_h as mh
import kin
import legs_i as I
import hips_i
import arms_i

arms_i.stronger_shoulder(mh)
import chest_i, stops_i, merge_i, head_i, front_i, doors_i, shoulders_i, heels_i, cube_i, compact_i, hands_i, exhaust_i, skirt_i, mech_i, core_i, truck_i, body_i, snap_i, print_i, paint_i
chest_i.setup(mh)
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
    plate = union([box(6.0, 18.0, HIP[0], y1, HIP[1] - 3.5, HIP[1] + 4.2), hull([(x, y, HIP[1] + z) for x in (6.0, 18.0) for y, z in ((141.4, -3.5), (y1 - .5, -8.0), (y1 - .5, 7.5), (141.4, 4.2))]),
                   mh.rnd(hull(mh.thigh_ring(y0, 5.4, 24.6 + HX, 23.0, 48.6, 5.0, 5.0) + mh.thigh_ring(y1, 4.2, 25.8 + HX, 21.4, 49.8, 5.4, 5.4)), 0.4)]) - cyl(c, 'x', PIN_R + PIN_C, 14.0, 64)
    P.append((plate, DARK))
    P.append((union([cyl((tx, 146.4, tz), 'y', TWP, 5.8, 64), cyl((tx, 148.7, tz), 'y', TWH, 2.2, 72)]), SILVER))      # the post the leg turns on: 10 mm thick
    P.append((union([cyl((tx, 145.95, tz - TWS), 'y', 0.8, 1.9, 20), box(tx - 0.8, tx + 0.8, y1 - 0.4, y1, tz - TWS - .8, tz - TWS + .8)]), GREY_D))
    d = mh.FACE_DET['twist']
    P.append((union([M.sphere(0.55, 16).translate([tx, y1 - 0.15, tz + d]), box(tx - 0.6, tx + 0.6, y1 - 0.5, y1 - 0.1, tz + d - 0.6, tz + d + 0.6)]), GREY_D))
    rest_ = mh.px(mh.BRK_X[0] - 1.1, mh.BRK_X[1] + 1.1, [(139.2, 40.6), (140.1, 38.2), (142.0, 38.2), (142.0, 41.6), (139.2, 41.6)])
    P = [(q - rest_, c) for q, c in P]
    # the front end of the deck on two posts
    cap = [(q, I.COL[c]) for q, c in I.to_shin(I.deck_cap())]
    P += cap + [(union([box(x, x + 4.0, y0 + 0.4, 150.4, 48.0, 54.2) for x in (9.0, 27.0)]) - box(0, 50, y1 + .1, 160, 40, 50.6), DARK)]
    return mh.keep(P)


TWP, TWH, TWS = 5.0, 8.0, 10.6            # hip: radius of the twist post, of its head, of the stop's circle


def carrier():
    P = [(q.translate([HX, 0, 0]), c) for q, c in mh.thigh_carrier()]
    # model H's post was 6 mm thick and would have broken: its hole and stop groove are filled, and cut anew for the 10 mm post
    (tx, tz), y0 = AX, mh.CARRIER_Y0; d = mh.FACE_DET['twist']; g = np.radians(np.arange(-30, 31, 3)); P0 = union([q for q, _ in P])
    fill = cyl((tx, y0 + 2.3, tz), 'y', 6.2, 4.6, 64) + (cyl((tx, y0 + .85, tz), 'y', 9.4, 1.7, 64))
    new = cyl((tx, y0 + 1.0, tz), 'y', TWP + .35, 3.0, 64) + cyl((tx, 148.7, tz), 'y', TWH + .4, 2.9, 72) + mh.dimple_ring([(tx + d * np.sin(np.radians(b)), y0, tz + d * np.cos(np.radians(b))) for b in (-30, -15, 0, 15, 30)])
    new = new + union([cyl((tx - TWS * np.sin(a), 146.55, tz - TWS * np.cos(a)), 'y', 1.15, 1.5, 20) for a in g])
    tongue = box(tx - 4.8, tx + 4.8, 151.0, ABD_Y, tz - 5.4, tz + 5.4) + cyl((tx, ABD_Y, tz), 'z', 4.8, 10.8, 48) - cyl((tx, ABD_Y, tz), 'z', I.AP + .35, 20.0, 40)
    P = [(P[0][0] + fill - new, P[0][1])] + [(q - new, c) for q, c in P[1:]]
    P = [((P[0][0] - cyl((tx, ABD_Y, tz), 'z', I.AP + .35, 20.0, 40)) + tongue, P[0][1])] + P[1:]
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
    m.strokes = chest_i.strokes(arms_i.strokes(out, kin))


KEY_OUT = 3.8                             # the knee's lock key: this far out to unlock
_p = {q[0]: q for q in mh.POSES}
POSES = [q if q[0] not in ('twist', 'abd', 'knee', 'ank_x', 'ank_z') else
         {'twist': q[:3] + ((AX[0], mh.CARRIER_Y0, AX[1]),) + q[4:], 'abd': q[:3] + ((AX[0], ABD_Y, 35.5),) + q[4:], 'knee': q[:3] + ((KNEE[0], KNEE[1], KNEE[2]),) + q[4:],
          'ank_x': q[:3] + ((ANK[0], ANK[1], ANK[2]),) + q[4:], 'ank_z': q[:3] + ((ANK[0], ANK[1], ANK[2]),) + q[4:6] + (0, 22, 11)}[q[0]] for q in mh.POSES]
POSES = [q if q[0] != 'head' else q[:3] + ((0.0, 0.0, head_i.FACE + head_i.AX),) + q[4:] for q in POSES]      # the head turns on the middle of its neck
POSES = [q if q[0] != 'arm' else q[:3] + ((q[3][0], q[3][1] + compact_i.D, q[3][2]),) + q[4:] for q in POSES]      # the shoulder stands further back (compact_i)
LOCKS = {'hip': mh.LOCKS['hip'], 'knee': ('klock_', (KEY_OUT, 0.0, 0.0), mh.KNEE_LOCKS)}
STANCE = mh.STANCE
# the poses, picked by balance_i.py so that each one stands: hips at 0 or 45, knees at 0, 30 or 60 (their locks hold there), the rest on clicks
PRESETS = {**mh.PRESETS,
           'Wide stance': dict(abd=(22, 22), ank_z=(22, 22), twist=(15, 15), arm=(45, 45), elbow=(30, 30)),
           'Lunge': dict(hip=(45, -45), knee=(60, 0), ank_x=(15, 0), abd=(0, 0), ank_z=(0, 0), arm=(60, 30), elbow=(0, 30)),
           'Kneel': dict(hip=(45, 0), knee=(60, 60), ank_x=(15, -15), abd=(0, 0), ank_z=(0, 0), arm=(60, 30), elbow=(0, 60)),
           'Deep crouch': dict(hip=(45, 45), knee=(60, 60), ank_x=(15, 15), abd=(22, 22), ank_z=(22, 22), twist=(0, 0), arm=(60, 60), elbow=(30, 30))}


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


def upper_body():
    """model H without its legs: they are only stand-ins here (this model has its own), so the old ones are never built"""
    old = mh.add_legs

    def stand_ins(m):
        for n, par in (('hipj_', 'waist'), ('hpawl_', 'waist'), ('tcap_', 'hipj_'), ('thigh_', 'tcap_'), ('kneeb_', 'thigh_'), ('kpawl_', 'kneeb_'), ('klock_', 'kneeb_'), ('rbody_', 'kneeb_'), ('pod_', 'rbody_'), ('guard_', 'pod_'), ('rwh1_', 'pod_'), ('rwh2_', 'pod_'),
                       ('knee_', 'rbody_'), ('ankle_', 'rbody_'), ('anklb_', 'ankle_'), ('tail_', 'anklb_'), ('toe_', 'tail_'), ('heel_', 'tail_'), ('cheek_', 'tail_')):
            m.side(n, par, [(box(20, 30, 400, 410, 30, 40), DARK)], 'leg')
    mh.add_legs = stand_ins
    try:
        return mh.build()
    finally:
        mh.add_legs = old


def pack(m):
    D = {n: (p.parent, p.role, [(np.asarray(q.to_mesh64().vert_properties)[:, :3], np.asarray(q.to_mesh64().tri_verts), c) for q, c in p.pieces]) for n, p in m.parts.items()}
    return dict(parts=D, strokes=m.strokes, initial=m.initial, poses=None)


def save_cache(path):
    pickle.dump(pack(upper_body()), open(path, 'wb'))


def from_cache(D):
    """D: a file written by save_cache, or what pack() gives"""
    D = D if isinstance(D, dict) else pickle.load(open(D, 'rb'))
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


def flat(m):
    """every shape as a plain mesh: forgets the chain of cuts it was made with, which otherwise fills the memory"""
    import gc
    from manifold3d import Manifold as M, Mesh64
    f = lambda q: M(Mesh64(*(lambda k: (np.asarray(k.vert_properties, np.float64)[:, :3], np.asarray(k.tri_verts, np.uint64)))(q.to_mesh64())))
    for n, p in m.parts.items():
        p.solid = f(p.solid); k = [(f(q), c) for q, c in p.pieces]; key = n if n in m.mats else n[:-1]; ok = [i for i, (q, _) in enumerate(k) if not q.is_empty()]
        p.pieces = [k[i] for i in ok] if m.mats.get(key) is None or len(ok) == len(k) else k
    gc.collect()
    try:
        import ctypes
        ctypes.CDLL('libc.so.6').malloc_trim(0)          # hands the freed memory back (Linux)
    except OSError:
        pass


def build(cache=None):
    m = from_cache(cache or pack(upper_body())); add_legs(m); hips_i.apply(m); arms_i.apply(m); chest_i.apply(m); stops_i.apply(m); strokes(m)
    merge_i.apply(m, kin.run(m)); m.strokes = merge_i.strokes(m.strokes); flat(m); head_i.apply(m); flat(m); front_i.apply(m); flat(m)
    doors_i.apply(m); heels_i.apply(m); cube_i.apply(m); flat(m); compact_i.apply(m); flat(m)
    for stage in (hands_i, exhaust_i, skirt_i, mech_i, core_i, truck_i, body_i):
        if stage is body_i:
            flat(m)          # (its searches are large: without this the build ran out of memory here)
        stage.apply(m)
    flat(m)
    snap_i.apply(m, kin.run(m), pose_moves, {q[0]: q for q in POSES})
    P = kin.run(m); snap_i.free(m, [print_i.lay(m, P, *a[1:])[:2] for a in print_i.PRINTS]); paint_i.apply(m)
    return m
