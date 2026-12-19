"""Concept C: hybrid of the two reference videos.

The robot lies face down in truck mode, head forward (video 2). Nothing turns at the waist.

- Backpack = cab. The windscreen is on the backpack's top face, behind the head; it faces
  forward once the robot lies down. The A+ telescoping roof shell gives the cab its height,
  and the cab slides down the back so a long hood fits in front of it.
- Chest = grille and hood front. The chest flips 90 at the collar so the grille faces
  forward, then rides a two-stage rail (up, then back) to the front of the hood. The
  fender front faces carry the bumper ends.
- Collar = hood front. A raised collar behind and beside the head (new) is the front half
  of the hood; the torso's back plate is the rear half. The head ducks into the torso.
- Shoulder pads = front fenders, with their own wheels as the front wheels (video 2). The
  pads swing forward 90 on the shoulder hub, a fender nose telescopes out of each crown and
  its front face (headlamp) folds down onto the bumper.
- Legs = chassis, face down and side by side (videos 1 and 2). The shin wheels swing down
  on their slots to become the tandem, the deck wings on the calf backs unfold over them,
  the 5th wheel halves meet across the calves, the toes retract and the boot soles (tail
  lamps) close the rear.
- Arms lie along the frame under the cab: the silver forearms are the fuel tanks.
- Exhaust stacks are removable: upright on the backpack in robot mode, plugged behind the
  cab in truck mode (video 1).
"""
import numpy as np
from kin import Model, box, cyl, shell, mx as mx_, rot_move as R, slide_move as S, place_move as P
import kin
from common import arm, stack_pieces, frame_map
from skins import skin, flap
from palette import *
from sculpt import bev, crown, arch, vents, loft, seams, bolt, xform

# set-down: robot front -> truck down, robot up -> truck forward, robot back -> truck up
SET_DOWN = np.eye(4)
SET_DOWN[:3, :3] = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]
SET_DOWN[:3, 3] = [0, 400, 45]

CHEST_PIVOT = (0, -21, 341)     # collar hinge at the chest's top back edge
POD_SLIDE = (0, -29, 22)        # shoulder pad rail: down (truck) onto the wheel and forward
CORNER_SLIDE = 48
CWALL_HINGE = (55.5, 31, 0)
WING_PIVOT = (50, 30, 0)

def chest_pieces():
    """Rover radiator chest with a hollow bumper bar (the bumper wings live inside it)."""
    bar = bev(-52, 52, -52, -22, 256, 280, k=2, faces=('-y', '+z', '-z')) - box(-53, 53, -51, -23, 257, 279)
    p = [(box(-28, 28, -50, -22, 281, 338), SILVER),
         (box(28, 52, -46, -22, 281, 338), RED), (box(-52, -28, -46, -22, 281, 338), RED),
         (box(31, 49, -48, -46, 314, 334), LAMP), (box(-49, -31, -48, -46, 314, 334), LAMP),
         (bar, SILVER)]
    for x in (-20, -10, 0, 10, 20):
        p.append((box(x - 2, x + 2, -51.5, -50, 286, 334), DARK))
    return p

def deck_pieces():
    """Rebuilt calf back = deck plate (truck: rear deck). Chamfered blue plate, half of a real
    5th-wheel saddle (silver rim, dark plate, kingpin throat and V mouth facing the rear, bolts)
    and a ribbed tread plate. In robot mode it is tiered calf armour."""
    c = (0, 31, 120)
    throat = box(-1, 3, 29, 34, 92, 121) + loft('y', [(29, [(0, 92), (9, 92), (3, 104), (0, 104)]),
                                                      (34, [(0, 92), (9, 92), (3, 104), (0, 104)])])
    half = box(1, 26, 29, 34, 90, 150)
    rim = ((cyl(c, 'y', 24, 2.4) - cyl(c, 'y', 20.5, 4)) ^ half) - throat
    plate = (cyl(c, 'y', 20.5, 1.6) ^ half) - throat
    p = [(bev(1, 50, 26.5, 30, 37, 148, k=1.2, faces=('+y', '+x', '+z', '-z')), BLUE),
         (rim, SILVER), (plate, DARK)]
    p += [(bolt('y', 30, 32.6, 1 + 22 * abs(np.cos(t)), 120 + 22 * np.sin(t), 1.1), CHROME)
          for t in np.radians((60, 120, 180 + 60))]
    p += [(s, GREY if r == 'frame' else SILVER) for s, r in vents('y', 30, 31.2, 3, 22, 42, 86, n=5, along='v')]
    return p

def wing_pieces():
    """Mudguard wing: stored flat on the deck plate, swings out over the tandem. A chamfered blue
    plate with a white down-turned outer lip (an angular arch flare in truck mode, a spine ridge
    on the calf in robot mode) and an amber side marker."""
    lip = loft('z', [(40, [(24.5, 33.5), (28, 33.5), (28, 35), (24.5, 35)]),
                     (49, [(24.5, 33.5), (28, 33.5), (28, 41), (24.5, 41)]),
                     (136, [(24.5, 33.5), (28, 33.5), (28, 41), (24.5, 41)]),
                     (145, [(24.5, 33.5), (28, 33.5), (28, 35), (24.5, 35)])])
    return [(bev(24.5, 50, 30, 33.5, 37, 148, k=1.2, faces=('+y', '+z', '-z')), BLUE), (lip, WHITE),
            (box(24.1, 24.5, 30, 33.5, 55, 130), LAMP)]

def legs(m):
    m.add('pelvis', None, [(box(-36, 36, -26, 26, 207, 249), DARK)])
    m.side('thigh_', 'pelvis', [(box(4, 40, -20, 20, 152, 203), GREY)])
    m.side('greave_', 'thigh_', [(box(1, 50, -28, 24, 56, 148), BLUE),
                                 (box(1, 5, -28, 24, 36, 56), BLUE), (box(47, 50, -28, 24, 36, 56), BLUE)])
    # rebuilt calf back: a flat deck plate (closing panel) with the 5th wheel half
    m.side('deck_', 'greave_', deck_pieces())
    m.side('knee_', 'greave_', [(box(6, 46, -36, -28, 96, 166), WHITE)])
    for n, z in (('wheel1_', 121), ('wheel2_', 64)):
        m.side(n, 'greave_', [(cyl((67, 11, z), 'x', 27, 22), TYRE), (cyl((67, 11, z), 'x', 13, 23), SILVER)], role='wheel')
    # mudguard wing: folded on the deck plate, swings out over the tandem
    m.side('wing_', 'greave_', wing_pieces())
    m.side('heel_', 'greave_', [(bev(6, 46, -20, 26, 1, 34, k=2, faces=('+x', '-x', '+y', '-z', '+z'))
                                 - box(10, 42, -21, 22, 4, 31), SILVER)])
    sole = box(6, 46, -20, 26, -1.5, 1)
    lamps = [box(9, 21, 8, 20, -1.6, 1), box(30, 43, 8, 20, -1.6, 1)]
    m.side('sole_', 'heel_', [(sole - lamps[0] - lamps[1], DARK), (lamps[0], LAMP_R), (lamps[1], LAMP_R),
                              (box(6, 46, -20, -12, -1.7, 1), GREY)])
    m.side('toe_', 'heel_', [(box(12, 40, -62, -21, 5, 24), RED)])

# truck frame -> shoulder pad authoring frame: the pad's final moves are the hub slide (-24 X)
# and the pad rail (POD_SLIDE), both pure translations, then the set-down
T_POD = np.array([[1, 0, 0, 24], [0, 0, 1, -45 - POD_SLIDE[1]], [0, -1, 0, 400 - POD_SLIDE[2]], [0, 0, 0, 1]], float)

def tp(solid):
    """A solid designed in truck coordinates (+X side), authored on the shoulder pad."""
    return xform(solid, T_POD)

def tb(x0, x1, y0, y1, z0, z1):
    return tp(box(x0, x1, y0, y1, z0, z1))

FW = (72, 27)            # front wheel centre in truck (y, z); the fender arch is cut around it

def pod(m, parent):
    """Rebuilt shoulder pad = front fender (video 2), sculpted like Relay Prime's fenders.
    Designed as the fender in truck mode: the pad's back is the fender top (chamfered crown and a
    raised relief tier), its outer face the fender side (wheel arch cut, white arch flare, amber
    marker), its top the fender front, and its own wheel sits in the arch. In robot mode it is a
    sculpted red shoulder shell with the wheel showing at the front and side. The fender front
    telescopes out of the pad and its face (headlamps, bumper corner) folds down."""
    wheel_cut = cyl((0, FW[0], FW[1]), 'x', 31, 400)
    side = bev(91, 94, 33, 99, 40, 64, k=1.2, faces=('+x', '-z', '-y')) - wheel_cut
    m.side('pod_', parent, [
        (bev(58, 82, -8, 8, 297, 323, k=2), DARK),                                   # link
        (tp(bev(58, 94, 33, 99, 64, 68, k=2.5, faces=('+x', '+z', '-y'))), RED),    # fender top (shoulder back)
        (tp(bev(64, 87, 40, 92, 67.9, 68.7, k=0.6, faces=('+z',))), RED),           # relief tier
        (tp(side), RED),                                                             # fender side, arched
        (tp(arch('x', 91, 95.2, FW[0], FW[1], 31, 35, 40, 153)), WHITE),          # arch flare
        (tp(bev(94, 94.7, 35, 44, 56, 61, k=0.3)), LAMP),                           # marker lamp
        (tp(bev(58, 61, 33, 95, 30, 64, k=0.5) - wheel_cut), RED),                  # inner arch wall
        (tp(bev(58, 94, 95, 99, 30, 68, k=1.5, faces=('+y', '+x', '-z', '+z'))), RED)])   # mudguard
    m.side('fwheel_', 'pod_', [(cyl((102, 11, 306), 'x', 27, 22), TYRE), (cyl((102, 11, 306), 'x', 13, 23), SILVER)], role='wheel')
    c = CORNER_SLIDE
    m.side('fcorner_', 'pod_', [
        (tp(bev(61.5, 90.5, -15 + c, 38 + c, 60.5, 63.5, k=1.5, faces=('+x', '+z', '-y'))), RED),
        (tp(bev(87.5, 90.5, -15 + c, 38 + c, 56, 60.5, k=0.8, faces=('+x', '-y', '-z'))), RED),
        (tp(bev(90.5, 90.9, -13 + c, -5 + c, 57, 59.5, k=0.2)), LAMP)])          # turn signal

def fface_pieces():
    """Fender front face, deployed (truck coordinates, +X side): chamfered red face, dark
    headlamp bezel with twin amber lenses, silver bumper corner with a fog-lamp slot."""
    return [(bev(61.5, 87.5, -18, -15, 30, 60.5, k=1.2, faces=('-y', '+x', '+z')), RED),
            (bev(63.5, 85.5, -18.9, -17.5, 39, 56, k=0.6, faces=('-y',)), DARK),
            (bev(65, 74, -19.4, -18.5, 41.5, 53.5, k=0.4, faces=('-y',)), LAMP),
            (bev(75.5, 84, -19.4, -18.5, 41.5, 53.5, k=0.4, faces=('-y',)), LAMP),
            (bev(61.5, 87.5, -20, -15, 18, 30, k=1.8, faces=('-y', '-z', '+x')), SILVER),
            (bev(66, 81, -20.4, -19.5, 21, 25, k=0.3), LAMP)]

def hood_pieces(z0, z1, half, top, edge, front=False):
    """A crowned hood panel (robot +Y = truck up; robot Z = truck length) with a raised blue
    centre stripe and white pinstripes that follow the crown. front: chamfer the nose edge."""
    k = 1.6 if front else 0.8
    body = crown('z', z0, z1, -half, half, 49, edge, top, k=k)
    def band(x0, x1, lift):
        return crown('z', z0 + k, z1 - k, -half, half, 49, edge + lift, top + lift, k=0.01) ^ box(x0, x1, 48, 60, z0, z1)
    return [(body, RED), (band(-7, 7, 0.7), BLUE), (band(8, 10, 0.5), WHITE), (band(-10, -8, 0.5), WHITE)]

def hood_side(sx, solid, depth, louvres=False, band=(24, 38)):
    """Hood side wall: the cab's blue beltline carried forward as a flush inlay (robot Y 24..38
    = truck Z 69..83, the same height as the cab's), an engraved character line above it and,
    near the cab, a louvre pack. Returns [(solid, rgb)]."""
    xs = lambda a, b: tuple(sorted((sx * a, sx * b)))
    face = depth + 0.6 if sx > 0 else -(depth + 0.6)
    b = solid.bounding_box()
    y0, y1 = max(band[0], b[1]), min(band[1], b[4])
    cuts = [xs(depth, 60) + (39.6, 40.4, 200, 400)]
    if louvres:
        cuts += [xs(depth, 60) + (42, 47.5, z, z + 1.4) for z in range(268, 292, 4)]
    out = []
    if y1 > y0:
        rec = box(*xs(depth, 60), y0, y1, b[2] + 1, b[5] - 1)
        out.append((bev(*xs(depth, abs(face)), y0, y1, b[2] + 1, b[5] - 1, k=0.4,
                        faces=(('+x' if sx > 0 else '-x'),)), BLUE))
        solid = solid - rec
    return [(seams(solid, cuts), RED)] + out

def cab_lower_pieces():
    """Backpack lower shell = cab body below the windows: chamfered walls, a raised blue beltline
    with a white pinstripe, grey entry steps."""
    lo = bev(-56, 56, 17, 57, 253, 340, k=1.5, faces=('+x', '-x', '-z')) - box(-53, 53, 16, 58, 256, 341) \
        - box(-53, 53, 16, 28, 252, 257)
    # beltline inlays sit flush (the roof shell telescopes over this wall in robot mode)
    belt = [box(55.2, 57, 24, 38, 262, 334), box(55.2, 57, 39.5, 41.5, 262, 334)]
    belt += [mx_(b) for b in belt]
    for b in belt:
        lo = lo - b
    p = [(lo, RED)]
    for sx in (1, -1):
        xs = lambda a, b: sorted((sx * a, sx * b))
        p += [(bev(*xs(55.2, 56), 24, 38, 262, 334, k=0.5, faces=(('+x' if sx > 0 else '-x'),)), BLUE),
              (bev(*xs(55.2, 55.9), 39.5, 41.5, 262, 334, k=0.3, faces=(('+x' if sx > 0 else '-x'),)), WHITE),
              (bev(*xs(56, 57.6), 17, 21, 290, 320, k=0.5), GREY)]
    return p

def cab_top_pieces():
    """Backpack roof shell = the cab: chamfered shell, windscreen and side windows recessed in
    raised dark frames, engraved door seams, a rear roof fairing and five clearance lamps."""
    up = bev(-59.2, 59.2, 57, 95, 250, 343, k=2.5, faces=('+x', '-x', '+y', '+z', '-z')) \
        - box(-56.2, 56.2, 56, 92, 253, 340) - box(-56.2, 56.2, 56, 66, 249, 254)
    up = seams(up, [(58.6, 60, 58, 93, 296, 296.8), (-60, -58.6, 58, 93, 296, 296.8),
                    (58.6, 60, 58, 93, 337.5, 338.3), (-60, -58.6, 58, 93, 337.5, 338.3),
                    (-60, 60, 94.4, 96, 296, 296.8)])
    up = up - box(-28, 28, 72, 87, 249, 250.6)                                   # rear window recess
    screen = bev(-49, 49, 58, 90, 343, 345, k=0.5, faces=('+z',)) - box(-47, -1, 60, 88, 342, 346) \
        - box(1, 47, 60, 88, 342, 346)
    p = [(up, RED), (screen, DARK),
         (box(-47, -1, 60, 88, 343, 344.2), GLASS), (box(1, 47, 60, 88, 343, 344.2), GLASS)]
    for sx in (1, -1):
        xs = lambda a, b: tuple(sorted((sx * a, sx * b)))
        frame = bev(*xs(59.2, 60.6), 58.5, 89.5, 299, 335, k=0.4) - box(*xs(58, 61), 60.5, 87.5, 301, 333)
        p += [(frame, DARK), (box(*xs(59.2, 59.9), 60.5, 87.5, 301, 333), GLASS)]
    p.append((loft('z', [(284, [(-50, 94), (50, 94), (48, 101), (-48, 101)]),
                         (290, [(-53, 94), (53, 94), (51, 101), (-51, 101)]),
                         (324, [(-55, 94), (55, 94), (55, 95.6), (-55, 95.6)])]), RED))
    p += [(bev(x - 3, x + 3, 94.5, 95.8, 333, 339, k=0.3), LAMP) for x in (-40, -20, 0, 20, 40)]
    p += [(box(-28, 28, 72, 87, 250.3, 250.6), GLASS)]
    # roof relief: two raised tier panels behind the fairing, a hatch, a blue roof stripe
    p += [(bev(*sorted((sx * 10, sx * 52)), 94.5, 95.9, 256, 281, k=0.7, faces=('+y',)), RED) for sx in (1, -1)]
    p += [(bev(-8, 8, 94.5, 96.2, 258, 278, k=0.8, faces=('+y',)), GREY),
          (bev(-5, 5, 94.5, 96.6, 326, 331, k=0.5, faces=('+y',)), BLUE)]
    return p

def base():
    m = Model('C: hybrid (videos 1 + 2)')
    legs(m)
    torso = box(-50, 50, -20, 44, 257, 336) - box(-23, 23, -21, 31, 268, 337) \
        - box(26, 51, -21, 16, 295, 347) - box(-51, -26, -21, 16, 295, 347)   # hub slots, open forward for the pad link
    m.add('torso', 'pelvis', [(torso, RED)])
    m.add('head', 'torso', [(box(-19, 19, -18, 18, 331, 376), BLUE), (box(-8, 8, -19, -18, 352, 362), LAMP)])
    # hood, rear half: the torso back plate (inside the backpack cab in robot mode)
    m.add('hoodplate', 'torso', hood_pieces(262, 338, 52.5, 54.0, 51.6) +
          hood_side(1, bev(51.5, 53, 17, 49, 262, 338, k=0.6, faces=('+x',)), 52.4, louvres=True) +
          hood_side(-1, bev(-53, -51.5, 17, 49, 262, 338, k=0.6, faces=('-x',)), 52.4, louvres=True) +
          [(s, DARK if r == 'frame' else GREY) for x in (1, -1)
           for s, r in vents('y', 52.4, 54.2, *sorted((27 * x, 41 * x)), 272, 296, n=4, along='v')])
    # lower hood side skirts: stored behind the upper skirts, slide down once the shoulder hubs are in
    m.side('skirt_', 'hoodplate', [(bev(50, 51.5, 17, 49, 262, 338, k=0.5, faces=('+x', '-y')), RED)])
    # hood, front half: the collar behind and beside the head
    m.add('collar', 'torso', hood_pieces(345, 390, 55.5, 55.0, 52.4, front=True) +
          hood_side(1, bev(52.5, 55.5, 31, 49, 345, 390, k=0.8, faces=('+x', '+z', '-z')), 54.9) +
          hood_side(-1, bev(-55.5, -52.5, 31, 49, 345, 390, k=0.8, faces=('-x', '+z', '-z')), 54.9) +
          [(s, DARK if r == 'frame' else GREY) for x in (1, -1)
           for s, r in vents('y', 53.2, 55.0, *sorted((29 * x, 43 * x)), 354, 380, n=4, along='v')])
    # front halves of the collar side walls: folded back along the outside in robot mode
    m.side('cwall_', 'collar', hood_side(1, bev(52.5, 55.5, 1, 31, 345, 390, k=0.8, faces=('+x', '+z', '-z', '-y')), 54.9))
    # chest on its rail
    m.add('chest_arm', 'torso', [(box(-10, 10, -26, -22, 330, 338), DARK)])
    m.add('chest', 'chest_arm', chest_pieces())
    # backpack = cab: two telescoping shells (A+)
    m.add('cab', 'torso', cab_lower_pieces())
    m.add('cab_top', 'cab', cab_top_pieces())
    m.side('hub_', 'torso', [(bev(50.5, 58, -15, 15, 296, 324, k=1.5), DARK)])
    pod(m, 'hub_')
    arm(m, 'hub_')
    m.add('stack_A', 'cab', stack_pieces((70, 50, 350), 'z'), role='stack')
    m.add('stack_B', 'cab', stack_pieces((-70, 50, 350), 'z'), role='stack')

    m.initial = [R('thigh_', (22, 0, 205), (0, 1, 0), -8), S('cab_top', (0, -34, 0)),
                 R('cwall_', CWALL_HINGE, (0, 0, 1), 180)]
    m.stroke('Legs', 'close the A-stance; the legs meet side by side', R('thigh_', (22, 0, 205), (0, 1, 0), 8))
    m.stroke('Arms', 'retract the fists into the forearms', S('fist_', (0, 0, 22)))
    m.stroke('Head', 'duck the head into the torso', S('head', (0, 0, -50)))
    m.stroke('Stacks', 'unplug the stacks from the backpack, plug them behind the cab',
             P('stack_A', frame_map((70, 50, 300), (0, 0, 1), (64, 20, 240), (0, 1, 0)), ref='cab'),
             P('stack_B', frame_map((-70, 50, 300), (0, 0, 1), (-64, 20, 240), (0, 1, 0)), ref='cab'))
    m.stroke('Hood', 'swing the collar wall halves forward 180: hood sides', R('cwall_', CWALL_HINGE, (0, 0, 1), -180))
    m.stroke('Cab', 'pull the backpack roof shell out (telescoping cab, 34)', S('cab_top', (0, 34, 0)))
    m.stroke('Cab', 'slide the backpack cab down the back (74)', S('cab', (0, 0, -74)))
    m.stroke('Hood', 'slide the torso back plate up to meet the collar', S('hoodplate', (0, 0, 6)))
    m.stroke('Nose', 'flip the chest forward 90 at the collar hinge', R('chest_arm', CHEST_PIVOT, (1, 0, 0), -90))
    m.stroke('Nose', 'raise the chest on its rail (49)', S('chest_arm', (0, 0, 49)))
    m.stroke('Nose', 'run the chest back over the collar: grille at the front of the hood', S('chest_arm', (0, 79, 0)))
    m.stroke('Arms', 'extend the shoulders (arms drop 24)', S('bicep_', (0, 0, -24)))
    m.stroke('Arms', 'slide the shoulder hubs into the torso (24)', S('hub_', (-24, 0, 0)))
    m.stroke('Fenders', 'run the shoulder pads down their rails onto the front wheels: fenders', S('pod_', POD_SLIDE))
    m.stroke('Hood', 'slide the lower hood skirts down (32)', S('skirt_', (0, -32, 0)))
    m.stroke('Fenders', f'telescope the fender fronts out of the pads ({CORNER_SLIDE})', S('fcorner_', (0, 0, CORNER_SLIDE)))
    m.stroke('Rear', 'swing the shin wheels down in their slots (29)', S('wheel1_', (0, -29, 0)), S('wheel2_', (0, -29, 0)))
    m.stroke('Rear', 'unfold the mudguard wings off the deck plates, over the tandem', R('wing_', WING_PIVOT, (0, 0, 1), -180))
    m.stroke('Rear', 'retract the toes into the heels', S('toe_', (0, 41, 0)))
    m.stroke('Rear', 'slide the heels 20 into the shins', S('heel_', (0, 0, 20)))
    m.S = SET_DOWN
    m.rebuilt = {'shoulder', 'fins'}   # Rover shoulder pads -> fender pads; chest fins trimmed to the hood line
    return m

def build():
    m = base()
    F = kin.run(m)[-1]
    # fender front faces: headlamp, folded flat under the nose top in robot mode
    flap(m, F, 'fface_', 'fcorner_', fface_pieces(),
         hinge=(0, -15, 60.5), axis=(1, 0, 0), deg=-90, phase='Fenders',
         label='fold the fender front faces down onto the bumper: headlamps')
    return m
