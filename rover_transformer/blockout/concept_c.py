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
from kin import Model, box, cyl, shell, rot_move as R, slide_move as S, place_move as P
import kin
from common import arm, stack_pieces, frame_map
from skins import skin, flap
from palette import *

# set-down: robot front -> truck down, robot up -> truck forward, robot back -> truck up
SET_DOWN = np.eye(4)
SET_DOWN[:3, :3] = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]
SET_DOWN[:3, 3] = [0, 400, 45]

CHEST_PIVOT = (0, -21, 341)     # collar hinge at the chest's top back edge
POD_PIVOT = (0, 7.5, 331.5)     # shoulder hub pivot: the pad swings 90 forward
NOSE_SLIDE = 42
CWALL_HINGE = (55.5, 31, 0)
WING_PIVOT = (50, 26.25, 0)

def chest_pieces():
    """Rover radiator chest with a hollow bumper bar (the bumper wings live inside it)."""
    bar = shell((-52, 52, -52, -22, 256, 280), (-53, 53, -51, -23, 257, 279))
    p = [(box(-28, 28, -50, -22, 281, 338), SILVER),
         (box(28, 52, -46, -22, 281, 338), RED), (box(-52, -28, -46, -22, 281, 338), RED),
         (box(31, 49, -48, -46, 314, 334), LAMP), (box(-49, -31, -48, -46, 314, 334), LAMP),
         (bar, SILVER)]
    for x in (-20, -10, 0, 10, 20):
        p.append((box(x - 2, x + 2, -51.5, -50, 286, 334), DARK))
    return p

def legs(m):
    m.add('pelvis', None, [(box(-36, 36, -26, 26, 207, 249), DARK)])
    m.side('thigh_', 'pelvis', [(box(4, 40, -20, 20, 152, 203), GREY)])
    disc = cyl((0, 24.75, 120), 'y', 24, 1.5) ^ box(1, 24, 24, 25.5, 90, 150)
    m.side('greave_', 'thigh_', [(box(1, 50, -28, 24, 56, 148), BLUE),
                                 (box(1, 5, -28, 24, 36, 56), BLUE), (box(47, 50, -28, 24, 36, 56), BLUE),
                                 (disc, DARK)])
    m.side('knee_', 'greave_', [(box(6, 46, -36, -28, 96, 166), WHITE)])
    for n, z in (('wheel1_', 121), ('wheel2_', 64)):
        m.side(n, 'greave_', [(cyl((67, 11, z), 'x', 27, 22), TYRE), (cyl((67, 11, z), 'x', 13, 23), SILVER)], role='wheel')
    m.side('wing_', 'greave_', [(box(24.5, 50, 24.5, 28, 37, 148), BLUE),
                                (box(24.1, 24.5, 24.5, 28, 50, 135), LAMP)])
    m.side('heel_', 'greave_', [(shell((6, 46, -20, 26, 1, 34), (10, 42, -21, 22, 4, 31)), SILVER)])
    sole = box(6, 46, -20, 26, -1.5, 1)
    lamps = [box(9, 21, 8, 20, -1.6, 1), box(30, 43, 8, 20, -1.6, 1)]
    m.side('sole_', 'heel_', [(sole - lamps[0] - lamps[1], DARK), (lamps[0], LAMP_R), (lamps[1], LAMP_R),
                              (box(6, 46, -20, -12, -1.7, 1), GREY)])
    m.side('toe_', 'heel_', [(box(12, 40, -62, -21, 5, 24), RED)])

def pod(m, parent):
    """Shoulder pad: wheel carrier, hollow crown (fender top), back plate (mudguard)."""
    crown = [box(86, 116, -12, 40, 359, 362), box(113, 116, -12, 40, 337, 359)]
    m.side('pod_', parent, [(box(84, 90, -14, 34, 284, 330), DARK),
                            (crown[0], RED), (crown[1], RED),
                            (box(86, 118, 41, 47, 280, 334), RED)])
    m.side('fwheel_', 'pod_', [(cyl((102, 11, 306), 'x', 27, 22), TYRE), (cyl((102, 11, 306), 'x', 13, 23), SILVER)], role='wheel')
    # fender nose: telescopes out of the crown (top plate and outer wall)
    m.side('fnose_', 'pod_', [(box(86.5, 112.5, -12, 36, 355.5, 358.5), RED),
                              (box(109.5, 112.5, -12, 36, 341, 355.5), RED)])
    # second stage, nested in the first
    m.side('fnose2_', 'fnose_', [(box(87, 109, -12, 32, 352, 355), RED),
                                 (box(106, 109, -12, 32, 344, 352), RED)])

def base():
    m = Model('C: hybrid (videos 1 + 2)')
    legs(m)
    torso = box(-50, 50, -20, 44, 257, 336) - box(-23, 23, -21, 31, 268, 337) \
        - box(26, 51, -16, 16, 295, 325) - box(-51, -26, -16, 16, 295, 325)
    m.add('torso', 'pelvis', [(torso, RED)])
    m.add('head', 'torso', [(box(-19, 19, -18, 18, 331, 376), BLUE), (box(-8, 8, -19, -18, 352, 362), LAMP)])
    # hood, rear half: the torso back plate (inside the backpack cab in robot mode)
    strip = box(-12, 12, 54, 55, 262, 338)
    m.add('hoodplate', 'torso', [(box(-52.5, 52.5, 49, 54, 262, 338), RED), (strip, SILVER),
                                 (box(51.5, 53, 17, 49, 262, 338), RED), (box(-53, -51.5, 17, 49, 262, 338), RED)])
    # lower hood side skirts: stored behind the upper skirts, slide down once the shoulder hubs are in
    m.side('skirt_', 'hoodplate', [(box(50, 51.5, 17, 49, 262, 338), RED)])
    # hood, front half: the collar behind and beside the head
    m.add('collar', 'torso', [(box(-55.5, 55.5, 49, 55, 345, 390), RED),
                              (box(52.5, 55.5, 31, 49, 345, 390), RED), (box(-55.5, -52.5, 31, 49, 345, 390), RED),
                              (box(-12, 12, 54.6, 55, 345, 390), SILVER),
                              (box(30, 44, 54.6, 55, 352, 382), DARK), (box(-44, -30, 54.6, 55, 352, 382), DARK)])
    # front halves of the collar side walls: folded back along the outside in robot mode
    m.side('cwall_', 'collar', [(box(52.5, 55.5, 1, 31, 345, 390), RED)])
    # chest on its rail
    m.add('chest_arm', 'torso', [(box(-10, 10, -26, -22, 330, 338), DARK)])
    m.add('chest', 'chest_arm', chest_pieces())
    # backpack = cab: two telescoping shells (A+)
    lo = shell((-56, 56, 17, 57, 253, 340), (-53, 53, 16, 58, 256, 341)) - box(-53, 53, 16, 28, 252, 257)
    m.add('cab', 'torso', [(lo, RED), (box(56, 56.1, 20, 40, 260, 334), BLUE), (box(-56.1, -56, 20, 40, 260, 334), BLUE)])
    up = shell((-59.2, 59.2, 57, 95, 250, 343), (-56.2, 56.2, 56, 92, 253, 340)) - box(-56.2, 56.2, 56, 66, 249, 254)
    m.add('cab_top', 'cab', [(up, RED),
                             (box(-47, -1, 60, 88, 343, 344.5), GLASS), (box(1, 47, 60, 88, 343, 344.5), GLASS),
                             (box(59.2, 60.7, 60, 88, 300, 334), GLASS), (box(-60.7, -59.2, 60, 88, 300, 334), GLASS),
                             (box(-57, 57, 95, 99, 326, 340), RED)] +
          [(box(x - 3, x + 3, 99, 99.6, 330, 336), LAMP) for x in (-40, -20, 0, 20, 40)])
    m.side('hub_', 'torso', [(box(50.5, 58, -15, 15, 296, 324), DARK)])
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
    m.stroke('Hood', 'slide the lower hood skirts down (32)', S('skirt_', (0, -32, 0)))
    m.stroke('Fenders', 'swing the shoulder pads forward 90: fenders over the front wheels',
             R('pod_', POD_PIVOT, (1, 0, 0), -90))
    m.stroke('Fenders', 'telescope the fender noses out of the crowns', S('fnose_', (0, -NOSE_SLIDE, 0)))
    m.stroke('Fenders', 'telescope the second nose stage out (22)', S('fnose2_', (0, -22, 0)))
    m.stroke('Rear', 'swing the shin wheels down in their slots (29)', S('wheel1_', (0, -29, 0)), S('wheel2_', (0, -29, 0)))
    m.stroke('Rear', 'unfold the deck wings over the tandem', R('wing_', WING_PIVOT, (0, 0, 1), -180))
    m.stroke('Rear', 'retract the toes into the heels', S('toe_', (0, 41, 0)))
    m.stroke('Rear', 'slide the heels 20 into the shins', S('heel_', (0, 0, 20)))
    m.S = SET_DOWN
    return m

def build():
    m = base()
    F = kin.run(m)[-1]
    # fender front faces: headlamp, folded flat under the nose top in robot mode
    flap(m, F, 'fface_', 'fnose2_',
         [(box(62, 81.5, -18, -15, 36, 72), RED), (box(62, 81.5, -18, -15, 18, 36), SILVER),
          (box(65, 78, -18.5, -18, 55, 66), LAMP), (box(64, 72, -18.5, -18, 24, 30), LAMP)],
         hinge=(0, -15, 72), axis=(1, 0, 0), deg=-90, phase='Fenders',
         label='fold the fender front faces down onto the bumper: headlamps')
    return m
