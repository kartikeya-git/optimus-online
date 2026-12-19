"""Concept A+ v2: the A+ transformation, re-worked so the truck matches the references.

What changed from A+ (M0), and why:

- Hood: a real long hood shell (with a silver centre strip and side skirts) on the torso
  back. In robot mode it sits inside the backpack cab, so the robot does not change. The flat
  hood plate is gone.
- Front fenders: the shoulder pods now sit 26 higher in truck mode and the front wheels drop
  out of them (and 10 outward), so the pads are fenders over the wheels instead of blocks on
  the ground. Each pod carries a fender top, and two flaps stored flat on the shoulder back
  in robot mode: the side flap (wheel arch) and the front flap (headlamp, bumper end). They
  swing out last and cover the shoulder pad's back, crown and claws. The white blades are gone.
- Bumper: a silver bar on the chest's lower edge joins the two bumper ends.
- Fuel tanks and steps: silver tank faces on the forearms, steps on the biceps.
- Cab: sun visor with marker lamps, mirrors, lower blue band.
- Rear deck: the knee shields are now full-length deck plates (blue, with the 5th wheel
  halves flush in them); they swivel 180 so the deck is up. The wings are long tandem fenders,
  out to the truck's full width; the rear wheels slide 8 out on their axles.
- Rear: the toes retract, the heels slide 20 into the shins (shorter rear overhang) and the
  boot soles carry the tail lamps and rear bumper, so the rear face is not a bare sole.
"""
import numpy as np
from kin import Model, box, cyl, shell, rot_move as R, slide_move as S, place_move as P
import kin
from common import chest_pieces, arm, stack_pieces, frame_map
from skins import skin, flap
from palette import *

KNEE_Y = (-39.0, -36.0, -32.5)      # knee shield: white face, blue deck plate (robot mode, in front of the shin)
KNEE_Z = (40.0, 168.0)

def legs(m):
    m.add('pelvis', None, [(box(-36, 36, -26, 26, 207, 249), DARK)])
    m.side('thigh_', 'pelvis', [(box(4, 40, -20, 20, 152, 203), GREY)])
    m.side('greave_', 'thigh_', [(box(1, 50, -28, 24, 56, 148), BLUE),
                                 (box(1, 5, -28, 24, 36, 56), BLUE), (box(47, 50, -28, 24, 36, 56), BLUE),
                                 (box(50, 55, 5, 17, 58, 70), DARK), (box(50, 55, 5, 17, 115, 127), DARK)])
    y0, y1, y2 = KNEE_Y; z0, z1 = KNEE_Z
    m.side('knee_', 'greave_', [(box(2, 50, y0, y1, z0, z1), WHITE)], role='fifth')
    disc = cyl((51, (y1 + y2) / 2, 131), 'y', 30, y2 - y1) ^ box(2, 50, y1, y2, z0, z1)
    m.side('deck_', 'knee_', [(box(2, 50, y1, y2, z0, z1) - disc, BLUE), (disc, DARK),
                              (box(2, 50, y1 - 0.01, y1 + 0.5, z0, z0 + 5), GREY)], role='skin')
    for n, z in (('wheel1_', 121), ('wheel2_', 64)):
        m.side(n, 'greave_', [(cyl((67, 11, z), 'x', 27, 22), TYRE), (cyl((67, 11, z), 'x', 13, 23), SILVER)], role='wheel')
    m.side('wing_', 'greave_', [(box(10, 50, -32, -28.5, 26, 150), BLUE),
                                (box(9.6, 10, -32, -28.5, 60, 140), LAMP)])
    m.side('heel_', 'greave_', [(shell((6, 46, -20, 26, 1, 34), (10, 42, -21, 22, 4, 31)), SILVER)])
    # rear face: tail lamps and bumper moulded into the boot sole (hidden on the ground in robot mode)
    sole = box(6, 46, -20, 26, -1.5, 1)
    lamps = [box(9, 21, -17, -7, -1.6, 1), box(30, 43, -17, -7, -1.6, 1)]
    m.side('sole_', 'heel_', [(sole - lamps[0] - lamps[1], DARK), (lamps[0], LAMP_R), (lamps[1], LAMP_R),
                              (box(6, 46, 14, 26, -1.7, 1), GREY)], role='skin')
    m.side('toe_', 'heel_', [(box(12, 40, -62, -21, 5, 24), RED)])

def pod(m, parent, carrier):
    m.side('pod_', parent, [(carrier, DARK),
                            (box(86, 116, -12, 40, 337, 362), RED),
                            (box(86, 118, 41, 47, 280, 334), RED)])
    m.side('fwheel_', 'pod_', [(cyl((102, 11, 306), 'x', 27, 22), TYRE), (cyl((102, 11, 306), 'x', 13, 23), SILVER)], role='wheel')

def base():
    m = Model('A+ v2: truck re-worked')
    legs(m)
    torso = box(-50, 50, -20, 44, 257, 336) - box(-23, 23, -21, 31, 268, 337) \
        - box(26, 51, -16, 16, 295, 325) - box(-51, -26, -16, 16, 295, 325)
    m.add('torso', 'pelvis', [(torso, RED)])
    m.add('head', 'torso', [(box(-19, 19, -18, 18, 331, 376), BLUE), (box(-8, 8, -19, -18, 352, 362), LAMP)])
    m.add('chest_arm', 'torso', [(box(-10, 10, -24, -19, 334, 346), DARK)])
    m.add('chest', 'chest_arm', chest_pieces())
    lo = shell((-56, 56, 17, 57, 253, 340), (-53, 53, 16, 58, 256, 341)) - box(-53, 53, 16, 28, 252, 257)
    m.add('cab', 'torso', [(lo, RED)])
    up = shell((-59.2, 59.2, 57, 95, 250, 343), (-56.2, 56.2, 56, 92, 253, 340)) - box(-56.2, 56.2, 56, 66, 249, 254)
    m.add('cab_top', 'cab', [(up, RED),
                             (box(-47, -1, 60, 88, 343, 344.5), GLASS), (box(1, 47, 60, 88, 343, 344.5), GLASS),
                             (box(59.2, 60.7, 60, 88, 300, 334), GLASS), (box(-60.7, -59.2, 60, 88, 300, 334), GLASS),
                             (box(-40, 40, 95, 99.5, 326, 338), LAMP)])
    m.side('hub_', 'torso', [(box(50.5, 58, -15, 15, 296, 324), DARK)])
    pod(m, 'hub_', box(84, 90, -14, 34, 284, 330))
    arm(m, 'hub_')
    m.add('stack_A', 'cab', stack_pieces((70, 50, 350), 'z'), role='stack')
    m.add('stack_B', 'cab', stack_pieces((-70, 50, 350), 'z'), role='stack')

    m.initial = [R('thigh_', (22, 0, 205), (0, 1, 0), -8), S('cab_top', (0, -34, 0))]
    m.stroke('Legs', 'close the A-stance (hip abduction hinge)', R('thigh_', (22, 0, 205), (0, 1, 0), 8))
    m.stroke('Arms', 'retract the fists into the forearms', S('fist_', (0, 0, 22)))
    m.stroke('Head', 'lower the head into the torso', S('head', (0, 0, -50)))
    m.stroke('Waist', 'turn the upper body 90', R('torso', (0, 0, 250), (0, 0, 1), 90))
    m.stroke('Waist', 'turn the upper body 90 more', R('torso', (0, 0, 250), (0, 0, 1), 90))
    m.stroke('Stacks', 'move the stacks to the truck sockets behind the cab',
             P('stack_A', frame_map((70, 50, 300), (0, 0, 1), (64, 20, 241), (0, 1, 0)), ref='cab'),
             P('stack_B', frame_map((-70, 50, 300), (0, 0, 1), (-64, 20, 241), (0, 1, 0)), ref='cab'))
    m.stroke('Cab', 'pull the cab roof shell out (telescoping cab, 34)', S('cab_top', (0, 34, 0)))
    m.stroke('Cab', 'slide the hollow cab down the back over the pelvis', S('cab', (0, 0, -74)))
    m.stroke('Nose', 'flip the chest up like a visor', R('chest_arm', (0, -21, 341), (1, 0, 0), -90))
    m.stroke('Nose', 'slide the chest down the nose', S('chest_arm', (0, 80, 0)))
    m.stroke('Arms', 'extend the shoulders (arms drop 24)', S('bicep_', (0, 0, -24)))
    m.stroke('Arms', 'slide the shoulder hubs into the torso', S('hub_', (-24, 0, 0)))
    m.stroke('Fenders', 'slide the pods in and up to fender height', S('pod_', (-9, 4, 0)))
    m.stroke('Fenders', 'drop the front wheels out of the shoulder pads (26 down, 10 out)', S('fwheel_', (10, -26, 0)))
    m.stroke('Rear', 'retract the toes into the heels', S('toe_', (0, 41, 0)))
    m.stroke('Rear', 'slide the heels 20 into the shins', S('heel_', (0, 0, 20)))
    m.stroke('Rear', 'slide the rear wheels 8 out on their axles', S('wheel1_', (8, 0, 0)), S('wheel2_', (8, 0, 0)))
    yc = sum(KNEE_Y[::2]) / 2 - 44
    m.stroke('Deck', 'pull the knee shields out 44', S('knee_', (0, -44, 0)))
    m.stroke('Deck', 'swivel the knee shields 180: deck plates and 5th wheel up', R('knee_', (26, yc, 0), (0, 0, 1), 180))
    m.stroke('Rear', 'unfold the tandem fenders', R('wing_', (50, -30, 0), (0, 0, 1), 180))
    m.stroke('Deck', 'push the knee shields back onto the shins', S('knee_', (0, 44, 0)))
    Sd = np.eye(4); Sd[:3, :3] = [[-1, 0, 0], [0, 0, -1], [0, -1, 0]]; Sd[:3, 3] = [0, 376, 38]
    m.S = Sd
    return m

def build():
    m = base()
    F = kin.run(m)[-1]
    # ---------------- hood (torso back; inside the backpack cab in robot mode)
    # top at 93.5: in robot mode the hood must stay inside the backpack cab (cavity ends there)
    strip = box(-13, 13, 40, 104, 92, 93.5)
    vents = box(30, 42, 60, 90, 92.5, 93.5) + box(-42, -30, 60, 90, 92.5, 93.5)
    skin(m, F, 'hood', 'torso', [
        (box(-49.5, 49.5, 38, 105, 87.5, 93.5) - strip - vents, RED), (strip, SILVER), (vents, DARK),
        (box(46, 49.5, 38, 105, 60, 87.5), RED), (box(-49.5, -46, 38, 105, 60, 87.5), RED),
        (box(-46, 46, 38, 41, 80, 87.5), RED)])
    # ---------------- bumper bar on the chest's lower edge
    skin(m, F, 'bumper', 'chest', [(box(-53, 53, -2, 3, 10, 32), SILVER),
                                   (box(-46, -34, -2.5, -2, 15, 25), LAMP), (box(34, 46, -2.5, -2, 15, 25), LAMP)])
    # ---------------- front fenders: rigid top, then flaps stored flat on the shoulder back
    skin(m, F, 'fender_', 'pod_', [(box(53, 93, 8, 104, 89, 93), RED)])
    flap(m, F, 'ffront_', 'pod_',
         [(box(53, 96, 0.5, 8, 40, 96), RED), (box(53, 96, 0.5, 8, 12, 40), SILVER),
          (box(60, 88, 0, 0.5, 62, 82), LAMP), (box(64, 76, 0, 0.5, 18, 28), LAMP)],
         hinge=(0, 0, 96), axis=(1, 0, 0), deg=270, phase='Fenders', label='swing the fender front flaps over the shoulder crowns: headlamps and bumper ends')
    flap(m, F, 'fside_', 'pod_',
         [(box(93, 96, 8, 104, 62, 93), RED), (box(93, 96, 8, 104, 52, 62), WHITE)],
         hinge=(96, 0, 93), axis=(0, 1, 0), deg=270, phase='Fenders', label='swing the fender side flaps down: wheel arches')
    # ---------------- fuel tanks (forearms) and steps (biceps)
    skin(m, F, 'tank_', 'gauntlet_', [(box(80, 86, 150, 224, 16, 50), CHROME), (box(50, 86, 150, 224, 50, 53), SILVER),
                                      (box(86, 86.6, 160, 214, 38, 43), LAMP)])
    skin(m, F, 'step_', 'bicep_', [(box(70, 86, 124, 148, 14, 40), DARK), (box(70, 86.4, 124, 148, 26, 28), SILVER)])
    # ---------------- cab details
    skin(m, F, 'visor', 'cab_top', [(box(-57, 57, 99, 106, 131, 137), RED)] +
         [(box(x - 3, x + 3, 98.4, 99, 132, 136), LAMP) for x in (-40, -20, 0, 20, 40)])
    skin(m, F, 'band', 'cab', [(box(56, 56.1, 112, 196, 58, 70), BLUE), (box(-56.1, -56, 112, 196, 58, 70), BLUE)])   # paint: the roof shell slides over it
    return m
