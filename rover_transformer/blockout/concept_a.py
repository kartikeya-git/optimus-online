"""Concept A: backpack cab (Relay-style layout on the Rover's proportions).

The legs lie face-up, the upper body turns 180 degrees at the waist, the hollow backpack
cab slides down the back onto the pelvis, the chest flips up like a visor and slides down
the nose to become the grille, and the shoulder pods slide in and down on a diagonal rail
to become the front wheels and fenders. The exhaust stacks ride inside the hollow cab in
robot mode and plug in behind the cab in truck mode.
"""
import numpy as np
from kin import Model, box, cyl, shell, rot_move as R, slide_move as S, place_move as P
from common import legs, chest_pieces, pod, arm, stack_pieces, BLADE_HINGE, frame_map
from palette import *

def build(collapsible=False):
    m = Model('A+: telescoping backpack cab' if collapsible else 'A: backpack cab')
    legs(m)

    # ---------------- upper body (turns at the waist)
    zt = 257 if collapsible else 254
    torso = box(-50, 50, -20, 44, zt, 336) - box(-23, 23, -21, 31, 268, 337) \
        - box(26, 51, -16, 16, 295, 325) - box(-51, -26, -16, 16, 295, 325)
    m.add('torso', 'pelvis', [(torso, RED)])
    m.add('head', 'torso', [(box(-19, 19, -18, 18, 331, 376), BLUE), (box(-8, 8, -19, -18, 352, 362), LAMP)])
    m.add('hood', 'torso', [(box(-42, 42, 44.5, 50.5, 258, 334), RED)])
    m.add('chest_arm', 'torso', [(box(-10, 10, -24, -19, 334, 346), DARK)])
    m.add('chest', 'chest_arm', chest_pieces())
    if not collapsible:
        # hollow backpack cab: open toward the torso, roof faces back, windscreen faces up
        cab = shell((-56, 56, 17, 95, 251, 340), (-53, 53, 16, 92, 254, 337)) - box(-53, 53, 16, 51, 330, 341) \
            - box(-53, 53, 16, 28, 250, 255)
        m.add('cab', 'torso', [(cab, RED),
                               (box(-47, 47, 56, 88, 340, 341.5), GLASS),
                               (box(56, 57.5, 58, 88, 300, 334), GLASS), (box(-57.5, -56, 58, 88, 300, 334), GLASS),
                               (box(-40, 40, 95, 99.5, 326, 338), LAMP)])
    else:
        # two nested shells. Lower: side walls and rear wall, open toward the torso.
        lo = shell((-56, 56, 17, 57, 253, 340), (-53, 53, 16, 58, 256, 341)) - box(-53, 53, 16, 28, 252, 257)
        m.add('cab', 'torso', [(lo, RED)])
        # upper: roof, upper side walls (3 mm wider), windscreen wall and upper rear wall.
        # authored extended (truck), then pushed down over the lower shell by the initial pose.
        up = shell((-59.2, 59.2, 57, 95, 250, 343), (-56.2, 56.2, 56, 92, 253, 340)) - box(-56.2, 56.2, 56, 66, 249, 254)
        m.add('cab_top', 'cab', [(up, RED),
                                 (box(-47, 47, 60, 88, 343, 344.5), GLASS),
                                 (box(59.2, 60.7, 60, 88, 300, 334), GLASS), (box(-60.7, -59.2, 60, 88, 300, 334), GLASS),
                                 (box(-40, 40, 95, 99.5, 326, 338), LAMP)])
    # ---------------- arms: shoulder hub slides into the torso; pod and arm hang from it
    m.side('hub_', 'torso', [(box(50.5, 58, -15, 15, 296, 324), DARK)])
    pod(m, 'hub_', box(84, 90, -14, 34, 284, 330))
    arm(m, 'hub_')
    # removable exhaust stacks, stored inside the hollow cab in robot mode
    if not collapsible:
        m.add('stack_A', 'cab', stack_pieces((0, 72, 300), 'x'), role='stack')
        m.add('stack_B', 'cab', stack_pieces((0, 72, 322), '-x'), role='stack')
    else:   # robot mode: plugged upright on the backpack corners
        m.add('stack_A', 'cab', stack_pieces((70, 50, 350), 'z'), role='stack')
        m.add('stack_B', 'cab', stack_pieces((-70, 50, 350), 'z'), role='stack')

    # ---------------- strokes
    m.initial = [R('thigh_', (22, 0, 205), (0, 1, 0), -8)]          # A-stance
    if collapsible:
        m.initial.append(S('cab_top', (0, -34, 0)))
    m.stroke('Legs', 'close the A-stance (hip abduction hinge)', R('thigh_', (22, 0, 205), (0, 1, 0), 8))
    m.stroke('Arms', 'retract the fists into the forearms', S('fist_', (0, 0, 22)))
    m.stroke('Head', 'lower the head into the torso', S('head', (0, 0, -50)))
    m.stroke('Waist', 'turn the upper body 90', R('torso', (0, 0, 250), (0, 0, 1), 90))
    m.stroke('Waist', 'turn the upper body 90 more', R('torso', (0, 0, 250), (0, 0, 1), 90))
    def stacks_stroke():
        src = [((-50, 72, 300), (1, 0, 0)), ((50, 72, 322), (-1, 0, 0))] if not collapsible else \
              [((70, 50, 300), (0, 0, 1)), ((-70, 50, 300), (0, 0, 1))]
        m.stroke('Stacks', 'move the stacks to the truck sockets behind the cab',
                 P('stack_A', frame_map(*src[0], (64, 20, 241), (0, 1, 0)), ref='cab'),
                 P('stack_B', frame_map(*src[1], (-64, 20, 241), (0, 1, 0)), ref='cab'))
    if collapsible:
        stacks_stroke()
    m.stroke('Hood', 'slide the hood toward the head end', S('hood', (0, 0, 4)))
    if collapsible:
        m.stroke('Cab', 'pull the cab roof shell out (telescoping cab, 34)', S('cab_top', (0, 34, 0)))
    m.stroke('Cab', 'slide the hollow cab down the back over the pelvis', S('cab', (0, 0, -74)))
    m.stroke('Nose', 'flip the chest up like a visor', R('chest_arm', (0, -21, 341), (1, 0, 0), -90))
    m.stroke('Nose', 'slide the chest down the nose', S('chest_arm', (0, 80, 0)))
    m.stroke('Arms', 'extend the shoulders (arms drop 24)', S('bicep_', (0, 0, -24)))
    m.stroke('Arms', 'slide the shoulder hubs into the torso', S('hub_', (-24, 0, 0)))
    m.stroke('Fenders', 'slide the pods down and in on the diagonal rail', S('pod_', (-9, -22, 0)))
    m.stroke('Fenders', 'fold the blades back as fender flares', R('blade_', BLADE_HINGE, (1, 0, 0), -180))
    m.stroke('Rear', 'unfold the deck wings over the rear wheels', R('wing_', (50, -30, 0), (0, 0, 1), 180))
    m.stroke('Rear', 'pull the knee shields out and down', S('knee_', (0, -22, -25)))
    m.stroke('Rear', 'swivel the knee shields 180: 5th wheel up', R('knee_', (26, -54.5, 0), (0, 0, 1), 180))
    m.stroke('Rear', 'push the knee shields back onto the shins', S('knee_', (0, 22, 0)))
    m.stroke('Rear', 'retract the toes into the heels', S('toe_', (0, 41, 0)))
    if not collapsible:
        stacks_stroke()
    # set-down: robot head -> truck front (-Y), shin fronts -> truck top (+Z)
    Sd = np.eye(4); Sd[:3, :3] = [[-1, 0, 0], [0, 0, -1], [0, -1, 0]]; Sd[:3, 3] = [0, 376, 38]
    m.S = Sd
    return m
