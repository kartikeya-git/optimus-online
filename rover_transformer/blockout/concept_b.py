"""Concept B: chest cab. The robot's torso is the cab and stays upright.

The chest (radiator) slides forward and down on telescoping rails to become the grille,
pulling three nested hood shells out of the hollow cab. The shoulder pods swing down and
forward on parallelogram links (they stay upright) to the front axle. The arms fold behind
the cab as sleeper pods. The pelvis slides up and back into the hollow cab, and the legs
swing back 90 degrees to form the rear deck; the shin wheels slide forward in slots so
they reach the ground. The stacks stay plugged into the back in both modes.
"""
import numpy as np
from kin import Model, box, cyl, rot_move as R, slide_move as S
from common import legs, chest_pieces, pod, arm, stack_pieces, BLADE_HINGE
from palette import *

# parallelogram link for the pods: pivot P on the torso side, pod attached at Q (wheel centre)
P_LINK = np.array([0, -23.5, 268.5])
Q_LINK = np.array([0, 11.0, 306.0])

def link_solid(x0, x1):
    d = Q_LINK - P_LINK; L = np.linalg.norm(d[1:]); ang = np.degrees(np.arctan2(d[2], d[1]))
    b = box(x0, x1, -4, L + 4, -4, 4).rotate([ang, 0, 0])
    return b.translate([0, P_LINK[1], P_LINK[2]])

def build():
    m = Model('B: chest cab')

    # ---------------- torso = cab: open-bottom shell that houses the head, the hood shells and the pelvis
    torso = box(-50, 50, -21, 44, 254, 336) - box(-46, 46, -17, 40, 250, 334) \
        - box(-45, 45, -22, -16, 258, 334) - box(-20, 20, -19, 39, 330, 337) \
        - box(-40, 40, 39, 45, 250, 290) \
        - box(42, 51, 32, 45, 288, 328) - box(-51, -42, 32, 45, 288, 328) \
        - box(30, 51, -16, 16, 295, 325) - box(-51, -30, -16, 16, 295, 325) \
        - box(24, 51, -22, -18, 260, 278) - box(-51, -24, -22, -18, 260, 278)
    m.add('torso', None, [(torso, RED), (box(-40, 40, -21, -19, 336, 340), LAMP)])
    legs(m, pelvis_parent='torso', fifth_on_back=True, pelvis_y=(-22, 2))
    m.add('head', 'torso', [(box(-19, 19, -18, 18, 337, 376), BLUE), (box(-8, 8, -19, -18, 352, 362), LAMP)])
    m.add('chest', 'torso', chest_pieces())
    # nested hood shells (inverted U): S1 rides on the chest, S2 and S3 follow at 2/3 and 1/3 travel
    def hood_shell(w, top):
        return box(-w, w, -21, 5, top, top + 4) + box(w - 4, w, -21, 5, 310, top) + box(-w, -w + 4, -21, 5, 310, top)
    m.add('hood1', 'chest', [(hood_shell(36, 321), RED)])
    m.add('hood2', 'torso', [(hood_shell(40.2, 325.2), RED)])
    m.add('hood3', 'torso', [(hood_shell(44.4, 329.4), RED)])

    # ---------------- shoulders: hub on the torso side carries the arm; the pod rides parallel links
    m.side('hub_', 'torso', [(box(50.5, 58, -15, 15, 296, 324), DARK)])
    m.side('link_', 'torso', [(link_solid(58.5, 61.5), DARK)])
    pod(m, 'link_', box(62, 90, -14, 34, 284, 330))
    arm(m, 'hub_')
    # stacks plug into the back of the torso and stay there in both modes
    m.side('stack_', 'torso', stack_pieces((30, 54, 330), 'z', length=80), role='stack')

    # ---------------- strokes
    m.initial = [R('thigh_', (22, 0, 205), (0, 1, 0), -8)]
    m.stroke('Legs', 'close the A-stance (hip abduction hinge)', R('thigh_', (22, 0, 205), (0, 1, 0), 8))
    m.stroke('Arms', 'retract the fists into the forearms', S('fist_', (0, 0, 22)))
    m.stroke('Nose', 'slide the chest out on the rails; the hood shells telescope out with it',
             S('chest', (0, -72, -36)), S('hood2', (0, -48, -36)), S('hood3', (0, -24, -36)))
    m.stroke('Head', 'lower the head into the cab', S('head', (0, 20, -50)))
    m.stroke('Fenders', 'swing the pods forward and up on the parallel links (they stay upright)',
             R('link_', P_LINK, (1, 0, 0), 90), R('pod_', Q_LINK, (1, 0, 0), -90))
    m.stroke('Arms', 'swing the arms back 90', R('bicep_', (0, 0, 310), (1, 0, 0), 90))
    m.stroke('Fenders', 'swing the pods on down to the front axle',
             R('link_', P_LINK, (1, 0, 0), 90), R('pod_', Q_LINK, (1, 0, 0), -90))
    m.stroke('Fenders', 'fold the blades back', R('blade_', BLADE_HINGE, (1, 0, 0), -180))
    m.stroke('Fenders', 'slide the links and pods in along the pivot pin to the front track', S('link_', (-33, 0, 0)))
    m.stroke('Arms', 'fold the forearms up under the biceps (elbow 180)', R('gauntlet_', (0, -24, 236), (1, 0, 0), -180))
    m.stroke('Arms', 'slide the shoulder hubs into the cab', S('hub_', (-20, 0, 0)))
    m.stroke('Waist', 'slide the pelvis up and back into the cab', S('pelvis', (0, 44, 37)))
    m.stroke('Legs', 'swing the legs back 90', R('thigh_', (22, 0, 205), (1, 0, 0), 90))
    m.stroke('Legs', 'slide the shin wheels forward in their slots', S('wheel1_', (0, -22, 0)), S('wheel2_', (0, -22, 0)))
    m.stroke('Rear', 'unfold the deck wings over the rear wheels', R('wing_', (50, 26, 0), (0, 0, 1), -180))
    m.stroke('Rear', 'retract the toes into the heels', S('toe_', (0, 41, 0)))

    Sd = np.eye(4); Sd[:3, 3] = [0, 128, -204]
    m.S = Sd
    return m
