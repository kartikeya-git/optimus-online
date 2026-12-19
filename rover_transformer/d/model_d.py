"""Concept D: the real Rover Mk II (x1.6, every part as printed, original stance and paint) lies
down head-first and becomes a long-nose truck (video 2). Parts are the watertight STL meshes.
Robot mode IS the Rover: nothing is scaled, replaced or recoloured. New parts are added on top of
that, stowed behind the robot, and are built to the Rover's own design language."""
import numpy as np, manifold3d as m3d
from kin import Model, box, cyl, rot_move as R, slide_move as S, place_move as P, about, move
import kin
from rsolid import solid
from palette import *

K = 1.6
HIP = np.array([12, 0, 139]) * K
SPLAY = float(np.degrees(np.arctan2(33, 116)))            # 15.9: Rover hip-to-ankle splay
CHEST_Y = -21.0                                            # chest radiator = 01_Cab in front of this
ZOFF = 52.0                                                # set-down height: robot y -> truck z
SET_DOWN = np.eye(4); SET_DOWN[:3, :3] = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]; SET_DOWN[:3, 3] = [0, 400, ZOFF]
GREY_ = (0.5, 0.5, 0.52)

PIVOT_CHEST = (0, CHEST_Y, 345)     # chest hinge: top-belly edge of the torso
WHEEL_SLIDE = 36.0                  # wheels drop onto the ground: robot -y
POD_DROP = 36.0

def sweep_cut(part, d, step=2, axis=2):
    """The region a part sweeps when it slides by d along +axis (union of copies): used to cut a
    pocket so the part can retract into its neighbour."""
    out = None
    for t in np.arange(0, abs(d) + 1e-9, step):
        v = [0, 0, 0]; v[axis] = float(np.sign(d) * t)
        c = part.translate(v); out = c if out is None else out + c
    return out

LEG_CLOSE = 8.0          # the stance closes from 15.9 to 7.9 deg: the tandem axles come level (8.5 deg up)
LEG_OUT = 5.0
ANKLE = np.array([72, 0, 36.8])
LEG_AXIS = (-np.sin(np.radians(SPLAY)), 0, np.cos(np.radians(SPLAY)))     # along the shin, A side
WHEEL_OUT = 12.0

def build():
    m = Model('D: the real Rover lies down')
    cab = solid('01_Cab')
    front = box(-80, 80, -80, CHEST_Y, 200, 420)
    chest = cab ^ front
    torso = cab - front
    head = solid('02_Helmet')
    pocket = sweep_cut(head, -50)
    torso = torso - pocket
    chest = chest - pocket
    m.add('pelvis', None, [(solid('03_Pelvis'), GREY_)])
    m.add('torso', 'pelvis', [(torso, GREY_)])
    m.add('chest', 'torso', [(chest, GREY_)])
    m.add('head', 'torso', [(head, GREY_)])
    for s in 'AB':
        gaunt = solid('05_Gauntlet_' + s)
        fist = solid('06_Fist_' + s)
        gaunt = gaunt - sweep_cut(fist, 24)
        m.add('upperarm_' + s, 'torso', [(solid('04_UpperArm_' + s), GREY_)])
        m.add('swheel_' + s, 'upperarm_' + s, [(solid('10_ShoulderWheel_' + s), GREY_)], role='wheel')
        m.add('gaunt_' + s, 'upperarm_' + s, [(gaunt, GREY_)])
        m.add('fist_' + s, 'gaunt_' + s, [(fist, GREY_)])
        m.add('thigh_' + s, 'pelvis', [(solid('07_Thigh_' + s), GREY_)])
        m.add('greave_' + s, 'thigh_' + s, [(solid('08_Greave_' + s), GREY_)])
        m.add('boot_' + s, 'greave_' + s, [(solid('09_Boot_' + s), GREY_)])
        m.add('wheel1_' + s, 'greave_' + s, [(solid('11_UpperWheel_' + s), GREY_)], role='wheel')
        m.add('wheel2_' + s, 'greave_' + s, [(solid('12_LowerWheel_' + s), GREY_)], role='wheel')

    m.stroke('Legs', 'close the stance to 8 degrees: the tandem axles come level',
             R('thigh_', tuple(HIP), (0, 1, 0), SPLAY - LEG_CLOSE), S('thigh_', (LEG_OUT, 0, 0)))
    m.stroke('Arms', 'retract the fists into the forearms', S('fist_', (0, 0, 24)))
    m.stroke('Head', 'sink the head into the torso', S('head', (0, 0, -50)))
    m.stroke('Nose', 'flip the chest forward 90 at the torso top', R('chest', PIVOT_CHEST, (1, 0, 0), -90))
    m.stroke('Nose', 'slide the chest over the torso top: grille at the nose', S('chest', (0, 70, 0)))
    m.stroke('Fenders', 'drop the shoulders onto the front wheels', S('upperarm_', (0, -POD_DROP, 0)))
    m.stroke('Rear', 'draw the shin wheels out on their axles', S('wheel1_', (WHEEL_OUT, 0, 0)), S('wheel2_', (WHEEL_OUT, 0, 0)))
    m.stroke('Rear', 'drop the shin wheels', S('wheel1_', (0, -35.5, 0)), S('wheel2_', (0, -43, 0)))
    m.stroke('Rear', 'pull the boots out of the ankle forks', S('boot_', (0, 0, -7)))
    m.stroke('Rear', 'turn the boots out across the rear: steps', R('boot_', tuple(ANKLE - [0, 0, 7]), LEG_AXIS, 90))
    m.S = SET_DOWN
    return m
