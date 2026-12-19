"""Concept E (truck first): the real Rover Mk II (x1.6, every part as printed) lies down head-first
and becomes a long-nose truck. Pods stay put and become the fender housings; their wheels swivel
level and drop onto the road. The arms trail back as side tanks, the legs are the tandem chassis,
the torso back is the hood, the chest radiator flips to the nose. New parts: a sculpted cab that
rides down the back, and two removable stacks."""
import numpy as np
from kin import Model, box, cyl, rot_move as R, slide_move as S, place_move as P, about, move
import kin
from rsolid import solid
from sculpt import xform
import cab as C
from model_d import (K, HIP, SPLAY, CHEST_Y, ZOFF, SET_DOWN, GREY_, PIVOT_CHEST, sweep_cut, LEG_CLOSE, LEG_OUT,
                      ANKLE, LEG_AXIS, WHEEL_OUT)

SWHEEL_C = (111.9, 11.2, 308.3)      # shoulder wheel centre (robot frame, A side)
SW_OUT, SW_DROP, SW_TOE = 22.0, 36.0, 14.0
BOOT_PULL = 24.0

def build():
    m = Model('E: truck first')
    cabm = solid('01_Cab')
    front = box(-80, 80, -80, CHEST_Y, 200, 420)
    chest = cabm ^ front
    torso = cabm - front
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
    # ---- new parts, authored in the truck frame and carried to the stowed robot frame
    C0 = C.to_robot(True)
    m.add('cab', 'torso', [(xform(s_, C0), rgb) for s_, rgb in C.cab()])
    Tup = C0 @ kin.move([0, 0, C.SKIRT_DROP])
    for s_, sg in (('A', 1), ('B', -1)):
        pcs = [(xform(sol, Tup), rgb) if sg > 0 else (xform(sol.mirror([1, 0, 0]), Tup), rgb) for sol, rgb in C.skirt()]
        m.add('skirt_' + s_, 'cab', pcs)
    for s_, sg in (('A', 1), ('B', -1)):
        T0 = C0 @ C.stack_T(False, sg)
        m.add('stack_' + s_, 'cab', [(xform(sol, T0), rgb) for sol, rgb in C.stack_local()])
    # ---- strokes
    m.stroke('Legs', 'close the stance to 8 degrees: the tandem axles come level',
             R('thigh_', tuple(HIP), (0, 1, 0), SPLAY - LEG_CLOSE), S('thigh_', (LEG_OUT, 0, 0)))
    m.stroke('Arms', 'retract the fists into the forearms', S('fist_', (0, 0, 24)))
    m.stroke('Head', 'sink the head into the torso', S('head', (0, 0, -50)))
    m.stroke('Nose', 'flip the chest forward 90 at the torso top', R('chest', PIVOT_CHEST, (1, 0, 0), -90))
    m.stroke('Nose', 'slide the chest over the torso top: grille at the nose', S('chest', (0, 70, 0)))
    m.stroke('Front', 'draw the shoulder wheels out', S('swheel_', (SW_OUT, 0, 0)))
    m.stroke('Front', 'swivel the shoulder wheels level (kingpin)', R('swheel_', (SWHEEL_C[0] + SW_OUT, SWHEEL_C[1], SWHEEL_C[2]), (0, 1, 0), SW_TOE))
    m.stroke('Front', 'drop the shoulder wheels onto the road', S('swheel_', (0, -SW_DROP, 0)))
    m.stroke('Rear', 'draw the shin wheels out on their axles', S('wheel1_', (WHEEL_OUT, 0, 0)), S('wheel2_', (WHEEL_OUT, 0, 0)))
    m.stroke('Rear', 'drop the shin wheels', S('wheel1_', (0, -35.5, 0)), S('wheel2_', (0, -43, 0)))
    m.stroke('Rear', 'pull the boots out of the ankle forks', S('boot_', (0, 0, -BOOT_PULL)))
    m.stroke('Rear', 'turn the boots out across the rear: steps', R('boot_', tuple(ANKLE - [0, 0, BOOT_PULL]), LEG_AXIS, 90))
    m.stroke('Cab', 'slide the cab down the back onto the pelvis', S('cab', (0, 0, -C.STOW)))
    m.stroke('Cab', 'drop the side skirts out of the doors', S('skirt_', (0, -C.SKIRT_DROP, 0)))
    moves = []
    for sg in (1, -1):
        T0 = C.stack_T(False, sg); T1 = C.stack_T(True, sg)
        D = C0 @ T1 @ np.linalg.inv(T0) @ np.linalg.inv(C0)
        moves.append(P('stack_' + ('A' if sg > 0 else 'B'), D))
    m.stroke('Cab', 'plug the stacks in behind the cab', *moves)
    m.S = SET_DOWN
    return m
