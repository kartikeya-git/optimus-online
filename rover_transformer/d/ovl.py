"""Painted display meshes for the real Rover parts of model D: one entry per part, in the part's
authored (robot-mode) frame. The chest is the part of 01_Cab in front of y = CHEST_Y (cut cleanly)."""
import numpy as np
from rv import PR
import overlay

CHEST_Y = -21.0

def disp(part):
    """[(verts, faces, ao, ci, colours)] for one model part (empty list: a new part, no Rover mesh)."""
    side = part[-1] if part[-2:] in ('_A', '_B') else ''
    base = part[:-2] if side else part
    table = {'pelvis': '03_Pelvis', 'torso': '01_Cab', 'chest': '01_Cab', 'head': '02_Helmet',
             'upperarm': '04_UpperArm', 'swheel': '10_ShoulderWheel', 'gaunt': '05_Gauntlet', 'fist': '06_Fist',
             'thigh': '07_Thigh', 'greave': '08_Greave', 'boot': '09_Boot', 'wheel1': '11_UpperWheel', 'wheel2': '12_LowerWheel'}
    if base not in table:
        return []
    name = table[base] + ('_' + side if side else '')
    d = PR[name]
    mesh = (d['v'], d['f'], d['ao'], d['ci'])
    if base in ('torso', 'chest'):
        inside, outside = overlay.split(mesh, (0, -1, 0), -CHEST_Y)     # inside: y <= CHEST_Y (the chest)
        mesh = overlay._compact(inside if base == 'chest' else outside)
    v, f, ao, ci = mesh
    return [(v, f, ao, ci, d['c'])]
