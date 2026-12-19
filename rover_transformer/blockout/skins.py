"""Truck skins: panels designed in truck coordinates and carried by robot parts.

A skin is a rigid child part of a carrier. It is designed where it must sit in truck mode
(truck frame: -Y forward, Z up, wheels on Z = 0) and mapped back into the carrier's robot-mode
authoring frame through the carrier's final pose, so in robot mode it rides wherever the
carrier is. A flap is a skin on a hinge: it is designed deployed, stored rotated back about its
hinge, and a stroke at the end swings it out.

Side skins are designed for the truck's +X side and mirrored to the other side.
"""
import numpy as np
import kin
from kin import M

def _truck_to_part(m, final_pose, part):
    return np.linalg.inv(m.S @ final_pose[part])

def _plus_x_side(m, final_pose, prefix):
    """Which of prefix+'A' / prefix+'B' sits on the truck's +X side."""
    b = kin.placed(m, final_pose, prefix + 'A', m.S).bounding_box()
    return 'A' if (b[0] + b[3]) > 0 else 'B'

def _mirror_solid(s):
    return s.mirror([1, 0, 0])

def _xf(solid, T):
    return solid.transform(np.asarray(T)[:3, :].tolist())

def skin(m, final_pose, name, carrier, pieces):
    """Rigid skin. carrier ending in '_' makes a left/right pair; pieces are (solid, rgb) in
    truck coordinates (+X side for a pair)."""
    if not carrier.endswith('_'):
        T = _truck_to_part(m, final_pose, carrier)
        m.add(name, carrier, [(_xf(s, T), c) for s, c in pieces], role='skin')
        return
    side = _plus_x_side(m, final_pose, carrier)
    T = _truck_to_part(m, final_pose, carrier + side)
    auth = [(_xf(s, T), c) for s, c in pieces]
    if side == 'B':                      # author for A: mirror back into side A's frame
        auth = [(_mirror_solid(s), c) for s, c in auth]
    m.side(name, carrier, auth, role='skin')

def flap(m, final_pose, name, carrier, pieces, hinge, axis, deg, phase, label):
    """Hinged skin pair on carrier_ ('_' required): pieces deployed, in truck coordinates on
    the +X side; hinge point and axis in truck coordinates; deg swings it from stored to
    deployed. Appends the stroke."""
    side = _plus_x_side(m, final_pose, carrier)
    T = _truck_to_part(m, final_pose, carrier + side)
    h = (T @ np.r_[np.asarray(hinge, float), 1])[:3]
    a = T[:3, :3] @ np.asarray(axis, float)
    stow = kin.about(h, a, -deg)
    auth = [(_xf(_xf(s, T), stow), c) for s, c in pieces]
    if side == 'B':
        auth = [(_mirror_solid(s), c) for s, c in auth]
        h = h * [-1, 1, 1]; a = a * [1, -1, -1]
    m.side(name, carrier, auth, role='skin')
    m.stroke(phase, label, kin.rot_move(name, h, a, deg))
