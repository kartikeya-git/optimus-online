"""Rover Mk II parts, swapped in exactly: the kit's own meshes, scaled and placed, never re-modelled.

Collision solid: the part's watertight print STL, moved back into the assembled pose (the STL is the assembled
part rotated +90 deg about X and shifted to the origin; fitted to the GLB to 0.000 mm).
Display: the kit's painted GLB surfaces, with the kit palette mapped to the Optimus red/blue scheme
(orange -> red, green -> blue, dark green -> navy; amber, light gold, white, greys and black kept).

Frames: the kit is in metres, Y up, +Z front, +X = side A. Everything here returns millimetres.
"""
from pathlib import Path
import re
import numpy as np
import trimesh
import manifold3d as m3d
from geom import (RED, RED_D, BLUE, NAVY, SILVER, GREY, GREY_D, DARK, BLACK, AMBER, YELLOW, WHITE, CYAN, TYRE)

KIT = Path(__file__).resolve().parents[2] / 'optimus-robot' / 'Rover_MkII_Kit' / 'Rover_MkII'

# kit palette (sRGB hex, rover.py) -> Optimus colours
_KIT = dict(W='dbd8cf', O='ec722d', G='26644f', K='171a1f', D='333941', M='6e777e', S='b2b8b7', L='42fcf1',
            B='12382e', A='eba448', T='fabe65', J='ab491e', C='484c4e', F='080c11')
_MAP = dict(W=WHITE, O=RED, G=BLUE, K=BLACK, D=DARK, M=GREY, S=SILVER, L=CYAN, B=NAVY, A=AMBER, T=YELLOW,
            J=RED_D, C=GREY_D, F=BLACK)

def _lin(h):
    c = np.array([int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)])
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)

_KIT_LIN = {k: _lin(v) for k, v in _KIT.items()}
_scene = None

def _glb():
    global _scene
    if _scene is None:
        _scene = trimesh.load(KIT / 'Rover_MkII.glb')
    return _scene

def _code(rgb):
    rgb = np.asarray(rgb[:3], float)
    if rgb.max() > 1.0:
        rgb = rgb / 255.0
    return min(_KIT_LIN, key=lambda k: np.sum((_KIT_LIN[k] - rgb) ** 2))

def _surfaces(key):
    """[(trimesh in kit mm, kit colour code)] for one part, e.g. '08_Greave_A'."""
    sc = _glb(); out = []
    for name in sc.graph.nodes_geometry:
        if re.sub(r'_\d+$', '', name) != key:
            continue
        T, g = sc.graph[name]
        m = sc.geometry[g].copy(); m.apply_transform(T); m.apply_scale(1000.0)
        out.append((m, _code(m.visual.material.baseColorFactor)))
    return out

def _stl_solid(key):
    """Watertight STL moved to the assembled pose (kit mm)."""
    s = trimesh.load(KIT / 'STL' / f'{key}.stl')
    v = s.vertices @ np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float).T
    G = np.vstack([m.vertices for m, _ in _surfaces(key)])
    v = v + (G.min(0) - v.min(0))
    return v, np.asarray(s.faces)

def _apply(T, v):
    return v @ T[:3, :3].T + T[:3, 3]

class RoverPart:
    """One kit part placed by a 4x4 T (kit mm -> model frame, may include uniform scale)."""
    def __init__(self, key, T, tyre=False, warp=None):
        """warp: optional kit-mm -> kit-mm map applied to every vertex before T (used to grow a part, e.g. the pelvis)."""
        self.key = key
        v, f = _stl_solid(key)
        if warp is not None:
            v = warp(v)
        vv = _apply(T, v)
        if np.linalg.det(T[:3, :3]) < 0:
            f = f[:, ::-1]
        self.solid = m3d.Manifold(m3d.Mesh(vert_properties=np.ascontiguousarray(vv, np.float32),
                                           tri_verts=np.ascontiguousarray(f, np.uint32)))
        assert self.solid.status() == m3d.Error.NoError and self.solid.volume() > 1, key
        self.display = []
        for m, code in _surfaces(key):
            col = TYRE if (tyre and code in 'KF') else _MAP[code]
            ff = np.asarray(m.faces)
            if np.linalg.det(T[:3, :3]) < 0:
                ff = ff[:, ::-1]
            mv = np.asarray(m.vertices)
            self.display.append((_apply(T, mv if warp is None else warp(mv)), ff, col))

def tyre_axis(key):
    """Wheel centre and axle (kit mm, unit vector with +X component) from the tyre surface."""
    m, _ = _surfaces(key)[0]
    v = np.asarray(m.vertices); c = v.mean(0)
    w, U = np.linalg.eigh(np.cov((v - c).T)); a = U[:, 0] * np.sign(U[0, 0])
    r = np.linalg.norm((v - c) - np.outer((v - c) @ a, a), axis=1).max()
    return c, a, r
