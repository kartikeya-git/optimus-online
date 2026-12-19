"""Watertight Rover solids (manifold3d) in the assembled robot pose, x1.6: the printed STL parts,
moved by the offset that matches them to the viewer meshes (which have the same triangles)."""
import numpy as np, trimesh, manifold3d as m3d
from rv import PR
STL = '/home/user/optimus-online/optimus-robot/Rover_MkII_Kit/Rover_MkII/STL/'
_cache = {}

def solid(name):
    if name in _cache:
        return _cache[name]
    d = PR[name]
    disp = trimesh.Trimesh(d['v'], d['f'], process=True)
    s = trimesh.load(STL + name + '.stl'); s.apply_scale(1.6)
    s.apply_translation(disp.bounds[0] - s.bounds[0])
    mesh = m3d.Mesh(vert_properties=np.asarray(s.vertices, np.float32), tri_verts=np.asarray(s.faces, np.uint32))
    _cache[name] = m3d.Manifold(mesh)
    return _cache[name]
