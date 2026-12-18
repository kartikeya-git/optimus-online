import trimesh, numpy as np, re, collections
from pathlib import Path
R=str(Path(__file__).resolve().parents[3])+"/"   # repository root
OUT=Path(__file__).resolve().parents[1]           # rover_transformer/study
def load(path):
    """Return {part: [(verts_mm_zup, faces, rgba)]} with CAD axes: X right, Y back(+)/front(-), Z up."""
    s=trimesh.load(R+path)
    parts=collections.defaultdict(list)
    for node in s.graph.nodes_geometry:
        T,g=s.graph[node]
        m=s.geometry[g]
        v=trimesh.transform_points(m.vertices,T)*1000
        v=np.c_[v[:,0],-v[:,2],v[:,1]]          # glTF Y-up (+Z front) -> Z-up, front = -Y
        try: c=m.visual.material.baseColorFactor
        except Exception: c=None
        if c is None:
            try: c=m.visual.face_colors[0]
            except Exception: c=[150,150,150,255]
        c=np.array(c,float); c=c/255 if c.max()>1 else c
        key=re.sub(r'_-?\d+$','',node)
        parts[key].append((v,np.asarray(m.faces),c))
    return parts
def bounds(items):
    v=np.vstack([i[0] for i in items]);return v.min(0),v.max(0)
