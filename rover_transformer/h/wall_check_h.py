"""Wall check of the legs (side A: thigh, knee parts, shin, mudguard, ankle). Method: 14 samples/mm2 on each part's solid; from each, a ray straight in along the face
normal; the thickness is the distance to the first face hit, counted only if that face looks roughly the other way (normal dot < -0.8, so chamfers and wedge edges wider
than about 37 degrees do not count). Reports the face area under 1.2 mm (1.18 with the sampling tolerance). Run from h/ with PYTHONPATH=../d:../f:."""
import numpy as np, trimesh
from trimesh.ray.ray_pyembree import RayMeshIntersector
import model_h

PARTS = ('thigh_A', 'kneeb_A', 'tcap_A', 'kpawl_A', 'klock_A', 'hipj_A', 'rbody_A', 'knee_A', 'pod_A', 'guard_A', 'ankle_A')
LIMIT, DENSITY = 1.18, 14.0

def thin(solid):
    """(area under the limit, area under 0.8 mm) in mm2"""
    me = solid.to_mesh()
    m = trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False, validate=False)
    np.random.seed(1)
    P, fi = trimesh.sample.sample_surface(m, int(m.area * DENSITY))
    N = m.face_normals[fi]
    loc, ray, tri = RayMeshIntersector(m).intersects_location(P - N * 0.003, -N, multiple_hits=False)
    d = np.linalg.norm(loc - (P - N * 0.003)[ray], axis=1) + 0.003
    d = d[(m.face_normals[tri] * N[ray]).sum(1) < -0.8]
    return (d < LIMIT).sum() / DENSITY, (d < 0.8).sum() / DENSITY

if __name__ == '__main__':
    m = model_h.build()
    total = 0.0
    for n in PARTS:
        a, b = thin(m.parts[n].solid)
        total += a
        print('%-9s under 1.2 mm: %7.1f mm2   under 0.8 mm: %6.1f mm2' % (n, a, b))
    print('total under 1.2 mm: %.1f mm2' % total)
