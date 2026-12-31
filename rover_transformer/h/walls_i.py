"""Wall thickness of every part of model I: rays from points spread evenly over the surface, straight into the material.  python walls_i.py CACHE.pkl [part to list the thinnest spots of]
Under LIMIT mm a 0.4 mm nozzle prints one weak line or nothing."""
import sys, os, pickle
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)) + '/../d')          # (the steps in the cache need kin)
import numpy as np, trimesh
from trimesh.ray.ray_pyembree import RayMeshIntersector

LIMIT = .5


def thickness(v, f, k):
    t = trimesh.Trimesh(v, f.astype(np.int64), process=False); p, i = trimesh.sample.sample_surface(t, k, seed=1); n = t.face_normals[i]; o = p - n * 1e-3
    loc, ri, _ = RayMeshIntersector(t).intersects_location(o, -n, multiple_hits=False); w = np.full(k, 99.0); w[ri] = np.linalg.norm(loc - o[ri], axis=1); return p, n, w, t.area


if __name__ == '__main__':
    d = pickle.load(open(sys.argv[1], 'rb'))['p']; tot = thin = 0
    if len(sys.argv) > 2:
        p, n, w, a = thickness(d[sys.argv[2]][1], d[sys.argv[2]][2], 60000); s = w < LIMIT; g = np.round(p[s] / 5).astype(int); u, c = np.unique(g, axis=0, return_counts=True)
        for j in np.argsort(-c)[:14]:
            q = (g == u[j]).all(1); print(f'{c[j] * a / 60000:5.1f} mm2 near {p[s][q].mean(0).round(1).tolist()} faces {n[s][q].mean(0).round(1).tolist()}, {w[s][q].mean():.2f} mm thick')
        sys.exit()
    R = []
    for n, (_, v, f) in d.items():
        if n.endswith('_B'):
            continue
        p, _, w, a = thickness(v, f, 30000); x = a * (w < LIMIT).mean(); tot += a; thin += x; R.append((x, n, a))
    for x, n, a in sorted(R, reverse=True)[:16]:
        print(f'{n:10s} {x:6.0f} of {a:6.0f} mm2 thinner than {LIMIT} mm ({100 * x / a:.1f} %)')
    print(f'all parts (one side): {100 * thin / tot:.2f} % of the surface')
