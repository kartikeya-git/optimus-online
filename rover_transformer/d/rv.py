"""The real Rover Mk II meshes (x1.6, original splayed stance), straight from the viewer data,
with paint (red/blue) and baked occlusion. No fitting, no scaling, no cutting."""
import sys; sys.path.insert(0, '../blockout')
import numpy as np
import overlay
from overlay import rover_prints, _xf

PR = rover_prints()

def items(names, T=None, T_of=None):
    """[(verts, faces, rgb)] painter items for the listed prints; T_of(name) -> 4x4 per print."""
    out = []
    for n in names:
        d = PR[n]
        M = np.eye(4) if T is None else T
        if T_of: M = T_of(n) @ M
        v = _xf(M, d['v'])
        band = np.minimum((d['ao'][d['f']].mean(1) * 5).astype(int), 4)
        for ci in np.unique(d['ci']):
            for b in range(5):
                m = (d['ci'] == ci) & (band == b)
                if m.any():
                    out.append((v, d['f'][m], np.array(d['c'][ci] * (0.3 + 0.7 * (b + 0.5) / 5))))
    return out
