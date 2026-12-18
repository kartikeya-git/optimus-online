from pathlib import Path
import numpy as np,json,sys
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'output'
CACHE=ROOT/'.cache'/'relay'
for p in (CACHE,OUT/'preview',OUT/'checks',OUT/'step'):p.mkdir(exist_ok=True,parents=True)
def bb(v):return np.array([v.min(0),v.max(0)])
def tess(s):
    v,f=s.tessellate(.015,.055)
    v,idx=np.unique(np.array([tuple(a) for a in v]).round(6),axis=0,return_inverse=True)
    return v,idx.ravel()[np.array(f)]
class rig:
    @staticmethod
    def apply(m,v):return v@m[:3,:3].T+m[:3,3]
    @staticmethod
    def place(s,m):
        from build123d import Location
        from OCP.gp import gp_Trsf
        t=gp_Trsf();t.SetValues(*m[:3].ravel().tolist())
        from OCP.TopLoc import TopLoc_Location
        return s.moved(Location(TopLoc_Location(t)))
