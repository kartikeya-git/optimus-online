"""Guide the Ø49.2 mm front wheel carriers (Z=24.6) in slots in the engine cheeks."""
from .kit import *

def mount(d,section):
    if section not in ['nose','torso','arms']:return
    if section=='arms':
        d.both('shoulder','arch_socket','G',C('x',38.7,47,75,24.6,5))
    r=2.04
    axle=C('x',37,74,75,24.6,r)
    # Rounded track: 9 mm level travel then a 9 by 30 mm descent to Z=24.6
    a,b=np.array([75.,24.6]),np.array([84.,54.6])
    normal=np.array([30.,-9])*r/np.linalg.norm(b-a)
    track=profile('x',20,37.4,[a+normal,b+normal,b-normal,a-normal]).fuse(
        C('x',20,37.4,75,24.6,r),slot('x',20,37.4,84,54.6,9,0,r))
    hood=slot('x',37.3,43,49,54.6,47,0,r)
    paths={'torso':track,'bonnet':hood,'shoulderR':axle,'shoulderL':axle}
    for n,(g,c,sh) in list(d.shapes.items()):
        if g not in paths:continue
        for cutter in [paths[g],mirror(paths[g])]:
            l,h=bounds(sh);u,v=bounds(cutter)
            if np.min(np.minimum(h,v)-np.maximum(l,u))<=0:continue
            sh=sh.cut(cutter)
        d.shapes[n]=(g,c,sh)
    if section=='arms':
        d.both('runner','axle_runner','S',C('x',21.45,69.4,75,24.6,1.72))
