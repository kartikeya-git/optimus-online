"""An underslung fender panel swings through 101 degrees on the light carrier."""
from .kit import *

def make(d):
    q=d.family('mantle',True)
    center=(53.6,9.8)
    q('mantle_socket','G',C('z',36.44,41.95,*center,5.65))
    q('mantle_base','O',chisel('z',36.58,41.8,[(44,7),(48.7,2),(60,3),(63.2,8),(63,22),(57,32),(57,38),(50.5,41),(44.2,33)],.89,.92))
    q('mantle_fold','A',loft('y',[
        (1.6, octa(49.5,58,36.8,41.45,1.3)),(6,octa(45,63.3,35.6,41.6,1.5)),
        (15,octa(44.2,63.45,34.7,41.4,1.8)), (24,octa(47,61.5,34.64,41.35,1.55)),
        (32,octa(48.2,57.6,35.5,41.28,1.6)), (41,octa(51.1,55,38.1,41.12,1.3))]))
    q('mantle_blade','A',chisel('z',34.52,40.6,[(54.7,17),(63.4,11.8),(63.6,23),(59,30),(57.5,39.8),(54.5,41),(50,33)],.84,.92))
    q('mantle_valley','K',chisel('z',34.55,38,[(45.3,7.4),(52,15.1),(53.2,25),(58.1,30.8),(57.7,34),(49.5,26.9),(47.8,17.6),(44.8,12.2)],.96,.97))
    q('mantle_lip','A',chisel('z',34.5,39.3,[(43.8,8),(47,15),(49.8,27),(56.4,34.5),(51.6,33),(44.4,26)],.86,.93))
    q('mantle_sliver','L',chisel('z',34.52,36.5,[(46.1,14),(47.7,16),(49.2,24.5),(47.7,23)],.9,.93))
    q('mantle_bead','S',chisel('z',34.54,38,[(60,5),(63.6,8),(63.8,21),(61.7,19.1)],.83,.93))
    for i,(x,y) in enumerate([(60.1,17),(47.2,23.8),(53.6,33.1)]):
        q('mantle_bolt'+str(i),'G',hex_nut('z',34.48,38.8,x,y,.85,.31))
    # A swept recessed pair of vents on the mantle, after the old
    # Vanguard shoulder cheek. Keep the bearing counterbore accessible.
    q('mantle_crown','A',chisel('z',34.39,38.2,[(54,3.4),(62.9,6.6),(63.72,23),(60.1,31),(57,37),(54.2,36.1),(51.5,26),(52.7,19.9)],.92,.94))
    q('mantle_brow','G',chisel('z',34.33,36.61,[(61.3,6.2),(63.6,10.8),(63.73,23.4),(60.9,30.7),(60.1,25.9)],.94,.96))
    q('mantle_slot','D',chisel('z',34.31,35.96,[(53.4,17),(59.75,20),(58.45,29.2),(53.7,26.1)],.94,.97))
    for i in range(3):
        y=18.1+i*2.6
        q('mantle_slat'+str(i),'G',chisel('z',34.29,35.65,[(54,y),(59.2,y+2.7),(59,y+4),(53.9,y+1.3)],.91,.97))
    tool=C('z',30,44,*center,2.06).fuse(C('z',29,36.4,*center,3.55))
    for n,(g,c,obj) in list(d.shapes.items()):
        if bounds(obj)[0,1]<14:d.shapes[n]=(g,c,obj.cut(tool if g[-1]=='R' else mirror(tool)))
