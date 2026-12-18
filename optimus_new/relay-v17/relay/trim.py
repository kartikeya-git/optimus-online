"""V14 detail pass. Parts are assigned to the carriers they travel with."""
from .kit import *

def make(d):
    wing=d.family('shoulder',True)
    step=d.family('step',True)
    block=d.family('block',True)
    a=d.family('cab',True,True)
    pipe=d.family('stack',True)
    f=d.family('grille',True,True)
    # Outer hooked shoulder ridge. Leave the tip pivot and insertion path clear.
    ear=C('y',40,49,66.5,66.5,1.72)
    wing('swept_epaulet','A',loft('x',[
        (44,[(42.31,60),(47.2,60),(47.2,69.7),(44,70.1),(42.3,68)]),
        (54,[(42.28,60.4),(47.2,60.4),(47.2,72.35),(44.8,72.6),(42.27,68.3)]),
        (64,[(42.26,56.8),(47.2,56.8),(47.2,69),(44.5,68.1),(42.26,64.6)]),
        (71.4,[(42.32,62.1),(47.2,61.6),(47.2,65.7),(45.5,65.2),(42.32,63.5)])]).cut(ear))
    wing('pauldron_rail','S',chisel('y',42.24,44,[(46,65.8),(55,63.6),(64,57.9),(60.9,62.1),(55.3,66.5),(47.6,68.1)],.92,.96))
    # Rebated lamp borders and a split chin guard on the bumper.
    # Two diagonal struts meet the underside of the radiator.
    f('lower_strake','K',chisel('y',-7.1,-3.6,[(4,11),(14.5,12.1),(31.2,26.6),(29.4,30),(17.6,27),(10.5,17)],.92,.97))
    f('lower_spar','W',chisel('y',-7.56,-3.7,[(10.65,11),(16.35,11.5),(28,25.7),(25.6,28.7),(21,25.8)],.86,.97))
    f('piston_socket','G',hex_nut('y',-7.81,-4,14,13,1.46,.73))
    f('piston_eye','G',hex_nut('y',-7.86,-4,25,25.7,1.24,.48))
    # Side intake vanes and exhaust screens.
    a('screen_wiper','K',loft('x',[
            (4,[(76.85,82.5),(77.4,83.6),(79,83.6),(79,82.5)]),
            (9,[(76.84,82.5),(77.35,83.6),(79,83.6),(79,82.5)]),
            (29,[(79.2,87.3),(79.7,88.45),(82,88.45),(82,87.3)])]))
    a('screen_pivot','G',C('y',76.1,79.6,5.5,83.3,1.37))
    pipe('stack_casing','S',loft('z',[
        (80,octa(45,55.2,136,148,3)),(85,octa(44.6,56.3,134.8,149.2,3)),
        (91,octa(44.6,56.3,134.8,149.2,3)),(92.5,octa(45,55,136,148,3))]).cut(C('x',42,58,142,95,2.3)))
    pipe('stack_mesh','K',hex_plate('x',55.4,56.65,137.5,146.5,84,90.9,.94,.94))
    for i in range(3):
        pipe('stack_grille'+str(i),'S',B(56,56.94,138,146,84.9+2*i,85.78+2*i))
    pipe('pipe_return','S',hex_plate('x',49,54.2,135,149,102,116,2,2))
    pipe('heat_guard','S',loft('z',[(116,octa(44.5,54.6,136.2,147.8,3)),(120,octa(44.5,54.6,136.2,147.8,3)),(123,octa(45,53.5,137.6,146.4,2))]))
    for j in range(1):
        pipe('neck_ring'+str(j),'G',C('z',129.2,130,49.2,142,4.18))

    from .cab import hollow
    hollow(d)
