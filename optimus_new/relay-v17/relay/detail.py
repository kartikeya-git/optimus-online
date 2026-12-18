"""Return plates and suspension details on the articulated ribs and elbows."""
from .kit import *

def make(d):
    j=d.family('joint',True)
    j('armature','K',loft('y',[
        (92.8,octa(49,63,17.7,21.6,1.1)),(106,octa(47.9,64,17.85,21.7,1.3)),
        (118,octa(48.3,63.1,17.6,21.55,1.25)),(128,octa(48.8,62.4,18.2,21.1,1.1)),
        (133,octa(49.4,56,18.7,20.7,.81))]))
    j('armature_rake','G',chisel('z',17.55,20.94,[(49.7,112),(61.8,99.4),(63,102.7),(58,114.2),(58.2,122.4),(52.8,132),(49.4,131.6)],.91,.97))
    j('floating_rib','W',chisel('z',17.18,20,[(49,116),(55.4,108.8),(62.8,105.9),(55.8,118.7),(55,124),(49.65,128.2)],.85,.94))
    j('floating_vent','D',chisel('z',17.19,20.4,[(58,111),(63.3,103),(63.1,114.5),(57,120.4)],.92,.96))
    for i in range(3):
        y=112+i*2.35
        j('underarm_vane'+str(i),'S',chisel('z',17.02,19.4,[(58.6,y),(62.4,y-4.9),(62.4,y-3.3),(58.6,y+1.42)],.91,.98))
    # Shorter collar on the rotating elbow. Retain clearance to the sleeve.
    q=d.family('slider',True)
    q('elbow_copper','H',C('y',147.7,148.6,61,33,7.8))
    # Faceted second skin flanking the elbow drum.
    r=d.family('step',True)
    r('brachial_fork','G',chisel('x',50.5,57,[(137.4,14.5),(142.7,12.8),(149,21.6),(148.2,26.2),(143.6,26.2)],.85,.92).cut(C('y',138,155,61,33,8.15)))
    r('brachial_side','K',chisel('x',65.2,70,[(136.6,13.5),(140.3,11),(148,18.5),(148.8,31.4),(142,27)],.87,.96).cut(C('y',135,155,61,33,8.15)))
    r('elbow_prow','W',loft('y',[(137,octa(53,65,7,15,2)),(142,octa(53,65,8.6,17,2.8)),(148.5,octa(56.2,62.9,11.2,19.2,1.8))]))
    r('elbow_scarf','G',chisel('z',7.6,16.9,[(54.1,141),(61,142.4),(64,140.3),(63,143.9),(60.5,145),(54,143)],.9,.94))
    # Keep the radius of the return below that of the arm spindle
    # throughout the quarter turn, including the diagonal approach.
    keepoff=B(-78,78,116.4,138,0,35)
    for name,(g,c,sh) in list(d.shapes.items()):
        if g.startswith('joint') and bounds(sh)[1,1]>116.4:
            d.shapes[name]=(g,c,sh.cut(keepoff))

    # Shoulder returns wrap the forward seam of the front wheel arch.
    # They travel with the wheel, independently of the hinged lamp panel.
    w=d.family('shoulder',True)
    w('shoulder_cheek','O',loft('x',[
        (43.4,octa(42.62,48.3,25,56,1.72)),(48.3,octa(42.47,49.5,27,59,1.64)),
        (59.7,octa(42.5,49.1,41.3,59.4,1.8)),(66.7,octa(42.53,48,51,57.2,1.16))]))
    w('swept_guard','A',chisel('y',42.32,47.5,[(43.7,25.5),(51.1,26.2),(56.6,40),(67.4,45.7),(70.1,53.7),(63.1,56.2),(44,46)],.92,.93))
    w('guard_reveal','K',chisel('y',42.27,45.1,[(43.4,36),(48.7,42.6),(62.5,48.8),(68.35,55.4),(62,52.3),(44.1,46.1)],.96,.94))
    w('guard_edge','W',chisel('y',42.26,45,[(44.6,25.4),(49.3,26.7),(54.4,38.7),(68.7,45.9),(66.4,48.45),(51.6,42.4)],.92,.92))
    w('indicator','H',chisel('y',42.23,44,[(53.8,38.8),(66.7,46.5),(65.6,47.3),(54.8,42)],.95,.98))
    w('guard_pin','G',hex_nut('y',42.26,46.2,48.8,31.7,.93,.34))
    # A deeper stepped double cuff behind the outer fork.
    q('elbow_bell','K',mech_drum('y',133.3,142.2,61,33,5.93,grooves=3,g_depth=.54,g_width=.88))
    q('elbow_bronze','H',C('y',143.1,143.98,61,33,7.84))
    r('deltoid_vane','W',chisel('z',6.7,14.1,[(48.9,114.9),(52,111.6),(56,114),(55.6,126.3),(50.1,131.8)],.88,.94))
    r('bicep_divide','K',chisel('z',6.4,11,[(51.4,113.7),(52.3,114.5),(53.2,122.4),(50.9,125.8)],.91,.93))
    r('bicep_end','G',chisel('z',6.1,14,[(49.5,133),(54.6,140.5),(63.5,142.9),(61.8,145.7),(52.7,142.6)],.86,.94))
    # A narrower exposed piston and sloped rib plate under the lamp.
    j('lat_return','W',chisel('z',17.44,20.8,[(49.2,99),(61,94.5),(64,97.2),(62.4,102.4),(55,110),(53,118),(47.8,112.4)],.88,.94))
    j('lat_channel','G',chisel('z',17.21,19.3,[(50,104),(58.5,100.8),(54,107.6),(52,113)],.94,.97))
    j('lat_bead','H',hex_nut('z',17.13,19.7,59.65,98.7,1.0,.4))

    j('arm_crank_pin','S',C('x',22,41.94,100.5,27.5,2.26))
    j('crank_press','G',C('x',39.3,41.9,100.5,27.5,3.2))

    # Leading edge of the shoulder fills the lateral seam when the
    # front arch is extended. In truck mode this is the fender flare.
    b=d.family('block',True)
    b('thrust_face','O',loft('y',[
        (6,octa(59.6,65.9,47,63,2)),(14,octa(58.6,69.4,43,66,2.5)),
        (25,octa(58,70.31,43,63,2.5)),(34,octa(58.7,69.5,45,62,2)),
        (41.43,octa(59,68.8,54,65,1.65))]))
    b('shoulder_fold','A',chisel('z',42.6,54.6,[(57,12.8),(65.4,9.5),(70.2,14.2),(70.21,31.4),(65.8,37.6),(57.1,40),(61.8,27)],.95,.97))
    b('fender_fillet','S',chisel('x',64.6,70.3,[(10.2,44.3),(24,44.1),(35,52),(41.4,55.8),(41,61.5),(33.1,59.4),(20,49.8),(12.5,49.8)],.94,.93))
    b('shoulder_line','K',chisel('z',42.41,46.7,[(56.8,36.7),(66.8,21.4),(70,20.4),(70.1,23.7),(66.6,25.6),(58.3,38)],.96,.97))
    b('shoulder_inner','A',chisel('z',42.36,48.8,[(62,35.9),(69.9,25.8),(69.96,34.85),(67,39.3),(60,41.45)],.85,.98))
    b('cheek_stud','G',hex_nut('z',42.24,45,66.9,34.5,.98,.38))

    # The crank carries a curved bridge over the exposed shoulder spindle.
    # Its slim radial section passes in front of the retracted step.
    j('acromion','K',loft('y',[
        (85.6,octa(57.2,64,17.8,21.35,1.2)),(89.3,octa(51,70.4,17.64,21.3,1.4)),
        (94.4,octa(50,73.4,17.6,21.35,2)),(101,octa(55,73.4,17.6,21.36,1.9)),
        (106,octa(61,70.2,17.21,21.27,1.28))]))
    j('acromion_drum','G',C('z',17.46,20.55,64,97.6,8.2))
    j('acromion_seal','D',C('z',17.25,18.9,64,97.6,6.85))
    j('acromion_collar','S',C('z',17,18.3,64,97.6,5.61).cut(C('z',14,18,64,97.6,4.55)))
    j('acromion_race','G',hex_nut('z',16.9,18.6,64,97.6,3.78,1.55))
    j('acromion_pin','H',C('z',16.97,18.1,64,97.6,1.12))
    j('acromion_guard','W',chisel('z',17.3,20.66,[(51.7,99.4),(58.6,96),(55.6,104.2),(61.2,113.1),(56.2,114.8),(50,108)],.88,.92))
    j('radius_cap','S',chisel('z',17.45,20.9,[(61,111),(69.2,109.5),(72,106),(72,111.5),(68.2,114.6),(62,114.1)],.88,.92))
    for name,(g,c,o) in list(d.shapes.items()):
        if name.startswith(('radius_cap','acromion_guard')):
            d.shapes[name]=(g,c,move(o,T(0,-6.55,0)))
    # The back of the trunnion is a ribbed saddle over the white links.
    # In truck mode this same cover caps the step just below the mirror.
    r('rear_deltoid','K',loft('x',[
        (42.6,octa(122,131.5,53,66,2.8)),(49.4,octa(122.9,132.4,47.4,68.4,3)),
        (57.5,octa(122.9,132.8,44,65.8,3)),(63.6,octa(122.6,133,43.8,59.2,3.1))]))
    r('rear_deltoid_cheek','W',chisel('z',56.1,67.6,[(43,123.8),(51,122.9),(58.5,125.6),(62.7,132.4),(54,130.6),(47.5,128)],.92,.86))
    r('rear_deltoid_groove','G',chisel('z',65,68.1,[(50,123.8),(52.1,123.7),(59.4,130),(56,129.6)],.97,.92))
    r('rear_pin_boss','S',C('z',65.3,68.4,48.7,126.4,2.4))
    r('rear_pin_head','K',hex_nut('z',67.7,68.6,48.7,126.4,1.56,.6))

    # A single clean folded lip runs over the return on the front wheel.
    w('arch_fold','A',chisel('y',42.33,45.7,[(43.9,24.9),(50.5,27.6),(56.1,39.2),(68.4,45.8),(70.6,51),(53.2,44.7),(46,33.6)],.94,.97))
    w('arch_fascia','K',chisel('y',42.29,45.4,[(44.3,41.5),(50.7,44),(55.5,50.1),(64.3,53.4),(63,54.8),(53.1,51.6),(48.7,46)],.97,.95))
    w('arch_lens','L',chisel('y',42.24,44.3,[(56,43),(67.4,47.7),(68.2,49.6),(56,45.7)],.94,.95))
