"""Pelvis, thigh slides, folding knees and retractable feet."""
from .kit import *

def make(d):
    core=d.family('waist');pel=d.family('waist',True,True)
    # 1. COMPACT SHARP V-PROW CODPIECE, DARK-FRAME BELT & RAZOR BLADE-LIKE HIP SKIRTS!
    core('hip_casting','K',bevel('y',157,186,-39.5,39.5,19,63,8,3).cut(C('y',156,188,0,44,6.36),C('y',181,188,0,44,9.4)))
    # Split girdle. Side plates rise over the hip joint while a dark lower
    # belt and sliding thigh fairings leave the swivel knuckles exposed.
    core('belt','K',loft('y',[(157.3,octa(-29,29,54,64,4)),(165,octa(-39,39,54,68,6)),(176,octa(-35,35,54,67,4)),(181,octa(-25,25,55,64,3))]))
    # Split front apron over the journal. Thick at the upper ridge, the
    # side panels pull back to expose the taper and the ribbed central lock.
    core('buckle','W',loft('y',[
        (157.4,octa(-11.1,11.1,60,75,2.5)),(166,octa(-11.9,11.9,61,77.4,3.7)),
        (178,octa(-9.6,9.6,62,77.9,2.8)),(186.6,octa(-8.3,8.3,61,75.3,2.6))]))
    core('buckle_chute','K',loft('y',[(176,octa(-10,10,62,74,2)),(189,octa(-8.8,8.8,60,75.9,2)),(197.25,octa(-5.1,5.1,59.8,68,1.9))]))
    core('buckle_inset','K',chisel('z',73,78.42,[(-8.2,158.3),(8.2,158.3),(6.3,167.3),(-6.3,167.3)],.96,.91))
    core('buckle_lamp','L',hex_plate('z',77.4,78.85,-5.5,5.5,160.8,164.2,.84,.81))
    core('tabard','W',chisel('z',75,78.26,[(-7.9,168.4),(7.9,168.4),(6.7,182.1),(4.7,184.8),(-4.7,184.8),(-6.7,182.1)],.92,.93))
    for i in range(3):
        core('buckle_vent'+str(i),'H',hex_plate('z',70-i,76.62-i*1.58,-4.3,4.3,186.3+i*3,187.7+i*3,.55,.48))
    pel('apron_channel','G',chisel('z',76,78.31,[(4.6,170),(5.5,170),(5,180.1),(3.9,183)],.92,.97))
    pel('buckle_fork','S',chisel('z',70,78.12,[(8.5,158),(11.7,158.8),(12.1,168),(9.4,181.7),(8,182.3),(9,168)],.93,.97))
    pel('apron_lock','G',hex_nut('z',77.6,78.53,6.5,169.8,.72,.23))
    pel('ilium','G',chisel('z',60,70,[(10.3,163),(31,158),(39.4,163),(38,174.5),(29,179.1),(9,179)],.98,.9))
    pel('hip_cap','B',loft('x',[
        (12.2,[(162.4,64),(181,63),(180,73),(164,74)]),
        (21,[(159.4,62),(177,61),(176.5,74),(161,75.6)]),
        (32.7,[(157,60),(175,61),(173.8,71.8),(157.8,72.9)]),
        (40.2,[(162.2,59.4),(173.2,59.4),(169.3,68),(164.5,68)])]))
    pel('hip_brow','W',chisel('z',67.5,75.95,[(12.5,164.6),(19,159),(30.4,157.4),(32.3,159.7),(19.4,162.2)],.86,.94))
    pel('hip_chine','J',chisel('z',69,75.2,[(14.8,170.2),(22,168.6),(32,170.2),(31,172.3),(19.4,172.1),(14.6,174.2)],.86,.94))
    for i,x in enumerate((16.4,29.8)):
        pel('belt_fastener'+str(i),'H',hex_nut('z',70.3,75.6,x,165,1.1,.37))
    pel('hip_skirt','K',loft('y',[
        (161.8,octa(34.2,45.3,54,68,3.6)),(170,octa(33.5,50,53,70.2,4)),
        (182,octa(40.1,55,53,69.8,4)),(199,octa(51,57.6,54.7,65,2.8))]))
    pel('tasset','B',loft('y',[
        (170.1,octa(34.8,47,61.8,72,2.2)),(177.7,octa(35.5,48.7,60,73,2.6)),
        (191,octa(43.4,55.8,59.2,71.4,2.8)),(199.4,octa(52.1,58.5,60.2,68.8,1.7))]))
    pel('tasset_rail','J',chisel('z',63,73.3,[(34.9,173),(37.5,173.9),(46,188.4),(54,196.2),(51.1,196.1),(39,185.1)],.93,.95))
    pel('tasset_vent','S',chisel('z',66,72.1,[(42.5,172),(46.2,173.3),(50,183.1),(46,180.7)],.93,.93))
    pel('tasset_stud','H',hex_nut('z',69.4,73.5,40.7,176.4,1.1,.48))
    pel('hip_cylinder','K',mech_drum('x',33,39.25,174,38,9,grooves=2,g_depth=0.75,g_width=1.1))
    pel('hip_drum_cap','S',hex_nut('x',38.7,39.6,174,38,5.4,1.9))
    for name,(g,c,sh) in list(d.shapes.items()):
        if name.startswith('hip_skirt'):
            d.shapes[name]=(g,c,sh.cut(B(-80,80,155,210,0,52.9)))
    pel('skirt_brow','K',chisel('z',52.9,60.5,[(37,161),(49.5,162),(56.0,171.5),(56.0,181.5),(49.5,176.5),(40,169)],0.84,0.94))

    # The paired blade profile comes from Vanguard waist.skirt_blade,
    # with the bottom end tucked above the leading edge of the folded deck.
    def skirt(points):return [(35+(x-383)*.56,170+(y-368)*.378) for x,y in points]
    pel('skirt_blade','B',chisel('z',65,74.1,skirt([(383,372),(402,368),(420,406),(424,452),(408,428),(390,400)]),.94,.91))
    pel('skirt_blade_edge','S',chisel('z',67,74.35,skirt([(398,372),(403,372),(419,406),(422,441),(416,424),(413,406)]),.96,.94))
    pel('skirt_lamp','H',chisel('z',69,74.45,skirt([(394,384),(397,383),(409,407),(406,408)]),.96,.96))
    pel('tasset_keel','B',loft('y',[
        (174,octa(34.4,43.7,64,74.6,2)),(186,octa(39.1,50.7,63.6,75,2.2)),
        (199,octa(47,55.5,64,73,2.6)),(201.75,octa(53.9,57.9,64,70,1.14))]))
    pel('hip_split','G',chisel('z',69.8,75.8,[(33.5,170.4),(40.3,178.6),(45.9,190.8),(39.6,183.3)],.9,.93))
    pel('tasset_flash','H',chisel('z',72.6,75.28,[(41,178),(43.4,180.3),(49,192.9),(46.6,190.1)],.89,.96))
    pel('hip_return','J',chisel('z',59,71.6,[(10,171),(31,166),(36,171),(32,178),(12,184)],.9,.89))
    pel('belt_trim','S',chisel('z',70.5,76,[(16.4,162.4),(26.3,160.5),(26,162.4),(17,164.8)],.91,.92))
    pel('abductor','G',chisel('z',57,64.5,[(11.7,176),(31,171.7),(34,175),(29,185),(21.4,186.3),(14,182.4)],.9,.88).cut(C('z',55,68,22,188,3.42)))
    pel('rear_skirt','B',chisel('z',15.8,24,[(6.1,158.6),(29.6,157.6),(37,165),(36,177),(25,179),(7,172)],.9,.9))
    pel('rear_skirt_plate','J',chisel('z',15.18,19,[(9,160),(28,159),(34,165),(34,173),(26,175),(9,170)],.92,.9))
    pel('rear_skirt_light','H',chisel('z',14.86,17,[(13,163),(24,162.4),(24,163.8),(13.7,164.6)],.95,.99))
    core('sacrum','W',chisel('z',14.7,21,[(-8.5,158.7),(8.5,158.7),(5.6,182.8),(0,185),(-5.6,182.8)],.89,.91))
    core('sacrum_port','K',hex_plate('z',14.4,17,-4,4,163,170,.9,.9))
    pel('sacral_wing','B',chisel('z',13.8,20,[(8.4,161.4),(30,158.4),(36.6,166),(35.6,178.8),(29,177.6),(8.4,172.2)],.91,.95))
    pel('sacral_seam','J',chisel('z',13.5,16,[(11,163.4),(29.6,160.3),(30.1,161.5),(11,164.8)],.92,.94))
    pel('sacral_marker','H',chisel('z',13.28,16,[(22.8,172.1),(29.3,173.8),(30,175.2),(23.3,173.6)],.9,.96))
    core('lumbar_fold','W',chisel('z',13.2,20,[(-5.5,168),(5.5,168),(6.3,183.6),(3,191),(-3,191),(-6.3,183.6)],.91,.97))
    core('lumbar_recess','G',hex_plate('z',12.8,15,-3.5,3.5,177,184,1,1))
    # Hip clevis & M4-reinforced hip_pin
    h=d.family('thigh',True)
    way=slot('x',0,44,206,34,50,0,2.82)
    throat=B(8,36,176,196,25,52)
    hole=C('z',12,72,22,188,3.24)
    for n,(g,c,obj) in list(d.shapes.items()):
        if g=='waist' and n=='hip_casting':
            d.shapes[n]=(g,c,obj.cut(throat,mirror(throat),hole,mirror(hole)))
    for z,Z in [(19,25),(52,58)]:
        pel('hip_clevis_'+str(z),'K',slot('z',z,Z,22,177,0,11,8).cut(hole))
    pel('hip_pin','S',C('z',19.5,57.5,22,188,2.95))
    h('upper_joint','K',slot('z',25.45,51.55,22,188,0,18,8.7).cut(way,hole))

    # 2. ATHLETIC 3D CURVED-PROW TAPERED PEARL-WHITE THIGHS (strictly Z<=58.45 to clear knee_grate!)
    h('femur','W',loft('y',[
        (198,octa(11,33,24,50,5)),(206,octa(4.4,39.6,20,55,7)),
        (223,octa(6.8,37.2,20,53,7)),(241,octa(13,32,22,52,5)),(252,octa(9,35,21,52,6))]).cut(way))
    # Smooth curved-prow front thigh muscle plate (proud along X=21, high-poly curved taper on sides!)
    # Ruled stations preserve the thigh facets without spline overshoot at the root.
    h('quad','W',engrave(loft('x',[
        ( 7.5,[(202.0,44.0),(248.0,44.0),(248.0,51.5),(202.0,52.0)]),
        (10.8,[(201.0,44.0),(248.5,44.0),(248.5,54.2),(201.0,54.8)]),
        (14.0,[(200.0,44.0),(249.0,44.0),(249.0,56.5),(200.0,57.2)]),
        (17.8,[(199.4,44.0),(249.6,44.0),(249.6,57.8),(199.4,58.1)]),
        (21.5,[(199.0,44.0),(250.0,44.0),(250.0,58.2),(199.0,58.4)]),
        (25.2,[(199.4,44.0),(249.6,44.0),(249.6,57.8),(199.4,58.1)]),
        (29.0,[(200.0,44.0),(249.0,44.0),(249.0,56.5),(200.0,57.2)]),
        (32.5,[(201.0,44.0),(248.5,44.0),(248.5,54.0),(201.0,54.5)]),
        (36.0,[(202.0,44.0),(248.0,44.0),(248.0,51.0),(202.0,51.5)])]),
        seam_cut('z',56.8,58.8,(13.5,219.5),(31.5,221.5),0.85),
        seam_cut('z',56.8,58.8,(15.5,231.0),(29.5,232.8),0.85)))
    h('quad_ridge','W',chisel('z',50.1,58.64,[(7.8,205),(12.2,199.7),(21,201.8),(20.1,222.4),(15,235.6),(12,239.5),(8.2,228.7)],.97,.91))
    h('quad_channel','G',chisel('z',55.1,58.68,[(19,202.2),(20,202),(19.6,221),(15.2,236),(14.3,236.3),(18.4,219.8)],.96,.96))
    h('quad_inset','K',chisel('z',52,58.45,[(13.8,229),(20,232.8),(30.8,228.3),(29.2,249.4),(16,250)],.96,.94))
    h('quad_tile','W',chisel('z',49.7,58.68,[(21,200.5),(30,201),(35.1,209),(32.3,223.8),(28.6,230.4),(21,232.1)],.92,.93))
    for i in range(4):
        h('knee_ratchet'+str(i),'G',hex_plate('z',56,58.66,17.2,27.3,233+i*4.1,236.5+i*4.1,.55,.64))
    h('knee_cuisse','W',chisel('z',51,58.7,[(29.7,231),(34,225),(32.3,246),(28,248)],.86,.93))
    h('thigh_return','W',chisel('z',47,57,[(11.3,199.4),(14.1,194.3),(30.5,194.5),(33,202.3),(30,209.6),(11.8,206)],.94,.9).cut(C('z',46,59,22,188,8.6)))
    h('femur_bead','G',chisel('z',56.6,58.73,[(10,221.6),(16.4,226.7),(22.5,225.7),(27,227.5),(32,220.5),(27,229.1),(22.3,227),(16,228)],.93,.98))
    h('quad_stud','G',hex_nut('z',56,58.9,28.5,225.9,.9,.39))
    h('outside_buttress','S',chisel('z',39.0,52.0,[(32,202),(37,207),(37,225),(34,239),(31,241),(30,215)],0.84,0.94))
    h('outside_thigh','W',chisel('z',43.0,55.2,[(33,207),(38,211),(37,222),(32,246),(30,241)],0.84,0.94))
    h('induction','K',hex_plate('x',34.0,38.2,207,227,38.5,49.5,2.0,1.8,0.84,0.95))
    h('inner_vent','K',panel('x',5.8,11,209,226,27,48,2).cut(way))
    for i in range(3):
        y=210+5*i
        h('quad_louvre'+str(i),'S',profile('x',37.9,38.6,[(y,40),(y+2,40),(y+4,48),(y+2,48)]))
        h('inlet_vane'+str(i),'S',B(5.45,7,y+1,y+3,38,46))
    h('quad_chamfer','W',chisel('z',44.0,56.8,[(6,203),(12,200),(11,216),(16,239),(13,244),(8,227),(4,212)],0.82,0.94))
    h('quad_sweep','W',chisel('z',49.0,57.2,[(31,199),(39.8,205),(39.9,211),(33,228),(30,244),(28,241),(33,210)],0.82,0.94))
    h('hip_duct','K',chisel('z',54.5,58.5,[(34,203),(39,206),(39,211),(33,223),(32,218)],0.80,0.95))
    for i in range(3):
        x=34.3-i*.84
        h('hip_fin'+str(i),'S',profile('z',57.2,58.7,[(x,206+4*i),(x+4,207+4*i),(x+3.3,209+4*i),(x-.2,208+4*i)]))
    h('femur_stripe','S',chisel('z',56.0,58.6,[(8,204),(10.5,201),(11,219),(14,232),(11,227),(8,213)],0.76,0.95))
    h('knee_piston','S',C('y',203,262,22,34,7).cut(way))
    h('servo','S',C('y',208,244,17,22.5,3.2))
    h('servo_b','S',C('y',209,242,27,22.8,2.6))
    for i,y in enumerate((208,236)):
        h('servo_gland'+str(i),'K',mech_drum('y',y,y+6,17,23,4.3,grooves=1,g_depth=0.45,g_width=0.9))
        h('servo_bgland'+str(i),'K',C('y',y+1,y+5,27,22.8,3.6))
    h('knee_ring','K',mech_drum('x',29,38,243,34,10.2,grooves=2,g_depth=0.75,g_width=1.1).cut(way))
    h('knee_ring_bead','S',hex_nut('x',37.5,38.55,243,34,7.6,0.0).cut(way))
    h('knee_keel','K',panel('y',246,261,13,30,20,51,4).cut(way))
    h('knee_cover','W',hex_plate('z',43,56.2,10,35,242,259,4.5,4.0,0.84,0.92))

    # 3. CONCEPT-ART LAYERED DARK-FRAME WARRIOR SHINS WITH BOLDLY EXPOSED TANDEM TIRES!
    sh=d.family('shin',True)
    sh('calf','K',bevel('y',201,316,.7,44.6,10,64,6,2).cut(
        B(5,39,200,264,18,59),C('x',0,48,206,34,2.65),C('y',200,251.55,21,76,23.25)))
    bell=profile('z',18,59,[(3.48,198),(40.52,198),(40.52,214),(39,229),(5,229),(3.48,214)])
    for side,k in SIDES:
        n='calf_'+k
        g,c,body=d.shapes[n]
        d.shapes[n]=(g,c,body.cut(bell if side==1 else mirror(bell)))
    sh('slide_pin','S',C('x',1,44,206,34,2.5))
    # Heavy enclosed chamfered dark-gunmetal mechanical knee-collar (replaces thin flimsy wire bridge!)
    knee_pin_bore=C('x',0,48,206,34,2.65)
    knee_deck_bore=C('y',200,251.55,21,76,23.25)
    sh('bridge','K',chisel('y',199.1,202.0,[(1.4,59.5),(43.2,59.5),(43.2,65.2),(38.5,66.2),(6.0,66.2),(1.4,65.2)],0.88,0.96).fuse(
        B(1.4,3.35,199.1,212.0,22.0,61.5),
        B(40.65,43.2,199.1,212.0,22.0,61.5),
        B(4.5,39.5,199.2,204.5,10.8,17.6)).cut(knee_pin_bore,knee_deck_bore))
    sh('knee_collar_cap','S',hex_nut('x',42.4,44.2,206,34,5.4,2.65))
    sh('knee_collar_in','S',hex_nut('x',0.6,2.0,206,34,5.0,2.65))
    sh('front_axial_stop','K',panel('y',199,201.5,15,27,59.1,82,3))
    sh('stop_disc','S',hex_nut('y',198.5,201.5,21,76,4.8,0.0))
    sh('deck_axis','G',C('y',200,264,21,76,2.6))
    sh('calf_reveal','G',panel('x',44,45,247,281,12,48,4))
    sh('ankle_block','W',panel('y',304,316.52,4,42,14,59,6))
    for z,y in enumerate([235,292]):
        sh('journal'+str(z),'G',C('x',40,63.0,y,24.6,3.0).cut(C('x',55,64,y,24.6,2.0)))

    # COHESIVE COBALT-BLUE CONTOURED TANDEM FENDER (seamless blue semi rear deck + boldly exposed tandem Ø49.2 mm tires!)
    def fender_prof(z_top, y_f, y_r, z_lo=56.0):
        return [(y_f,z_lo),(y_f,z_top-11.0),(y_f+14.0,z_top),(255.0,z_top),(290.0,z_top-2.0),
                (y_r-8.0,z_top-8.5),(y_r,z_lo+8.5),(y_r,z_lo),(y_r-6.5,z_lo-1.8),
                (302.0,57.5),(270.0,57.5),(263.5,54.8),(257.0,57.5),(220.0,57.5),(y_f+10.0,z_lo-1.8)]
    sh('rear_wing','B',engrave(curved_loft('x',[
        (41.7, rounded_poly(fender_prof(81.8, 201.0, 315.5, 56.0), 2.2, 4)),
        (46.2, rounded_poly(fender_prof(81.2, 201.5, 315.0, 56.1), 2.2, 4)),
        (50.5, rounded_poly(fender_prof(80.5, 202.0, 314.5, 56.2), 2.2, 4)),
        (55.8, rounded_poly(fender_prof(75.5, 204.5, 312.5, 56.8), 2.0, 4)),
        (58.8, rounded_poly(fender_prof(69.5, 208.0, 310.0, 57.8), 1.8, 4))]),
        seam_cut('x',54.0,59.5,(260,59),(264,76),0.85)).cut(C('y',200,251.55,21,76,23.25)))
    # Bold chamfered & curved Bright Titanium-White (W) angular tandem wheel-arch flares over both rear axles
    sh('arch_bead','W',profile('x',46.5,59.8,rounded_poly([
        (202.0,54.5),(213.0,54.5),(220.0,59.5),(302.0,59.5),(310.0,54.5),(314.5,54.5),
        (314.5,61.5),(304.0,65.2),(221.0,65.2),(211.0,61.5),(202.0,61.5)], 1.8, 4)))
    sh('fender_rib','K',chisel('x',55.5,59.8,[(210,63.5),(254,63.5),(260,68.5),(253,74.5),(216,74.5),(210,70.0)],0.80,0.94))
    sh('wing_marker_base','L',hex_plate('x',57.8,60.3,215,249,65.8,72.8,2.0,1.6,0.82,0.95))
    sh('wing_marker','K',hex_plate('x',59.2,60.7,220,244,68.2,70.4,1.2,0.8,0.75,0.95))
    sh('wing_insert','B',chisel('z',76.5,82.6,[(44.8,208),(54.5,214),(56.5,232),(50.5,254),(44.8,254)],0.84,0.94))
    sh('wing_glow','K',hex_plate('z',81.2,83.0,45.5,53.2,216.0,224.0,1.2,1.2,0.82,0.95))
    sh('running_glass','L',hex_plate('z',82.2,83.6,46.8,51.8,217.2,222.8,0.8,0.8,0.74,0.95))
    sh('wing_chevron','W',chisel('z',76.5,81.8,[(44.5,248),(55.0,226),(57.5,229),(56.0,248),(50.0,260)],0.80,0.94))
    sh('wing_fold','B',chisel('z',79.5,82.5,[(46.0,252),(56.0,235),(56.0,248),(50.5,258)],0.80,0.94))
    sh('calf_rim','K',chisel('z',74.0,80.4,[(43,254),(55,254),(51,262),(42,262)],0.82,0.94))
    for i in range(4):
        sh('rear_gill'+str(i),'G',chisel('x',57.2,59.6,[(265+6.5*i,64.5),(268.2+6.5*i,64.5),(270.8+6.5*i,72.5),(267.6+6.5*i,72.5)],0.75,0.95))
    sh('inner_vane','D',hex_plate('x',.25,3.2,253,293,22,46,4.0,4.0,0.86,0.95))
    for i in range(4):sh('inner_slat'+str(i),'S',B(.15,3.2,257+7*i,260+7*i,27,42))
    sh('servo_back','K',bevel('z',6.5,12,7,40,213,299,5,1))
    sh('calf_spine','B',chisel('z',4.2,8.5,[(9,215),(37,217),(33,272),(31,298),(12,291)],0.84,0.94))
    sh('heel_lens','K',hex_plate('z',3.2,6.5,14,33,223,236,2.2,2.0,0.84,0.95))
    sh('heel_glass','L',hex_plate('z',2.6,5.5,16,31,225,234,1.6,1.4,0.76,0.95))
    sh('calf_vent','K',hex_plate('z',3.4,7.2,12,33,246,278,2.0,2.0,0.86,0.95))
    for i in range(6):sh('calf_louvre'+str(i),'G' if i in (1,4) else 'K',B(13,32,248+5*i,251+5*i,2.1,5.2))

    # 4. COHESIVE CO-LEVEL COBALT-BLUE DECK + LAYERED V-CHEVRON ROBOT GREAVES!
    sh('calf_trim','B',chisel('z',61.0,74.5,[(2.5,253),(39.5,253),(41.0,276),(34.5,307),(11.0,308),(2.5,295)],0.86,0.94))
    sh('shin_face','B',curved_loft('x',[
        ( 6.0,[(255.0,70.0),(306.0,70.0),(304.0,75.0),(256.0,75.5)]),
        ( 9.8,[(254.5,70.0),(307.0,70.0),(305.8,77.8),(255.0,78.2)]),
        (13.5,[(254.0,70.0),(308.0,70.0),(307.0,80.0),(254.0,80.5)]),
        (17.6,[(253.7,70.0),(308.3,70.0),(307.6,81.1),(253.7,81.4)]),
        (21.8,[(253.5,70.0),(308.5,70.0),(308.0,81.6),(253.5,81.8)]),
        (26.0,[(253.7,70.0),(308.3,70.0),(307.6,81.1),(253.7,81.4)]),
        (30.2,[(254.0,70.0),(308.0,70.0),(307.0,80.0),(254.0,80.5)]),
        (34.0,[(254.5,70.0),(307.0,70.0),(305.8,77.8),(255.0,78.2)]),
        (37.8,[(255.0,70.0),(306.0,70.0),(304.0,75.0),(256.0,75.5)])]))
    # The shin tapers in section as well as in elevation. A long break in
    # the centre reveals the ribbed black piston below the two blue shells.
    sh('shin_track','K',chisel('z',78,82.45,[(12,256),(31,256),(28,295),(23,302),(14.2,296)],.97,.96))
    for i in range(6):
        y=266.5+5*i
        sh('shin_rib'+str(i),'G',hex_plate('z',81,83.3,16.6,27.6,y,y+4.4,.87,.84))
    sh('shin_glow','L',hex_plate('z',82,83.65,17.8,26.2,267.8,270.1,.74,.7))
    for i,sign in enumerate([-1,1]):
        x=lambda u:22+sign*u
        def rib(z,a,b,pts,fa=.94,fb=.9):return chisel('z',a,b,[(x(u),v) for u,v in pts],fa,fb)
        sh('shin_chevron'+str(i),'W',rib(0,74.4,84.6,[(.1,253),(16.6,253.1),(13.7,259.8),(8.4,265.7),(.1,264.6)]))
        sh('greave'+str(i),'B',loft('y',[(y,octa(*sorted([x(u),x(v)]),lo,hi,r)) for y,u,v,lo,hi,r in [
            (253.6,15.3,20.2,71,82,1.7),(267,8,20.5,72,84.5,3.6),(281,6.8,18.8,72.5,84.2,2.5),(296,6,18,70,82.3,2.5),(311,11,17.4,68,77,2)]]))
        sh('shin_flank'+str(i),'J',rib(0,77,84.7,[(10,269),(20,259),(18.4,266),(11,277.6),(10,286.8),(7.4,283.3)]))
        sh('shin_jaw'+str(i),'B',rib(0,71,84.65,[(9.6,290),(16.3,278),(18.3,282),(15.5,301),(11.2,309.9),(9.1,299.5)]))
        sh('shin_plate'+str(i),'W',rib(0,75,84.8,[(.1,294.5),(6,291.6),(10.3,300),(10,308),(.1,306.7)]))
        sh('shin_fix'+str(i),'G',hex_nut('z',81.4,85.1,x(12.2),293,1.04,.36))
    sh('shin_return','G',hex_plate('z',76,84.92,18,26,258,263,.76,.64))
    sh('shin_scoop','K',hex_plate('z',77,84.95,16,28,304,306,.5,.46))

    sh('shin_side','B',curved_loft('z',[
        (71.0,rounded_poly([(41.0,265),(52.5,263),(56.8,270),(55.5,297),(50.5,305),(41.0,303)], 2.0, 4)),
        (75.0,rounded_poly([(41.0,265.5),(52.0,263.5),(56.0,270.5),(54.8,296.5),(50.0,304.5),(41.0,302.5)], 2.0, 4)),
        (79.0,rounded_poly([(41.0,266),(51.5,264),(55.2,271),(54.0,296),(49.5,304),(41.0,302)], 2.0, 4)),
        (82.4,rounded_poly([(42.8,268),(50.2,268),(52.8,274),(51.8,294),(48.2,300),(42.8,299)], 1.6, 4))]))
    sh('shin_side_accent','W',chisel('z',79.5,82.8,[(42.5,267),(51.2,267),(53.5,275),(43.0,279)],0.80,0.95))
    sh('shin_mark0','K',hex_plate('z',81.6,82.9,44.5,51.2,282.5,294.5,1.2,1.2,0.82,0.95))
    sh('shin_mark1','L',hex_plate('z',82.2,83.2,46.0,49.8,285.0,292.0,0.8,0.8,0.74,0.95))
    # Relief over the two wheels follows the old paired shin rails.
    sh('shin_outer_spar','W',chisel('z',79,85.6,[(37.7,263),(45.5,257),(48,266.5),(44.9,276.3),(44,291),(38,300),(36.2,296),(39.1,275)],.92,.87))
    sh('shin_flute','G',chisel('z',80,85.88,[(39.5,272),(43.4,267.3),(42.4,276.7),(39.4,290.2)],.91,.94))
    sh('shin_inside','J',chisel('z',74,85,[(2.5,255),(9.3,262.5),(13.5,283),(8.4,303.1),(5.5,291.4)],.91,.94))
    sh('shin_rail','S',chisel('z',77,85.55,[(2.5,258),(6.3,268),(8.4,286),(5.5,295.2),(3.4,278)],.96,.91))
    sh('greave_toe','W',chisel('z',78,85.4,[(15,290.4),(29,290.4),(31.8,308.2),(13,308.2)],.96,.91))
    sh('greave_gasket','G',hex_plate('z',83.5,85.71,18.2,26.2,293,303.6,.73,.8))
    sh('greave_tab','W',hex_plate('z',84.6,85.91,18.9,25.5,293.81,302.8,.68,.71))
    for i,x in enumerate((15.5,29.1)):
        sh('greave_bolt'+str(i),'G',hex_nut('z',82,85.92,x,305,.79,.28))
    # Framed recessed piston bank on the rear of each calf.
    sh('calf_heel','W',chisel('z',2.21,8,[(6.4,238),(13,241),(32,241),(38,239),(33,251.5),(12.5,251.4)],.91,.97))
    sh('calf_socket','G',hex_plate('z',1.95,6,15.2,30.2,242.1,248.4,.82,.9))
    for j,x in enumerate((9,34.4)):
        sh('calf_stay'+str(j),'S',C('y',246,290,x,5.4,2.5))
        sh('calf_gland'+str(j),'G',mech_drum('y',271,287,x,5.3,3.5,grooves=3))
    sh('heel_catch','W',chisel('z',2,9,[(8,278),(36,278),(31,295),(15,295)],.86,.95))
    sh('heel_pawl','K',hex_plate('z',1.4,6,15,30,282,291,1,1))
    sh('ankle_shell','B',chisel('z',60.0,73.5,[(41,296),(52,302),(54,310),(49,315),(41,315),(37,308)],0.84,0.94))
    sh('inside_calf','W',chisel('x',.3,4.2,[(245,32),(255,22),(292,26),(306,50),(296,61),(255,61)],0.86,0.94))
    sh('shin_frame','K',chisel('x',4.0,9.0,[(252,68),(261,81.5),(290,81.5),(304,72),(279,73)],0.84,0.94))
    sh('ankle_bevel','B',hex_plate('y',307,316,5,39,46,66,3.5,3.5,0.86,0.94))
    for i in range(3):sh('ankle_port'+str(i),'S',B(12+i*7,17+i*7,310,312,65,67))

    # RAZOR-SHARP CHISELED HEXAGONAL/CHEVRON KNEECAP (Robot) / Ø44 mm SUPER MODE 5TH-WHEEL (Truck)
    def knee(n,c,shape):
        if n=='knee_plate':shape=shape.cut(C('y',199,254,21,76,2.92))
        d.both('knee',n,c,shape)
    # 5. CONCEPT-ART HIGH-RISING SPLIT V-COLLAR KNEE ARMOR (Dark knee piston core + twin vertical amber slits + White V-wings!)
    knee('knee_plate','K',bevel('z',72,81.2,2.4,39.6,202,251,4,1))
    knee('knee_guard','K',curved_loft('x',[
        ( 6.0,[(207.5,67.5),(245.0,67.5),(245.0,73.2),(207.5,73.2)]),
        ( 9.5,[(206.0,64.8),(246.5,65.0),(246.5,73.1),(206.0,73.1)]),
        (13.0,[(204.5,62.2),(248.0,62.5),(248.0,73.0),(204.5,73.0)]),
        (17.0,[(203.5,60.6),(249.0,60.9),(249.0,73.0),(203.5,73.0)]),
        (21.0,[(203.0,59.8),(249.5,60.2),(249.5,73.0),(203.0,73.0)]),
        (25.0,[(203.5,60.6),(249.0,60.9),(249.0,73.0),(203.5,73.0)]),
        (29.0,[(204.5,62.2),(248.0,62.5),(248.0,73.0),(204.5,73.0)]),
        (32.5,[(206.0,64.8),(246.5,65.0),(246.5,73.1),(206.0,73.1)]),
        (36.0,[(207.5,67.5),(245.0,67.5),(245.0,73.2),(207.5,73.2)])]))
    # A recessed ratchet and two brass runners sit between white V returns.
    # Stations follow the cylindrical swept volume of the other face, the hitch.
    knee('knee_slot','D',chisel('z',59.17,65,[(14.5,206),(27.5,206),(26,237),(16,237)],.95,.96))
    for i in range(6):
        y=207.1+i*4.16
        knee('ratchet_face'+str(i),'G',hex_plate('z',59.16,62,17.45,24.55,y,y+3.41,.55,.54))
    for i,sig in enumerate((-1,1)):
        def u(dx):return 21+sig*dx
        def course(key,col,stations):
            knee(key+str(i),col,loft('x',sorted((u(dx),octa(y,Y,z,Z,k)) for dx,y,Y,z,Z,k in stations)))
        course('rail_socket','K',[(3.9,205,229,59.3,67,.76),(8,202.8,236,60,69,.7),(12,211,234,62.6,72,1.34)])
        course('prong','H',[(5.6,204,225,59.28,63,.56),(7.75,204,225,59.95,64,.56)])
        course('outer_knee','B',[(6.8,223,246,60,70,1),(12.6,217,245,63.2,72,1),(17.76,208,236,68.3,74,1.7)])
        course('wing_chime','W',[(.15,230,249,59.15,67,.67),(6.7,228,249,59.18,66,.87),(11.3,221,233,61.55,68,1.1),(16.1,209.6,226.5,65.5,72,1.22),(18.22,209.3,220.7,69.5,74,1.1)])
        course('inset_edge','G',[(8.4,230,231,60.33,62,.2),(14.7,221,221.9,64.23,68,.2)])
        knee('guard_stud'+str(i),'G',hex_nut('z',59.11,63,u(4.4),246,.81,.3))
    knee('cap_lock','W',hex_plate('z',59.16,64,15.4,26.6,231.4,249,1.6,1.6))
    knee('guard_channel','G',hex_plate('z',59.12,62,17.3,24.7,235,244,.64,.79))
    knee('guard_tile','W',hex_plate('z',59.09,62,17.85,24.15,235.7,243.3,.65,.6))
    knee('hitch_plinth','K',hex_plate('z',80.2,82.6,3,37,206,247,4.2,4.2,0.88,0.95))
    plate=engrave(
        C('z',82.0,87.2,0,226,22.0).intersect(B(1.0,25.5,201,251,81,88.5))[0].cut(
            C('z',81,89,0,226,4.2),profile('z',81,89,[(0,226),(3.5,226),(10.5,250),(0,250)])),
        seam_cut('z',86.3,87.6,(5.5,226.0),(21.5,226.0),0.9),
        seam_cut('z',86.3,87.6,(4.2,221.5),(15.5,210.5),0.9))
    knee('fifth_wheel','K',plate)
    knee('hitch_ring','S',C('z',86.6,87.6,0,226,18.5).cut(C('z',86,88,0,226,14.5)).intersect(B(1.2,24,203,249,86,88))[0].cut(
        profile('z',85,89,[(0,226),(4.5,226),(11.0,250),(0,250)])))
    for i,(hx,hy) in enumerate(((14.0,224.0),(7.5,212.0),(14.8,237.5))):
        knee('hitch_bolt'+str(i),'S',hex_nut('z',86.4,87.7,hx,hy,1.45,0.48))

    # CHISELED ANGULAR MECHA COMBAT BOOTS (36 mm tuck, dead-flat sole Y=341.0 -> 37+ mm stability!)
    # Sculpted cybernetic semi rear bumper, diffuser slats & tow shackles recessed cleanly <= Y=340.95!
    f=d.family('foot',True)
    toe=d.family('toe',True)
    f('boot','W',loft('y',[(319,octa(13,39,17,65,5)),(324,octa(3,44,11,72,5.5)),(327.3,octa(1,45,10,74.5,5))]))
    f('instep','K',loft('y',[(319.6,octa(14.2,31,56,69.4,2.3)),(323.6,octa(11.8,33.2,58,75.8,2.1)),(327.35,octa(11.5,33.5,60,82,2.2))]))
    for i in range(3):
        y=321+2.3*i
        f('instep_rib'+str(i),'G',hex_plate('z',66,74.1+3.7*i,16,29,y,y+1.72,.6,.56))
    f('heel_box','K',bevel('y',324,341,1,44,4.2,45.8,4,1.1).cut(
        B(4.5,40.5,340.25,341.5,9.5,39.5)))
    # Sculpted semi rear bumper bar, vertical diffuser fins, DOT bar & machined recovery bolts (flush <= 340.92!)
    f('rear_bumper_bar','S',hex_plate('y',339.7,340.92,5.2,39.8,19.0,26.8,1.8,1.5,0.84,0.95))
    f('rear_plate','G',hex_plate('y',339.7,340.88,8.5,36.5,28.8,38.2,1.8,1.6,0.84,0.95))
    for i in range(3):
        f('rear_diffuser'+str(i),'K',B(10.5+9.5*i,14.5+9.5*i,339.9,340.92,29.5,37.5))
    for i,rx_pos in enumerate((7.8,37.2)):
        f('rear_bolt'+str(i),'K',hex_nut('y',340.0,340.95,rx_pos,22.9,1.75,0.6))
    f('rear_dot_frame','K',hex_plate('y',339.7,340.85,9.5,35.5,10.5,16.8,1.4,1.2,0.84,0.95))
    f('rear_dot','R',hex_plate('y',340.0,340.94,11.5,33.5,12.0,15.3,1.0,0.8,0.75,0.95))
    f('rear_cheek','B',loft('y',[(319,octa(34,49,35,58,4)),(327,octa(38,64,31,68,5)),(340,octa(45,65,32,64,4))]))
    f('heel','K',profile('x',37,63,[(324,14),(333,5),(340,5),(340,39),(324,39)]))
    f('heel_hub','K',mech_drum('x',60,64,332,23,8,grooves=1,g_depth=0.6,g_width=1.0))
    f('heel_cap','S',hex_nut('x',63,65.1,332,23,5.2,1.8))
    # Gold/amber louvered rear truck exhaust/tail clusters (flush <= Y=340.95 for dead-flat robot soles!)
    f('tail_cluster','K',hex_plate('y',338.8,340.6,46,64,39,59,2.2,2.2,0.86,0.95))
    for jl in range(3):
        f('rear_louver'+str(jl),'L',hex_plate('y',339.8,340.95,47.2,62.8,49.0+3.0*jl,51.2+3.0*jl,0.8,0.6,0.78,0.95))
    f('brake','R',hex_plate('y',339.8,340.95,47.5,54.5,41.2,47.2,1.1,1.1,0.78,0.95))
    f('brake2','R',hex_plate('y',339.8,340.95,55.5,62.5,41.2,47.2,1.1,1.1,0.78,0.95))
    f('mudflap','S',hex_plate('y',338.4,340.8,47,63,25,35,1.6,1.2,0.84,0.95))
    # Sloped armored white instep bridge
    f('ankle_cowl','W',loft('z',[
        (59,octa(5,42,321,327.5,2.5)),(67,octa(6,43,318.5,327.5,2.5)),(74.2,octa(11,39,320,327.5,2.5))]))
    f('instep_inlet','K',hex_plate('y',318.8,324.0,16.5,29.5,64.5,73.0,1.6,1.4,0.82,0.95))
    f('instep_vent','S',hex_plate('z',72.0,75.0,17,29,321.5,326.2,1.4,1.0,0.76,0.95))
    f('sole_slider','G',B(3,42,329,339,5.0,45.5))

    recess=B(9.65,35.35,328.6,339.4,4.0,76)
    drill=C('x',-1,68,334,42.5,2.31)
    window=B(.1,45,327.8,346,46.0,95).fuse(B(43,52,327.8,346,58.0,93))
    for n,(g,c,obj) in list(d.shapes.items()):
        if g.startswith('foot'):
            tools=[recess,drill,window]
            d.shapes[n]=(g,c,obj.cut(*(tools if g.endswith('R') else list(map(mirror,tools)))))
    f('toe_pin','S',C('x',2,43,334,42.5,2.02))

    # 6. HEAVY DARK-GUNMETAL & PEARL-WHITE SPLIT-CLAW MECHA WEDGE BOOTS (dead-flat Y=341.0 sole!)
    toe('sole_tongue','K',panel('z',4.5,52.0,10,35,329,339,1.0).cut(slot('x',6,38,334,6.5,0,36.0,2.35)))
    toe('toe','K',engrave(loft('z',[
        (46.5,[( 3.0,328.3),(42.5,328.3),(44.0,331.5),(44.0,340.5),(39.5,341.0),( 6.0,341.0),( 2.0,340.5),( 2.0,331.5)]),
        (56.0,[( 4.8,328.2),(40.8,328.2),(43.2,332.5),(43.2,341.0),(38.5,341.0),( 7.0,341.0),( 2.5,341.0),( 2.5,332.5)]),
        (66.5,[( 8.0,331.2),(37.5,331.2),(40.5,335.5),(40.5,341.0),(36.0,341.0),( 9.5,341.0),( 5.2,341.0),( 5.2,335.5)]),
        (75.0,[(11.5,335.8),(34.0,335.8),(36.8,338.2),(36.8,341.0),(33.0,341.0),(12.5,341.0),( 8.8,341.0),( 8.8,338.2)])]),
        seam_cut('z',73.8,75.4,(11.5,338.2),(34.0,338.2),0.8)))
    toe('toe_fairing','K',loft('z',[
        (58.5,octa(33.5,43.2,329.0,339.5,2.4)),
        (66.5,octa(34.0,47.5,332.0,340.6,2.4)),
        (74.8,octa(33.5,43.0,336.5,341.0,2.2))]))
    toe('toe_crease','B',chisel('x',39.0,43.5,[(330.5,62),(334,67.5),(340,73.5),(335.5,73.5)],0.78,0.95))
    toe('toe_lip','G',loft('x',[
        ( 9.5,[(329.5,51.0),(332.5,63.0),(336.2,73.8),(338.2,73.8),(336.0,62.0),(332.5,51.0)]),
        (22.8,[(328.2,49.5),(330.2,61.5),(334.5,74.5),(337.2,74.5),(334.8,61.0),(331.5,50.0)]),
        (36.0,[(329.5,51.0),(332.5,63.0),(336.2,73.8),(338.2,73.8),(336.0,62.0),(332.5,51.0)])]))
    toe('toe_notch','K',profile('y',328.2,329.2,[(13,54),(30,54),(29,56),(14,56)]))
    # Two swept instep plates taper to a split metallic toe. Keep the 341 sole.
    for i,side in enumerate([-1,1]):
        x=lambda w:22.8+side*w
        toe('boot_cheek'+str(i),'G',loft('z',[
           (48,octa(*sorted([x(6),x(18.5)]),328.22,335.5,1.3)),
           (60,octa(*sorted([x(7),x(18)]),328.28,337.5,1.8)),
           (68,octa(*sorted([x(4.6),x(15.5)]),330.2,339.6,1.5)),
           (76,octa(*sorted([x(4.3),x(13.2)]),335,340.9,1.35))]))
        toe('boot_claw'+str(i),'W',loft('z',[
           (59,octa(*sorted([x(6.5),x(10.8)]),328.21,332,1)),
           (68,octa(*sorted([x(3.5),x(11.6)]),329.9,336,1)),
           (77.5,octa(*sorted([x(3.3),x(10.5)]),334.8,340.8,1.45))]))
    toe('toe_spine','K',loft('z',[(48,octa(16,29,328.3,332,1)),(62,octa(16.8,28.5,328.46,334.1,1.3)),(73,octa(18,27.6,334.3,338.7,1))]))
    toe('toe_grip','K',hex_plate('z',73.4,75.6,15.0,30.5,335.5,340.8,1.8,1.2,0.82,0.95))
    toe('toe_tread','G',hex_plate('z',73.2,75.2,10.5,35.0,336.2,338.8,1.6,1.0,0.82,0.95))
    for j in range(3):toe('toe_rib'+str(j),'S',B(16.8,28.8,336.0+j*1.6,337.0+j*1.6,75.2,76.2))
    for j,x in enumerate([8.5,31.2]):
        toe('toe_bar'+str(j),'W',chisel('x',x,x+5.8,[(328.4,49.0),(329.4,59.5),(334.8,74.4),(337.4,74.4),(332.4,55.5),(331.6,49.0)],0.78,0.95))
    toe('toe_inlay','K',chisel('x',15.5,30.0,[(328.4,53.5),(331.2,64.5),(332.6,64.5),(330.8,53.5)],0.80,0.95))
    toe('toe_amber','L',hex_plate('y',328.6,330.4,17.5,28.0,57.5,60.8,1.0,0.8,0.74,0.95))
    toe('bumper_bevel','K',profile('x',5,40,[(337,46.5),(340,47.5),(341,52),(341,62),(338,69)]))
    toe('tail_recess','K',hex_plate('y',339.8,340.9,8,38,52,61,2.0,1.6,0.84,0.95))
    toe('tail_reflector','L',hex_plate('y',340.4,340.95,11,35,55,58,1.2,0.8,0.75,0.95))

    # Centred ankle pivot, deck_axis bore, and two-position shin lock latch (unchanged precision kinematics!)
    socket=C('z',20,51,22,318,8.6)
    drill=C('z',0,108,22,318,2.78)
    for n,(g,c,shp) in list(d.shapes.items()):
        if g[:4]=='shin' and bounds(shp)[1,1]>=308:
            d.shapes[n]=(g,c,shp.cut(*((socket,drill) if g=='shinR' else (mirror(socket),mirror(drill)))))
        if g[:4]=='foot':
            tools=[drill,C('z',9,20.32,22,318,8.22),C('z',50.68,61,22,318,8.22)]
            d.shapes[n]=(g,c,shp.cut(*(tools if g=='footR' else list(map(mirror,tools)))))
    f('ankle_eye','G',slot('z',20.4,50.6,22,318,0,1.2,8.15).cut(drill))
    for i,z in enumerate((13,51)):
        sh('ankle_boss'+str(i),'W',slot('z',z,z+7,22,311,0,7,7.8).cut(drill))
    sh('ankle_pin','S',C('z',13,58,22,318,2.45))

    for n,(g,c,shp) in list(d.shapes.items()):
        if g.startswith('shin') and not n.startswith('deck_axis'):
            lo,hi=bounds(shp)
            if hi[2]>73 and lo[1]<265:
                d.shapes[n]=(g,c,shp.cut(C('y',190,264.4,21 if g[-1]=='R' else -21,76,2.77)))

    sh('detent_boss','K',mech_drum('x',41,55,206,45,5.8,grooves=1,g_depth=0.55,g_width=1.0))
    latch=d.family('lock',True)
    latch('bolt','S',C('x',24,58,206,45,2.4))
    latch('bolt_knob','K',mech_drum('x',55.4,61.4,206,45,5.2,grooves=2,g_depth=0.5,g_width=0.9))
    latch('bolt_collar','S',hex_nut('x',55.4,57.0,206,45,5.35,2.5))
    latch('bolt_indicator','W',hex_plate('x',61.0,62.6,202,210,43,47,1.0,0.8,0.75,0.95))
    for n,(g,c,obj) in list(d.shapes.items()):
        if not g.startswith(('thigh','shin')):continue
        a,b=bounds(obj)
        tools=[]
        for y in ([206,256] if g.startswith('thigh') else [206]):
            if a[1]<y+3 and b[1]>y-3 and a[2]<48 and b[2]>42:
                cutter=C('x',23.5,59,y,45,2.74)
                tools.append(cutter if g[-1]=='R' else mirror(cutter))
        if tools:d.shapes[n]=(g,c,obj.cut(*tools))

    sh('knee_fairing','B',chisel('z',41.0,60.2,[(39.5,216),(44,216),(44,246),(42,251),(39.5,248)],0.86,0.94).cut(C('y',200,251.55,21,76,23.25)))
    sh('wheel_stay','J',chisel('x',40.6,45.2,[(219,44),(224,50),(244,53),(250,49),(247,43),(231,45)],0.84,0.95))
    sh('shin_cheek','G',hex_plate('x',.18,3.9,215,251,38,53,4.0,3.5,0.86,0.95))
    sh('shin_cheek_lip','J',chisel('x',.12,3.0,[(220,42),(247,43),(245,48),(223,47)],0.80,0.95))
    sh('rear_keel','S',chisel('z',6.5,11.0,[(2,245),(8,250),(10,293),(5,284)],0.80,0.95))
    sh('ankle_scallop','W',chisel('z',62.0,72.5,[(4,301),(16.5,301),(17.5,314),(5.5,314)],0.80,0.94))
    sh('ankle_spur','W',chisel('z',62.0,72.5,[(26.5,301),(39.5,301),(38.5,314),(27.5,314)],0.80,0.94))
