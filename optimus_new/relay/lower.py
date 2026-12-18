"""Relay Prime v2 Chiseled Lower Body:
- Faceted V-tapered pelvis, hexagonal codpiece & swept angular hip tassets
- Layered multi-facet Pearl White athletic thighs with angled induction vents
- Sharp 6-sided chiseled hexagonal/chevron kneecaps (reversing to Ø44 mm / Ø8.4 mm 5th-wheel)
- Lofted multi-angle tapered Cobalt Blue shin greaves / armored cybernetic semi fenders
- Sculpted tapered angular mecha boots with 36 mm rear tuck & dead-flat sole contact."""
from .kit import *

def make(d):
    core=d.family('waist');pel=d.family('waist',True,True)
    # 1. COMPACT SHARP V-PROW CODPIECE, DARK-FRAME BELT & RAZOR BLADE-LIKE HIP SKIRTS!
    core('hip_casting','K',bevel('y',157,186,-41,41,19,63,8,3).cut(C('y',156,188,0,44,6.36),C('y',181,188,0,44,9.4)))
    core('belt','K',bevel('z',50.5,68,-39,39,157,177,6,2))
    core('buckle','W',loft('x',[
        (-12.2,[(158.0,66.0),(182.0,66.5),(182.0,70.5),(158.0,70.5)]),
        ( -6.8,[(157.0,64.5),(189.0,65.5),(189.0,74.0),(157.0,73.5)]),
        (  0.0,[(156.5,63.5),(195.8,65.0),(195.8,76.4),(156.5,76.0)]),
        (  6.8,[(157.0,64.5),(189.0,65.5),(189.0,74.0),(157.0,73.5)]),
        ( 12.2,[(158.0,66.0),(182.0,66.5),(182.0,70.5),(158.0,70.5)])]))
    core('buckle_inset','K',loft('x',[
        (-7.0,[(160.8,72.4),(169.5,72.6),(169.5,74.2),(160.8,74.0)]),
        ( 0.0,[(160.0,74.2),(170.0,74.4),(170.0,76.8),(160.0,76.6)]),
        ( 7.0,[(160.8,72.4),(169.5,72.6),(169.5,74.2),(160.8,74.0)])]))
    core('buckle_lamp','L',loft('x',[
        (-5.0,[(162.4,73.4),(167.8,73.6),(167.8,75.0),(162.4,74.8)]),
        ( 0.0,[(161.8,75.2),(168.2,75.4),(168.2,77.2),(161.8,77.0)]),
        ( 5.0,[(162.4,73.4),(167.8,73.6),(167.8,75.0),(162.4,74.8)])]))
    core('buckle_vent_lo','K',loft('x',[
        (-5.6,[(176.5,72.4),(192.5,72.8),(192.5,74.4),(176.5,74.2)]),
        ( 0.0,[(176.0,74.4),(193.5,74.8),(193.5,76.6),(176.0,76.4)]),
        ( 5.6,[(176.5,72.4),(192.5,72.8),(192.5,74.4),(176.5,74.2)])]))
    # Rover Mk II 3 horizontal glowing amber codpiece slats!
    for ja in range(3):
        ya = 178.4 + ja * 4.4
        core('buckle_amber_'+str(ja),'L',loft('x',[
            (-3.8,[(ya,73.2),(ya+2.0,73.3),(ya+2.0,74.8),(ya,74.7)]),
            ( 0.0,[(ya-0.2,75.2),(ya+2.2,75.3),(ya+2.2,77.0),(ya-0.2,76.9)]),
            ( 3.8,[(ya,73.2),(ya+2.0,73.3),(ya+2.0,74.8),(ya,74.7)])]))
    # 30-deg Downward-Flared Rover Mk II Diagonal Hip Blades + White Upper Brow + Exposed Amber Pivot Medallion!
    pel('hip_cap','B',loft('x',[
        (12.2,[(158.0,61.0),(174.5,61.0),(174.5,73.0),(158.0,72.8)]),
        (24.0,[(161.5,60.5),(178.0,60.5),(178.0,71.8),(161.5,71.6)]),
        (37.5,[(168.0,60.0),(184.5,60.0),(184.5,69.8),(168.0,69.6)])]))
    pel('hip_brow_w','W',loft('x',[
        (13.5,[(158.8,71.8),(164.0,71.8),(164.0,73.8),(158.8,73.8)]),
        (35.5,[(168.2,69.0),(173.0,69.0),(173.0,71.2),(168.2,71.2)])]))
    pel('hip_band','K',loft('x',[
        (15.5,[(164.5,71.4),(170.5,71.4),(170.5,73.2),(164.5,73.2)]),
        (34.0,[(172.5,68.8),(178.5,68.8),(178.5,70.6),(172.5,70.6)])]))
    # Razor-slim diagonal blade-like hip tassets + Rover Mk II exposed circular hip-hinge medallion (Y<=199.5, Z>=52.9!)
    pel('hip_skirt','K',loft('y',[
        (160.5,octa(35.5,48.5,53.0,66.5,3.5)),
        (172.0,octa(38.0,55.5,53.0,69.5,4.0)),
        (189.0,octa(43.5,58.5,53.0,71.2,3.5)),
        (199.2,octa(49.0,58.0,55.0,71.4,2.5))]))
    pel('guard_reveal','B',rover_slab('z',65.5,7.3,[(37.5,164.5),(48.5,166.0),(58.0,185.0),(56.8,198.8),(51.0,199.5),(42.5,184.5)],k=0.75))
    pel('dart','W',rover_slab('z',70.5,3.5,[(41.5,168.0),(45.5,169.5),(55.5,194.5),(51.5,191.5)],k=0.45))
    pel('guard_tip','S',rover_slab('z',69.2,5.0,[(48.5,178.0),(53.5,180.0),(56.8,195.0),(52.2,190.0)],k=0.45))
    pel('skirt_hub_k','K',C('z',69.0,73.8,43.0,172.0,3.2))
    pel('skirt_hub_l','L',C('z',73.2,74.5,43.0,172.0,1.75))
    pel('hip_cylinder','K',mech_drum('x',35,41.6,174,38,10,grooves=2,g_depth=0.75,g_width=1.1))
    pel('hip_drum_cap','S',hex_nut('x',41.0,42.1,174,38,5.4,1.9))
    for name,(g,c,sh) in list(d.shapes.items()):
        if name.startswith('hip_skirt'):
            d.shapes[name]=(g,c,sh.cut(B(-80,80,155,210,0,52.9)))
    pel('skirt_brow','K',chisel('z',52.9,60.5,[(37,161),(49.5,162),(56.0,171.5),(56.0,181.5),(49.5,176.5),(40,169)],0.84,0.94))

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
    h('quad','W',engrave(curved_loft('x',[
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
    h('quad_spine','S',rover_slab('z',54.0,4.35,[(12.5,204),(17.2,208),(19.0,235),(15.8,238)],k=0.55))
    h('quad_recess','K',hex_plate('z',57.0,58.35,19.5,30.5,206.5,218.5,1.8,1.8,0.82,0.95))
    h('quad_tile','W',rover_slab('z',56.0,2.45,[(16.5,220.0),(30.0,222.5),(28.6,232.0),(17.4,229.5)],k=0.50))
    # Rover Mk II dark/silver 3-slat lower-thigh knee cuff above knee joint (strictly Z<=58.45!)
    h('quad_kicker','K',rover_slab('z',55.6,2.65,[(14.2,233.5),(29.4,233.5),(28.0,247.5),(15.8,247.5)],k=0.55))
    for jq in range(3):
        yq=235.8 + jq*3.8
        h('quad_cuff_slat'+str(jq),'S',rover_slab('z',57.2,1.25,[(16.6,yq),(27.2,yq),(26.8,yq+2.0),(17.0,yq+2.0)],k=0.25))
    h('quad_ridge','W',chisel('z',48.0,58.4,[(6.8,204),(10.2,202),(13.2,224),(14.2,246),(11.0,247),(8.8,232)],0.82,0.94))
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
    for i in range(6):sh('calf_louvre'+str(i),'L' if i in (1,4) else 'G',B(13,32,248+5*i,251+5*i,2.1,5.2))

    # 4. ROVER MK II ICONIC WHITE Y-FRAME SHIN GREAVES, 4-SLAT PISTON PACK & FLARING 4-BOLT ANKLE CUFF!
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
    # Rover Mk II crisp Silver under-bevel + bold Titanium-White Y-frame sweeping down into center shin collar!
    sh('shin_y_under','S',rover_slab('z',77.4,4.8,[(3.8,253.5),(11.8,253.5),(21.8,266.2),(31.8,253.5),(39.8,253.5),(38.0,264.8),(27.2,273.5),(26.8,280.5),(16.8,280.5),(16.4,273.5),(5.6,264.8)],k=0.70))
    sh('shin_v_hi','W',engrave(rover_slab('z',78.5,4.4,[(4.6,254.0),(11.6,254.0),(21.8,267.0),(32.0,254.0),(39.0,254.0),(37.0,264.0),(26.2,272.6),(25.8,279.5),(17.8,279.5),(17.4,272.6),(6.6,264.0)],k=0.65),
        seam_cut('z',82.0,83.4,(5.5,259.0),(16.0,266.5),0.7),
        seam_cut('z',82.0,83.4,(38.0,259.0),(27.5,266.5),0.7)))
    sh('shin_mid_l','B',engrave(rover_slab('z',75.2,7.6,[(3.5,264.0),(15.2,273.5),(13.6,294.5),(4.5,288.0)],k=0.70),
        seam_cut('z',81.2,83.4,(4.5,277.0),(14.2,283.0),0.7)))
    sh('shin_mid_r','B',engrave(rover_slab('z',75.2,7.6,[(28.4,273.5),(40.2,264.0),(39.2,288.0),(30.0,294.5)],k=0.70),
        seam_cut('z',81.2,83.4,(39.0,277.0),(29.4,283.0),0.7)))
    # Flaring Rover Mk II White/Silver ankle cuff with 4 corner machined micro-bolts!
    sh('shin_v_lo','W',engrave(rover_slab('z',76.5,6.4,[(6.5,292.5),(15.2,298.0),(28.4,298.0),(37.2,292.5),(35.2,308.0),(8.5,308.0)],k=0.65),
        seam_cut('z',81.6,83.4,(11.5,303.8),(32.0,303.8),0.7)))
    sh('shin_ankle_s','S',rover_slab('z',81.8,1.25,[(14.2,299.5),(29.4,299.5),(28.6,306.8),(15.0,306.8)],k=0.35))
    for jb,(bx,by) in enumerate(((10.5,296.5),(33.0,296.5),(11.2,305.5),(32.4,305.5))):
        sh('shin_bolt'+str(jb),'S',hex_nut('z',81.8,83.3,bx,by,1.15,bore_r=0.40))
    # Rover Mk II recessed dark center piston pack (glowing amber top bar + 4 horizontal silver piston slats!)
    sh('shin_badge','K',hex_plate('z',80.2,82.4,15.0,28.6,274.5,297.2,1.6,1.6,0.84,0.95))
    sh('shin_lamp','L',rover_slab('z',81.6,1.45,[(16.8,276.2),(26.8,276.2),(26.8,279.6),(16.8,279.6)],k=0.30))
    for jp in range(4):
        yp=281.4 + jp*3.4
        sh('shin_piston'+str(jp),'S',rover_slab('z',81.5,1.45,[(17.0,yp),(26.6,yp),(26.6,yp+1.85),(17.0,yp+1.85)],k=0.25))
    # Unified Cobalt-Blue outer calf pod co-level with deck (eliminates chunky white island on truck bed!)
    sh('shin_side','B',curved_loft('z',[
        (71.0,rounded_poly([(41.0,265),(52.5,263),(56.8,270),(55.5,297),(50.5,305),(41.0,303)], 2.0, 4)),
        (75.0,rounded_poly([(41.0,265.5),(52.0,263.5),(56.0,270.5),(54.8,296.5),(50.0,304.5),(41.0,302.5)], 2.0, 4)),
        (79.0,rounded_poly([(41.0,266),(51.5,264),(55.2,271),(54.0,296),(49.5,304),(41.0,302)], 2.0, 4)),
        (82.4,rounded_poly([(42.8,268),(50.2,268),(52.8,274),(51.8,294),(48.2,300),(42.8,299)], 1.6, 4))]))
    sh('shin_side_accent','W',chisel('z',79.5,82.8,[(42.5,267),(51.2,267),(53.5,275),(43.0,279)],0.80,0.95))
    sh('shin_mark0','K',hex_plate('z',81.6,82.9,44.5,51.2,282.5,294.5,1.2,1.2,0.82,0.95))
    sh('shin_mark1','L',hex_plate('z',82.2,83.2,46.0,49.8,285.0,292.0,0.8,0.8,0.74,0.95))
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
    # Rover Mk II paired tall vertical glowing amber knee pistons + stepped center blade with 3 horizontal louvers!
    for i,xk in enumerate((14.0,25.4)):
        knee('knee_slit'+str(i),'L',rover_slab('z',63.2,-3.8,[(xk,207.0),(xk+2.6,207.0),(xk+2.6,236.5),(xk,236.5)],k=0.40))
    knee('knee_spine','K',rover_slab('z',62.8,-3.5,[(17.8,205.5),(24.2,205.5),(24.2,239.0),(17.8,239.0)],k=0.45))
    for jk in range(3):
        yk=211.0 + jk*8.2
        knee('knee_louver'+str(jk),'S',rover_slab('z',60.5,-1.3,[(18.6,yk),(23.4,yk),(23.4,yk+4.2),(18.6,yk+4.2)],k=0.25))
    # Dramatic 3D swept V-collar Pearl-White knee armor wings (strictly within R<=18.6 of deck_axis (21,76)!)
    knee('knee_wing_l','W',loft('x',[
        ( 5.0,[(209.5,67.2),(239.5,67.2),(239.5,72.6),(209.5,72.6)]),
        (10.5,[(206.5,61.6),(244.5,61.6),(244.5,72.4),(206.5,72.4)]),
        (14.0,[(208.5,60.2),(248.0,60.4),(248.0,72.0),(208.5,72.0)])]))
    knee('knee_wing_r','W',loft('x',[
        (28.0,[(208.5,60.2),(248.0,60.4),(248.0,72.0),(208.5,72.0)]),
        (31.5,[(206.5,61.6),(244.5,61.6),(244.5,72.4),(206.5,72.4)]),
        (37.0,[(209.5,67.2),(239.5,67.2),(239.5,72.6),(209.5,72.6)])]))
    knee('kneecap_chin','W',chisel('z',60.0,67.2,[(12.5,237.0),(21.0,241.0),(29.5,237.0),(27.5,247.5),(21.0,249.5),(14.5,247.5)],0.78,0.94))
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
    toe('toe_grip','K',hex_plate('z',73.4,75.6,15.0,30.5,335.5,340.8,1.8,1.2,0.82,0.95))
    toe('toe_tread','G',hex_plate('z',73.2,75.2,10.5,35.0,336.2,338.8,1.6,1.0,0.82,0.95))
    for j in range(3):toe('toe_rib'+str(j),'S',B(16.8,28.8,336.0+j*1.6,337.0+j*1.6,75.2,76.2))
    for j,x in enumerate([8.5,31.2]):
        toe('toe_bar'+str(j),'W',chisel('x',x,x+5.8,[(328.4,49.0),(329.4,59.5),(334.8,74.4),(337.4,74.4),(332.4,55.5),(331.6,49.0)],0.78,0.95))
    toe('toe_inlay','K',chisel('x',15.5,30.0,[(328.4,53.5),(331.2,64.5),(332.6,64.5),(330.8,53.5)],0.80,0.95))
    # Rover Mk II 5-step dorsal boot spine ribs + glowing amber toe accent!
    for jr in range(4):
        zr=62.0 + jr*3.0
        yr=329.8 + jr*1.25
        toe('toe_spine'+str(jr),'S',rover_slab('y',yr+1.4,-1.8,[(17.8,zr),(27.8,zr),(27.8,zr+1.8),(17.8,zr+1.8)],k=0.25))
    toe('toe_amber','L',rover_slab('y',330.4,-1.9,[(17.5,56.8),(28.0,56.8),(28.0,60.4),(17.5,60.4)],k=0.32))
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
