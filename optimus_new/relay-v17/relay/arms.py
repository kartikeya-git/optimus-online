"""Wheel arches, hinged shoulder tips, arm links, sliding cuffs and fists."""
from .kit import *

def make(d):
    wing=d.family('shoulder',True)
    wing('axle','G',C('x',45,68.5,75,24.6,3.0).cut(C('x',60,70,75,24.6,2.0)))
    wing('scapula','K',panel('x',44,51,45,104,14,60,7))
    wing('wing_tie','K',panel('x',48,51,57,93,14,37,4))

    # 1. SLIM CURVED WHEEL ARCH LINER & BOLD CHISELED BRUSHED-SILVER ANGULAR WHEEL-ARCH FLARE (Image 3 & 1/2!)
    arch_out=[(43.2,24.0)] + arc_pts(74.6,25.5,30.6,32.0,172,8,11) + [(105.0,22.0)]
    arch_in =[(101.8,22.0)] + arc_pts(74.6,24.6,27.4,27.8,8,172,11) + [(46.8,24.0)]
    wing('arch','K',profile('x',46.0,71.2,arch_out+arch_in))
    # Bold chamfered & curved Bright Titanium-White (W) angular front wheel-arch flare (matches reference armored tractor!)
    lip_out=rounded_poly([(43.4,24.5),(44.6,42.5),(56.8,56.5),(92.4,56.5),(104.2,42.0),(105.2,22.5)], 2.4, 4)
    lip_in =[(101.6,22.5),(100.4,39.5),(90.2,52.6),(58.8,52.6),(48.2,40.0),(47.2,24.5)]
    wing('arch_lip','W',profile('x',66.4,71.8,lip_out+lip_in))

    # 2. DEAD-LEVEL Z=72.0 CURVED CRIMSON FENDER CANOPY (X>=42.9 -> >=1.0 mm clear of block X<=64.9 in Robot Mode!)
    tip_pocket=B(43.8,71.5,48.3,61.2,63.2,76.0).fuse(C('y',48.3,61.2,66.5,66.5,3.1))
    wing('cowling','A',engrave(curved_loft('x',[
        (43.0,rounded_poly([(42.55,44.0),(47.5,43.0),(60.0,50.0),(96.0,55.5),(98.5,68.5),(95.0,72.0),(42.55,72.0)], 1.8, 4)),
        (50.0,rounded_poly([(42.55,44.2),(48.0,44.0),(60.5,51.8),(96.0,55.8),(97.8,68.4),(94.2,72.0),(42.55,72.0)], 1.8, 4)),
        (56.5,rounded_poly([(42.55,44.5),(48.5,45.0),(61.0,53.5),(96.0,56.0),(97.0,68.2),(93.5,72.0),(42.55,72.0)], 1.8, 4)),
        (60.2,rounded_poly([(42.55,45.8),(49.2,46.8),(61.2,54.5),(94.5,56.4),(95.0,68.0),(91.8,72.0),(42.55,72.0)], 1.8, 4)),
        (63.2,rounded_poly([(42.55,47.0),(50.0,48.5),(61.5,55.5),(93.0,56.8),(93.0,67.8),(90.0,72.0),(42.55,72.0)], 1.8, 4)),
        (67.2,rounded_poly([(42.55,51.0),(51.5,52.0),(62.5,57.2),(89.0,57.6),(88.5,65.2),(85.5,68.2),(42.55,68.2)], 1.6, 4))]),
        seam_cut('z',69.5,72.6,(43.5,63.0),(63.5,64.5),0.70),
        seam_cut('z',69.5,72.6,(43.5,87.0),(62.5,86.0),0.70)).cut(tip_pocket))
    wing('pauldron_silver','S',chisel('z',69.5,72.0,[(59.5,65.0),(63.8,65.5),(63.2,84.0),(59.5,84.5)],0.76,0.95).cut(tip_pocket))
    # Faceted crest continues the hood shoulder line across the folding seam.
    wing('chevron_base','O',chisel('y',42.31,46.8,[(43.6,45),(53,47.4),(63.5,53),(66.6,61),(61,66),(43.6,58)],.92,.98))
    wing('chevron_shell','A',chisel('y',42.26,44.7,[(43.6,53),(60.2,58.8),(62.8,64.2),(59.8,70.8),(43.6,71.7)],.88,.94))
    wing('chevron_scarf','K',chisel('y',42.27,44,[(44.8,51.5),(61.4,57.1),(65.5,61.8),(63.5,55.4),(47.2,48.7)],.91,.98))
    wing('pauldron_glow','L',chisel('y',42.24,43,[(49,50.2),(61.6,55),(62.5,56.8),(49.3,52.3)],.91,.98))
    wing('fender_band','W',chisel('x',64.2,68,[(42.85,55.8),(52.2,55),(59,57.8),(86.8,58.2),(89,60.5),(57.8,62.2),(49,59.3),(42.85,60.7)],.99,.97))
    for i,y in enumerate([53,69,83]):
        wing('band_rivet'+str(i),'G',hex_nut('x',66,68.3,y,58.2 if i==0 else 60,1.12,.4))
    # The flush radiator door pivots on a separate through pin. The
    # counterbore exits aft so the pin can be installed in truck mode.
    hinge=C('y',61.85,105,46.9,69.45,1.62)
    recess=B(43.48,72,66,89,63.8,80)
    for name,(g,c,obj) in list(d.shapes.items()):
        if not g.startswith('shoulder') or bounds(obj)[1,2]<63.6:continue
        cut=lambda a:a if g[-1]=='R' else mirror(a)
        d.shapes[name]=(g,c,obj.cut(cut(recess),cut(hinge)))
    wing('crest_pin','S',C('y',62,96,46.9,69.45,1.34))
    wing('crest_bed','K',bevel('z',61.8,64.35,44,64,66.2,88.8,2,.6))
    peak=d.family('crest',True)
    peak('crest_knuckle','K',C('y',66.4,88.6,46.9,69.45,2.81).cut(hinge))
    peak('crest_shell','A',loft('x',[
        (46.8,octa(66.55,88.5,66,71.8,1.5)),(52,octa(66.45,88.6,65.25,72.22,1.2)),
        (59,octa(67.7,87.8,65.7,72.25,1.1)),(64,octa(68.6,86,66.8,71.6,1.2)),
        (67.5,octa(69,82,69.1,70.9,.6))]).cut(hinge))
    peak('crest_lip','O',chisel('y',66.34,73,[(50,70.2),(54,71.5),(64,71.2),(67.4,70.3),(61,68.5),(54,66.3),(50,66.8)],.88,.94))
    peak('crest_inlet','D',chisel('z',70,72.48,[(49.5,69),(61.7,70.8),(61.5,83),(50,86)],.95,.97))
    for i in range(5):
        x=50.35+i*2.2
        peak('crest_fan'+str(i),'G',chisel('z',71.5,72.74,[(x,70+i*.35),(x+1.35,70.5+i*.35),(x+1.35,84.9-i*.59),(x,85-i*.59)],.99,.91))
    peak('crest_spur','S',chisel('z',69.8,72.53,[(62.4,69.9),(65,71),(65.7,80.3),(62.2,84)],.91,.94))
    peak('crest_face','G',chisel('y',66.27,69.8,[(51,69.3),(56,69.5),(61,70.4),(59,68.9),(51,67.7)],.9,.96))
    peak('crest_fastener','S',hex_nut('y',66.25,68.2,52.2,68.8,.88,.36))

    # 3. FLUSH-NESTING UPSWEPT SHOULDER WING-PAULDRON (dead-level Z=72.0 in Truck Mode, flared wing in Robot Mode!)
    #    tbore opens cleanly out the front Y=42.55 wall for straight-line tip_pin insertion (concealed behind block in Truck Mode!)
    tbore=C('y',40.0,65.5,66.5,66.5,1.72)
    wing('tip_ear_f','A',chisel('y',45.0,48.0,[(63.6,61.5),(68.6,61.5),(68.6,67.6),(67.4,69.0),(65.0,69.0),(63.6,67.6)],0.86,0.94).cut(tbore))
    wing('tip_ear_r','A',chisel('y',61.5,64.5,[(63.6,61.5),(68.6,61.5),(68.6,67.6),(67.4,69.0),(65.0,69.0),(63.6,67.6)],0.86,0.94).cut(tbore))
    for n,(g,c,obj) in list(d.shapes.items()):
        if g.startswith('shoulder'):
            lo,hi=bounds(obj)
            if hi[1]>40.0 and lo[1]<65.5 and hi[2]>64.5 and lo[2]<68.5:
                d.shapes[n]=(g,c,obj.cut(tbore if g[-1]=='R' else mirror(tbore)))
    wing('tip_pin','S',C('y',45.2,64.2,66.5,66.5,1.45))
    tip=d.family('tip',True)
    tip('tip_barrel','A',C('y',48.8,60.7,66.5,66.5,2.55).cut(tbore))
    # Clipped delta profile in the fender recess. Thicker at the hinge, a narrow
    # leading edge at the swept end, and an exposed titanium return.
    tip('tip_blade','A',loft('x',[
        (44.4,[(49.3,69.8),(55.7,69.8),(58.8,71),(57.5,72),(49.8,72)]),
        (49,[(48.8,66.4),(58,66),(60.8,70.1),(59.1,72),(49.1,72)]),
        (58,[(48.7,63.85),(58.8,63.9),(60.7,69.7),(58.8,72),(49,72)]),
        (62.2,[(48.7,64.3),(59,64.4),(60.7,69.6),(58.9,72),(48.9,72)]),
        (66.5,[(48.7,66.4),(59.3,66.4),(60.7,68.3),(58.6,69),(48.85,68.8)])]).cut(tbore))
    tip('tip_inlay','W',chisel('y',48.63,51.6,[(45.5,70),(57,64.9),(61.5,65.1),(59.3,67.4),(55.3,67.6)],.95,.97))
    tip('tip_foil','J',chisel('z',70.5,72.24,[(48.8,50.1),(59.4,51.3),(61.6,55.6),(53,54.4)],.99,.92))
    tip('tip_glow','L',chisel('z',70.6,72.31,[(53,51.6),(58.6,52.3),(59.4,54),(54,53.4)],.96,.94))
    tip('tip_stripe','S',chisel('z',70.5,72.15,[(46,55),(61.5,57.4),(61.8,59.1),(51,57.5)],.98,.96))

    # The rib shield turns under the wheel, concealing the spindle in
    # the standing posture. The relief between its fins clears the step.
    j=d.family('joint',True)
    j('upper_arm','K',loft('y',[
        (85.0,octa(43,62,17.8,21.7,1.45)),
        (95,octa(43,64,17.8,21.6,1.55)),
        (106,octa(43,63.5,17.85,21.6,1.5)),
        (116,octa(46,58,17.9,21.5,1.35)),
        (124.8,octa(49.4,54.4,18.6,21.2,1))]))
    j('lat_cap','A',chisel('z',17.7,20.7,[(43.5,85),(62,85),(62.2,90.9),(53,95.4),(44.2,107)],.92,.94))
    j('lat_shear','W',chisel('z',17.48,19.9,[(49.9,109),(56.6,99),(62.5,97.6),(61,104),(55,108.6),(50.1,121.3)],.87,.93))
    j('lat_panel','G',chisel('z',12,20,[(43.2,86),(48,89),(48,109.1),(43,113.2)],.9,.93))
    for i in range(3):
        y=95+i*4
        j('vent'+str(i),'S',chisel('z',11.44,14,[(43.8,y),(47.5,y-1),(47.5,y+1),(43.8,y+2.1)],.85,.96))
    j('lat_hub','G',hex_plate('z',17.49,20.8,51,63,88,98,2,1.5))
    j('lat_insert','K',hex_plate('z',17.3,19.3,52,62,90,96,1,1.4))
    for i in range(3):
        j('lat_port'+str(i),'H',hex_plate('z',17.21,19,53+2.7*i,54.55+2.7*i,91,94.7,.45,.55))
    j('upper_strake','G',B(44.5,48,95,109,12,21))

    # A narrow clevis around the bridge spindle leaves daylight between the
    # torso and deltoid. The outer white fork is also the truck step housing.
    step=d.family('step',True)
    step('humerus','K',loft('y',[
        (118,octa(51.7,69.6,18,41,5)),(124,octa(49.6,70.5,11,50,6)),
        (134,octa(49.6,70.6,14,51.3,6)),(141,octa(50,70.6,19,46,6)),
        (147.2,octa(51.4,70.55,23.4,42.6,4))]))
    step('deltoid_hood','W',loft('y',[
        (111.7,octa(57,69,12,21,3)),(116.8,octa(51.6,71.5,7.5,26.5,4)),
        (124.2,octa(49.7,71.6,6.1,27.6,4.4)),(129.6,octa(53.2,69.8,10,23,3.8))]))
    step('deltoid_shoulder','G',chisel('z',6.5,15,[(54,115),(60,111.9),(67,111.9),(71,117),(68,119.7),(59,118.7)],.93,.96))
    step('deltoid_clip','S',chisel('z',5.7,11.2,[(51.7,121),(53.6,116),(62.5,119.7),(67,119.7),(62,122.6),(57,122.8)],.87,.97))
    step('deltoid_gate','K',chisel('x',68.2,71.85,[(113,16),(117,12),(124,11),(118,18),(117,23),(114,22)],.86,.97))
    # The new bearing sits behind the upper shoulder guard.
    step('spindle_seat','G',mech_drum('x',42.45,52,122,60.5,5.86,grooves=2,g_width=1.25))
    step('root_spar','K',loft('x',[
        (42.5,octa(117.6,130.6,55.2,65.1,2.2)),(49,octa(117.2,131.3,54.65,65.6,2.2)),
        (54,octa(118.3,131.1,43.1,63,3.8)),(60,octa(119.8,133,43,59,3.2)),(67,octa(122,134,43,55,3.6))]))
    step('root_rib','G',chisel('x',51.2,59,[(118.8,58),(121,55.7),(130,59),(129,62),(121,64)],.92,.94))
    step('deltoid','G',mech_drum('x',46,70.1,128.5,25,10.6,grooves=3,g_depth=1.6,g_width=1.4))
    step('split_deltoid','K',mech_drum('x',49.3,70.4,126.5,18.5,8.8,grooves=3,g_depth=1.35,g_width=1.55))
    step('deltoid_race','G',C('x',67.4,71.3,126.5,18.5,7.45))
    step('deltoid_seal','D',C('x',70.6,71.65,126.5,18.5,6.1))
    step('deltoid_pivot','S',hex_nut('x',71.1,72,126.5,18.5,3.75,1.45))
    # Two sloping planes share the ridge of a tapered, hollow bicep.
    step('bicep_cuirass','W',loft('y',[
        (116.6,octa(59.3,69.2,9.4,20,2.8)),(122,octa(51.5,71.5,5.8,22,3.3)),
        (129.5,octa(46.9,70.6,4.4,22,4.1)),(138,octa(45.6,67.3,6,23.1,4.2)),
        (146.7,octa(48.7,61.9,12.2,24.5,3.6))]))
    step('bicep_chine','W',chisel('z',3.65,15,[(50.3,125),(60.6,119),(64.1,122.6),(58.7,140.2),(54.2,145),(48.3,137.7)],.79,.93))
    step('bicep_inset','K',chisel('z',3.48,8.9,[(63.5,120.9),(65,122.5),(59.7,139.5),(57.1,143.2),(57.4,139.9)],.94,.96))
    step('bicep_ridge','S',chisel('z',4,14.5,[(66,121.3),(70.3,125),(66.5,137.1),(60.9,141.9),(61.1,137)],.83,.98))
    step('brachial_seam','G',chisel('z',3.42,8.9,[(52.1,132),(58.8,133.8),(58.6,134.7),(51.8,132.9)],.95,.96))
    step('brachial_flange','S',chisel('x',44.8,53,[(127,13),(132,8),(141,12),(146,19),(141,22),(133,21)],.84,.92))
    for i,(x,y) in enumerate([(53.2,127.3),(55,138.9),(66.4,128)]):
        step('brachial_stud'+str(i),'G',hex_nut('z',3.32,8,x,y,.84,.33))
    # Split bearing above the inner arm. Its back stays outside the
    # telescoping bore and leaves room for the rotating rib panel.
    step('inner_saddle','K',loft('x',[
        (44.8,octa(121,133,23.8,36,2)),(48,octa(118.5,137,16,39,4)),
        (55,octa(118.1,139,14,40,4))]))
    step('deltoid_bearing','G',mech_drum('x',44.6,56,127,29,7.13,grooves=3,g_depth=.7,g_width=.85))
    step('deltoid_boss','S',hex_nut('x',44.2,46.8,127,29,4.2,1.7))
    step('deltoid_face','W',chisel('z',5.24,17,[(46,130),(50.8,121.2),(57,119.3),(50.2,132),(48.4,137.6),(45.7,136)],.92,.87))
    step('elbow_cuff_hi','K',mech_drum('y',141,149.2,61,33,9.61,grooves=2,g_depth=.74,g_width=1.2))
    step('elbow_rim','G',C('y',147.6,149,61,33,9.8))
    step('elbow_gusset','K',chisel('x',53,62,[(133,13),(140,13),(147.3,22),(148,28),(139,27),(134,22)],.92,.94))
    step('step_cheek','W',chisel('x',67,71.07,[(120,29),(129,26.4),(135,20),(145.7,29.7),(142.5,42.9),(138,48),(124,48)],.96,.91))
    step('step_trench','K',chisel('x',69.4,71.51,[(122.4,30.3),(134,27),(143,32),(141.4,43),(125,43.6)],.94,.94))
    for j in range(3):
        z=30+j*4.6
        step('stepslat'+str(j),'S',chisel('x',70,72.05,[(125,z),(138+j,z+1),(139+j,z+2.75),(125,z+1.85)],.92,.95))
    step('step_top','A',loft('z',[(45,octa(51.1,69.3,121.5,143,3)),(49.6,octa(49.3,71.4,122,141,3.6)),(52.8,octa(51.1,69,125,136.5,2.6))]))
    step('step_chrome','S',hex_plate('x',68.8,71.8,125,138,46.2,49,.7,.6))

    # Ribbed underside remains visible with the telescopic elbow extended.
    step('elbow_damper','K',mech_drum('y',139,149,58,18.9,4.45,grooves=3,g_depth=1,g_width=1.2))
    step('bicep_return','S',C('y',137,148.9,62,21,1.6))
    # 6. DRAMATICALLY TAPERED HEXAGONAL MECHA GAUNTLET + INTERLOCKING ELBOW SHIELD (arm)
    #    Strictly Y_local <= 20.4 so arm clears shin detent_boss & lock bolt_knob cleanly in Truck Mode!
    arm=d.family('arm',True)
    hand_pocket=B(-9.8,9.8,-5.2,22.0,-8.8,8.8)
    arm('cuff','K',curved_loft('y',[
        (-21.8,rounded_poly(octa(-10.6,10.2,-11.8,11.3,4.0), 2.4, 4)),
        (-10.5,rounded_poly(octa(-14.6,13.6,-14.0,13.2,4.4), 2.6, 4)),
        (  6.5,rounded_poly(octa(-13.2,12.6,-13.2,12.6,4.0), 2.4, 4)),
        ( 15.5,rounded_poly(octa(-11.8,11.6,-11.8,11.4,3.6), 2.2, 4)),
        ( 20.4,rounded_poly(octa(-10.8,10.8,-10.4,10.6,3.2), 2.0, 4))]).cut(hand_pocket))
    arm('wrist_eave_f','A',loft('x',[
        (-9.4,[(15.5,-11.4),(20.4,-10.6),(20.4,-8.8),(15.5,-9.2)]),
        ( 0.0,[(15.0,-13.4),(20.4,-12.0),(20.4,-8.8),(15.0,-9.4)]),
        ( 9.4,[(15.5,-11.4),(20.4,-10.6),(20.4,-8.8),(15.5,-9.2)])]).cut(hand_pocket))
    arm('brachial','G',hex_plate('y',-22.2,-18.0,-9.5,9.5,-9.5,10.0,2.8,2.8,0.84,0.95))

    # Recess the elbow end and taper two unequal shells toward the wrist.
    arm('forearm_bone','G',loft('y',[
        (-21.5,octa(-9,8,-13.1,-9.7,1.6)),(-12.8,octa(-13,12,-15.4,-10,1.8)),
        (4.8,octa(-11.4,12.4,-15,-9.75,2.2)),(18.8,octa(-8.9,9.5,-12.8,-9.1,1.8))]))
    arm('vambrace_left','K',chisel('z',-17.7,-10.2,[(-13,-20.5),(-7.5,-17),(-1.5,-8),(5,-16),(12,-21),(10,-6),(-.2,4),(-10,11),(-13,5)],.87,.95))
    arm('vambrace_inner','G',chisel('z',-17.95,-11.3,[(-13.3,-20),(-8,-16),(-5,-10),(.6,-6),(-2.3,-1.4),(-11,-7.4)],.88,.96))
    arm('vambrace_crown','A',loft('y',[
        (-23,octa(9.4,13,-14.7,-11,1.1)),(-15,octa(3.3,15.2,-17.5,-9.6,2)),
        (-5,octa(-5.7,15,-18.5,-10.5,2)),(2,octa(-10.5,11,-18,-10,2.2)),
        (13,octa(-11,5.6,-16.5,-10,2.2)),(20.18,octa(-8,1.8,-14,-9.2,1.7))]))
    arm('vambrace_gorge','D',chisel('z',-18.65,-12,[(-11.8,-4),(-4.7,-.4),(4,-8),(12.4,-20),(9.4,-9),(2.9,.2),(-.3,3.3),(-10.2,1.7)],.94,.96))
    arm('vambrace_sweep','A',chisel('z',-19.15,-12,[(-10.8,1),(-2,2.7),(11.6,-11.7),(7,-2.2),(1.3,5),(2,15.3),(-6.7,19.4),(-11.4,13)],.86,.94))
    arm('vambrace_shin','O',chisel('z',-17.86,-11.55,[(12,-9.4),(14,4),(7,12),(3,14.5),(2.3,5)],.96,.98))
    arm('vambrace_seam','K',chisel('z',-18.35,-12,[(6.5,2),(12.4,-7),(13.3,3),(7,9.8)],.81,.96))
    for i in range(3):
        y=1.25+i*2.2
        arm('vambrace_vane'+str(i),'G',chisel('z',-18.59,-16.5,[(7.25,y),(12,y-4.7),(12,y-3.45),(7.25,y+1.22)],.9,.94))
    arm('elbow_blade','W',chisel('z',-16.8,-10.1,[(-5,-17.8),(0,-18.1),(4.7,-16.3),(.4,-10.6),(-3.4,-13.1)],.84,.96))
    arm('gauntlet_return','W',chisel('x',12.3,17.25,[(-19,-9.1),(-14,-14.7),(-3,-14.3),(2,-10.1),(-8,-9.1)],.96,.86))
    for i,(x,y,z) in enumerate([(-7,6,-19.28),(-4,15,-19.19),(7,-11,-18.26)]):
        arm('vambrace_stud'+str(i),'G',hex_nut('z',z,-14,x,y,.91,.36))
    # Two forks straddle the hinge. The black inside face follows
    # the rising line of the orange outer cheek and exposes the elbow.
    arm('cuff_reveal','K',chisel('z',-20.62,-12,[(-15.6,-18.4),(-12.6,-25.4),(-9.3,-14),(.5,-3),(9,-14),(4.2,-2.1),(-1.4,4.6),(-13,-3.8)],.89,.95))
    arm('cuff_beak','G',chisel('z',-20.86,-11,[(-15,-19),(-12.9,-22),(-10,-12),(-4.8,-6.5),(-7.9,-4.2),(-14.1,-7.8)],.87,.94))
    arm('wrist_shield','A',loft('y',[
        (-27.1,octa(12.5,15.7,-17.9,-12.1,1.4)),(-19,octa(8.1,16.9,-20.2,-10.7,2.3)),
        (-10,octa(1.2,16.8,-20.85,-10.4,2)),(-1,octa(-7.2,14.4,-21.15,-10,2.4)),
        (7.5,octa(-10.6,9.8,-20.5,-10,2.4)),(18.9,octa(-8.8,5,-17.8,-9.9,2))]))
    arm('wrist_notch','D',chisel('z',-21.49,-15.6,[(10,-13.5),(14,-18.6),(13.1,-1),(6.8,9.1),(5.7,3.2)],.9,.98))
    arm('wrist_fin','O',chisel('z',-21.62,-16.2,[(11.9,-8.7),(15,-14.2),(15,2.2),(8.5,12.7),(8.8,7.5)],.84,.95))
    for i in range(4):
        x=9.2-i*.67
        y=-6.15+i*2.6
        arm('wrist_louvre'+str(i),'G',chisel('z',-21.71,-19,[(x,y),(x+2.84,y-3.75),(x+2.61,y-2),(x-.23,y+1.7)],.9,.97))
    arm('wrist_rake','A',chisel('z',-21.41,-15,[(-10.6,3.7),(3.4,-6.1),(5.9,-8.5),(3.9,3.6),(6.2,13.4),(-5.2,18.7),(-10.3,12.7)],.85,.93))
    arm('wrist_strut','G',chisel('z',-21.33,-13.5,[(-14.6,-4.1),(-8.1,-.4),(-5,3.4),(-9.8,11.5),(-14.2,8.6)],.89,.92))
    for i,(x,y) in enumerate([(-6.7,8),(-3.4,14.7),(6,-10.5)]):
        arm('wrist_stud'+str(i),'G',hex_nut('z',-21.56,-17,x,y,.79,.31))
    # Recess the outer skin at the split line with the pelvis in truck mode.
    for name,(group,color,obj) in list(d.shapes.items()):
        if group.startswith('arm') and name.startswith(('wrist_shield','wrist_notch','wrist_fin','wrist_louvre','wrist_rake','wrist_strut','wrist_stud')):
            d.shapes[name]=(group,color,move(obj,T(0,0,.84)))
    # Tapered curved outer forearm shield (Crimson outer vambrace tapering cleanly to Y=20.2!)
    arm('outer_gauntlet','A',engrave(curved_loft('y',[
        (-21.6,rounded_poly(octa(10.0,15.8,-11.0,11.6,2.6), 1.8, 4)),
        (-10.5,rounded_poly(octa(10.0,17.2,-13.2,12.8,2.8), 2.0, 4)),
        (  8.0,rounded_poly(octa(10.0,16.8,-12.8,12.8,2.8), 2.0, 4)),
        ( 20.2,rounded_poly(octa(10.0,13.6, -9.8,10.2,2.4), 1.6, 4))]),
        seam_cut('x',15.8,17.8,(-10.5,-10.0),(-10.5,10.0),0.8),
        seam_cut('x',15.8,17.8,(  8.0,-10.0),(  8.0,10.0),0.8)).cut(hand_pocket))
    for ys in (-10.2, 7.6):
        arm('tank_strap'+str(int(ys+20)),'W',B(15.2,17.4,ys,ys+2.2,-10.4,10.8))
    arm('tank_cap','S',hex_nut('x',16.4,17.6,-1.0,7.2,2.2,bore_r=0.75))
    arm('flank_bezel','K',hex_plate('x',15.0,17.2,-9.5,8.5,-8.0,8.0,2.0,2.0,0.84,0.94))

    # Tight-hugging captive blaster rail
    arm('blaster_stem','G',B(15.2,19.4,-18.5,18.5,-1.25,1.25))
    arm('blaster_flange','S',B(19.0,20.1,-18.5,18.5,-2.85,2.85))

    # Sleek chamfered Bright Titanium-White (W) side fuel tank with glowing horizontal lower amber light bar (matches reference!)
    arm('tank_band','B',hex_plate('z',11.6,17.2,-12.6,13,-20.2,20.2,3.2,3.2,.87,.93))
    arm('tank_window','J',hex_plate('z',16.7,17.66,-9.6,9.6,-16,16,1.6,1.8))
    for i,ty in enumerate((-10,0,10)):
        arm('tank_bezel'+str(i),'G',hex_plate('z',17,17.96,-8.4,8.6,ty-4.4,ty+4.4,1,1))
        arm('tank_light'+str(i),'L',hex_plate('z',17.5,18.25,-6.8,6.8,ty-3.05,ty+3.05,1,.8))
    for i,ty in enumerate((-17.5,17.5)):
        arm('tank_cinch'+str(i),'S',hex_plate('z',16,17.76,-10.7,11,ty-1,ty+1,.6,.6))
    arm('palm_seat','G',panel('y',-17.68,-15.95,-9,9,-8,8,2))

    # 7. SLEEK INTEGRATED SHROUDED TWIN FOREARM RAIL-CANNONS
    t_cut=B(17.4,19.35,-20,5,-1.65,1.65).fuse(B(18.65,20.45,-20,5,-3.25,3.25))
    bl=d.family('blaster',True)
    bl('blaster_shoe','G',bevel('x',17.85,21.8,-18.0,1.0,-5.4,5.4,1.4,0.5).cut(t_cut))
    bl('blaster_breech','S',engrave(loft('y',[
        (-17.0,octa(20.6,24.4,-5.0,5.0,1.4)),
        (-11.0,octa(20.6,25.8,-5.8,5.8,1.6)),
        ( -1.5,octa(20.6,25.6,-5.6,5.6,1.6)),
        (  1.5,octa(20.6,24.4,-4.8,4.8,1.2))]),
        seam_cut('x',24.6,26.2,(-7.0,-5.2),(-7.0,5.2),0.8)))
    # Twin stepped jackets fit below the step when the slide retracts.
    bl('breech_armor','W',loft('y',[
        (-18,octa(20.55,25.2,-6.9,6.9,1.4)),(-13,octa(20.55,27.4,-9,9,2)),
        (-4,octa(20.55,27.3,-8.8,8.8,1.8)),(1.3,octa(20.7,26.8,-7.3,7.3,1.4))]))
    bl('breech_rib','K',hex_plate('x',26,27.7,-13.6,-4.1,-7.9,7.9,1.2,1.2,.93,.97))
    for i in range(7):
        z=-6.7+2.05*i
        bl('breech_grate'+str(i),'G',chisel('x',27.2,27.96,[(-11.9,z),(-5.35,z+.9),(-5.35,z+1.85),(-11.9,z+.95)],.91,.94))
    for i,z in enumerate((-3.46,3.46)):
        bl('barrel'+str(i),'S',C('y',0,18.5,23.8,z,2.72))
        bl('jacket'+str(i),'G',mech_drum('y',1.2,6.6,23.8,z,3.21,grooves=2,g_depth=.55,g_width=.84))
        bl('collar'+str(i),'G',C('y',10.8,12.3,23.8,z,3.03))
        bl('muzzle'+str(i),'S',C('y',16.0,20.4,23.8,z,3.08).cut(C('y',17.0,21.4,23.8,z,1.92)))
        bl('end_ring'+str(i),'K',C('y',19.1,20.49,23.8,z,3.16).cut(C('y',18.4,21.4,23.8,z,1.92)))

    # 8. CLEAN-SHEET SPHERICAL BALL-SOCKET WRIST & DYNAMIC 15-DEG RAKED ANATOMICAL MECHA FISTS!
    #    - Anti-rotation keyed dovetail wrist slide (NO spinning on a round pipe!)
    #    - Faceted spherical ball-socket wrist joint tucked inside forearm wrist eaves (ZERO gap!)
    #    - Natural 15-deg sloped knuckle ridge + progressively curled 3-phalanx fingers + contoured palm & opposing thumb!
    hand=d.family('hand',True)
    # Spherical-faceted dark-gunmetal ball wrist joint seated deeply inside wrist_eave (Y=19.2..25.6)
    hand('wrist_ball','K',loft('y',[
        (19.2,octa(-6.8,6.8,-6.0,5.6,2.6)),
        (21.4,octa(-8.6,8.6,-7.6,7.0,3.2)),
        (23.8,octa(-8.4,8.4,-7.4,6.8,3.0)),
        (25.6,octa(-6.8,6.8,-6.0,5.2,2.4))]))
    hand('wrist_bezel','G',loft('y',[
        (20.6,octa(-8.9,8.9,-7.8,7.2,3.2)),
        (23.2,octa(-8.9,8.9,-7.8,7.2,3.2))]))
    hand('wrist_ring_s','S',chisel('z',-8.1,-6.6,[(-6.8,21.2),(6.8,21.2),(6.2,23.8),(-6.2,23.8)],0.76,0.95))

    # Dynamic anatomical metacarpal palm core with natural 15-deg sloped knuckle line & sculpted palm heel!
    hand('hand','K',loft('y',[
        (24.6,octa(-7.2,7.0,-5.8,5.0,2.2)),
        (29.0,octa(-8.8,8.2,-6.8,5.6,2.4)),
        (33.4,octa(-9.0,8.4,-7.2,4.4,2.2)),
        (36.0,octa(-8.4,7.6,-6.4,1.8,1.8))]))
    # Sculpted contoured thenar/hypothenar palm pad (inside +Z palm hollow!)
    hand('palm_heel','G',loft('x',[
        (-8.2,[(25.6,2.0),(32.4,2.0),(32.4,5.6),(26.4,5.4)]),
        (-3.5,[(25.6,2.4),(31.8,2.4),(31.8,6.2),(26.4,5.8)]),
        ( 4.5,[(26.0,1.8),(32.8,1.8),(32.8,5.4),(26.8,5.0)]),
        ( 8.0,[(26.6,1.4),(33.0,1.4),(33.0,4.6),(27.4,4.2)])]))
    # Chiseled multi-facet metallic back-of-hand gauntlet plate with sloped knuckle brow!
    hand('hand_armor','G',engrave(
        chisel('z',-8.2,-5.6,[(-7.2,24.8),(6.8,24.8),(8.4,30.6),(7.6,34.4),(-8.4,36.2),(-9.0,31.2)],0.82,0.94),
        seam_cut('z',-8.4,-6.8,(-6.2,29.6),(0.0,31.8),0.7),
        seam_cut('z',-8.4,-6.8,( 5.8,29.0),(0.0,31.8),0.7)))
    hand('knuckle_bar','S',chisel('z',-8.35,-6.6,[(-8.6,32.6),(7.8,31.4),(7.4,34.6),(-8.2,36.2)],0.76,0.95))

    # 4 Individually raked, progressively curled 3-phalanx articulated-look mecha fingers (index -> pinky!)
    # Index (i=0) longest & semi-open ready grip; pinky (i=3) shortest & curled tight into palm!
    finger_specs = [
        # (x0, w, y_knuck, p_len, m_curl_z, d_tip_y, d_tip_z)
        (-8.6, 3.70, 34.4, 5.8,  2.2, 37.8, 5.8),   # Index
        (-4.3, 3.80, 34.8, 6.2,  2.6, 38.0, 6.0),   # Middle (longest)
        ( 0.1, 3.65, 34.0, 5.6,  3.2, 37.0, 6.2),   # Ring
        ( 4.3, 3.45, 32.8, 4.8,  3.8, 35.6, 6.2),   # Pinky (tighter curl)
    ]
    for i, (a, w, yk, plen, mcz, dty, dtz) in enumerate(finger_specs):
        yp1 = yk + plen
        ym_tip = yp1 + 3.4
        # Proximal phalanx (beveled octagonal armor link)
        hand('finger_p'+str(i),'K',loft('y',[
            (yk-1.2, octa(a, a+w, -7.2, -2.6, 0.7)),
            (yp1,    octa(a+0.12, a+w-0.12, -6.5, -2.0, 0.7))]))
        hand('knuckle'+str(i),'G',chisel('z',-7.9,-6.2,[(a+0.3,yk-0.6),(a+w-0.3,yk-0.6),(a+w-0.4,yp1-0.6),(a+0.4,yp1-0.6)],0.76,0.95))
        # Silver micro-joint pin between proximal & middle phalanx
        hand('fpin'+str(i),'S',C('x',a+0.25,a+w-0.25,yp1-0.4,-4.2,0.95))
        # Middle phalanx curling progressively inward toward palm
        hand('finger_m'+str(i),'K',profile('x',a+0.12,a+w-0.12,[
            (yp1-1.0, -6.0), (ym_tip, -3.4), (ym_tip-0.3, mcz), (yp1-1.4, -0.4)]))
        hand('finger_mid_cap'+str(i),'G',chisel('y',ym_tip-1.2,ym_tip+0.2,[(a+0.35,-3.2),(a+w-0.35,-3.2),(a+w-0.45,mcz-0.5),(a+0.45,mcz-0.5)],0.76,0.95))
        # Distal fingertip curling smoothly back into the palm hollow
        hand('finger_d'+str(i),'K',profile('x',a+0.18,a+w-0.18,[
            (ym_tip-1.4, mcz-1.0), (ym_tip-1.0, dtz-0.8), (dty-1.0, dtz), (dty-1.6, mcz-0.4)]))

    # Opposable articulated-look armored thumb curving naturally across the index/middle fingers!
    hand('thumb_base','K',loft('y',[
        (25.0,[(-7.4,-1.6),(-4.2,-1.6),(-4.0,4.2),(-7.6,4.0)]),
        (30.4,[(-9.0,-0.8),(-5.0,-0.8),(-4.8,6.0),(-9.2,5.6)]),
        (34.6,[(-9.0, 1.2),(-5.4, 1.2),(-5.2,7.2),(-9.0,6.8)])]))
    hand('thumb_armor','G',chisel('x',-9.25,-7.6,[(26.2,-0.2),(33.8,1.6),(33.6,6.2),(26.0,4.0)],0.78,0.95))
    hand('thumb_pin','S',C('z',2.4,6.4,-7.4,34.0,1.0))
    hand('thumb_tip','K',loft('x',[
        (-8.8,[(33.0,2.8),(38.8,3.6),(38.4,7.8),(32.8,7.2)]),
        (-5.2,[(33.6,3.8),(39.6,4.6),(39.2,8.1),(33.4,7.5)]),
        (-1.8,[(34.4,4.6),(39.2,5.2),(38.8,7.9),(34.2,7.3)])]))
    hand('thumb_plate','S',chisel('z',7.1,8.2,[(-8.0,33.6),(-2.8,34.6),(-3.0,37.8),(-7.8,36.8)],0.74,0.95))

    # 9. SEAMLESS TELESCOPING Ø15.5 mm ARMORED DOUBLE-DRUM ELBOW JOINT & KEYED ANTI-ROTATION WRIST SLIDE!
    slider=d.family('slider',True)
    # Stepped bore in step: R=6.23 guide bore (Y=116..141.2) + R=8.15 armored elbow drum pocket (Y=141.0..156.0)!
    axle=C('y',116,156,61,33,6.23).fuse(C('y',141.0,156.0,61,33,8.15))
    # Matching double-keyed octagonal sleeve inside cuff for hand_stem (0.45 mm all-around clearance!)
    bore=loft('y',[
        (-18.0, octa(-3.55,3.55,-4.05,4.05,1.35)),
        (  0.5, octa(-3.55,3.55,-4.05,4.05,1.35))])
    for n,(g,c,shp) in list(d.shapes.items()):
        if g.startswith('step'):
            d.shapes[n]=(g,c,shp.cut(axle if g[-1]=='R' else mirror(axle)))
        if g.startswith('arm') and n.startswith('cuff_'):
            d.shapes[n]=(g,c,shp.cut(bore))
    slider('elbow_stem','K',C('y',121,143.5,61,33,5.8))
    # Beefy Ø15.5 mm (R=7.75) telescoping armored elbow barrel — eliminates skinny exposed pipe during reach=7.5 mm!
    slider('elbow_drum_hi','K',mech_drum('y',142.0,149.55,61,33,7.75,grooves=2,g_depth=0.55,g_width=1.0))
    slider('elbow_drum_ring','S',C('y',144.6,146.9,61,33,7.75))
    slider('elbow_pad','K',C('y',149.2,150.44,61,33,5.8))
    slider('elbow_pad_stem','G',C('y',148,150.43,61,33,5.65))

    # Keyed anti-rotation hand stem & dovetail rail (eliminates loose round-pipe wrist spin!)
    hand('hand_stem','K',loft('y',[
        (7.5,  octa(-3.1,3.1,-3.6,3.6,1.2)),
        (22.5, octa(-3.1,3.1,-3.6,3.6,1.2))]))
    key_bore=loft('y',[
        (3.0,  octa(-2.0,2.0,-2.5,2.5,0.8)),
        (35.8, octa(-2.0,2.0,-2.5,2.5,0.8))])
    for n,(g,c,obj) in list(d.shapes.items()):
        if g.startswith('hand'):
            d.shapes[n]=(g,c,obj.cut(key_bore))
    arm('palm_guide','G',loft('y',[
        (-20.0, octa(-1.62,1.62,-2.12,2.12,0.65)),
        ( 12.2, octa(-1.62,1.62,-2.12,2.12,0.65))]))

    # 28 mm lateral travel, 5.5 mm nominal engagement in the extended pose.
    step('arm_trunnion','K',mech_drum('x',7.5,50,122,60.5,4.28,grooves=3,g_depth=0.45,g_width=1.2))
    d.family('joint',True)('crank','K',slot('x',39,42.1,100.5,16,0,11.5,4.6).cut(C('x',38,43,100.5,27.5,2.57)))
    d.family('joint',True)('crank_root','K',panel('x',39.5,47,94,107,11,19,2))

    # Heavy Armored Double-Drum Elbow Core (slider) + Interlocking Swept Elbow Forks & Caps (arm)
    pin=C('x',-17,17,-24,0,2.12)
    for n,(g,c,obj) in list(d.shapes.items()):
        if g.startswith('arm') and bounds(obj)[0,1]<-15:
            d.shapes[n]=(g,c,obj.cut(B(-6.8,6.8,-30,-17.75,-10,10)))
    # Beefy armored elbow drum housing on slider (strictly within step axle R=6.23 & Y>=149.8 clear of step_frame 149.2!)
    slider('trunnion_neck','K',loft('y',[
        (149.7, octa(55.8,66.2,27.8,38.2,2.4)),
        (155.0, octa(55.8,66.2,28.2,37.8,2.4))]).cut(C('x',53,69,155,33,2.04)))
    slider('trunnion_collar','S',C('y',149.6,151.6,61,33,5.75))
    slider('trunnion_eye','K',mech_drum('x',55.2,66.8,155,33,4.85,grooves=2,g_depth=0.45,g_width=0.95).cut(C('x',53,69,155,33,2.04)))
    slider('trunnion_ring','G',C('x',56.0,66.0,155,33,5.15).cut(C('x',53,69,155,33,2.04),C('x',57.8,64.2,155,33,6.0)))
    for sign,k in SIDES:
        cut=pin if sign==1 else mirror(pin)
        for n,(g,c,obj) in list(d.shapes.items()):
            if g=='slider'+k and bounds(obj)[1,1]>150:
                d.shapes[n]=(g,c,obj.cut(C('x',53,69,155,33,2.04)))
            if g=='arm'+k and bounds(obj)[0,1]<-15:
                d.shapes[n]=(g,c,obj.cut(cut))
    slider('pivot_pin','S',C('x',47,75,155,33,1.82))
    # Wide sculpted interlocking elbow clevis armor + brushed-silver mechanical drum caps on arm!
    for sign,k in SIDES:
        lug=slot('x',7.0,14.2,-24,0,12,0,4.85).cut(pin)
        arm('elbow_fork'+k,'K',lug if sign==1 else mirror(lug))
        cowl=chisel('x',7.2,14.4,[(-23.2,-6.0),(-14.5,-7.0),(-14.5,6.8),(-23.2,5.8)],0.84,0.94).cut(pin)
        arm('elbow_cowl'+k,'G',cowl if sign==1 else mirror(cowl))
    arm('elbow_ring','S',mech_drum('x',13.6,15.6,-24,0,4.8,grooves=1,g_depth=0.4,g_width=0.7).cut(pin))
    arm('elbow_hub','G',hex_nut('x',15.4,16.4,-24,0,3.6,0.0).cut(pin))

    arm('elbow_cap','H',C('x',15.8,16.55,-24,0,3.15).cut(pin))
    arm('elbow_cheek','G',chisel('z',-10.22,-5.8,[(7.2,-24),(11.4,-26),(14,-23),(14,-16),(7.2,-15)],.89,.97))
    for i in range(2):
        arm('elbow_tendon'+str(i),'S',C('y',-23,-14,8.5+i*3.6,-9.65,1.19))
