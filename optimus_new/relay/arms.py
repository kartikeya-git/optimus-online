"""Relay Prime v9 Clean-Sheet Level-Fender Shoulders, Armored Mechanical Joints & Dynamic Anatomical Fists:
- Level Z=72.0 Truck Fender Canopy (cowling + flush tip_blade match block Z=72.0 with 0.00 mm step & 0.40 mm seam!)
- Tapered armored lat-ribcage contour on joint (replaces boxy square dark-grey chest ears!)
- Centered Robot Arms (steps=20 mm -> arm centerline X=81 directly under shoulder wheel!) with upper deltoid collar
- Heavy Armored Double-Drum Mecha Elbow Joint (slider armored drum + interlocking curved arm elbow shield -> ZERO pipe look!)
- Dramatically Tapered Hexagonal Mecha Forearm Gauntlet with angled wrist eaves & tight-hugging shrouded twin cannons
- Keyed Anti-Rotation Armored Wrist Slide + Spherical Ball-Socket Wrist Housing + Dynamic 15-deg Raked 3-Phalanx Mecha Fists."""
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
    wing('pauldron_silver','S',rover_slab('z',69.5,2.5,[(59.0,64.0),(64.2,65.2),(63.6,85.0),(59.0,85.5)],k=0.55).cut(tip_pocket))
    wing('pauldron_white_brow','W',rover_slab('y',42.50,3.2,[(44.8,63.2),(62.5,64.8),(63.6,69.5),(44.8,68.2)],k=0.55).cut(tip_pocket))
    wing('pauldron_stripe','K',chisel('y',42.50,45.8,[(45.5,55.5),(63.2,58.2),(64.4,62.8),(45.5,60.2)],0.80,0.95).cut(tip_pocket))
    wing('pauldron_glow','L',rover_slab('y',44.2,-1.75,[(47.8,57.2),(61.0,59.2),(61.6,61.2),(47.8,59.2)],k=0.32).cut(tip_pocket))
    # Ultra-flush Rover Mk II vented shoulder spoiler louvers (<= Z=72.25 -> preserves dead-level fender plane!)
    wing('wing_grate','K',hex_plate('z',70.8,72.05,46.4,58.0,65.0,86.0,1.6,1.6,0.84,0.95))
    for i in range(4):
        wing('wing_vane'+str(i),'S',rover_slab('z',71.4,0.85,[(47.8,66.6+4.8*i),(56.6,66.6+4.8*i),(56.6,68.8+4.8*i),(47.8,68.8+4.8*i)],k=0.25))

    # 3. ROVER MK II MULTI-TIER UPSWEPT DOGLEG SHOULDER WING-PAULDRON (dead-level Z=72.0 in Truck Mode, swept dogleg blade in Robot Mode!)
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
    # Swept Rover Mk II dogleg primary wing blade (peaks at X=44.2 with raked dogleg bevel, Z<=72.0 flush in Truck Mode!)
    tip('tip_blade','A',loft('x',[
        (44.2,[(53.0,68.2),(60.6,68.2),(60.8,70.6),(59.4,72.0),(53.6,72.0)]),
        (50.5,[(49.6,67.2),(60.6,67.2),(60.8,70.6),(58.8,72.0),(50.0,72.0)]),
        (58.5,[(48.6,66.6),(60.6,66.6),(60.8,70.4),(58.4,72.0),(48.8,72.0)]),
        (63.2,[(48.6,66.6),(60.6,66.6),(60.8,70.2),(58.4,72.0),(48.8,72.0)]),
        (66.5,[(48.6,66.5),(60.6,66.5),(60.8,68.6),(58.4,69.2),(48.8,68.8)])]).cut(tbore))
    # Secondary stainless rear vane behind the dogleg wing (Rover Mk II signature!)
    tip('tip_vane_s','S',loft('x',[
        (45.2,[(49.2,67.6),(53.4,67.6),(53.4,70.6),(49.6,70.4)]),
        (55.0,[(48.8,67.0),(52.6,67.0),(52.6,70.8),(49.0,70.6)]),
        (63.0,[(48.8,66.8),(52.2,66.8),(52.2,70.6),(49.0,70.4)])]).cut(tbore))
    # Bright Titanium-White leading dogleg edge + dark shadow slot + glowing amber strip!
    tip('tip_white','W',loft('x',[
        (45.0,[(57.4,69.6),(60.7,69.6),(60.7,71.95),(57.4,71.95)]),
        (55.5,[(56.8,69.6),(60.7,69.6),(60.7,71.95),(56.8,71.95)]),
        (63.0,[(56.8,69.6),(60.7,69.6),(60.7,71.95),(56.8,71.95)])]).cut(tbore))
    tip('tip_foil','K',loft('x',[
        (46.0,[(53.4,69.0),(56.8,69.0),(56.8,71.8),(53.4,71.8)]),
        (56.0,[(51.5,69.2),(55.2,69.2),(55.2,71.9),(51.5,71.9)]),
        (63.0,[(50.5,69.4),(54.2,69.4),(54.2,71.9),(50.5,71.9)])]).cut(tbore))
    tip('tip_glow','L',rover_slab('y',59.4,1.35,[(47.5,68.6),(63.0,68.6),(63.0,71.0),(49.5,71.0)],k=0.25).cut(tbore))

    # 4. SHARPLY V-TAPERED ARMORED LAT-RIBCAGE CONTOUR (joint -> kills boxy grey ears beside the chest!)
    #    Tapers aggressively inward from X=61.0 at Y=85 down to X=51.5 at Y=114.5 (clears step X>=64 at steps=20 mm!)
    j=d.family('joint',True)
    j('upper_arm','K',loft('y',[
        ( 85.0,[(43.0,11.0),(59.5,11.8),(61.0,15.5),(61.0,21.0),(43.0,21.0)]),
        ( 98.0,[(43.0,10.5),(56.8,11.4),(58.2,15.2),(58.2,21.0),(43.0,21.0)]),
        (114.5,[(43.0,11.5),(50.2,12.5),(51.5,16.0),(51.5,20.8),(43.0,20.8)])]))
    # Swept Crimson/Orange upper shoulder-to-chest fairing cap + dark mechanical oblique rib louvers + amber slit!
    j('lat_cap','A',chisel('z',10.2,14.2,[(44.2,86.2),(59.2,86.8),(57.4,96.5),(44.2,94.2)],0.82,0.95))
    for ir in range(2):
        yr = 98.2 + ir * 6.8
        xr = 55.6 - ir * 2.8
        j('lat_rib'+str(ir),'G',chisel('z',10.2,13.6,[(44.8,yr),(xr,yr+1.2),(xr-1.4,yr+4.8),(44.8,yr+4.2)],0.80,0.95))
    j('lat_glow','L',chisel('z',10.1,12.2,[(46.5,95.4),(56.2,96.4),(55.4,98.0),(46.5,97.2)],0.76,0.95))
    j('upper_strake','G',B(44.5,48.5,95,109,12,21))

    # 5. ATHLETIC CENTERED BICEP (DEAD-ON X=61.0 ELBOW AXIS!), ARMORED SHOULDER BRIDGE & CLEAN CRIMSON/WHITE ROCKER STEP!
    step=d.family('step',True)
    # Muscular curved deltoid collar closing shoulder-to-bicep void cleanly (centered on X=61.0!)
    step('bicep_deltoid','K',curved_loft('y',[
        (118.4,rounded_poly(octa(51.2,69.8, 9.0,26.0,3.6), 2.2, 4)),
        (122.5,rounded_poly(octa(49.8,70.4, 7.0,32.0,4.2), 2.6, 4)),
        (127.5,rounded_poly(octa(49.5,70.6, 8.2,44.0,4.8), 2.8, 4))]))
    step('bicep_deltoid_trim','G',chisel('z',6.2,9.8,[(53.0,119.0),(68.5,119.0),(69.5,123.6),(52.0,123.6)],0.82,0.95))
    step('bicep_root_shroud','K',loft('x',[
        (42.6,[(121.5,32.0),(142.0,32.0),(142.0,51.8),(121.5,51.8)]),
        (50.5,[(120.8,18.0),(144.5,18.0),(144.5,51.8),(120.8,51.8)])]))
    # Beefy sculpted mechanical shoulder-armpit truss + twin chrome hydraulic pistons (kills bare floating rod look!)
    step('bicep_inner_shroud','K',loft('x',[
        (36.5,[(123.5,14.5),(140.5,14.5),(140.5,38.5),(123.5,38.5)]),
        (50.5,[(121.0,11.0),(144.0,11.0),(144.0,42.0),(121.0,42.0)])]))
    for ip, zp in enumerate((18.5, 29.5)):
        step('bicep_piston'+str(ip),'S',C('x',37.2,50.8,131.5,zp,1.85))
    # Athletic curved-tapered bicep core centered cleanly on X=61.0 (eliminates 3.2 mm off-center crook!)
    step('step_frame','K',curved_loft('y',[
        (120.4,rounded_poly(octa(49.5,70.6, 8.8,49.5,5.2), 3.0, 4)),
        (129.0,rounded_poly(octa(49.2,70.8, 7.2,51.0,5.6), 3.2, 4)),
        (142.0,rounded_poly(octa(49.6,70.6, 7.8,49.8,5.4), 3.0, 4)),
        (149.2,rounded_poly(octa(50.5,70.4,10.0,46.0,4.8), 2.8, 4))]))
    # Sculpted 3D curved Titanium-White (W) bicep armor shell dead-centered on X=61.0!
    step('bicep_front','W',engrave(curved_loft('x',[
        (50.4,[(121.2,10.5),(147.8,11.0),(147.8,16.5),(121.2,16.5)]),
        (53.0,[(120.7, 7.8),(148.4, 8.4),(148.4,16.0),(120.7,16.0)]),
        (55.6,[(120.4, 5.8),(148.8, 6.4),(148.8,15.5),(120.4,15.5)]),
        (58.2,[(120.2, 4.6),(149.0, 5.2),(149.0,15.0),(120.2,15.0)]),
        (60.8,[(120.2, 4.2),(149.2, 4.8),(149.2,14.5),(120.2,14.5)]),
        (63.4,[(120.2, 4.6),(149.0, 5.2),(149.0,15.0),(120.2,15.0)]),
        (66.0,[(120.4, 5.8),(148.8, 6.4),(148.8,15.5),(120.4,15.5)]),
        (68.2,[(120.7, 7.8),(148.4, 8.4),(148.4,16.0),(120.7,16.0)]),
        (70.4,[(121.2,10.5),(147.8,11.0),(147.8,16.5),(121.2,16.5)])]),
        seam_cut('z',4.0,6.8,(52.0,130.5),(69.5,134.0),0.85),
        seam_cut('z',4.0,7.0,(52.5,141.0),(69.0,142.5),0.80)))
    # Crisp Rover Mk II multi-tier bicep armor relief (silver chamfered middle tier + raised white plate!)
    step('bicep_tier_s','S',rover_slab('z',6.2,-2.2,[(55.2,123.0),(66.4,123.0),(65.4,142.5),(56.2,142.5)],k=0.55))
    step('bicep_channel','K',hex_plate('z',3.8,6.8,57.4,64.2,124.5,145.0,1.6,1.6,0.84,0.95))
    for i in range(2):
        step('bicep_rib'+str(i),'S',B(58.5+3.0*i,60.1+3.0*i,125.5,144.0,3.6,5.6))
    # Armored lower-bicep elbow cuff wrapping cleanly over the telescoping Ø15.5 mm elbow drum!
    step('elbow_housing','K',loft('x',[
        (50.6,[(143.5, 9.6),(152.8,10.2),(152.8,16.0),(143.5,16.0)]),
        (60.8,[(143.0, 5.6),(153.2, 6.2),(153.2,16.0),(143.0,16.0)]),
        (70.4,[(143.5, 9.6),(152.8,10.2),(152.8,16.0),(143.5,16.0)])]))
    step('elbow_trim','G',hex_plate('z',5.2,8.2,55.2,66.4,145.5,152.0,1.4,1.2,0.80,0.95))
    step('elbow_cuff_hi','K',mech_drum('y',144.2,149.2,61,33,9.6,grooves=1,g_depth=0.65,g_width=1.1))
    step('hinge','G',C('x',51,68,144,32,6))

    # Sleek flush Crimson & Titanium-White side rocker step (NO protruding black waffle box on robot bicep!)
    step('step_edge','A',engrave(
        chisel('x',67.0,70.8,[(121.0,14.5),(127.0,11.5),(143.5,14.5),(149.2,20.5),(149.2,44.0),(145.5,49.5),(121.5,49.5)],0.86,0.94),
        seam_cut('x',69.6,71.2,(122,42.0),(147,42.0),0.8)))
    step('step_lip','W',hex_plate('z',49.4,52.4,50.5,70.4,121.5,146.5,2.6,2.6,0.84,0.94))
    step('step_cap_bar','W',hex_plate('x',69.8,71.2,123,145.5,43.5,48.2,1.2,0.9,0.82,0.95))
    step('step_recess','A',hex_plate('x',69.6,71.0,123.5,145.5,16.0,41.0,1.8,1.8,0.86,0.95))
    for i in range(2):
        step('step_tread'+str(i),'S',hex_plate('z',21.0+11.0*i,23.8+11.0*i,68.6,71.2,124.5,144.5,1.2,0.9,0.78,0.95))

    # 6. DRAMATICALLY TAPERED HEXAGONAL MECHA GAUNTLET + INTERLOCKING ELBOW SHIELD (arm)
    #    Strictly Y_local <= 20.4 so arm clears shin detent_boss & lock bolt_knob cleanly in Truck Mode!
    arm=d.family('arm',True)
    hand_pocket=B(-9.8,9.8,-5.2,22.0,-8.8,8.8)
    arm('cuff','K',curved_loft('y',[
        (-21.8,rounded_poly(octa(-13.6,13.2,-13.4,12.8,4.0), 2.4, 4)),
        (-10.5,rounded_poly(octa(-14.6,13.6,-14.0,13.2,4.4), 2.6, 4)),
        (  6.5,rounded_poly(octa(-13.2,12.6,-13.2,12.6,4.0), 2.4, 4)),
        ( 15.5,rounded_poly(octa(-11.8,11.6,-11.8,11.4,3.6), 2.2, 4)),
        ( 20.4,rounded_poly(octa(-10.8,10.8,-10.4,10.6,3.2), 2.0, 4))]).cut(hand_pocket))
    arm('wrist_eave_f','A',loft('x',[
        (-9.4,[(15.5,-11.4),(20.4,-10.6),(20.4,-8.8),(15.5,-9.2)]),
        ( 0.0,[(15.0,-13.4),(20.4,-12.0),(20.4,-8.8),(15.0,-9.4)]),
        ( 9.4,[(15.5,-11.4),(20.4,-10.6),(20.4,-8.8),(15.5,-9.2)])]).cut(hand_pocket))
    arm('brachial','G',hex_plate('y',-22.2,-18.0,-9.5,9.5,-9.5,10.0,2.8,2.8,0.84,0.95))

    # Sweeping curved Crimson front vambrace + upward-reaching interlocking elbow guard!
    arm('forearm_ridge','A',engrave(curved_loft('x',[
        (-12.2,[(-18.0,-13.6),( 15.5,-12.6),( 20.2,-10.6),( 20.2,-8.8),(-18.0,-10.0)]),
        ( -8.8,[(-21.0,-15.1),( 16.0,-14.0),( 20.3,-11.5),( 20.3,-8.9),(-21.0,-10.4)]),
        ( -5.4,[(-23.0,-16.2),( 16.5,-15.0),( 20.4,-12.2),( 20.4,-9.0),(-23.0,-10.8)]),
        ( -2.2,[(-24.0,-17.0),( 17.0,-15.6),( 20.4,-12.6),( 20.4,-9.1),(-24.0,-11.1)]),
        (  0.8,[(-24.4,-17.4),( 17.2,-15.8),( 20.4,-12.8),( 20.4,-9.2),(-24.4,-11.2)]),
        (  4.0,[(-23.8,-17.0),( 16.9,-15.6),( 20.4,-12.6),( 20.4,-9.1),(-23.8,-11.0)]),
        (  7.2,[(-22.8,-16.2),( 16.5,-15.0),( 20.4,-12.2),( 20.4,-9.0),(-22.8,-10.8)]),
        ( 10.4,[(-20.8,-15.0),( 16.0,-13.9),( 20.3,-11.5),( 20.3,-8.9),(-20.8,-10.4)]),
        ( 13.6,[(-18.0,-13.6),( 15.5,-12.6),( 20.2,-10.6),( 20.2,-8.8),(-18.0,-10.0)])]),
        seam_cut('z',-17.8,-14.8,(-8.0,-7.0),(8.0,-3.0),0.8),
        seam_cut('z',-17.8,-14.8,(-8.0, 7.5),(8.0, 9.5),0.8)).cut(hand_pocket))
    # Crisp Rover Mk II elbow cuff crown + swept outer forearm fin + recessed 3-slat dark vent & amber service tab!
    arm('forearm_cuff_w','W',loft('x',[
        (-9.4,[(-23.4,-14.6),(-18.0,-14.6),(-18.0,-12.0),(-23.4,-12.0)]),
        ( 0.8,[(-24.8,-16.2),(-19.4,-16.2),(-19.4,-12.4),(-24.8,-12.4)]),
        ( 9.6,[(-23.2,-14.6),(-18.0,-14.6),(-18.0,-12.0),(-23.2,-12.0)])]))
    # Swept Rover Mk II elbow-wrapping outer vambrace blade fin (Y=-24.4..+18.5, clears elbow & blaster!)
    arm('forearm_fin','A',rover_slab('x',12.0,3.0,[(-24.4,-11.5),(-16.0,-16.2),(14.0,-14.4),(18.8,-11.0),(14.0,-9.5),(-18.0,-9.5)],k=0.55).cut(hand_pocket))
    arm('wrist_slot','K',hex_plate('z',-16.8,-14.4,-5.6,6.2,3.5,15.2,1.6,1.6,0.84,0.95))
    arm('wrist_glow','L',rover_slab('z',-15.4,-1.9,[(-3.6,5.0),(4.2,5.0),(4.2,8.0),(-3.6,8.0)],k=0.35))
    for jv in range(2):
        arm('wrist_slat'+str(jv),'S',rover_slab('z',-15.4,-1.75,[(-3.4,9.6+2.6*jv),(4.0,9.6+2.6*jv),(4.0,11.2+2.6*jv),(-3.4,11.2+2.6*jv)],k=0.25))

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
    arm('tank_band','W',engrave(
        hex_plate('z',11.6,17.2,-12.6,13.0,-20.2,20.2,3.2,3.2,0.88,0.94),
        seam_cut('z',16.2,17.6,(-12.0,-10.0),(12.0,-10.0),0.8),
        seam_cut('z',16.2,17.6,(-12.0, 10.0),(12.0, 10.0),0.8)))
    for i,ty in enumerate((-16.2,16.2)):
        arm('tank_strap'+str(i),'S',hex_plate('z',16.6,17.8,-11.2,11.4,ty-1.3,ty+1.3,0.9,0.7,0.80,0.95))
    arm('tank_frame','K',hex_plate('z',16.4,17.6,4.2,11.4,-14.5,15.5,1.6,1.8,0.84,0.95))
    arm('tank_stripe','L',hex_plate('z',17.0,18.2,5.6,10.0,-12.5,13.5,1.1,1.3,0.78,0.95))
    arm('tank_hub','S',hex_nut('z',16.4,18.0,-4.5,-6.5,3.4,1.6))
    arm('tank_hole','K',C('z',16.0,17.6,-4.5,-6.5,1.85))
    arm('tank_plate_hi','W',hex_plate('z',16.4,17.5,-10.4,1.8,2.5,14.5,1.5,1.5,0.84,0.95))
    arm('palm_seat','G',panel('y',-17.68,-15.95,-9,9,-8,8,2))

    # 7. ROVER MK II 7-STEP TWIN-BARREL FOREARM RAIL-CANNONS (WHITE SHROUD + 3 VENTS + STEPPED BARRELS!)
    t_cut=B(17.4,19.35,-20,5,-1.65,1.65).fuse(B(18.65,20.45,-20,5,-3.25,3.25))
    bl=d.family('blaster',True)
    bl('blaster_shoe','G',bevel('x',17.85,21.8,-18.0,1.0,-5.4,5.4,1.4,0.5).cut(t_cut))
    bl('blaster_breech','W',engrave(loft('y',[
        (-16.8,rounded_poly(octa(20.6,24.8,-5.2,5.2,1.4), 0.9, 3)),
        (-11.0,rounded_poly(octa(20.6,25.8,-5.8,5.8,1.6), 1.0, 3)),
        ( -1.5,rounded_poly(octa(20.6,25.6,-5.6,5.6,1.6), 1.0, 3)),
        (  1.5,rounded_poly(octa(20.6,24.4,-4.8,4.8,1.2), 0.8, 3))]),
        seam_cut('x',24.6,26.2,(-7.0,-5.2),(-7.0,5.2),0.8)))
    # Twin chrome clamp straps + dark recessed 3-louver side vent (matching rover.py L428-432!)
    for ys in (-13.6, -3.2):
        bl('breech_strap'+str(int(ys+20)),'S',B(20.4,26.1,ys,ys+2.2,-6.0,6.0))
    bl('breech_rib','K',hex_plate('x',24.8,26.0,-11.0,-3.6,-4.2,4.2,1.0,1.0,0.82,0.95))
    for jb in range(3):
        bl('breech_slat'+str(jb),'S',B(25.3,26.35,-10.2+2.2*jb,-9.0+2.2*jb,-3.4,3.4))
    # Angled Crimson upper cannon cowl fin (matching rover.py L433-435!)
    bl('shroud_fin','A',rover_slab('z',-4.4,8.8,[(20.8,-16.8),(25.4,-16.8),(24.6,-4.0),(21.6,-4.0)],k=0.45))
    for i,z in enumerate((-2.65,2.65)):
        # 7-step Rover Mk II multi-diameter stepped metallic barrel + blind dark muzzle bore!
        bl('barrel_base'+str(i),'G',C('y',0.0,4.5,23.2,z,2.35))
        bl('barrel_mid'+str(i),'S',C('y',4.2,10.2,23.2,z,2.15))
        bl('jacket'+str(i),'K',C('y',9.8,11.6,23.2,z,2.38))
        bl('barrel_fore'+str(i),'S',C('y',11.4,16.4,23.2,z,1.98))
        bl('collar'+str(i),'K',C('y',16.2,17.8,23.2,z,2.28))
        bl('muzzle'+str(i),'S',C('y',17.6,20.4,23.2,z,1.95).cut(C('y',18.2,21.4,23.2,z,1.15)))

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
    # Chiseled multi-facet metallic back-of-hand gauntlet plate + Rover Mk II White/Silver outer hand guard!
    hand('hand_armor','G',engrave(
        chisel('z',-8.2,-5.6,[(-7.2,24.8),(6.8,24.8),(8.4,30.6),(7.6,34.4),(-8.4,36.2),(-9.0,31.2)],0.82,0.94),
        seam_cut('z',-8.4,-6.8,(-6.2,29.6),(0.0,31.8),0.7),
        seam_cut('z',-8.4,-6.8,( 5.8,29.0),(0.0,31.8),0.7)))
    hand('hand_guard_w','W',rover_slab('x',6.4,2.8,[(25.6,-6.2),(33.8,-5.4),(33.4,3.8),(25.6,4.2)],k=0.55))
    hand('hand_guard_s','S',rover_slab('x',8.4,1.0,[(26.8,-4.4),(32.4,-3.8),(32.2,2.2),(26.8,2.6)],k=0.35))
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

    # Lateral arm bridge spindle (at steps=20 mm, 13.5 mm deep structural engagement in torso!)
    step('arm_trunnion','K',mech_drum('x',7.5,50,129,48.3,5.2,grooves=4,g_depth=0.45,g_width=1.2))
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
    arm('elbow_hub','K',hex_nut('x',15.4,16.4,-24,0,3.6,0.0).cut(pin))
