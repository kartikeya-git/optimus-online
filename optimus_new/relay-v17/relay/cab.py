"""Cab shell, visor, dark glazing and two folding roof panels."""
from .kit import *

def make(d):
    p=d.family('cab');a=d.family('cab',True,True)

    # Low-profile engraved cab roof deck (pocketed for 180-deg folding visor)
    visor_pocket=B(-35.4,35.4,80.0,97.6,105.0,115.0).fuse(C('x',-35.4,35.4,87,111,3.2))
    p('cab_top','A',bevel('z',105,111,-41,41,85.5,155,4.5,1.2).cut(visor_pocket))
    p('roof_seal','O',bevel('z',110,111.8,-39,39,98.0,153.5,3.5,.7))
    p('aero','A',curved_loft('z',[
        (111.0,rounded_poly(octa(-15.5,15.5,98.5,153.5,3), 2.2, 4)),
        (112.4,rounded_poly(octa(-15.0,15.0,101.2,152.0,3), 2.2, 4)),
        (113.8,rounded_poly(octa(-12.5,12.5,110.5,147.5,2), 1.8, 4))]))
    hatch=bevel('z',113.5,114.4,-10.0,10.0,116.5,139.5,2,.4)
    hatch=engrave(hatch,
        seam_cut('z',113.9,115.0,(-9,122),(9,122),0.65),
        seam_cut('z',113.9,115.0,(-9,134),(9,134),0.65))
    p('top_hatch','G',hatch)
    a('hatch_rail','G',B(10.5,12.2,115,141,113.4,114.3))
    # Sleek curved low-profile Crimson roof aero-scoop + recessed glowing amber roof beacon bar (1.5+ mm clear of folded roof wings!)
    p('roof_scoop','A',curved_loft('z',[
        (110.8,rounded_poly([(-6.2,98.4),(6.2,98.4),(4.8,104.8),(-4.8,104.8)], 1.4, 4)),
        (114.4,rounded_poly([(-6.0,98.7),(6.0,98.7),(4.6,104.6),(-4.6,104.6)], 1.4, 4)),
        (117.4,rounded_poly([(-5.6,99.1),(5.6,99.1),(4.3,104.4),(-4.3,104.4)], 1.3, 4)),
        (119.0,rounded_poly([(-4.8,99.8),(4.8,99.8),(3.8,103.8),(-3.8,103.8)], 1.1, 4))]))
    p('roof_beacon_bezel','K',hex_plate('y',98.4,100.6,-4.8,4.8,114.4,117.8,0.8,0.8,0.84,0.95))
    p('roof_beacon','L',hex_plate('y',97.8,100.0,-3.8,3.8,115.1,117.1,0.6,0.5,0.78,0.95))
    a('roof_aero_strake','S',chisel('z',112.4,114.2,[(6.8,101.0),(9.4,101.0),(9.8,113.5),(7.2,113.5)],0.76,0.95))

    # Rear cab bulkhead + multi-fin sleeper louvers + bolted twin chrome breather canisters
    relief=B(-6.4,6.4,144.5,157,74,105)
    p('rear_bulkhead','A',bevel('y',148.5,154.5,-39,39,83,108,3).cut(relief))
    p('rear_grate','K',hex_plate('y',153.5,155.5,-18,18,86,105,2.5,2.5,0.86,0.95).cut(relief))
    for i in range(4):
        p('rear_slat'+str(i),'S',B(-16,16,154.5,155.9,88+i*4,90+i*4).cut(relief))
    a('rear_canister','S',mech_drum('y',154.2,158.8,22,95,4.2,grooves=1,g_depth=0.45,g_width=0.9))
    a('rear_canister_core','K',hex_nut('y',158.0,159.3,22,95,2.6,bore_r=1.1))
    a('rear_vent_lo','K',hex_plate('y',153.5,155.4,20,34,83,89,1.4,1.2,0.84,0.95))

    # Slanted split cab windshield, recessed wiper cowl, engraved doors & bolted chrome mirrors
    p('windscreen_frame','A',profile('x',-37.5,37.5,[(76,78),(89,105.5),(96,105.5),(83,78)]))
    p('windscreen_pillar','A',profile('x',-1.4,1.4,[(76.6,81.0),(87.8,104.2),(91.6,104.2),(81.2,81.0)]))
    a('windshield','V',profile('x',1.5,33.8,[(76.9,81.5),(87.6,103.5),(91.2,103.5),(81,81.5)]))
    a('wiper','G',profile('x',4,29,[(77,83.5),(78,85.5),(81,85.5),(81,83.5)]))
    door=engrave(profile('x',34.5,40.2,[(78,77),(92,106.5),(153.5,106.5),(153.5,82.4),(111.7,82.4),(107,77)]),
        seam_cut('x',39.3,40.6,(124.5,78),(124.5,105.5),0.75),
        seam_cut('x',39.3,40.6,(84,82),(124.5,82),0.7))
    a('door','A',door)
    a('window_trim','K',profile('x',39.6,40.6,[(84,82.5),(94,104.0),(123,104.0),(123,82.5)]))
    a('side_window','V',profile('x',40.1,41.1,[(86,84.5),(95,102.2),(121,102.2),(121,84.5)]))
    a('window_seal','D',B(40.1,41.1,119,121,83.5,103.0))
    a('mirror_support','G',B(40,44.5,110,113,90,95))
    a('mirror_arm_lo','S',B(40,44.0,110.5,112.5,86.5,88.5))
    a('mirror','S',hex_plate('y',108,115,43.0,48.5,85,101.5,1.6,1.6,0.82,0.94))
    a('mirror_face','V',panel('y',114,115.5,43.8,47.8,87,99.5,1))
    a('door_handle','S',hex_plate('x',39.2,41.3,112,121,82.5,84.8,1.0,0.8,0.78,0.95))
    # Iconic Royal Cobalt Blue horizontal cab lower beltline stripe matching the reference armored tractor!
    a('door_step_trim','B',hex_plate('x',39.6,41.4,81.0,148.5,77.2,82.6,1.2,0.8,0.84,0.95))
    a('cab_seam','O',B(39.2,40.5,125,126,79,105.5))
    a('quarter_bevel','O',profile('x',39.8,41,[(128,81),(150.5,81),(150.5,105.5),(145.5,105.5),(142,87),(128,85)]))
    a('quarter_panel','A',profile('x',40,41.4,[(129,86),(143,87),(147.5,104.8),(135,104.8),(129,98)]))
    for j in range(3):
        a('cab_sharkfin'+str(j),'S',profile('x',40.9,41.65,[(132,89+3.8*j),(142,90+3.8*j),(142,92+3.8*j),(132,90.5+3.8*j)]))

    # Cab tilt fork straddling the stiffened mast (0.40 mm clear of Ø7.3 mm inner_lift!)
    a('tilt_fork','G',slot('x',4.05,6.65,116,100,0,7,3.9).cut(C('x',3,7.5,116,100,1.9)))
    p('roof_saddle','K',panel('z',105.5,109.0,-6.8,6.8,106,127,2))

    # Shrouded 180-deg aerodynamic sunvisor + 5 machined amber roof beacons (hinged at Y=87, Z=111)
    vbore=C('x',-41.5,41.5,87,111,1.62)
    a('visor_eye','G',chisel('x',35.5,40.4,[(84.2,108.4),(89.8,108.4),(90.4,111.5),(88.8,113.8),(85.2,113.8),(83.8,111.5)],0.84,0.92).cut(vbore))
    for n,(g,c,obj) in list(d.shapes.items()):
        if g=='cab':
            lo,hi=bounds(obj)
            if hi[1]>85.0 and lo[1]<89.0 and hi[2]>109.0 and lo[2]<113.0:
                d.shapes[n]=(g,c,obj.cut(vbore))
    p('visor_pin','S',C('x',-40.0,40.0,87,111,1.35))
    v=d.family('visor');vp=d.family('visor',True,True)
    v('visor_barrel','G',C('x',-34.9,34.9,87,111,2.60).cut(vbore))
    # Sleek curved aerodynamic sunvisor concealing visor_barrel cleanly in truck mode!
    v('sunshade','A',curved_loft('z',[
        (108.8,rounded_poly(sym([(0,78.2),(28.5,78.8),(34.6,81.8),(34.6,87.5),(0,87.5)]), 2.2, 4)),
        (110.2,rounded_poly(sym([(0,77.9),(29.2,78.4),(34.8,81.4),(34.8,87.8),(0,87.8)]), 2.4, 4)),
        (111.5,rounded_poly(sym([(0,78.2),(29.0,78.7),(34.6,81.7),(34.6,87.6),(0,87.6)]), 2.4, 4)),
        (112.5,rounded_poly(sym([(0,79.2),(28.0,79.8),(33.6,82.5),(33.6,87.4),(0,87.4)]), 2.0, 4))]).cut(vbore))
    # Iconic 4 crisp glowing amber armored cab roof clearance bars on sleek Crimson brow (matches reference!)
    v('marker_tray','K',hex_plate('z',112.0,113.5,-26.5,26.5,79.2,84.4,1.6,1.2,0.82,0.95))
    for idx,xm in enumerate((-21,-10.5,0,10.5,21)):
        v('marker_bezel'+str(idx),'A',hex_plate('z',112.8,114.4,xm-4.4,xm+4.4,79.4,83.8,1.0,0.9,0.84,0.95))
        v('marker'+str(idx),'L',hex_plate('z',113.6,115.6,xm-3.4,xm+3.4,79.0,82.8,0.7,0.6,0.80,0.95))

    # Streamlined aerodynamic roof fairings (sleek flush sleeper-cab silhouette in Truck Mode!)
    roof=d.family('roof',True)
    bore=C('y',97,155,20,118,1.91)
    for i,y in enumerate((100,144)):
        a('roof_eye'+str(i),'A',chisel('y',y,y+6.2,[(17.0,110.5),(23.0,110.5),(23.0,118.8),(21.4,120.5),(18.6,120.5),(17.0,118.8)],0.84,0.92).cut(bore))
    a('roof_pin','S',C('y',100.3,150.7,20,118,1.62))
    roof('hinge_barrel','G',C('y',106.8,143.6,20,118,2.95).cut(bore))
    roof('hinge_shroud','J',chisel('y',106.9,143.5,[(17.8,116.2),(23.6,116.2),(25.4,119.2),(21.6,120.4),(18.2,119.6)],0.86,0.94).cut(bore))
    roof('hinge_flange','A',B(22.5,28,107.2,143.2,115.2,117.8).cut(bore))
    leaf=curved_loft('x',[
        (24.0,rounded_poly(octa(100,149,114.2,119.6,1.8), 1.4, 4)),
        (29.5,rounded_poly(octa(102,150,114.2,118.8,1.8), 1.4, 4)),
        (34.5,rounded_poly(octa(105,148.5,114.2,117.6,1.4), 1.2, 4)),
        (38.8,rounded_poly(octa(109,147,114.2,116.4,1.0), 1.0, 4))])
    leaf=engrave(leaf,
        seam_cut('z',117.5,122,(24,116),(39,118),0.75),
        seam_cut('z',117.5,122,(24,134),(39,132),0.75))
    roof('roof_leaf','B',leaf)
    roof('roof_strake','S',chisel('x',27.2,29.2,[(104,119.0),(108,120.3),(145,120.3),(147,119.0)],0.78,0.95))

    # The underside of each roof leaf becomes half of the central
    # spine. Its bevel closes toward x=0 about the x=20 roof hinge.
    roof('spine_seat','K',hex_plate('z',114.56,116.54,24.18,38.5,102,147.7,2.2,2.2))
    roof('spine_shell','W',chisel('z',113.79,115.79,[
        (24.85,114),(28.7,104.2),(32,108.1),(38.75,110.3),
        (38.75,145.4),(31.3,145.4),(25.3,139.8)],.92,.96))
    roof('spine_centre','S',chisel('z',113.56,115.10,[
        (29.4,119),(32,115.8),(38.6,115.8),(38.6,135.6),(30.5,135.6)],.89,.94))
    roof('spine_rib','G',chisel('z',113.36,114.54,[(24.9,117),(26.5,114),(27,134),(25.3,133)],.85,.92))
    roof('spine_cap','H',chisel('z',113.38,114.59,[(31.5,141.6),(38.6,141.6),(38.6,143.4),(33.5,143.4)],.87,.94))
    roof('spine_exhaust','D',chisel('z',113.37,115.54,[(28.4,102.9),(38,102.9),(38.7,115),(31.8,114.8)],.92,.92))
    for i in range(4):
        y=104.15+i*2.64
        roof('spine_vane'+str(i),'G',chisel('z',113.08,114.34,[(30+i*.72,y),(38.4,y),(38.4,y+1.37),(30.45+i*.72,y+1.37)],.88,.96))
    for i,y in enumerate([117,135]):
        roof('spine_lock'+str(i),'K',hex_nut('z',113.26,114.54,28.5,y,.92,.31))

    # Four dark recessed intakes flank the folding spine. Stay below
    # the truck fairings when they open flat against the roof.
    a('dorsal_sill','O',chisel('z',110.3,111.98,[(23.6,99),(35.6,99),(40,109),(40,145.5),(35.5,153),(23.7,150)],.96,.93))
    a('dorsal_bridge','A',chisel('z',111,112.06,[(23.8,119.5),(39,120.5),(39,130.8),(24.2,131.6)],.94,.94))
    for i,y in enumerate([100.1,130.4]):
        v=str(i)
        a('cooler_bezel'+v,'S',hex_plate('z',110.75,112.13,24.05,39.52,y,y+19.65,2.5,2.5))
        a('cooler_well'+v,'D',hex_plate('z',111.5,112.28,25.05,38.42,y+1,y+18.55,1.92,2.1))
        for k in range(5):
            t=y+3.25+2.91*k
            a('cooler_fin'+v+str(k),'G',chisel('z',111.91,112.64,[(26.4,t),(37,t),(36.6,t+1.55),(26.4,t+1.55)],.94,.87))
    a('dorsal_latch','K',chisel('z',111.36,112.28,[(28,124),(36.2,124),(34.8,125.7),(27.1,125.7)],.92,.94))

    for n,(g,c,sh) in list(d.shapes.items()):
        if g!='cab':continue
        lo,hi=bounds(sh)
        if hi[0]>32 and lo[1]<118 and hi[1]>114 and lo[2]<102 and hi[2]>98:
            d.shapes[n]=(g,c,sh.cut(C('x',32,54,116,100,2)))

    # 90-DEG HINGED TALL CHROME SMOKESTACKS ON CAB (UPRIGHT ABOVE ROBOT BACKPACK & UPRIGHT BEHIND TRUCK CAB!)
    # Pivot at (X=±46.5, Y=142.0, Z=95.0):
    #   - Truck Mode (r=0 deg): Stands vertically Z=78..166 mm behind cab doors with 45-deg slash-cut chrome exhaust tips!
    #   - Robot Mode (r=90 deg): Swings straight UP over robot backpack (Y_torso=107 -> 19 mm, towering beside helmet V-fins!)
    sbore=C('x',40.2,57.0,142.0,95.0,1.95)
    for n,(g,c,sh) in list(d.shapes.items()):
        if g!='cab':continue
        lo,hi=bounds(sh)
        if (hi[0]>40.2 or lo[0]<-40.2) and lo[1]<144.5 and hi[1]>139.5 and lo[2]<97.5 and hi[2]>92.5:
            d.shapes[n]=(g,c,sh.cut(sbore if hi[0]>40.2 else mirror(sbore)))
    a('stack_ear','G',chisel('x',39.8,43.6,[(137.5,90.5),(146.5,90.5),(146.5,99.5),(137.5,99.5)],0.84,0.94).cut(sbore))
    a('stack_pin','S',C('x',40.8,52.8,142.0,95.0,1.65))
    pipe=d.family('stack',True)
    # Armored cylindrical-oval chrome muffler canister + perforated heat shield + glowing vertical amber cab marker light!
    pipe('stack_hinge','G',C('x',44.2,52.6,142.0,95.0,4.6).cut(sbore))
    pipe('muffler_body','S',curved_loft('z',[
        ( 79.0, arc_pts(49.8,142.0,4.5,5.0,0,340,18)),
        ( 84.0, arc_pts(50.2,142.0,5.0,5.8,0,340,18)),
        (115.0, arc_pts(50.2,142.0,5.0,5.8,0,340,18)),
        (119.5, arc_pts(49.8,142.0,4.0,4.6,0,340,18))]).cut(sbore))
    pipe('muffler_bezel','K',hex_plate('x',53.8,55.3,138.6,145.4,98.2,117.4,1.4,1.4,0.84,0.95))
    pipe('muffler_glow','L',hex_plate('x',54.6,55.9,140.0,144.0,99.6,116.0,0.9,0.9,0.78,0.95))
    pipe('muffler_bolt_ring','G',C('x',53.6,55.3,142.0,95.0,3.4).cut(sbore))
    for k in range(4):
        pipe('muffler_strap'+str(k),'S',B(44.6,54.2,135.4,136.8,87.0+6.8*k,89.4+6.8*k))
    # Louvered heat shield and turned bands, leaving the rotating journal clear.
    for i,z in enumerate([80.5,85.7,117,121]):
        pipe('stack_collar'+str(i),'G' if i%2 else 'S',C('z',z,z+1.45,50 if z<119 else 49.2,142,5.65 if z<119 else 4.5))
    for i in range(4):
        pipe('screen_rib'+str(i),'G',B(53.6,55.7,139,145,87.8+i*1.43,88.45+i*1.43))
    a('door_kick','B',chisel('x',40.3,41.74,[(88,78),(121,78),(121,81.6),(106,81.6),(102,80.5),(90,80.5)]))
    a('quarter_valance','S',chisel('x',40.7,42,[(125,82.2),(135,82.2),(135,84.7),(130,84.7),(126.4,88),(125,88)],.97,.9))
    for i in range(3):
        a('door_vent'+str(i),'G',chisel('x',40.65,42.15,[(129,88+3*i),(135,89+3*i),(135,90.6+3*i),(129,89.7+3*i)],.96,.87))
    # Tall heavy brushed-silver cylindrical exhaust chimney + machined bands + iconic 45-deg aft-angled exhaust tip!
    pipe('chimney_main','S',C('z',118.0,130.0,49.2,142.0,4.03))
    pipe('chimney_band0','G',mech_drum('z',124.5,129.0,49.2,142.0,4.35,grooves=1,g_depth=0.4,g_width=0.9))
    pipe=d.family('pipe',True)
    pipe('chimney_stem','S',C('z',123.8,159,49.2,142,3.23))
    pipe('chimney_band1','G',mech_drum('z',156.6,159.6,49.2,142.0,4.35,grooves=1,g_depth=0.4,g_width=0.9))
    # The exhaust bends above the telescopic section.
    pipe('chimney_tip','S',curved_loft('z',[
        (158.0, arc_pts(49.2,142.0,3.8,3.8,0,340,18)),
        (161.2, arc_pts(49.2,143.2,3.8,3.8,0,340,18)),
        (165.0, arc_pts(49.2,145.6,3.7,3.7,0,340,18)),
        (168.5, arc_pts(49.2,148.2,3.6,3.6,0,340,18)),
        (171.5, arc_pts(49.2,150.4,3.5,3.5,0,340,18))]))
    pipe('chimney_void','D',curved_loft('z',[
        (169.5, arc_pts(49.2,149.1,2.4,2.4,0,340,14)),
        (171.8, arc_pts(49.2,150.6,2.4,2.4,0,340,14))]))

    hollow(d)

def hollow(d):
    bore=C('z',101,165,49.2,142,3.54)
    for name,(g,c,sh) in list(d.shapes.items()):
        if g.startswith('stack') and bounds(sh)[1,2]>101:
            d.shapes[name]=(g,c,sh.cut(bore if g[-1]=='R' else mirror(bore)))
