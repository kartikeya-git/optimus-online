"""Relay Prime v12 — Reference-Matched Heavy Armored Optimus Prime Truck Front & 3D V-Chest:
- FAITHFUL MATCH TO REFERENCE ARMORED TRACTOR:
    * PART 1 (CENTER: grille + narrowed podR/L X=±3.15..±42.2):
      Thick chamfered OCTAGONAL BRIGHT TITANIUM-WHITE (W) grille frame (X=±23.2, Y=-5.8, Z=27.5..81.0)
      enclosing a deep charcoal cavity (K) with 5 heavy continuous horizontal chrome bars (S) + glowing amber
      hood crest lamp (L) + sleek uncluttered Crimson longnose hood (A) with thin Royal Cobalt power stripe!
    * PARTS 2 & 3 (WIDE PROTRUDING HORIZONTAL AMBER HEADLAMP PODS across pod outer + blockR/L):
      Wide horizontal triple-segment glowing warm-amber armored headlamps protruding forward beside the grille,
      sloped amber turn-signal brow lights tucked under muscular stepped Crimson fenders rising cleanly to Z=72.0,
      and bold chamfered Bright Titanium-White (W) angular front wheel-arch flares!
    * HEAVY CHAMFERED BRIGHT TITANIUM-WHITE FRONT BUMPER (skid + cornerR/L + padR/L):
      Continuous sculpted Titanium-White armored bull-bumper with deep recessed black fog pockets housing
      wide glowing warm-amber horizontal fog-lamp bars directly under the headlamps + outer lower amber slits!
- ROBOT MODE (podR/L hinged at X=±22.8, X=±3.15..±42.2):
    * Preserves the clean-sheet 8-deg swept 3D V-chest with giant tinted windshields, 3-bar glowing amber intakes,
      and narrow V-tapered silver/white abdomen radiator!"""
from .kit import *

def make(d):
    front=d.family('grille');p=d.family('grille',True,True)

    # Master continuous bonnet profile function (shared identically by grille Y=0..19.55 and bonnet Y=19.85..75.5!)
    def hood_top_z(x, y):
        """Smooth automotive longnose deck: Z=82.0 at Y=0 -> Z=84.2 at Y=75.5, gentle crown across X=0..42.1."""
        rake = 2.2 * (y / 75.5)
        ax = abs(x)
        if ax <= 15.5:
            drop = 0.8 * ((ax / 15.5) ** 2)
        elif ax <= 38.0:
            t = (ax - 15.5) / 22.5
            drop = 0.8 + 4.2 * (t ** 1.65)
        else:
            t = min(1.0, (ax - 38.0) / 4.1)
            drop = 5.0 + 2.6 * (t ** 1.35)
        return 82.0 + rake - drop

    def bonnet_half_sec(y, x_start=0.0, x_end=42.1, thick=3.6):
        xs = [x_start + (x_end - x_start) * i / 20 for i in range(21)]
        top = [(x, hood_top_z(x, y)) for x in xs]
        bot = [(x, min(hood_top_z(x, y) - 1.4, max(72.8, hood_top_z(x, y) - thick))) for x in reversed(xs)]
        return top + bot

    def bonnet_center_sec(y, x_lim=21.2):
        xs = [-x_lim + 2 * x_lim * i / 24 for i in range(25)]
        top = [(x, hood_top_z(x, y)) for x in xs]
        return [(-x_lim, 72.8), (x_lim, 72.8)] + list(reversed(top))

    # 1. HEAVY CHAMFERED TITANIUM-WHITE CENTER BUMPER CHIN + V-RADIATOR ABDOMEN CORE
    front('front_beam','K',loft('x',[
        (-33.5,[( 9.5,14.5),(15.6,14.2),(15.6,23.2),( 9.5,22.8)]),
        (-22.0,[( 7.2,13.5),(15.6,13.0),(15.6,24.8),( 7.2,24.2)]),
        (-13.8,[( 2.8,12.2),(15.6,11.6),(15.6,26.8),( 2.8,26.2)]),
        (  0.0,[( 0.0,11.8),(15.6,11.4),(15.6,27.2),( 0.0,26.8)]),
        ( 13.8,[( 2.8,12.2),(15.6,11.6),(15.6,26.8),( 2.8,26.2)]),
        ( 22.0,[( 7.2,13.5),(15.6,13.0),(15.6,24.8),( 7.2,24.2)]),
        ( 33.5,[( 9.5,14.5),(15.6,14.2),(15.6,23.2),( 9.5,22.8)])]))
    # Heavy chamfered & curved Titanium-White (W) center bumper block directly beneath the octagonal grille
    front('skid','W',loft('z',[
        (10.8,rounded_poly(sym([(0,-4.4),(14.0,-3.6),(18.5, 1.5),(18.5,11.5),(0,11.5)]),1.6,4)),
        (13.5,rounded_poly(sym([(0,-5.2),(15.5,-4.4),(20.0, 1.5),(20.0,11.5),(0,11.5)]),2.0,4)),
        (25.5,rounded_poly(sym([(0,-5.2),(16.2,-4.4),(20.5, 1.5),(20.5,11.5),(0,11.5)]),2.0,4)),
        (27.2,rounded_poly(sym([(0,-4.4),(15.2,-3.6),(19.0, 1.5),(19.0,11.5),(0,11.5)]),1.6,4))]))
    front('skid_recess','K',loft('x',[
        (-11.5,[(-5.3,13.4),(-2.0,13.4),(-2.0,23.5),(-5.3,23.5)]),
        (  0.0,[(-5.6,13.4),(-2.0,13.4),(-2.0,23.5),(-5.6,23.5)]),
        ( 11.5,[(-5.3,13.4),(-2.0,13.4),(-2.0,23.5),(-5.3,23.5)])]))
    # Robot abdomen silver radiator slats cleanly integrated into center bumper recess!
    for i, z in enumerate((15.2, 19.4)):
        front('ab_slat'+str(i),'S',loft('x',[
            (-9.6,[(-5.5,z),(-2.4,z+0.3),(-2.4,z+2.6),(-5.5,z+2.3)]),
            ( 0.0,[(-5.8,z),(-2.4,z+0.3),(-2.4,z+2.6),(-5.8,z+2.3)]),
            ( 9.6,[(-5.5,z),(-2.4,z+0.3),(-2.4,z+2.6),(-5.5,z+2.3)])]))
    # Stealth dark-charcoal recessed bumper intake bridge (keeps Robot waist V-tapered & Truck bumper high-contrast!)
    p('bumper_bridge','K',loft('x',[
        (17.5,[(1.0,11.5),(11.0,11.5),(11.0,24.8),(1.0,24.8)]),
        (34.5,[(3.2,12.0),(11.4,12.0),(11.4,24.4),(3.2,24.4)])]))
    p('bumper_vent_in','G',hex_plate('y',2.2,4.4,21.0,32.5,14.5,22.2,1.2,1.2,0.84,0.95))

    # 2. BOLD OCTAGONAL BRIGHT TITANIUM-WHITE (W) 5-BAR GRILLE CORE & LOWER OCTAGONAL SILL
    front('center_spine','K',loft('z',[
        (27.0,sym([(0,-2.8),(2.15,-2.4),(2.15,15.6),(0,15.6)])),
        (37.2,sym([(0,-2.8),(2.15,-2.4),(2.15,15.6),(0,15.6)])),
        (72.8,sym([(0,-2.8),(2.15,-2.4),(2.15,15.6),(0,15.6)])),
        (78.6,sym([(0,-2.4),(2.15,-2.0),(2.15,15.6),(0,15.6)]))]))
    front('lower_rad_box','K',loft('z',[
        (27.0,sym([(0,-2.4),(16.0,-2.0),(18.5, 2.0),(18.5,15.6),(0,15.6)])),
        (37.2,sym([(0,-2.4),(19.5,-2.0),(21.5, 2.0),(21.5,15.6),(0,15.6)]))]))
    # Thick chamfered & curved octagonal bottom sill & angled lower corners (W Titanium-White matching reference!)
    front('lower_sill','W',loft('z',[
        (27.2,rounded_poly(sym([(0,-5.4),(15.8,-4.8),(19.2,-1.5),(19.2,2.2),(0,2.2)]),1.6,4)),
        (31.8,rounded_poly(sym([(0,-5.8),(18.0,-5.0),(21.8,-1.5),(21.8,2.2),(0,2.2)]),2.0,4)),
        (33.4,rounded_poly(sym([(0,-5.6),(17.2,-4.8),(21.2,-1.5),(21.2,2.2),(0,2.2)]),1.8,4))]))
    p('lower_rad_col','W',loft('z',[
        (27.2,[(14.4,-5.4),(18.6,-4.4),(20.2, 2.2),(14.8, 2.2)]),
        (37.2,[(17.6,-5.8),(22.6,-4.2),(23.2, 2.2),(17.8, 2.2)])]))
    # Bar 0 (lowest of the 5 heavy horizontal metallic grille bars inside the octagonal frame!)
    front('lower_rad_bar0','S',loft('x',[
        (-16.2,[(-4.8,33.6),(-1.0,33.9),(-1.0,37.2),(-4.8,36.9)]),
        (  0.0,[(-5.0,33.6),(-1.0,33.9),(-1.0,37.2),(-5.0,36.9)]),
        ( 16.2,[(-4.8,33.6),(-1.0,33.9),(-1.0,37.2),(-4.8,36.9)])]))
    # Bars 1..4 center bridge on center_spine (EXACT match to pod's 4 upper bars -> 5 thick unbroken bars total!)
    for i in range(4):
        zb = 40.6 + i * 7.8
        front('spine_slat'+str(i),'S',loft('x',[
            (-2.15,[(-4.8,zb),(-2.2,zb+0.3),(-2.2,zb+3.6),(-4.8,zb+3.3)]),
            ( 0.00,[(-4.9,zb),(-2.2,zb+0.3),(-2.2,zb+3.6),(-4.9,zb+3.3)]),
            ( 2.15,[(-4.8,zb),(-2.2,zb+0.3),(-2.2,zb+3.6),(-4.8,zb+3.3)])]))

    # 3. PROUD CURVED OCTAGONAL TITANIUM-WHITE (W) GRILLE CROWN + GLOWING AMBER CREST LAMP + CLEAN CRIMSON HOOD!
    front('header','W',loft('y',[
        (-5.6, rounded_poly([(-17.2,72.8),(17.2,72.8),(20.8,76.8),(16.2,81.4),(-16.2,81.4),(-20.8,76.8)], 2.2, 4)),
        (-1.6, rounded_poly([(-21.2,72.8),(21.2,72.8),(21.2,77.6),(16.2,81.8),(-16.2,81.8),(-21.2,77.6)], 2.4, 4)),
        ( 2.2, bonnet_center_sec(2.2, 21.2))]))
    front('header_rear','A',curved_loft('y',[
        ( 2.2,  bonnet_center_sec(2.2, 21.2)),
        ( 7.5,  bonnet_center_sec(7.5, 21.2)),
        (13.5,  bonnet_center_sec(13.5, 21.2)),
        (19.55, bonnet_center_sec(19.55, 21.2))]))
    def ridge_sec(y, hw_top=9.5, hw_bot=11.4, h_add=1.1):
        zc = hood_top_z(0, y)
        return sym([(0, zc + h_add), (hw_top, zc + h_add - 0.5), (hw_bot, zc - 0.6), (0, zc - 0.6)])
    front('header_ridge','A',loft('y',[
        ( 2.2,  ridge_sec( 2.2,  8.6, 10.6, 0.9)),
        (19.55, ridge_sec(19.55, 10.0, 12.0, 1.1))]))
    # Subtle dark Royal-Cobalt/Charcoal center power-channel hood stripe (matches reference — NO chunky white stripes!)
    front('header_stripe','B',loft('y',[
        ( 2.2,  sym([(0, hood_top_z(0, 2.2)+1.15),(3.2, hood_top_z(3.2, 2.2)+1.05),(3.2, 77.0),(0, 77.0)])),
        (19.55, sym([(0, hood_top_z(0,19.55)+1.30),(4.0, hood_top_z(4.0,19.55)+1.20),(4.0, 77.0),(0, 77.0)]))]))
    # Glowing amber rectangular hood crest light perched cleanly on the angled top bevel of the white octagonal crown!
    front('hood_emblem','K',loft('y',[
        (-3.6,[(-6.8,79.6),(6.8,79.6),(6.8,81.8),(-6.8,81.8)]),
        ( 2.0,[(-6.8,80.4),(6.8,80.4),(6.8,82.6),(-6.8,82.6)])]))
    front('hood_tab','L',loft('y',[
        (-3.8,[(-5.0,80.2),(5.0,80.2),(5.0,82.1),(-5.0,82.1)]),
        ( 1.4,[(-5.0,81.0),(5.0,81.0),(5.0,82.9),(-5.0,82.9)])]))

    dowel=C('z',25,83,22.8,.3,2.04)
    dowel_both=dowel.fuse(mirror(dowel))
    p('pivot_cap','A',curved_loft('y',[
        ( 0.2,  bonnet_half_sec( 0.2, 20.0, 42.1, 8.0)),
        ( 6.5,  bonnet_half_sec( 6.5, 20.0, 42.1, 8.0)),
        (13.0,  bonnet_half_sec(13.0, 20.0, 42.1, 8.0)),
        (19.55, bonnet_half_sec(19.55, 20.0, 42.1, 8.0))]))
    p('pivot_liner','K',B(38.8,42.1,14.5,19.55,56.2,72.8))
    p('brow_flash','A',loft('x',[
        (20.0,[(-2.2,72.8),(1.6,72.8),(1.6,hood_top_z(20.0,1.6)),(-2.2,77.2)]),
        (34.0,[(-1.4,72.8),(1.6,72.8),(1.6,hood_top_z(34.0,1.6)),(-1.4,75.8)]),
        (42.1,[(-0.8,72.8),(1.6,72.8),(1.6,hood_top_z(42.1,1.6)),(-0.8,74.4)])]))
    p('pivot_base','K',loft('x',[
        (13.5,[(-1.6,29.0),(15.6,29.0),(15.6,37.0),(-1.6,37.0)]),
        (22.8,[(-0.8,33.0),(15.6,33.0),(15.6,37.0),(-0.8,37.0)]),
        (36.0,[( 0.8,35.8),( 8.0,35.8),( 8.0,37.0),( 0.8,37.0)])]))
    for n,(g,k,obj) in list(d.shapes.items()):
        if g=='grille':
            lo,hi=bounds(obj)
            if hi[2]>25.0 and lo[1]<2.4 and hi[1]>-1.8 and (hi[0]>20.6 or lo[0]<-20.6):
                d.shapes[n]=(g,k,obj.cut(dowel_both))
    p('lamp_pin','G',C('z',30,77,22.8,.3,1.73))

    # 4. REVERSIBLE CHEST-WINDSHIELD / OCTAGONAL-GRILLE + INNER HEADLAMP PODS (podR/L, X=3.15..42.2!)
    #    - Truck face (-Y):
    #        * X=3.15..23.2: Deep charcoal cavity (K) + 4 heavy continuous horizontal chrome bars (S) +
    #          THICK CHAMFERED BRIGHT TITANIUM-WHITE (W) vertical octagonal surround pillar (X=17.5..23.4, Y=-5.8)!
    #        * X=23.2..42.2: Clean Crimson body panel (A) + INNER HALF of the WIDE PROTRUDING GLOWING AMBER HEADLAMP POD
    #          (Z=39.0..54.5, Y=-4.9!) + recessed dark bezel + crisp horizontal amber brow signal slit (Z=58.0..61.4)!
    #    - Robot face (+Y): 8-deg 3D swept V-chest with giant tinted windshields & 3-bar glowing amber intakes!
    pod=d.family('pod',True)
    pod('pod_hull','K',loft('x',[
        ( 3.15,[(-2.2,45.8),( 1.1,46.8),( 1.5,49.0),( 1.5,69.8),( 1.1,72.0),(-2.2,72.0),(-2.4,69.5),(-2.4,44.8)]),
        (16.0,[(-2.2,40.8),( 1.9,41.6),( 2.3,44.0),( 2.3,69.8),( 1.9,72.0),(-2.2,72.0),(-2.4,69.5),(-2.4,40.2)]),
        (23.5,[(-2.0,38.4),( 2.5,38.4),( 2.9,41.0),( 2.9,69.8),( 2.5,72.0),(-2.0,72.0),(-2.2,69.5),(-2.2,38.4)]),
        (42.2,[(-1.4,38.4),( 3.6,38.4),( 4.0,41.0),( 4.0,69.5),( 3.6,72.0),(-1.4,72.0),(-1.6,69.2),(-1.6,38.8)])]))

    # Thick chamfered & curved Bright Titanium-White (W) vertical octagonal grille pillar (X=17.6..23.4, proud at Y=-5.8!)
    pod('truck_rad_col','W',loft('z',[
        (38.4,rounded_poly([(17.0,-5.4),(22.4,-4.2),(23.2, 0.4),(17.0, 0.4)], 1.2, 4)),
        (42.5,rounded_poly([(18.0,-5.8),(23.4,-4.4),(23.6, 0.4),(18.0, 0.4)], 1.4, 4)),
        (68.2,rounded_poly([(18.0,-5.8),(23.4,-4.4),(23.6, 0.4),(18.0, 0.4)], 1.4, 4)),
        (72.0,rounded_poly([(16.8,-5.4),(22.0,-4.2),(22.6, 0.4),(16.8, 0.4)], 1.2, 4))]))
    # 4 heavy continuous horizontal metallic chrome bars (S, matching lower_rad_bar0 & spine_slat0..3 = 5 bars total!)
    for i in range(4):
        zb = 40.6 + i * 7.8
        pod('truck_rad_bar'+str(i),'S',loft('x',[
            ( 3.15,[(-4.8,zb),(-2.0,zb+0.3),(-2.0,zb+3.6),(-4.8,zb+3.3)]),
            (18.60,[(-4.8,zb),(-2.0,zb+0.3),(-2.0,zb+3.6),(-4.8,zb+3.3)])]))
    # Clean uncluttered deep Crimson inner fender cheek (A) supporting the inner headlamp pod!
    pod('truck_cheek','A',loft('x',[
        (22.8,[(-2.2,38.4),(-0.2,38.4),(-0.2,72.0),(-2.2,72.0)]),
        (42.0,[(-2.2,38.8),(-0.2,38.8),(-0.2,72.0),(-2.2,72.0)])]))
    # INNER HALF OF WIDE PROTRUDING HORIZONTAL GLOWING AMBER HEADLAMP POD (bridges cleanly into block X>=42.8!)
    pod('pod_lamp_shroud','A',loft('x',[
        (25.2,[(-4.8,39.2),(-1.4,39.2),(-1.4,54.8),(-4.8,54.8)]),
        (42.0,[(-4.8,39.2),(-1.4,39.2),(-1.4,54.8),(-4.8,54.8)])]))
    pod('pod_lamp_bezel','K',hex_plate('y',-5.05,-4.2,26.2,41.6,40.4,53.6,1.2,1.2,0.88,0.95))
    # Two crisp wide glowing amber chambers on pod + 1 outer chamber on block = iconic triple glowing amber headlamp cluster!
    pod('pod_lamp_l0','L',hex_plate('y',-5.25,-4.4,27.2,33.6,41.8,52.2,0.8,0.8,0.82,0.95))
    pod('pod_lamp_l1','L',hex_plate('y',-5.25,-4.4,34.6,41.0,41.8,52.2,0.8,0.8,0.82,0.95))
    # Sleek horizontal glowing amber turn-signal brow slit right above the headlamp pod (matches reference!)
    pod('pod_brow_bezel','K',hex_plate('y',-3.4,-2.0,28.5,41.6,57.4,61.6,0.9,0.8,0.84,0.95))
    pod('pod_brow_glow','L',hex_plate('y',-3.7,-2.4,29.8,41.0,58.2,60.8,0.6,0.6,0.78,0.95))

    # --- ROBOT FACE (+Y): ROVER MK II MULTI-TIER SWEPT 3D V-CHEST + TINTED WINDSHIELDS & 6-SEGMENT AMBER INTAKES ---
    def sw_y_r(x): return 1.1 + (x-3.2)*(2.5/39.0)
    pod('chest_plate','A',engrave(loft('x',[
        ( 3.4,[(sw_y_r( 3.4)-0.6,47.0),(sw_y_r( 3.4)+0.75,47.4),(sw_y_r( 3.4)+0.75,71.8),(sw_y_r( 3.4)-0.6,72.0)]),
        (16.0,[(sw_y_r(16.0)-0.6,41.6),(sw_y_r(16.0)+0.75,42.0),(sw_y_r(16.0)+0.75,71.8),(sw_y_r(16.0)-0.6,72.0)]),
        (26.5,[(sw_y_r(26.5)-0.6,38.4),(sw_y_r(26.5)+0.75,38.8),(sw_y_r(26.5)+0.75,71.8),(sw_y_r(26.5)-0.6,72.0)]),
        (41.9,[(sw_y_r(41.9)-0.6,38.4),(sw_y_r(41.9)+0.75,38.8),(sw_y_r(41.9)+0.75,71.8),(sw_y_r(41.9)-0.6,72.0)])]),
        seam_cut('y',1.0,4.5,(27.5,38.8),(27.5,51.8),0.65),
        seam_cut('y',1.0,4.5,(27.5,51.8),(41.5,50.5),0.65)))
    # Crisp Rover Mk II swept Titanium-White upper chest brow rail crowning the tinted windshields!
    pod('chest_brow_w','W',loft('x',[
        ( 3.8,[(sw_y_r( 3.8)+0.45,69.6),(sw_y_r( 3.8)+1.08,69.9),(sw_y_r( 3.8)+1.08,71.9),(sw_y_r( 3.8)+0.45,72.0)]),
        (41.4,[(sw_y_r(41.4)+0.45,69.2),(sw_y_r(41.4)+1.08,69.5),(sw_y_r(41.4)+1.08,71.9),(sw_y_r(41.4)+0.45,72.0)])]))
    pod('pec_win_bezel','W',loft('x',[
        ( 4.8,[(sw_y_r( 4.8)+0.35,55.4),(sw_y_r( 4.8)+0.92,55.8),(sw_y_r( 4.8)+0.92,69.8),(sw_y_r( 4.8)+0.35,70.0)]),
        (40.6,[(sw_y_r(40.6)+0.35,51.2),(sw_y_r(40.6)+0.92,51.5),(sw_y_r(40.6)+0.92,69.6),(sw_y_r(40.6)+0.35,69.8)])]))
    pod('pec_win_trim','K',loft('x',[
        ( 5.5,[(sw_y_r( 5.5)+0.45,56.0),(sw_y_r( 5.5)+0.96,56.3),(sw_y_r( 5.5)+0.96,69.2),(sw_y_r( 5.5)+0.45,69.4)]),
        (39.8,[(sw_y_r(39.8)+0.45,52.0),(sw_y_r(39.8)+0.96,52.3),(sw_y_r(39.8)+0.96,69.0),(sw_y_r(39.8)+0.45,69.2)])]))
    pod('pec_window','V',loft('x',[
        ( 6.4,[(sw_y_r( 6.4)+0.55,56.8),(sw_y_r( 6.4)+1.04,57.1),(sw_y_r( 6.4)+1.04,68.6),(sw_y_r( 6.4)+0.55,68.8)]),
        (39.0,[(sw_y_r(39.0)+0.55,52.8),(sw_y_r(39.0)+1.04,53.1),(sw_y_r(39.0)+1.04,68.4),(sw_y_r(39.0)+0.55,68.6)])]))
    pod('pec_wiper','S',loft('x',[
        ( 8.5,[(sw_y_r( 8.5)+0.75,57.6),(sw_y_r( 8.5)+1.10,57.7),(sw_y_r( 8.5)+1.10,58.7),(sw_y_r( 8.5)+0.75,58.8)]),
        (31.5,[(sw_y_r(31.5)+0.75,54.4),(sw_y_r(31.5)+1.10,54.5),(sw_y_r(31.5)+1.10,55.5),(sw_y_r(31.5)+0.75,55.6)])]))
    # Rover Mk II multi-slat center-lower radiator bay + crisp white bevel cheek + 4 stepped silver louvers!
    pod('bot_rad_bay','K',loft('x',[
        (29.2,[(sw_y_r(29.2)+0.25,38.4),(sw_y_r(29.2)+0.92,38.4),(sw_y_r(29.2)+0.92,50.5),(sw_y_r(29.2)+0.25,50.5)]),
        (41.8,[(sw_y_r(41.8)+0.25,38.4),(sw_y_r(41.8)+0.92,38.4),(sw_y_r(41.8)+0.92,50.5),(sw_y_r(41.8)+0.25,50.5)])]))
    pod('bot_rad_col','W',loft('z',[
        (38.4,[(28.6,sw_y_r(28.6)+0.4),(31.6,sw_y_r(31.6)+0.4),(31.6,sw_y_r(31.6)+1.08),(28.6,sw_y_r(28.6)+1.08)]),
        (50.6,[(26.8,sw_y_r(26.8)+0.4),(30.0,sw_y_r(30.0)+0.4),(30.0,sw_y_r(30.0)+1.08),(26.8,sw_y_r(26.8)+1.08)])]))
    for i in range(4):
        zb = 39.2 + i*2.75
        pod('bot_rad_slat'+str(i),'S',loft('x',[
            (30.8,[(sw_y_r(30.8)+0.55,zb),(sw_y_r(30.8)+1.10,zb),(sw_y_r(30.8)+1.10,zb+1.65),(sw_y_r(30.8)+0.55,zb+1.65)]),
            (41.4,[(sw_y_r(41.4)+0.55,zb),(sw_y_r(41.4)+1.10,zb),(sw_y_r(41.4)+1.10,zb+1.65),(sw_y_r(41.4)+0.55,zb+1.65)])]))
    # Rover Mk II 6-segment diagonal glowing amber chest intake bar (matching rover.py L186-189!)
    pod('pec_light_bezel','K',loft('x',[
        ( 5.8,[(sw_y_r( 5.8)+0.35,47.4),(sw_y_r( 5.8)+0.94,47.7),(sw_y_r( 5.8)+0.94,54.2),(sw_y_r( 5.8)+0.35,54.4)]),
        (26.8,[(sw_y_r(26.8)+0.35,40.2),(sw_y_r(26.8)+0.94,40.5),(sw_y_r(26.8)+0.94,48.8),(sw_y_r(26.8)+0.35,49.0)])]))
    for kseg in range(6):
        xa = 6.8 + kseg * 3.25
        xb = xa + 2.45
        za = 48.6 - (xa - 5.8) * (7.2 / 21.0)
        zb = 48.6 - (xb - 5.8) * (7.2 / 21.0)
        pod('pec_amber_'+str(kseg),'L',loft('x',[
            (xa,[(sw_y_r(xa)+0.55,za),(sw_y_r(xa)+1.10,za+0.2),(sw_y_r(xa)+1.10,za+3.9),(sw_y_r(xa)+0.55,za+4.1)]),
            (xb,[(sw_y_r(xb)+0.55,zb),(sw_y_r(xb)+1.10,zb+0.2),(sw_y_r(xb)+1.10,zb+3.9),(sw_y_r(xb)+0.55,zb+4.1)])]))
    pbore=C('z',36,74,22.8,.3,2.1)
    for n,(g,k,obj) in list(d.shapes.items()):
        if g.startswith('pod'):
            d.shapes[n]=(g,k,obj.cut(pbore if g[-1]=='R' else mirror(pbore)))

    # 5. FULL-WIDTH HEAVY CHAMFERED BRIGHT TITANIUM-WHITE (W) ARMORED BUMPER + GLOWING AMBER FOG BARS!
    c=d.family('corner',True)
    c('bumper_wing','W',engrave(loft('z',[
        ( 9.5,rounded_poly([(37.5,21.0),(64.5,21.0),(69.5,25.0),(69.5,39.5),(65.0,41.0),(37.5,41.0)], 2.0, 4)),
        (13.0,rounded_poly([(37.0,20.9),(66.8,20.9),(70.2,24.2),(70.2,40.0),(66.5,41.0),(37.0,41.0)], 2.2, 4)),
        (29.0,rounded_poly([(37.0,20.9),(66.8,20.9),(70.2,24.2),(70.2,40.0),(66.5,41.0),(37.0,41.0)], 2.2, 4)),
        (33.5,rounded_poly([(37.5,21.5),(64.5,21.5),(68.5,25.2),(68.5,39.5),(65.0,40.8),(37.5,40.8)], 2.0, 4))]).cut(B(40.3,66.7,19,42,11.6,27.4)),
        seam_cut('x',69.2,71.0,(24,22),(39,22),0.75),
        seam_cut('x',69.2,71.0,(24,27),(39,27),0.65)))
    c('side_reflector','L',hex_plate('x',68.8,70.8,24.5,35.5,14.2,17.4,1.0,0.8,0.78,0.95))
    c('wing_top_bevel','K',chisel('z',33.0,34.2,[(39.5,22.8),(63.5,22.8),(66.5,26.0),(66.5,37.0),(39.5,37.0)],0.84,0.94))

    pad=d.family('pad',True)
    # Heavy chamfered Bright Titanium-White (W) front bumper housing wrapping glowing amber fog bar!
    pad('bumper_shoe','W',loft('y',[
        (17.1,[(38.0,10.6),(64.6,10.6),(69.0,14.2),(69.0,25.6),(65.0,27.0),(38.0,27.0)]),
        (19.0,[(37.65,9.8),(66.4, 9.8),(69.6,13.0),(69.6,26.0),(66.6,27.2),(37.65,27.2)]),
        (20.45,[(37.65,9.8),(66.4,9.8),(69.6,13.0),(69.6,26.0),(66.6,27.2),(37.65,27.2)])]))
    pad('bumper_core','K',panel('y',20.0,40.5,40.7,66.3,12.0,27.0,1))
    # Deep recessed charcoal pocket + bold wide glowing warm-amber horizontal fog-lamp bar (directly under headlamps!)
    pad('lamp_shroud','K',hex_plate('y',16.7,18.0,39.8,63.2,12.2,24.4,1.8,1.5,0.86,0.95))
    pad('fog_glow_main','L',hex_plate('y',16.4,17.5,41.8,60.4,14.2,22.0,1.2,1.0,0.80,0.95))
    pad('fog_rib_mid','K',B(41.5,60.7,16.3,17.2,17.6,18.6))
    # Outer lower amber corner slit + solid Titanium-White outer bumper cheek
    pad('fog_corner_slit','L',hex_plate('y',16.6,17.5,63.2,67.6,13.6,16.2,0.8,0.6,0.78,0.95))
    pad('bull_upright','W',hex_plate('y',16.8,18.4,63.2,68.6,17.0,25.8,1.2,1.2,0.84,0.95))
    chase=slot('x',-72,72,22,22,15.2,0,2.58)
    for n,(g,k,obj) in list(d.shapes.items()):
        if g.startswith('pad'):d.shapes[n]=(g,k,obj.cut(chase))

    # 6. PARTS 2 & 3 (LEFT/RIGHT): HIGH-POLY CURVED STEPPED CRIMSON FENDERS + OUTER AMBER HEADLAMP WRAP + WHITE ARCH FLARES!
    block=d.family('block',True)
    def fender_step_sec(x_out, z_lo=35.4, z_in=72.0, z_hi=72.0, r_top=4.8, r_bot=4.2):
        pts=[(42.8,z_lo)]
        pts+=arc_pts(x_out-r_bot,z_lo+r_bot,r_bot,r_bot,-90,0,9)
        pts+=arc_pts(x_out-r_top,z_hi-r_top,r_top,r_top,0,90,9)
        pts+=[(42.8,z_in)]
        return pts
    block('forward_lamp','A',engrave(loft('y',[
        (-3.6,  fender_step_sec(61.5, 37.6, 56.0, 55.2, 3.2, 3.4)),
        (-1.0,  fender_step_sec(62.8, 36.8, 58.6, 57.6, 3.8, 3.6)),
        ( 2.8,  fender_step_sec(63.8, 36.2, 62.0, 60.2, 4.4, 3.8)),
        ( 6.5,  fender_step_sec(64.4, 35.8, 67.2, 66.2, 5.0, 4.0)),
        (10.5,  fender_step_sec(64.8, 35.6, 72.0, 72.0, 5.2, 4.2)),
        (18.0,  fender_step_sec(64.8, 35.4, 72.0, 72.0, 5.2, 4.2)),
        (29.0,  fender_step_sec(64.8, 35.4, 72.0, 72.0, 5.2, 4.2)),
        (42.00, fender_step_sec(64.8, 35.4, 72.0, 72.0, 5.2, 4.2))]),
        seam_cut('x',60.0,65.8,(22.5,36.5),(22.5,71.0),0.75),
        seam_cut('x',60.0,65.8,(11.0,55.5),(29.0,55.5),0.65)))
    # Side fender aerodynamic gill louvre inset
    block('fender_side_gill','K',hex_plate('x',64.1,65.3,13.5,20.5,58.5,64.8,1.2,1.2,0.82,0.95))
    # Outer wrap of the wide horizontal glowing warm-amber headlamp pod (continuous with pod_lamp_l0/l1!)
    block('headlamp_housing','K',hex_plate('y',-4.9,-2.8,43.0,60.2,40.4,53.6,1.2,1.2,0.88,0.95))
    block('headlamp_lens_out','L',hex_plate('y',-5.2,-3.4,43.6,58.8,41.8,52.2,0.8,0.8,0.82,0.95))
    block('headlamp_div','K',B(50.6,51.8,-5.3,-3.6,41.6,52.4))
    # Outer wrap glowing amber side turn-signal around fender corner!
    block('headlamp_side_glow','L',hex_plate('x',60.2,63.2,-1.5,6.8,42.5,51.5,1.0,1.0,0.80,0.95))
    # Outer half of horizontal glowing amber brow signal aligned cleanly level with pod_brow_glow!
    block('brow_sig_bezel','K',hex_plate('y',0.6,5.8,43.2,57.4,57.4,61.6,0.9,0.8,0.84,0.95))
    block('brow_signal','L',hex_plate('y',0.2,4.8,44.2,56.2,58.2,60.8,0.6,0.6,0.78,0.95))
    # Bold chamfered & curved Bright Titanium-White (W) angular wheel-arch flare transition feeding into shoulder arch_lip!
    block('fender_arch_w','W',loft('x',[
        (62.2,rounded_poly([(29.0,35.6),(42.0,35.6),(42.0,58.5),(35.5,58.5),(29.0,45.0)], 1.6, 4)),
        (65.4,rounded_poly([(30.5,36.2),(42.0,36.2),(42.0,57.5),(36.5,57.5),(30.5,45.5)], 1.6, 4))]))
    block('shoulder_accent','K',chisel('z',35.2,37.4,[(43.8,14.5),(57.0,17.0),(61.2,26.0),(43.8,24.5)],0.82,0.95))

    # 7. SLEEK COMPOUND-CURVED CRIMSON LONGNOSE BONNET (CONTINUOUS WITH header_rear, THIN COBALT CENTER STRIPE!)
    hood=d.family('bonnet')
    hp=d.family('bonnet',True,True)
    hp('hood_shell','A',engrave(curved_loft('y',[
        (19.85, bonnet_half_sec(19.85, 0.0, 42.1, 3.6)),
        (30.0,  bonnet_half_sec(30.0,  0.0, 42.1, 3.6)),
        (40.0,  bonnet_half_sec(40.0,  0.0, 42.1, 3.6)),
        (51.0,  bonnet_half_sec(51.0,  0.0, 42.1, 3.6)),
        (61.2,  bonnet_half_sec(61.2,  0.0, 42.1, 3.6))]),
        seam_cut('z',79.0,86.0,(21.0,22.0),(22.0,59.0),0.7),
        seam_cut('z',79.0,86.0,(14.5,21.0),(16.0,59.0),0.65)))
    fw_xs = [17.0 + (40.5 - 17.0) * i / 8 for i in range(9)]
    fw_pts = [(17.0, 73.2), (40.5, 73.2)] + [(x, hood_top_z(x, 19.85) - 0.3) for x in reversed(fw_xs)]
    hp('hood_front_wall','A',profile('y',19.85,23.8,fw_pts))
    hp('bonnet_flank','A',profile('x',38.0,42.1,[(19.85,41),(24,37),(52,37),(61.2,50),(61.2,73.5),(40.0,73.2),(19.85,72.4)]))
    hp('hood_vent_bay','K',hex_plate('z',79.4,81.2,23.5,33.5,39.0,54.5,1.8,1.8,0.84,0.94))
    for i in range(3):
        yv=40.8+i*4.4
        hp('hood_louver'+str(i),'G',chisel('z',80.8,81.8,[(24.8,yv),(32.2,yv+0.4),(32.2,yv+2.2),(24.8,yv+1.8)],0.72,0.95))
    # Continuous Crimson power ridge + subtle Royal Cobalt center power-channel accent (matches reference!)
    hood('racing_stripe','A',loft('y',[
        (19.85, ridge_sec(19.85, 10.0, 12.0, 1.1)),
        (40.0,  ridge_sec(40.0,  12.2, 14.2, 1.1)),
        (61.2,  ridge_sec(61.2,  14.4, 16.4, 1.1))]).fuse(loft('y',[
        (17.55, sym([(0, hood_top_z(0,17.55)+1.15),(8.1, hood_top_z(8.1,17.55)+0.7),(8.1, 76.2),(0, 76.2)])),
        (20.4,  sym([(0, hood_top_z(0,20.4)+1.15), (8.1, hood_top_z(8.1,20.4)+0.7), (8.1, 76.2),(0, 76.2)]))])))
    hood('bonnet_center_blue','B',loft('y',[
        (17.6, sym([(0, hood_top_z(0,17.6)+1.30),(4.0, hood_top_z(4.0,17.6)+1.20),(4.0, 77.5),(0, 77.5)])),
        (40.0, sym([(0, hood_top_z(0,40.0)+1.35),(4.8, hood_top_z(4.8,40.0)+1.25),(4.8, 77.5),(0, 77.5)])),
        (61.2, sym([(0, hood_top_z(0,61.2)+1.35),(5.4, hood_top_z(5.4,61.2)+1.25),(5.4, 77.5),(0, 77.5)]))]))
    def cowl_sec(y, x_start=7.4, x_end=38.2):
        xs = [x_start + (x_end - x_start) * i / 10 for i in range(11)]
        top = [(x, hood_top_z(x, y)) for x in xs]
        bot = [(x, max(76.6, hood_top_z(x, y) - 3.6)) for x in reversed(xs)]
        return top + bot
    hp('cowl_return','A',loft('y',[
        (60.6, cowl_sec(60.6, 7.4, 38.4)),
        (68.0, cowl_sec(68.0, 7.4, 37.8)),
        (75.5, cowl_sec(75.5, 7.4, 36.8))]))
    hood('cowl_center','A',loft('y',[
        (60.6, sym([(0, hood_top_z(0,60.6)+1.15),(8.2, hood_top_z(8.2,60.6)+0.6),(8.2, 77.5),(0, 77.5)])),
        (66.2, sym([(0, hood_top_z(0,66.2)+1.15),(8.2, hood_top_z(8.2,66.2)+0.6),(8.2, 77.5),(0, 77.5)]))]))

    # Fixed inner engine cowl & floor + kinematic guides (unchanged precision clearances!)
    back=d.family('torso');bp=d.family('torso',True,True)
    back('engine_roof','A',bevel('z',69,72,-34,34,60,104,3,1))
    back('cowl_stripe','B',B(-6,6,61,99,71,73))
    bp('engine_cheek','A',bevel('x',31,36,59,103,26,69,4,1))
    bp('telescopic_guide','G',panel('x',36,36.9,61,102,50,56,1))
    back('bonnet_floor','G',bevel('z',23,28,-35,35,64,105,5,1).cut(B(-3.1,3.1,60,110,18,27)))

    p('wing_post','G',panel('x',3,5.55,12,27,14,28,2).cut(C('x',2,7,22,22,2.49)))
    front('wing_rail','S',C('x',-47,47,22,22,2.25))
    for n,(g,k,obj) in list(d.shapes.items()):
        if g.startswith('corner'):
            d.shapes[n]=(g,k,obj.cut(C('x',-80,80,22,22,2.57)))

    bp('guide_rod','G',C('y',40,101,13,75.8,1.77))
    bp('guide_foot','G',panel('y',98,103,10,16,69,77,1))
    hp('guide_shoe','O',panel('y',41,53,9.6,16.4,73.18,80.0,1))
    for n,(g,k,obj) in list(d.shapes.items()):
        if g=='bonnet':
            d.shapes[n]=(g,k,obj.cut(C('y',15,65,13,75.8,2.1),C('y',15,65,-13,75.8,2.1)))
    for n,(g,k,obj) in list(d.shapes.items()):
        if g=='grille' and n.startswith(('pivot_cap','pivot_base')):
            clearance=B(38.6,48,10.4,24,32,54).fuse(B(42.2,54,5.8,24,34.8,73.5))
            d.shapes[n]=(g,k,obj.cut(clearance if n.endswith('R') else mirror(clearance)))

    block('lamp_dowel','G',C('x',37.28,48,32,64,1.98))
    chase=slot('x',37.1,42.4,30,42,0,22,2.29).fuse(slot('x',37.1,42.4,30,64,2,0,2.29))
    for n,(g,k,obj) in list(d.shapes.items()):
        if g=='bonnet' and n.startswith(('bonnet_flank',)):
            d.shapes[n]=(g,k,obj.cut(chase if n.endswith('R') else mirror(chase)))

    d.add('swing','chest_link','G',slot('x',-2.66,2.66,22,22,50,0,4.26).cut(
        C('x',-4,4,22,22,2.56),C('x',-4,4,72,22,2.56)))
    bp('swing_ear','G',C('x',3,8,72,22,4.26))
    for n,(g,k,obj) in list(d.shapes.items()):
        if g=='torso' and n in ('bonnet_floor','swing_ear_R','swing_ear_L'):
            d.shapes[n]=(g,k,obj.cut(C('x',-42,42,72,22,2.49)))
        if g=='grille' and n not in ('wing_rail','wing_post_R','wing_post_L'):
            lo,hi=bounds(obj)
            if lo[0]<8.6 and hi[0]>-8.6 and hi[1]>17.1:
                d.shapes[n]=(g,k,obj.cut(B(-8.6,8.6,17.1,46,0,90)))
    back('swing_pin','S',C('x',-7.95,7.95,72,22,2.24))
