"""Common grille carrier, swept lamp banks, hollow bonnet and moving fenders."""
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
    front('skid','G',loft('z',[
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
    front('header_ridge','S',loft('y',[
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
    # Fixed radiator. Tie both cheeks into the central rail, header and sill.
    pod=p
    front('core_web','K',B(-17.7,17.7,-2.55,1.35,36.2,74))
    p('cheek_web','A',B(16,39.5,-1.25,1.2,68,74.1))
    p('sill_web','K',B(12.5,30,-.65,1.65,35.8,42))
    pod('pod_hull','K',loft('x',[
        ( 3.15,[(-2.2,45.8),( 1.1,46.8),( 1.5,49.0),( 1.5,69.8),( 1.1,72.0),(-2.2,72.0),(-2.4,69.5),(-2.4,44.8)]),
        (16.0,[(-2.2,40.8),( 1.9,41.6),( 2.3,44.0),( 2.3,69.8),( 1.9,72.0),(-2.2,72.0),(-2.4,69.5),(-2.4,40.2)]),
        (23.5,[(-2.0,38.4),( 2.5,38.4),( 2.9,41.0),( 2.9,69.8),( 2.5,72.0),(-2.0,72.0),(-2.2,69.5),(-2.2,38.4)]),
        (42.2,[(-1.4,38.4),( 3.6,38.4),( 4.0,41.0),( 4.0,69.5),( 3.6,72.0),(-1.4,72.0),(-1.6,69.2),(-1.6,38.8)])]))

    # One tapered radiator, flanked by two swept intake banks. These faces
    # point forward both when the grille is seated and when it forms the chest.
    for name in ('lower_rad_col_R','lower_rad_col_L','lower_rad_bar0'):
        del d.shapes[name]
    front('radiator_throat','D',chisel('y',-5.52,.26,[(-11,29),(11,29),(16,72),(-16,72)],.99,.96))
    for j in range(5):
        z=32.8+j*7.79
        w=10.3+.84*j
        def slat(x,y,rise):
            return (x,[(y+1.1,z+rise),(y,z+1.18+rise),(y,z+3.37+rise),(y+1.44,z+4.82+rise),(-4.52,z+4.76+rise),(-4.52,z+rise)])
        front('radiator_vane'+str(j),'S',loft('x',[slat(-w,-7.05,1.18),slat(.2-w*.81,-8.17,.25),slat(0,-8.71,0),slat(w*.81-.2,-8.17,.25),slat(w,-7.05,1.18)]))
    front('chin_guard','W',chisel('y',-7.46,-3.8,[(-14.6,33),(-10,27.1),(10,27.1),(14.6,33.0),(10,31.4),(-10,31.4)],.86,.94))
    p('radiator_rim','W',loft('z',[
        (29,octa(9.8,14.6,-7.17,.3,1.35)),(35,octa(10.4,15.1,-7.88,.3,1.37)),
        (63,octa(13.65,17.25,-7.87,.3,1.2)),(74,octa(14.55,19.5,-7.43,.4,1.34))]))
    for i in range(3):
        x=3+3.4*i
        p('matrix_'+str(i),'G',B(x,x+.46,-5.74,-4.82,33,71.6))
    front('crest_recess','G',chisel('y',-6.75,-3.4,[(-10,81),(10,81),(7,76),(-7,76)]))
    front('crest_insert','B',chisel('y',-7,-4.7,[(-7,80),(7,80),(5,77),(-5,77)]))
    front('crest_split','S',profile('y',-7.3,-5.7,[(-2.8,79.6),(2.8,79.6),(0,77.3)]))
    pod('lamp_back','O',chisel('y',-5.18,.25,[(13,33.3),(19.5,32.4),(32,40),(42,43),(42,73),(15.1,71.8)],.97,.95))
    pod('pec_shadow','D',chisel('y',-6.22,-2.4,[(14.4,36.7),(35.2,47.9),(42.05,55),(42,76),(16.64,69.9)],.99,.93))
    for i in range(4):
        z=40.5+6.65*i
        x=14.48+.67*i
        pod('intake_fin_'+str(i),'G',loft('x',[
            (x,[(z1,z+dh) for z1,dh in [(-7.5,0),(-7.9,1),(-6.03,3.86),(-4.1,3.9),(-4,0)]]),
            (41.4,[(z1,z+dh) for z1,dh in [(-6.1,7.8),(-6.7,9),(-5,11.56),(-3,11.6),(-3,7.8)]])]))
    for i in range(6):
        x=22+3.33*i
        pod('vent_wall'+str(i),'K',panel('y',-6.54,-4,x,x+.78,61+i,70+i,.29))
    pod('lamp_beam','A',chisel('y',-7.3,-3.7,[(14.85,32.3),(22.8,36.6),(26.5,47.5),(41.8,52.2),(42.1,63.3),(23.7,57.2),(18.5,41),(14.8,39.7)],.95,.98))
    pod('lamp_bezel','D',chisel('y',-7.71,-5.35,[(23.5,49.2),(41.6,55.8),(41.65,62.3),(24.9,56.7)],.98,.96))
    pod('lamp_rim','H',chisel('y',-8.05,-6.1,[(24.4,49.72),(41.65,55.92),(41.67,61.56),(25.28,55.98)],.99,.97))
    for i in range(7):
        x=25.36+2.28*i
        z=51.1+i*.795
        pod('amber_cell_'+str(i),'L',chisel('y',-8.43,-6.3,[(x,z),(x+1.81,z+.61),(x+1.86,z+4.48),(x+.35,z+3.88)],.9,.96))
    pod('pec_rail','A',chisel('y',-6.78,-1,[(13.7,71.5),(40.9,74.6),(42.1,84.3),(35.4,83.5),(20.6,78.6)],.94,.97))
    pod('pectoral_yoke','W',loft('x',[
        (9.3,octa( -7.72,-3.1,71,74.7,.74)),(16.2,octa(-8.04,-3.1,69.3,75.9,1.06)),
        (32.2,octa(-7.25,-1.8,73.7,78.9,1.1)),(41.95,octa(-6.32,-1.8,77,82.3,1.06))]))
    pod('pec_brow','K',chisel('y',-7.16,-3.4,[(29.1,79.4),(39.8,82),(40,85.2),(29.5,83.8)],.97,.94))
    pod('pec_brow_glass','L',chisel('y',-7.44,-5,[(30.7,80.8),(38.4,82.6),(38.4,84.3),(30.8,83.1)],.91,.97))
    pod('pectoral_miter','W',chisel('y',-6.45,-1,[(21,31.4),(26,43.5),(41.9,51.7),(40.3,40.9),(28.3,33.5)],.87,.94))
    pod('miter_intake','K',chisel('y',-6.86,-4,[(29,36),(37,40.1),(38,45.7),(28,41.2)],.9,.97))
    for i in range(3):
        x=29.4+i*2.28
        pod('miter_port'+str(i),'G',chisel('y',-7.1,-5,[(x,37.8+i),(x+1.2,38.4+i),(x+1.8,41.4+i),(x+.5,40.8+i)],.89,.94))
    for i,(x,z) in enumerate([(12.75,36),(15.75,66.6),(19,73.5),(37.7,78),(26,39.7)]):
        p('bezel_fixing'+str(i),'G',hex_nut('y',-8.19,-4.6,x,z,.81,.32))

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
    c('wing_top_bevel','K',chisel('z',33.0,34.03,[(39.5,22.8),(63.5,22.8),(66.5,26.0),(66.5,37.0),(39.5,37.0)],0.84,0.94))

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
    block('headlamp_housing','G',chisel('y',-5.48,-2.5,[(43,44),(58,42),(62,45),(60.6,54.4),(43,56.6)],.92,.95))
    block('lens_bed','K',chisel('y',-5.73,-4.8,[(43,45.6),(59,44.8),(59.7,53.6),(43,55.7)],.98,.98))
    for i in range(2):
        x=43.35+i*7.84
        z=47-i*.73
        block('lens_'+str(i),'L',chisel('y',-6.18,-4.65,[(x,z),(x+6.95,z-.64),(x+6.95,z+6.55),(x,z+7.36)],.89,.94))
    block('wrap_lip','W',chisel('y',-6.32,-2.04,[(43,43.1),(58,40),(62.4,42.3),(62.4,51),(60,51),(58,44),(43,46.1)],.95,.99))
    block('wrap_spear','W',chisel('x',61,65.28,[(-2.1,42.2),(17,40.5),(29,44.8),(35.9,57),(40.8,57.2),(40.8,61.5),(32,61.5),(21,49),(1.3,50)],.99,.92))
    block('side_blade','G',chisel('x',64.3,65.56,[(5,45),(22,44.5),(30,54),(21,47.2),(6,47.9)],.98,.93))
    # Outer wrap glowing amber side turn-signal around fender corner!
    block('headlamp_side_glow','L',hex_plate('x',60.2,63.2,-1.5,6.8,42.5,51.5,1.0,1.0,0.80,0.95))
    # Outer half of horizontal glowing amber brow signal aligned cleanly level with pod_brow_glow!
    block('brow_sig_bezel','K',hex_plate('y',0.6,5.8,43.2,57.4,57.4,61.6,0.9,0.8,0.84,0.95))
    block('brow_signal','L',hex_plate('y',0.2,4.8,44.2,56.2,58.2,60.8,0.6,0.6,0.78,0.95))
    # Bold chamfered & curved Bright Titanium-White (W) angular wheel-arch flare transition feeding into shoulder arch_lip!
    block('fender_arch_w','W',loft('x',[
        (62.2,rounded_poly([(29.0,35.6),(42.0,35.6),(42.0,58.5),(35.5,58.5),(29.0,45.0)], 1.6, 4)),
        (65.4,rounded_poly([(30.5,36.2),(42.0,36.2),(42.0,57.5),(36.5,57.5),(30.5,45.5)], 1.6, 4))]))
    for i in range(3):
        block('gill_vane'+str(i),'S',B(64.7,65.59,14.4+1.92*i,15.2+1.92*i,59.4,63.7))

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
    hood('racing_stripe','S',loft('y',[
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

    # Parallel polished bumper tubes and their dark couplers.
    for i,z in enumerate([13.6,23.4]):
        front('bumper_tube_'+str(i),'G',C('x',-32.5,32.5,-4,z,1.84))
        p('bumper_band_'+str(i),'K',C('x',18,21,-4,z,2.32))
        p('bumper_bracket_'+str(i),'G',B(25,31,-4,5,z-1.55,z+1.55))

    # The lower surface of the painted lamp housing forms a bearing land.
    for n,(g,c,obj) in list(d.shapes.items()):
        if not g.startswith('block'):continue
        if bounds(obj)[0,2]<42.3:
            obj=obj.cut(B(-80,80,-10,44,0,42.3))
        bit=C('z',32,51,53.6,9.8,2.04)
        if n.startswith('forward_lamp'):
            relief=B(42.42,65,16.9,43,39,45.1)
            obj=obj.cut(bit if g.endswith('R') else mirror(bit),relief if g.endswith('R') else mirror(relief))
        if obj is None or not len(obj.solids()):del d.shapes[n]
        else:d.shapes[n]=(g,c,obj)
    block('mantle_pin','H',C('z',34.8,50.55,53.6,9.8,1.72).fuse(C('z',34.55,36.05,53.6,9.8,3.16)).cut(C('z',34.2,35.28,53.6,9.8,2.38),C('z',34,36.8,53.6,9.8,1.08)))
    block('fender_sole','O',chisel('z',43.42,46.9,[(44,21),(53,16),(64,23),(64,31),(53,41.3),(43.2,40.9)],.94,.98))
    block('socket_brow','J',chisel('z',42.88,46.4,[(44.2,36),(46,29),(61,21),(62,25),(54,32)],.9,.98))
    block('socket_glint','L',chisel('z',42.3,45,[(47.5,32.5),(49,29.8),(59,24),(57,27.4)],.94,.98))

    block('beveled_flank','A',chisel('z',42.36,46.8,[(43.4,17),(61.9,17.3),(53.7,23.2),(48,26.3),(43.4,35.8)],.91,.96))
    block('outer_fold','A',chisel('z',42.26,47.4,[(46.8,40.9),(54.3,30.9),(62.8,25.6),(63.9,33.2),(56.2,40.6)],.9,.94))
    block('lower_cove','K',chisel('z',42.27,46.2,[(55.4,40.7),(62.1,34.4),(64,34.7),(64,41.6)],.92,.97))
    block('plate_screw','G',hex_nut('z',42.18,45.3,55.9,35.7,.98,.36))
    # Inboard skirt over each end of the folded bumper. 
    p('sternum','G',chisel('y',-6.1,3.8,[(13.3,12),(20,11.6),(32,24),(32,28.2),(27.5,29.5),(23,24.7)],.9,.98))
    p('sternum_plate','W',chisel('y',-6.5,-3.2,[(16.7,11.8),(21.6,12.2),(33,24.2),(31,27.6),(26.9,26.4)],.88,.93))
    p('sternum_pip','G',hex_nut('y',-6.7,-5.6,28.7,23.65,1.18,.45))
